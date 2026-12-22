#include "SensorManagerComponent.h"
#include "ImuSensorComponent.h"
#include "SensorDefinition.h"
#include "SensorJson.h"
#include "Dom/JsonObject.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "JsonObjectConverter.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"

namespace
{
bool ReadJson(const FString& Path, TSharedPtr<FJsonObject>& Object)
{
    FString Text;
    return FFileHelper::LoadFileToString(Text, *Path) && XoviumSensors::ParseUniqueJsonObject(Text,Object);
}
bool Pose(const TSharedPtr<FJsonObject>& Object, FTransform& Result)
{
    const TArray<TSharedPtr<FJsonValue>>* Values;
    if (!Object || !Object->TryGetArrayField(TEXT("pose"), Values) || Values->Num() != 6) return false;
    double V[6];
    for (int32 I = 0; I < 6; ++I) if (!(*Values)[I]->TryGetNumber(V[I]) || !FMath::IsFinite(V[I])) return false;
    Result = FTransform(XoviumSensors::FluRotation(FVector(V[3], V[4], V[5])), FVector(V[0], V[1], V[2]));
    return true;
}
TSharedPtr<FJsonObject> ObjectValue(const TSharedPtr<FJsonValue>& Value)
{
    return Value && Value->Type == EJson::Object ? Value->AsObject() : nullptr;
}
}

bool USensorManagerComponent::LoadModel(const FString& Path)
{
    TSharedPtr<FJsonObject> Document;
    const TArray<TSharedPtr<FJsonValue>> *Links, *Definitions;
    FString Frame, Units;
    if (!ReadJson(Path, Document) || !Document->TryGetStringField(TEXT("frame"), Frame) || Frame != TEXT("FLU")
        || !Document->TryGetStringField(TEXT("units"), Units) || Units != TEXT("m")
        || !Document->TryGetArrayField(TEXT("links"), Links) || !Document->TryGetArrayField(TEXT("sensors"), Definitions))
        return Reject(TEXT("Cannot read sensor model: expected project.json with FLU/metre links and sensors."));
    ImportDiagnostics.Reset();
    TMap<FString, FTransform> LinkPoses;
    for (const auto& Value : *Links)
    {
        auto Link = ObjectValue(Value); FString Name; FTransform Transform;
        if (Link && Link->TryGetStringField(TEXT("name"), Name) && Pose(Link, Transform)) LinkPoses.Add(Name, Transform);
    }
    TMap<FString, FString> FixedParents;
    TSet<FString> Articulated;
    const TArray<TSharedPtr<FJsonValue>>* Joints;
    if (Document->TryGetArrayField(TEXT("joints"), Joints)) for (const auto& Value : *Joints)
    {
        auto Joint = ObjectValue(Value); FString Parent, Child, Type;
        if (Joint && Joint->TryGetStringField(TEXT("parent"), Parent) && Joint->TryGetStringField(TEXT("child"), Child) && Joint->TryGetStringField(TEXT("type"), Type))
        {
            if (Type == TEXT("fixed")) FixedParents.Add(Child, Parent);
            else Articulated.Add(Child);
        }
    }
    auto Rigid = [&](FString Name) {
        TSet<FString> Seen;
        while (Name != TEXT("base_link"))
        {
            if (Seen.Contains(Name) || Articulated.Contains(Name) || !FixedParents.Contains(Name)) return false;
            Seen.Add(Name); Name = FixedParents[Name];
        }
        return LinkPoses.Contains(Name);
    };
    auto* Definition = LoadObject<USensorDefinition>(nullptr, TEXT("/XoviumSensors/DA_GenericIMU.DA_GenericIMU"));

    for (const auto& Value : *Definitions)
    {
        auto Sensor = ObjectValue(Value); FString Kind, Parent, Error; FTransform Local;
        ESimSensorKind SensorKind;
        if (!Sensor || !Sensor->TryGetStringField(TEXT("type"), Kind)) { ImportDiagnostics.Add(TEXT("Malformed sensor entry.")); continue; }
        if (!XoviumSensors::ParseKind(Kind, SensorKind)) { ImportDiagnostics.Add(Kind + TEXT(": unknown sensor type")); continue; }
        FSimSensorConfiguration Config = XoviumSensors::Defaults(SensorKind);
        const TSubclassOf<USimSensorComponent> Class = SensorKind == ESimSensorKind::Imu && Definition && Definition->SensorClass
            ? Definition->SensorClass : ClassForKind(SensorKind);
        bool Valid = Sensor->TryGetStringField(TEXT("id"), Config.SensorId)
            && Sensor->TryGetStringField(TEXT("name"), Config.SensorName)
            && Sensor->TryGetStringField(TEXT("parent"), Parent) && Pose(Sensor, Local)
            && Sensor->TryGetBoolField(TEXT("enabled"), Config.bEnabled)
            && Sensor->TryGetNumberField(TEXT("rate_hz"), Config.UpdateRateHz);
        if (Valid && (!LinkPoses.Contains(Parent) || !Rigid(Parent)))
        { Error = TEXT("mount must be on base_link or a fixed child; articulated mounts are unsupported"); Valid = false; }
        if (Valid)
        {
            // Exported link poses are already resolved in the model frame.
            const FTransform Mount = Local * LinkPoses[Parent];
            Config.PositionFluM = Mount.GetTranslation(); Config.RotationFluRad = XoviumSensors::QuaternionRpy(Mount.GetRotation());
            const TSharedPtr<FJsonObject>* Parameters;
            if (!Sensor->TryGetObjectField(TEXT("parameters"), Parameters)) Valid = false;
            else
            {
                auto Number = [&](const TCHAR* Key, double& Out) {
                    if ((*Parameters)->HasField(Key) && !(*Parameters)->TryGetNumberField(Key, Out)) Valid = false;
                };
                auto Integer = [&](const TCHAR* Key, int32& Out) {
                    double Value = Out; Number(Key, Value);
                    if (!FMath::IsFinite(Value) || Value < 1 || Value > MAX_int32 || FMath::FloorToDouble(Value) != Value) Valid = false;
                    else Out = static_cast<int32>(Value);
                };
                if((*Parameters)->HasField(TEXT("triggered"))&&!(*Parameters)->TryGetBoolField(TEXT("triggered"),Config.Camera.bTriggered))Valid=false;
                if(SensorKind==ESimSensorKind::Lidar||SensorKind==ESimSensorKind::GpuLidar||SensorKind==ESimSensorKind::RayLidar)
                {
                    auto Bool=[&](const TCHAR* Key,bool& Out){if((*Parameters)->HasField(Key)&&!(*Parameters)->TryGetBoolField(Key,Out))Valid=false;};
                    Bool(TEXT("publish_point_cloud"),Config.Lidar.bPublishPointCloud);Bool(TEXT("ignore_owner"),Config.Lidar.bIgnoreOwner);Bool(TEXT("trace_complex"),Config.Lidar.bTraceComplex);
                    if((*Parameters)->HasField(TEXT("frame_id"))&&!(*Parameters)->TryGetStringField(TEXT("frame_id"),Config.Lidar.FrameId))Valid=false;
                    if((*Parameters)->HasField(TEXT("collision_channel")))
                    {double Channel=0;Number(TEXT("collision_channel"),Channel);if(!FMath::IsFinite(Channel)||Channel<0||Channel>=ECC_MAX||FMath::FloorToDouble(Channel)!=Channel)Valid=false;else Config.Lidar.CollisionChannel=static_cast<ECollisionChannel>(int32(Channel));}
                    Number(TEXT("bias"),Config.Bias);
                    TSet<FString> Allowed{TEXT("horizontal_samples"),TEXT("vertical_samples"),TEXT("horizontal_min_angle"),TEXT("horizontal_max_angle"),TEXT("vertical_min_angle"),TEXT("vertical_max_angle"),TEXT("min_range"),TEXT("max_range"),TEXT("noise"),TEXT("noise_stddev"),TEXT("bias"),TEXT("publish_point_cloud"),TEXT("ignore_owner"),TEXT("trace_complex"),TEXT("collision_channel"),TEXT("frame_id"),TEXT("triggered")};
                    if(SensorKind==ESimSensorKind::RayLidar)
                    {
                        Allowed.Add(TEXT("rt_lidar"));
                        const TSharedPtr<FJsonObject>* Options;
                        if((*Parameters)->HasField(TEXT("rt_lidar")) &&
                            (!(*Parameters)->TryGetObjectField(TEXT("rt_lidar"),Options) || !Config.RayLidar.LoadJson(*Options,Error))) Valid=false;
                    }
                    if(SensorKind==ESimSensorKind::GpuLidar)
                    {
                        Allowed.Add(TEXT("face_size"));Allowed.Add(TEXT("visibility_mask"));
                        auto Gpu=MakeShared<FJsonObject>();
                        if((*Parameters)->HasField(TEXT("face_size")))Gpu->SetField(TEXT("faceSize"),(*Parameters)->Values[TEXT("face_size")]);
                        if((*Parameters)->HasField(TEXT("visibility_mask")))Gpu->SetField(TEXT("visibilityMask"),(*Parameters)->Values[TEXT("visibility_mask")]);
                        if(!Config.GpuLidar.LoadJson(Gpu,Error))Valid=false;
                    }
                    for(const auto& Field:(*Parameters)->Values)if(!Allowed.Contains(Field.Key)){ImportDiagnostics.Add(Config.SensorName+TEXT(": Unsupported LiDAR parameter ")+Field.Key);Valid=false;}
                }
                if(SensorKind==ESimSensorKind::OpticalFlow)
                {
                    const TSharedPtr<FJsonObject>* Input;
                    if((*Parameters)->HasField(TEXT("optical_flow"))&&(!(*Parameters)->TryGetObjectField(TEXT("optical_flow"),Input)||!Config.OpticalFlow.LoadJson(*Input,Error)))Valid=false;
                    if((*Parameters)->HasField(TEXT("camera")))
                    {
                        TSharedPtr<FJsonObject> Canonical;
                        if(!(*Parameters)->TryGetObjectField(TEXT("camera"),Input)||!XoviumSensors::CanonicalSensorStructJson(*Input,FCameraConfiguration::StaticStruct(),Canonical)||!FJsonObjectConverter::JsonObjectToUStruct(Canonical.ToSharedRef(),&Config.Camera,0,0))Valid=false;
                    }
                    const TSet<FString> Allowed{TEXT("optical_flow"),TEXT("camera"),TEXT("horizontal_fov"),TEXT("near"),TEXT("far"),TEXT("width"),TEXT("height")};
                    for(const auto& Field:(*Parameters)->Values)if(!Allowed.Contains(Field.Key)){ImportDiagnostics.Add(Config.SensorName+TEXT(": Unsupported optical flow parameter ")+Field.Key);Valid=false;}
                }
                if(SensorKind==ESimSensorKind::Dvl)
                {
                    const TSharedPtr<FJsonObject>* Dvl;
                    if((*Parameters)->HasField(TEXT("dvl"))&&(!(*Parameters)->TryGetObjectField(TEXT("dvl"),Dvl)||!Config.Dvl.LoadJson(*Dvl,Error)))Valid=false;
                    for(const auto& Field:(*Parameters)->Values)if(Field.Key!=TEXT("dvl")&&Field.Key!=TEXT("noise")&&Field.Key!=TEXT("noise_stddev"))
                    {ImportDiagnostics.Add(Config.SensorName+TEXT(": Unsupported DVL parameter ")+Field.Key);Valid=false;}
                    if(!Config.Dvl.WaterDataset.DatasetFile.IsEmpty())Config.Dvl.WaterDataset.DatasetFile=FPaths::ConvertRelativePathToFull(FPaths::GetPath(Path),Config.Dvl.WaterDataset.DatasetFile);
                }
                if(SensorKind==ESimSensorKind::Touch)
                {
                    const TMap<FString,FString> Names{{TEXT("target"),TEXT("targetSubstring")},{TEXT("time"),TEXT("durationSeconds")},{TEXT("armed"),TEXT("bInitiallyArmed")}};
                    auto Touch=MakeShared<FJsonObject>();
                    for(const auto& Field:(*Parameters)->Values)
                    {
                        if(const auto* Name=Names.Find(Field.Key))Touch->SetField(*Name,Field.Value);
                        else if(Field.Key==TEXT("collision_names"))
                        {
                            if(Field.Value->Type!=EJson::Array)Valid=false;
                            else for(const auto& Name:Field.Value->AsArray()){FString Value;if(Name->Type!=EJson::String||!Name->TryGetString(Value))Valid=false;else Config.Contact.CollisionNames.Add(Value);}
                        }
                        else{ImportDiagnostics.Add(Config.SensorName+TEXT(": Unsupported touch parameter ")+Field.Key);Valid=false;}
                    }
                    if(!Config.Touch.LoadJson(Touch,Error))Valid=false;
                }
                if(SensorKind==ESimSensorKind::Environmental)
                {
                    const TMap<FString,FString> Names{{TEXT("dataset_id"),TEXT("datasetId")},{TEXT("dataset_file"),TEXT("datasetFile")},{TEXT("dataset_asset"),TEXT("datasetAsset")},{TEXT("dataset_format"),TEXT("fileFormat")},{TEXT("csv"),TEXT("csv")},{TEXT("output"),TEXT("output")},{TEXT("environment_variable"),TEXT("scalarVariable")},{TEXT("environment_variable_x"),TEXT("variableX")},{TEXT("environment_variable_y"),TEXT("variableY")},{TEXT("environment_variable_z"),TEXT("variableZ")},{TEXT("vector_basis"),TEXT("vectorBasis")},{TEXT("vector_heading_rad"),TEXT("vectorHeadingRad")},{TEXT("transform"),TEXT("transform")},{TEXT("frame_id"),TEXT("frameId")}};
                    auto Environment=MakeShared<FJsonObject>();
                    for(const auto& Field:(*Parameters)->Values)
                    {
                        if(const auto* Name=Names.Find(Field.Key))Environment->SetField(*Name,Field.Value);
                        else if(Field.Key!=TEXT("noise")&&Field.Key!=TEXT("noise_stddev")&&Field.Key!=TEXT("bias")){ImportDiagnostics.Add(Config.SensorName+TEXT(": Unsupported environmental parameter ")+Field.Key);Valid=false;}
                    }
                    if((*Parameters)->HasField(TEXT("dataset_id"))||(*Parameters)->HasField(TEXT("dataset_file")))Config.Environmental.DatasetAsset.Reset();
                    if(!Config.Environmental.LoadJson(Environment,Error))Valid=false;
                    if(!Config.Environmental.DatasetFile.IsEmpty())Config.Environmental.DatasetFile=FPaths::ConvertRelativePathToFull(FPaths::GetPath(Path),Config.Environmental.DatasetFile);
                    Number(TEXT("bias"),Config.Bias);
                }
                if(SensorKind==ESimSensorKind::LogicalAudio)
                {
                    const TMap<FString,FString> Names{{TEXT("detect"),TEXT("bDetect")},{TEXT("volume_threshold"),TEXT("volumeThreshold")},{TEXT("emit"),TEXT("bEmit")},{TEXT("playing"),TEXT("bPlayOnStart")},{TEXT("volume"),TEXT("emissionVolume")},{TEXT("inner_radius"),TEXT("innerRadiusM")},{TEXT("falloff_distance"),TEXT("falloffDistanceM")},{TEXT("play_duration"),TEXT("playDurationSeconds")},{TEXT("frame_id"),TEXT("frameId")}};
                    auto Audio=MakeShared<FJsonObject>();
                    for(const auto& Field:(*Parameters)->Values)
                    {
                        if(const auto* Name=Names.Find(Field.Key))Audio->SetField(*Name,Field.Value);
                        else{ImportDiagnostics.Add(Config.SensorName+TEXT(": Unsupported logical audio parameter ")+Field.Key);Valid=false;}
                    }
                    if(!Config.LogicalAudio.LoadJson(Audio,Error))Valid=false;
                }
                if(SensorKind==ESimSensorKind::LogicalCamera)
                {
                    Number(TEXT("aspect_ratio"),Config.LogicalCamera.AspectRatio);
                    if((*Parameters)->HasField(TEXT("include_owner"))&&!(*Parameters)->TryGetBoolField(TEXT("include_owner"),Config.LogicalCamera.bIncludeOwner))Valid=false;
                    if((*Parameters)->HasField(TEXT("frame_id"))&&!(*Parameters)->TryGetStringField(TEXT("frame_id"),Config.LogicalCamera.FrameId))Valid=false;
                    const TSet<FString> Allowed{TEXT("horizontal_fov"),TEXT("near"),TEXT("far"),TEXT("min_range"),TEXT("max_range"),TEXT("aspect_ratio"),TEXT("include_owner"),TEXT("frame_id"),TEXT("noise"),TEXT("noise_stddev"),TEXT("triggered")};
                    for(const auto& Field:(*Parameters)->Values)if(!Allowed.Contains(Field.Key)){ImportDiagnostics.Add(Config.SensorName+TEXT(": Unsupported logical camera parameter ")+Field.Key);Valid=false;}
                }
                Number(TEXT("accel_noise"), Config.AccelNoiseStdDev); Number(TEXT("gyro_noise"), Config.GyroNoiseStdDev);
                Number(TEXT("noise"), Config.NoiseStdDev); Number(TEXT("pressure_noise"), Config.NoiseStdDev); Number(TEXT("noise_stddev"), Config.NoiseStdDev);
                if (SensorKind == ESimSensorKind::Altimeter)
                {
                    Number(TEXT("vertical_position_noise"), Config.AltimeterPositionNoiseM);
                    Number(TEXT("vertical_velocity_noise"), Config.AltimeterVelocityNoiseMps);
                    if ((*Parameters)->HasField(TEXT("vertical_reference")))
                    { Config.bAltimeterUseInitialReference = false; Number(TEXT("vertical_reference"), Config.AltimeterReferenceM); }
                }
                if(SensorKind==ESimSensorKind::Gps&&(*Parameters)->HasField(TEXT("real_gps")))
                {
                    const TSharedPtr<FJsonObject>* Input;TSharedPtr<FJsonObject> Canonical;
                    if(!(*Parameters)->TryGetObjectField(TEXT("real_gps"),Input)
                        ||!XoviumSensors::CanonicalSensorStructJson(*Input,FRealGpsConfiguration::StaticStruct(),Canonical)
                        ||!FJsonObjectConverter::JsonObjectToUStruct(Canonical.ToSharedRef(),&Config.RealGps,0,0)
                        ||!Config.RealGps.Validate(Error))Valid=false;
                    if(!Config.RealGps.AlmanacPath.IsEmpty())Config.RealGps.AlmanacPath=FPaths::ConvertRelativePathToFull(FPaths::GetPath(Path),Config.RealGps.AlmanacPath);
                }
                Number(TEXT("position_noise"), Config.PositionNoiseM); Number(TEXT("velocity_noise"), Config.VelocityNoiseMps);
                Number(TEXT("horizontal_fov"), Config.HorizontalFovRad); Number(TEXT("near"), Config.MinRangeM); Number(TEXT("far"), Config.MaxRangeM);
                Integer(TEXT("width"), Config.ImageWidth); Integer(TEXT("height"), Config.ImageHeight);
                Integer(TEXT("horizontal_samples"), Config.HorizontalSamples); Integer(TEXT("vertical_samples"), Config.VerticalSamples);
                Number(TEXT("horizontal_min_angle"), Config.HorizontalMinRad); Number(TEXT("horizontal_max_angle"), Config.HorizontalMaxRad);
                Number(TEXT("vertical_min_angle"), Config.VerticalMinRad); Number(TEXT("vertical_max_angle"), Config.VerticalMaxRad);
                Number(TEXT("min_range"), Config.MinRangeM); Number(TEXT("max_range"), Config.MaxRangeM);
                if ((*Parameters)->HasField(TEXT("collision")) && !(*Parameters)->TryGetStringField(TEXT("collision"), Config.CollisionName)) Valid = false;
            }
        }
        if (!Valid || !ValidateConfiguration(Config,Error))
        { ImportDiagnostics.Add(Config.SensorName + TEXT(": ") + (Error.IsEmpty() ? TEXT("malformed sensor configuration") : Error)); continue; }
        if (Definition && SensorKind == ESimSensorKind::Imu) Config.DefinitionPath = Definition->GetPathName();
        if (AddSensor(Class, Config).IsEmpty()) ImportDiagnostics.Add(Config.SensorName + TEXT(": ") + LastError);
    }
    return true;
}

bool USensorManagerComponent::SaveSensorConfiguration()
{
    if (!Pending.IsEmpty() || bAdvancing) return Reject(TEXT("Wait for the pending physics-step changes before saving."));
    auto Root = MakeShared<FJsonObject>();
    Root->SetNumberField(TEXT("version"), 1); Root->SetStringField(TEXT("model_key"), ModelKey);
    TArray<TSharedPtr<FJsonValue>> Entries;
    for (auto* Sensor : GetAllSensors())
    {
        auto Entry = MakeShared<FJsonObject>();
        Entry->SetStringField(TEXT("class"), Sensor->GetClass()->GetPathName());
        auto Config = MakeShared<FJsonObject>();
        FJsonObjectConverter::UStructToJsonObject(FSimSensorConfiguration::StaticStruct(), &Sensor->Configuration, Config, 0, 0);
        Entry->SetObjectField(TEXT("configuration"), Config);
        Entries.Add(MakeShared<FJsonValueObject>(Entry));
    }
    Root->SetArrayField(TEXT("sensors"), Entries);
    FString Text; FJsonSerializer::Serialize(Root, TJsonWriterFactory<>::Create(&Text));
    const FString Path = GetProfilePath(), Temp = Path + TEXT(".tmp");
    IFileManager::Get().MakeDirectory(*FPaths::GetPath(Path), true);
    if (!FFileHelper::SaveStringToFile(Text, *Temp) || !IFileManager::Get().Move(*Path, *Temp, true, true))
        return Reject(TEXT("Could not save the sensor profile."));
    LastError.Reset(); return true;
}
bool USensorManagerComponent::LoadSensorConfiguration()
{
    if (!Pending.IsEmpty() || bShuttingDown) return Reject(TEXT("Wait for the pending physics-step changes before loading."));
    TSharedPtr<FJsonObject> Root; double Version; FString Key;
    const TArray<TSharedPtr<FJsonValue>>* Entries;
    if (!ReadJson(GetProfilePath(), Root) || !Root->TryGetNumberField(TEXT("version"), Version) || Version != 1
        || !Root->TryGetStringField(TEXT("model_key"), Key) || Key != ModelKey || !Root->TryGetArrayField(TEXT("sensors"), Entries))
        return Reject(TEXT("Missing, incompatible, or invalid profile for this model."));
    TArray<FPendingSensorCommand> Validated;
    FPendingSensorCommand Clear; Clear.Operation = 4; Validated.Add(Clear);
    TSet<FString> Ids;
    for (const auto& Value : *Entries)
    {
        auto Entry = ObjectValue(Value); const TSharedPtr<FJsonObject>* Config; FString ClassPath, Error;
        FPendingSensorCommand Command;
        if (!Entry || !Entry->TryGetStringField(TEXT("class"), ClassPath) || !Entry->TryGetObjectField(TEXT("configuration"), Config))
            return Reject(TEXT("Invalid sensor configuration in profile."));
        // Validate byte enums before JsonObjectConverter can narrow/coerce their values.
        bool HasDvl=false;
        for(const auto& Field:(*Config)->Values)if(Field.Key.Equals(TEXT("dvl"),ESearchCase::IgnoreCase))
        {
            const TSharedPtr<FJsonObject>* Object;FDvlConfiguration Dvl;
            if(HasDvl||!Field.Value->TryGetObject(Object)||!Dvl.LoadJson(*Object,Error))return Reject(Error.IsEmpty()?TEXT("Invalid DVL configuration in profile."):Error);
            HasDvl=true;
        }
        bool HasOpticalFlow=false;
        for(const auto& Field:(*Config)->Values)if(Field.Key.Equals(TEXT("opticalFlow"),ESearchCase::IgnoreCase))
        {
            const TSharedPtr<FJsonObject>* Object;FOpticalFlowConfiguration OpticalFlow;
            if(HasOpticalFlow||!Field.Value->TryGetObject(Object)||!OpticalFlow.LoadJson(*Object,Error))return Reject(Error.IsEmpty()?TEXT("Invalid optical flow configuration in profile."):Error);
            HasOpticalFlow=true;
        }
        bool HasTouch=false;
        for(const auto& Field:(*Config)->Values)if(Field.Key.Equals(TEXT("touch"),ESearchCase::IgnoreCase))
        {
            const TSharedPtr<FJsonObject>* Object;FTouchConfiguration Touch;
            if(HasTouch||!Field.Value->TryGetObject(Object)||!Touch.LoadJson(*Object,Error))return Reject(Error.IsEmpty()?TEXT("Invalid touch configuration in profile."):Error);
            HasTouch=true;
        }
        bool HasLidar=false;
        for(const auto& Field:(*Config)->Values)if(Field.Key.Equals(TEXT("lidar"),ESearchCase::IgnoreCase))
        {
            const TSharedPtr<FJsonObject>* Object;FLidarConfiguration Lidar;
            if(HasLidar||!Field.Value->TryGetObject(Object)||!Lidar.LoadJson(*Object,Error))return Reject(Error.IsEmpty()?TEXT("Invalid LiDAR configuration in profile."):Error);
            HasLidar=true;
        }
        bool HasRayLidar=false;
        for(const auto& Field:(*Config)->Values)if(Field.Key.Equals(TEXT("rayLidar"),ESearchCase::IgnoreCase))
        {
            const TSharedPtr<FJsonObject>* Object;FRayLidarConfiguration Ray;
            if(HasRayLidar||!Field.Value->TryGetObject(Object)||!Ray.LoadJson(*Object,Error))return Reject(Error.IsEmpty()?TEXT("Invalid Ray LiDAR configuration in profile."):Error);
            HasRayLidar=true;
        }
        bool HasGpu=false;
        for(const auto& Field:(*Config)->Values)if(Field.Key.Equals(TEXT("gpuLidar"),ESearchCase::IgnoreCase))
        {
            const TSharedPtr<FJsonObject>* Object;FGpuLidarConfiguration Gpu;
            if(HasGpu||!Field.Value->TryGetObject(Object)||!Gpu.LoadJson(*Object,Error))return Reject(Error.IsEmpty()?TEXT("Invalid GPU LiDAR configuration in profile."):Error);
            HasGpu=true;
        }
        for(const auto& Field:(*Config)->Values)if(Field.Key.Equals(TEXT("logicalAudio"),ESearchCase::IgnoreCase))
        {
            const TSharedPtr<FJsonObject>* Object;FLogicalAudioConfiguration Audio;
            if(!Field.Value->TryGetObject(Object)||!Audio.LoadJson(*Object,Error))return Reject(Error.IsEmpty()?TEXT("Invalid logical audio configuration in profile."):Error);
        }
        for(const auto& Field:(*Config)->Values)if(Field.Key.Equals(TEXT("environmental"),ESearchCase::IgnoreCase))
        {
            const TSharedPtr<FJsonObject>* Object;FEnvironmentalConfiguration Environment;
            if(!Field.Value->TryGetObject(Object)||!Environment.LoadJson(*Object,Error))return Reject(Error.IsEmpty()?TEXT("Invalid environmental configuration in profile."):Error);
        }
        if (!FJsonObjectConverter::JsonObjectToUStruct((*Config).ToSharedRef(), &Command.Config, 0, 0)
            || !ValidateConfiguration(Command.Config,Error) || Ids.Contains(Command.Config.SensorId))
            return Reject(Error.IsEmpty() ? TEXT("Invalid or duplicate sensor configuration in profile.") : Error);
        Command.SensorClass = LoadClass<USimSensorComponent>(nullptr, *ClassPath);
        if (!Command.SensorClass || Command.SensorClass->HasAnyClassFlags(CLASS_Abstract) || !Command.SensorClass->GetDefaultObject<USimSensorComponent>()->SupportsKind(Command.Config.Kind))
            return Reject(TEXT("Profile references an unavailable sensor class: ") + ClassPath);
        if (!Command.Config.DefinitionPath.IsEmpty() && !LoadObject<USensorDefinition>(nullptr, *Command.Config.DefinitionPath))
            return Reject(TEXT("Profile references an unavailable sensor definition."));
        if (!Command.SensorClass->GetDefaultObject<USimSensorComponent>()->PrepareConfiguration(Command.Config, Command.Resources, Error)) return Reject(Error);
        Ids.Add(Command.Config.SensorId); Validated.Add(Command);
    }
    // Publish the entire validated transaction only after every record succeeds.
    Pending = MoveTemp(Validated);
    for (const auto& S : Sensors) if (IsValid(S)) PendingRemoval.Add(S->Configuration.SensorId);
    ReservedIds = MoveTemp(Ids);
    LastError.Reset(); return true;
}
