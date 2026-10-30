#include "SensorSdfLibrary.h"
#include "SensorSdfImport.h"
#include "HAL/FileManager.h"
#include "Misc/FileHelper.h"

bool FSensorSdfMetadata::Validate(FString& Error) const
{
    Error.Reset();
    if((bImported&&SourceType.IsEmpty())||SourceType.Len()>128||Topic.Len()>1024||FrameId.Len()>1024||ParentFrame.Len()>1024||PoseRelativeTo.Len()>1024||Properties.Num()>128)
        Error=TEXT("SDF metadata exceeds its name, topic, frame or property limits.");
    else if(!FMath::IsFinite(DeclaredRateHz)||DeclaredRateHz<0)Error=TEXT("SDF declared rate must be finite and nonnegative.");
    for(const auto& P:Properties)if(P.Key.IsEmpty()||P.Key.Len()>256||P.Value.Len()>4096)Error=TEXT("SDF metadata properties require 1–256 character keys and at most 4096 character values.");
    return Error.IsEmpty();
}
bool FSensorSdfImportOptions::Validate(FString& Error) const
{
    Error.Reset();
    auto ValidFrame=[](const FSensorSdfFrame& F){return F.bRigidlyAttached&&!F.PositionFluM.ContainsNaN()&&!F.RotationFluRad.ContainsNaN();};
    if(!FMath::IsFinite(PhysicsRateHz)||PhysicsRateHz<.01||PhysicsRateHz>1000)Error=TEXT("SDF import requires a physics rate between 0.01 and 1000 Hz.");
    else if(IdPrefix.Len()>255||ParentFrame.IsEmpty()||ParentFrame.Len()>1024||ConstraintName.Len()>1024||RelativeFrames.Num()>1024)Error=TEXT("Invalid SDF import prefix, parent frame or frame map size.");
    else if(!ValidFrame(ParentMount))Error=TEXT("The SDF parent mount must be finite and rigidly attached.");
    for(const auto& P:RelativeFrames)if(P.Key.IsEmpty()||P.Key.Len()>1024||!ValidFrame(P.Value))Error=TEXT("SDF relative frames must have names and finite, rigid transforms.");
    if(EnvironmentalDatasetId.IsNone()||EnvironmentalDatasetId.ToString().Len()>256||ContactCollisions.Num()>128||OpticalTactileDepthSensor.Len()>1024*1024||OpticalTactileSizeM.ContainsNaN())Error=TEXT("Invalid SDF system-plugin dataset, collision or depth-camera context.");
    for(const auto& Name:ContactCollisions)if(Name.IsEmpty()||Name.Len()>1024)Error=TEXT("Contact bindings require component names/tags of 1–1024 characters.");
    return Error.IsEmpty();
}
namespace XoviumSensors::Sdf
{
void FImport::Warn(FElement* E,const FString& Message)
{
    if(Warnings.Num()>=256)return;
    FSensorSdfDiagnostic D;D.Severity=ESensorSdfSeverity::Warning;D.Path=Reader.Path(E);D.Line=E?E->GetLineNum():0;D.Message=Message;Warnings.Add(MoveTemp(D));
}
void FImport::Num(FElement* E,const char* N,double& V){if(auto* C=Reader.Child(E,N))Reader.Number(C,V);}
void FImport::Int(FElement* E,const char* N,int32& V)
{
    if(auto* C=Reader.Child(E,N)){double D=V;if(Reader.Number(C,D)){if(D<MIN_int32||D>MAX_int32||FMath::FloorToDouble(D)!=D)Reader.Error(C,TEXT("Expected an integer in the signed 32-bit range."));else V=static_cast<int32>(D);}}
}
void FImport::Bool(FElement* E,const char* N,bool& V){if(auto* C=Reader.Child(E,N))Reader.Boolean(C,V);}
void FImport::Str(FElement* E,const char* N,FString& V){if(auto* C=Reader.Child(E,N))if(Reader.Text(C,V))V.TrimStartAndEndInline();}
void FImport::SaveText(FElement* E,const char* N,const FString& Key,const FString& Warning)
{
    if(auto* C=Reader.Child(E,N)){FString V;if(Reader.Text(C,V)){Config.Sdf.Properties.Add(Key,V.TrimStartAndEnd());if(!Warning.IsEmpty())Warn(C,Warning);}}
}
void FImport::Noise(FElement* E,FName Channel,double MeanSign)
{
    if(!E)return;
    FString Type=TEXT("none");Reader.Attribute(E,"type",Type,true);FSensorNoiseConfiguration N;
    if(Type==TEXT("none"))N.Type=ESensorNoiseType::None;
    else if(Type==TEXT("gaussian"))N.Type=ESensorNoiseType::Gaussian;
    else if(Type==TEXT("gaussian_quantized"))N.Type=ESensorNoiseType::GaussianQuantized;
    else Reader.Error(E,TEXT("Noise type must be none, gaussian or gaussian_quantized."));
    Num(E,"mean",N.Mean);Num(E,"stddev",N.StdDev);Num(E,"bias_mean",N.BiasMean);Num(E,"bias_stddev",N.BiasStdDev);
    Num(E,"dynamic_bias_stddev",N.DynamicBiasStdDev);Num(E,"dynamic_bias_correlation_time",N.DynamicBiasCorrelationTime);Num(E,"precision",N.Precision);
    // Noise is applied after the native FLU -> FRD measurement conversion. The
    // white mean changes sign; Gazebo's randomly signed startup bias is symmetric.
    N.Mean*=MeanSign;FString Error;if(!N.Validate(Error))Reader.Error(E,Error);
    Config.NoiseModels.Add(Channel,N);
}
void FImport::Pose(FElement* E,FVector& P,FQuat& Q,FString& RelativeTo)
{
    if(!E)return;
    FString Format=TEXT("euler_rpy"),Degrees=TEXT("false");Reader.Attribute(E,"relative_to",RelativeTo);Reader.Attribute(E,"rotation_format",Format);Reader.Attribute(E,"degrees",Degrees);
    const bool IsDegrees=Degrees.Equals(TEXT("true"),ESearchCase::IgnoreCase)||Degrees==TEXT("1");
    if(!IsDegrees&&!Degrees.Equals(TEXT("false"),ESearchCase::IgnoreCase)&&Degrees!=TEXT("0"))Reader.Error(E,TEXT("Pose degrees must be true, false, 1 or 0."));
    TArray<double> V;
    if(Format==TEXT("euler_rpy"))
    {if(Reader.Vector(E,6,V)){P=FVector(V[0],V[1],V[2]);Q=FluRotation(FVector(V[3],V[4],V[5])*(IsDegrees?UE_DOUBLE_PI/180:1));}}
    else if(Format==TEXT("quat_xyzw"))
    {
        if(IsDegrees)Reader.Error(E,TEXT("Quaternion poses cannot use degrees."));
        if(Reader.Vector(E,7,V))
        {
            P=FVector(V[0],V[1],V[2]);Q=FQuat(V[3],V[4],V[5],V[6]);
            if(!FMath::IsFinite(Q.SizeSquared())||Q.SizeSquared()<1.e-24)Reader.Error(E,TEXT("Quaternion must have finite, nonzero length."));
            else {if(FMath::Abs(Q.SizeSquared()-1)>1.e-8)Warn(E,TEXT("Nonunit quaternion normalized for a rigid Unreal mount."));Q.Normalize();}
        }
    }
    else Reader.Error(E,TEXT("Pose rotation_format must be euler_rpy or quat_xyzw."));
}
void FImport::Common(FElement* S)
{
    FString Name,Type;Reader.Attribute(S,"name",Name,true);Reader.Attribute(S,"type",Type,true);
    if(Name.IsEmpty()||Name==TEXT("world")||(Name.Len()>=4&&Name.StartsWith(TEXT("__"))&&Name.EndsWith(TEXT("__"))))Reader.Error(S,TEXT("Sensor name is empty or reserved by SDFormat."));
    Config.SensorId=Options.IdPrefix+Name;Config.SensorName=Name;Config.Seed=Options.Seed;Config.bEnabled=Options.bEnabled;
    Config.Sdf.bImported=true;Config.Sdf.SourceType=Type;Config.Sdf.ParentFrame=Options.ParentFrame;
    Config.PositionNoiseM=Config.VelocityNoiseMps=0;Config.RealGps.bEnabled=false;Config.bAtmosphereUseGeographicAltitude=false;
    Config.ImuOrientationReference=EImuOrientationReference::Initial;
    const TMap<FString,ESimSensorKind> Types={
        {TEXT("imu"),ESimSensorKind::Imu},{TEXT("navsat"),ESimSensorKind::Gps},{TEXT("gps"),ESimSensorKind::Gps},
        {TEXT("air_pressure"),ESimSensorKind::Barometer},{TEXT("air_speed"),ESimSensorKind::Airspeed},{TEXT("altimeter"),ESimSensorKind::Altimeter},
        {TEXT("magnetometer"),ESimSensorKind::Magnetometer},{TEXT("force_torque"),ESimSensorKind::ForceTorque},{TEXT("contact"),ESimSensorKind::Contact},
        {TEXT("logical_camera"),ESimSensorKind::LogicalCamera},{TEXT("camera"),ESimSensorKind::Camera},
        {TEXT("depth_camera"),ESimSensorKind::DepthCamera},{TEXT("depth"),ESimSensorKind::DepthCamera},{TEXT("rgbd_camera"),ESimSensorKind::RgbdCamera},{TEXT("rgbd"),ESimSensorKind::RgbdCamera},
        {TEXT("segmentation_camera"),ESimSensorKind::SegmentationCamera},{TEXT("segmentation"),ESimSensorKind::SegmentationCamera},
        {TEXT("boundingbox_camera"),ESimSensorKind::BoundingBoxCamera},{TEXT("boundingbox"),ESimSensorKind::BoundingBoxCamera},
        {TEXT("thermal_camera"),ESimSensorKind::ThermalCamera},{TEXT("thermal"),ESimSensorKind::ThermalCamera},{TEXT("wide_angle_camera"),ESimSensorKind::WideAngleCamera},
        {TEXT("lidar"),ESimSensorKind::Lidar},{TEXT("ray"),ESimSensorKind::Lidar},{TEXT("gpu_lidar"),ESimSensorKind::GpuLidar},{TEXT("gpu_ray"),ESimSensorKind::GpuLidar}};
    if(const auto* Kind=Types.Find(Type))Config.Kind=*Kind;
    else if(Type==TEXT("custom"))
    {
        FString Custom;Reader.Attribute(S,"gz:type",Custom,true);Config.Sdf.Properties.Add(TEXT("gz:type"),Custom);
        if(Custom==TEXT("dvl"))Config.Kind=ESimSensorKind::Dvl;
        else if(Custom.StartsWith(TEXT("environmental_sensor/"),ESearchCase::CaseSensitive))Config.Kind=ESimSensorKind::Environmental;
        else Reader.Error(S,TEXT("Unsupported custom sensor type: ")+Custom);
    }
    else Reader.Error(S,TEXT("Unsupported SDF sensor type: ")+Type);
    // The namespace declaration is authoring metadata, not a plugin loader.
    FString Namespace;if(Reader.Attribute(S,"xmlns:gz",Namespace))Config.Sdf.Properties.Add(TEXT("xmlns:gz"),Namespace);
    Num(S,"update_rate",Config.Sdf.DeclaredRateHz);
    Config.UpdateRateHz=Config.Sdf.DeclaredRateHz==0?Options.PhysicsRateHz:Config.Sdf.DeclaredRateHz;
    if(Config.UpdateRateHz>Options.PhysicsRateHz)Reader.Error(S,TEXT("Sensor update_rate exceeds the active physics rate; it is not clamped."));
    SensorPlugins(S);
    Bool(S,"always_on",Config.Sdf.bAlwaysOn);Bool(S,"visualize",Config.Sdf.bVisualize);Bool(S,"enable_metrics",Config.Sdf.bEnableMetrics);
    Str(S,"topic",Config.Sdf.Topic);if(Config.Sdf.Topic==TEXT("__default__"))Config.Sdf.Topic.Reset();Str(S,"frame_id",Config.Sdf.FrameId);
    if(!Config.Sdf.Topic.IsEmpty())Warn(S,TEXT("Topic retained as metadata; native subscriptions use vehicle instance and sensor ID, without Gazebo transport."));
    if(Config.Sdf.bEnableMetrics)Warn(S,TEXT("Native diagnostics are available; a Gazebo metrics topic is not published."));
    if(Config.Sdf.bVisualize&&Config.Kind!=ESimSensorKind::Dvl)Warn(S,TEXT("visualize is retained as metadata; Gazebo GUI visualization is not imported."));
    Mount(Reader.Child(S,"pose"));
}
void FImport::Mount(FElement* Element)
{
    auto* S=Element?Element:Reader.Root();
    FVector P=FVector::ZeroVector;FQuat Q=FQuat::Identity;FString Relative;
    Pose(Element,P,Q,Relative);Config.Sdf.PoseRelativeTo=Relative;
    if(!Relative.IsEmpty()&&Relative!=Options.ParentFrame)
    {
        if(const auto* F=Options.RelativeFrames.Find(Relative)){const auto R=FluRotation(F->RotationFluRad);P=F->PositionFluM+R.RotateVector(P);Q=R*Q;}
        else Reader.Error(S,TEXT("Unresolved pose relative_to frame: ")+Relative);
    }
    if(Config.Kind==ESimSensorKind::ForceTorque)
    {
        if(!Options.bParentIsJoint)Reader.Error(S,TEXT("Force-torque import requires an explicit joint parent and constraint binding."));
        Config.ForceTorque.bMountRelativeToJoint=true;Config.ForceTorque.ConstraintName=Options.ConstraintName;
    }
    else
    {
        if(Options.bParentIsJoint)Reader.Error(S,TEXT("This sensor requires a rigid link parent; articulated joint mounts are unsupported."));
        const auto R=FluRotation(Options.ParentMount.RotationFluRad);P=Options.ParentMount.PositionFluM+R.RotateVector(P);Q=R*Q;
    }
    Config.PositionFluM=P;Config.RotationFluRad=QuaternionRpy(Q);
}
}
bool USensorSdfLibrary::ParseDefinitions(const FString& Xml,const FSensorSdfImportOptions& Options,TArray<FSimSensorConfiguration>& Configurations,TArray<FSensorSdfDiagnostic>& Diagnostics)
{
    Diagnostics.Reset();XoviumSensors::Sdf::FImport I(Options);FString Error;TArray<FSimSensorConfiguration> Parsed;
    if(!Options.Validate(Error))I.Reader.Error(nullptr,Error);
    else if(I.Reader.Parse(Xml))
    {
        auto* Root=I.Reader.Root();
        if(FCStringAnsi::Strcmp(Root->Name(),"plugin")==0)I.Plugin(Root,Parsed);
        else if(FCStringAnsi::Strcmp(Root->Name(),"sensor")!=0)I.Reader.Error(Root,TEXT("Expected a standalone <sensor> or supported <plugin>; model/world physics import is outside this API."));
        else
        {
            I.Common(Root);
            switch(I.Config.Kind)
            {
            case ESimSensorKind::OpticalFlow:case ESimSensorKind::Camera:case ESimSensorKind::DepthCamera:case ESimSensorKind::RgbdCamera:case ESimSensorKind::SegmentationCamera:
            case ESimSensorKind::BoundingBoxCamera:case ESimSensorKind::ThermalCamera:case ESimSensorKind::WideAngleCamera:I.Camera(Root);break;
            case ESimSensorKind::Lidar:case ESimSensorKind::GpuLidar:I.Lidar(Root);break;
            case ESimSensorKind::Dvl:I.Dvl(Root);break;
            case ESimSensorKind::Environmental:I.Environmental(Root);break;
            default:I.Inertial(Root);break;
            }
            Parsed.Add(MoveTemp(I.Config));
        }
    }
    I.Reader.Finish();
    TSet<FString> Ids;
    for(const auto& C:Parsed)
    {
        if(!C.Validate(Error))I.Reader.Error(I.Reader.Root(),Error);
        if(Ids.Contains(C.SensorId))I.Reader.Error(I.Reader.Root(),TEXT("Duplicate sensor ID: ")+C.SensorId);
        Ids.Add(C.SensorId);
    }
    Diagnostics=MoveTemp(I.Warnings);
    for(const auto& E:I.Reader.Diagnostics()){FSensorSdfDiagnostic D;D.Path=E.Path;D.Line=E.Line;D.Message=E.Message;Diagnostics.Add(MoveTemp(D));}
    if(!I.Reader.Diagnostics().IsEmpty())return false;
    Configurations=MoveTemp(Parsed);return true;
}
bool USensorSdfLibrary::ParseSensor(const FString& Xml,const FSensorSdfImportOptions& Options,FSimSensorConfiguration& Configuration,TArray<FSensorSdfDiagnostic>& Diagnostics)
{
    TArray<FSimSensorConfiguration> Parsed;
    if(!ParseDefinitions(Xml,Options,Parsed,Diagnostics))return false;
    if(Parsed.Num()!=1){FSensorSdfDiagnostic D;D.Path=TEXT("/import");D.Message=TEXT("This definition produces multiple sensors; use ParseDefinitions or the manager batch import.");Diagnostics.Add(D);return false;}
    Configuration=MoveTemp(Parsed[0]);return true;
}
bool USensorSdfLibrary::ParseSensorFile(const FString& Path,const FSensorSdfImportOptions& Options,FSimSensorConfiguration& Configuration,TArray<FSensorSdfDiagnostic>& Diagnostics)
{
    Diagnostics.Reset();FString Xml;const int64 Size=IFileManager::Get().FileSize(*Path);
    if(Size<0||Size>32*1024*1024||!FFileHelper::LoadFileToString(Xml,*Path))
    {FSensorSdfDiagnostic D;D.Path=Path;D.Message=TEXT("Cannot read SDF file, or file exceeds 32 MiB.");Diagnostics.Add(D);return false;}
    return ParseSensor(Xml,Options,Configuration,Diagnostics);
}
