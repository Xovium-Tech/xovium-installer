#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "SensorSdfLibrary.h"
#include "SensorManagerComponent.h"
#include "SimSensorComponent.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"
#include "Serialization/JsonSerializer.h"
namespace
{
TSharedPtr<FJsonObject> SdfFixture()
{
    FString Text;TSharedPtr<FJsonObject> Root;
    if(FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/gazebo-sdf-sensor-reference.json"))))FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),Root);
    return Root;
}
TSharedPtr<FJsonValue> SdfValue(TSharedPtr<FJsonObject> Node,const FString& Path)
{
    TArray<FString> Parts;Path.ParseIntoArray(Parts,TEXT("/"),true);
    for(const auto& Part:Parts)
    {
        TSharedPtr<FJsonObject> Next;for(const auto& C:Node->GetArrayField(TEXT("children")))if(C->AsObject()->GetStringField(TEXT("name"))==Part){Next=C->AsObject();break;}
        if(!Next)return nullptr;Node=Next;
    }
    return Node->GetObjectField(TEXT("value"))->TryGetField(TEXT("value"));
}
struct FSdfWorld
{
    UWorld* World;USensorManagerComponent* Manager;
    FSdfWorld()
    {
        auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
        World=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);
        auto* Actor=World->SpawnActor<AActor>();auto* Root=NewObject<USceneComponent>(Actor);Actor->SetRootComponent(Root);Root->RegisterComponent();
        Manager=NewObject<USensorManagerComponent>(Actor);Actor->AddInstanceComponent(Manager);Manager->RegisterComponent();
    }
    ~FSdfWorld(){World->DestroyWorld(false);}
    void Step(int64 Time){FSensorPhysicsState S;S.TimeUs=Time;Manager->SubmitPhysicsState(S);}
};
FString SdfIssues(const TArray<FSensorSdfDiagnostic>& Ds){FString S;for(const auto& D:Ds)if(D.Severity==ESensorSdfSeverity::Error)S+=D.Path+TEXT(": ")+D.Message+TEXT("; ");return S;}
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FSdfImportSource,"Xovium.Sensors.SdfImportSource",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FSdfImportSource::RunTest(const FString&)
{
    const auto Fixture=SdfFixture();if(!TestTrue(TEXT("Pinned actual-source fixture"),Fixture.IsValid()))return false;
    const TSet<FString> Cases={TEXT("default_imu"),TEXT("default_navsat"),TEXT("default_gps"),TEXT("default_magnetometer"),TEXT("default_altimeter"),TEXT("default_air_pressure"),TEXT("default_air_speed"),TEXT("default_force_torque"),
        TEXT("default_camera"),TEXT("default_depth_camera"),TEXT("default_depth"),TEXT("default_rgbd_camera"),TEXT("default_rgbd"),TEXT("default_segmentation_camera"),TEXT("default_segmentation"),TEXT("default_boundingbox_camera"),TEXT("default_boundingbox"),TEXT("default_thermal_camera"),TEXT("default_thermal"),TEXT("default_wide_angle_camera"),
        TEXT("common_metadata"),TEXT("pose_radians"),TEXT("pose_degrees"),TEXT("pose_unit_quaternion"),TEXT("imu_noise_and_reference"),TEXT("imu_custom_reference"),TEXT("navsat_noise"),TEXT("magnetometer_noise"),TEXT("pressure_reference_noise"),TEXT("airspeed_noise"),TEXT("altimeter_noise"),TEXT("force_torque_frame_noise"),TEXT("contact_collision"),TEXT("logical_camera_limits"),TEXT("camera_trigger_intrinsics"),TEXT("rgbd_depth_limits"),TEXT("segmentation_instance"),TEXT("boundingbox_3d"),TEXT("thermal_format"),TEXT("custom_dvl")};
    int32 Compared=0,NoiseValues=0;
    for(const auto& Entry:Fixture->GetArrayField(TEXT("scenarios")))
    {
        const auto Case=Entry->AsObject();const FString Name=Case->GetStringField(TEXT("name"));if(!Cases.Contains(Name))continue;
        FSensorSdfImportOptions Options;Options.PhysicsRateHz=Name.Contains(TEXT("camera"))||Name==TEXT("wide_lens")||Name.StartsWith(TEXT("default_depth"))||Name.StartsWith(TEXT("default_rgbd"))||Name.StartsWith(TEXT("default_segmentation"))||Name.StartsWith(TEXT("default_boundingbox"))||Name.StartsWith(TEXT("default_thermal"))||Name==TEXT("rgbd_depth_limits")||Name==TEXT("segmentation_instance")||Name==TEXT("boundingbox_3d")||Name==TEXT("thermal_format")?30:1000;
        Options.bParentIsJoint=Name.Contains(TEXT("force_torque"));Options.ConstraintName=Options.bParentIsJoint?TEXT("hinge"):TEXT("");
        FSimSensorConfiguration C;TArray<FSensorSdfDiagnostic> Issues;
        const bool Parsed=USensorSdfLibrary::ParseSensor(Case->GetStringField(TEXT("fragment")),Options,C,Issues);
        if(!TestTrue(Name+TEXT(" translated: ")+SdfIssues(Issues),Parsed)){AddError(SdfIssues(Issues));continue;}
        const auto Source=Case->GetArrayField(TEXT("sensors"))[0]->AsObject();const auto Typed=Source->GetObjectField(TEXT("typed_element"));++Compared;
        TestEqual(Name+TEXT(" stable ID"),C.SensorId,Source->GetStringField(TEXT("name")));TestEqual(Name+TEXT(" topic metadata"),C.Sdf.Topic,Source->GetStringField(TEXT("topic")));TestEqual(Name+TEXT(" frame metadata"),C.Sdf.FrameId,Source->GetStringField(TEXT("frame_id")));
        const double Rate=Source->GetNumberField(TEXT("update_rate"));TestEqual(Name+TEXT(" source rate"),C.Sdf.DeclaredRateHz,Rate);TestEqual(Name+TEXT(" effective rate"),C.UpdateRateHz,Rate==0?Options.PhysicsRateHz:Rate);
        const auto& P=Source->GetArrayField(TEXT("position"));TestTrue(Name+TEXT(" source mount position"),C.PositionFluM.Equals(FVector(P[0]->AsNumber(),P[1]->AsNumber(),P[2]->AsNumber()),1.e-12));
        const auto& Q=Source->GetArrayField(TEXT("quaternion_xyzw"));TestTrue(Name+TEXT(" source mount rotation"),XoviumSensors::FluRotation(C.RotationFluRad).Equals(FQuat(Q[0]->AsNumber(),Q[1]->AsNumber(),Q[2]->AsNumber(),Q[3]->AsNumber()),1.e-10));
        for(const auto& Noise:C.NoiseModels)
        {
            FString Path=Noise.Key.ToString();Path.ReplaceInline(TEXT("."),TEXT("/"));
            switch(C.Kind){case ESimSensorKind::Imu:Path=TEXT("imu/")+Path;break;case ESimSensorKind::Gps:Path.ReplaceInline(TEXT("position/"),TEXT("position_sensing/"));Path.ReplaceInline(TEXT("velocity/"),TEXT("velocity_sensing/"));Path=TEXT("navsat/")+Path;break;case ESimSensorKind::Magnetometer:Path=TEXT("magnetometer/")+Path;break;case ESimSensorKind::Barometer:Path=TEXT("air_pressure/")+Path;break;case ESimSensorKind::Airspeed:Path=TEXT("air_speed/")+Path;break;case ESimSensorKind::Altimeter:Path=TEXT("altimeter/")+Path;break;case ESimSensorKind::ForceTorque:Path=TEXT("force_torque/")+Path;break;default:continue;}
            Path+=TEXT("/noise/");
            const bool Flip=(C.Kind==ESimSensorKind::Imu||C.Kind==ESimSensorKind::Magnetometer||C.Kind==ESimSensorKind::ForceTorque)&&(Noise.Key.ToString().EndsWith(TEXT("y"))||Noise.Key.ToString().EndsWith(TEXT("z")));
            const TArray<TPair<FString,double>> Values={{TEXT("mean"),Noise.Value.Mean*(Flip?-1:1)},{TEXT("stddev"),Noise.Value.StdDev},{TEXT("bias_mean"),Noise.Value.BiasMean},{TEXT("bias_stddev"),Noise.Value.BiasStdDev},{TEXT("dynamic_bias_stddev"),Noise.Value.DynamicBiasStdDev},{TEXT("dynamic_bias_correlation_time"),Noise.Value.DynamicBiasCorrelationTime},{TEXT("precision"),Noise.Value.Precision}};
            for(const auto& V:Values){const auto Expected=SdfValue(Typed,Path+V.Key);if(TestTrue(Name+TEXT(" source noise field exists ")+Path+V.Key,Expected.IsValid())){TestEqual(Name+TEXT(" noise ")+Path+V.Key,V.Value,Expected->AsNumber());++NoiseValues;}}
        }
        if(C.Kind==ESimSensorKind::Gps){TestFalse(TEXT("Native NavSat leaves Real GPS optional"),C.RealGps.bEnabled);TestEqual(TEXT("No legacy default GPS noise"),C.PositionNoiseM,0.);}
        if(C.Kind==ESimSensorKind::Camera||C.Kind==ESimSensorKind::RgbdCamera||C.Kind==ESimSensorKind::DepthCamera||C.Kind==ESimSensorKind::SegmentationCamera||C.Kind==ESimSensorKind::BoundingBoxCamera||C.Kind==ESimSensorKind::ThermalCamera||C.Kind==ESimSensorKind::WideAngleCamera)
        {
            TestEqual(Name+TEXT(" width"),C.ImageWidth,int32(SdfValue(Typed,TEXT("camera/image/width"))->AsNumber()));TestEqual(Name+TEXT(" height"),C.ImageHeight,int32(SdfValue(Typed,TEXT("camera/image/height"))->AsNumber()));
            TestEqual(Name+TEXT(" FOV"),C.HorizontalFovRad,SdfValue(Typed,TEXT("camera/horizontal_fov"))->AsNumber());TestEqual(Name+TEXT(" near clip"),C.MinRangeM,SdfValue(Typed,TEXT("camera/clip/near"))->AsNumber());TestEqual(Name+TEXT(" far clip"),C.MaxRangeM,SdfValue(Typed,TEXT("camera/clip/far"))->AsNumber());
        }
    }
    TestEqual(TEXT("Every selected source case compared"),Compared,Cases.Num());TestTrue(TEXT("All seven noise fields across source models compared"),NoiseValues>=100);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FSdfImportValidation,"Xovium.Sensors.SdfImportValidation",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FSdfImportValidation::RunTest(const FString&)
{
    FSensorSdfImportOptions O;FSimSensorConfiguration C;C.SensorId=TEXT("unchanged");C.Seed=987;TArray<FSensorSdfDiagnostic> D;
    const TArray<FString> Invalid={TEXT("<sensor name='x' type='imu'>bogus</sensor>"),TEXT("<sensor name='x' type='imu'><imu>bogus</imu></sensor>"),TEXT("<sensor name='x' type='imu'><update_rate>251</update_rate></sensor>"),TEXT("<sensor name='x' type='imu'><update_rate>nan</update_rate></sensor>"),TEXT("<sensor name='x' type='imu'><update_rate>1e-999</update_rate></sensor>"),TEXT("<sensor name='x' type='imu'><unknown/></sensor>"),TEXT("<sensor name='x' type='imu' extra='x'/>"),TEXT("<sensor name='x' type='imu'><update_rate>10</update_rate><update_rate>20</update_rate></sensor>"),TEXT("<sensor name='x' type='imu'><pose relative_to='missing'>0 0 0 0 0 0</pose></sensor>"),TEXT("<sensor name='x' type='imu'><pose rotation_format='quat_xyzw'>0 0 0 0 0 0 0</pose></sensor>"),TEXT("<sensor name='world' type='imu'/>"),TEXT("<sensor name='x' type='force_torque'/>"),TEXT("<sensor name='x' type='camera'/>"),TEXT("<sensor name='x' type='sonar'/>"),TEXT("<sdf version='1.12'><model name='m'/></sdf>"),TEXT("<sensor name='x' type='imu'><imu><linear_acceleration><x><noise type='gaussian'><stddev>-1</stddev></noise></x></linear_acceleration></imu></sensor>")};
    for(const auto& Xml:Invalid)
    {TestFalse(TEXT("Invalid import rejected"),USensorSdfLibrary::ParseSensor(Xml,O,C,D));TestEqual(TEXT("Output ID preserved"),C.SensorId,FString(TEXT("unchanged")));TestEqual(TEXT("Output seed preserved"),C.Seed,987);TestFalse(TEXT("Explicit error diagnostic"),SdfIssues(D).IsEmpty());}
    const auto Fixture=SdfFixture();if(Fixture.IsValid())for(const auto& Entry:Fixture->GetArrayField(TEXT("scenarios")))if(Entry->AsObject()->GetStringField(TEXT("name"))==TEXT("wide_lens"))
    {auto CameraOptions=O;CameraOptions.PhysicsRateHz=30;TestFalse(TEXT("Source parser acceptance does not make a non-invertible custom lens valid"),USensorSdfLibrary::ParseSensor(Entry->AsObject()->GetStringField(TEXT("fragment")),CameraOptions,C,D));TestTrue(TEXT("Native projection limit explained"),SdfIssues(D).Contains(TEXT("non-invertible")));}
    O.ParentMount.PositionFluM=FVector(10,0,0);O.ParentMount.RotationFluRad=FVector(0,0,UE_DOUBLE_PI/2);FSensorSdfFrame Frame;Frame.PositionFluM=FVector(2,0,0);O.RelativeFrames.Add(TEXT("mount"),Frame);
    TestTrue(TEXT("Named rigid frame resolved"),USensorSdfLibrary::ParseSensor(TEXT("<sensor name='x' type='imu'><pose relative_to='mount' degrees='true'>1 0 0 0 0 90</pose></sensor>"),O,C,D));
    TestTrue(TEXT("Parent and frame offsets composed"),C.PositionFluM.Equals(FVector(10,3,0),1.e-12));TestTrue(TEXT("Parent and mount rotations composed"),XoviumSensors::FluRotation(C.RotationFluRad).RotateVector(FVector::XAxisVector).Equals(FVector(-1,0,0),1.e-12));
    for(double Pitch:{UE_DOUBLE_PI/2,-UE_DOUBLE_PI/2,UE_DOUBLE_PI/2-1.e-12,-UE_DOUBLE_PI/2+1.e-12,1.2,-2.1})
    {
        FSensorSdfImportOptions Gimbal;Gimbal.ParentMount.RotationFluRad=FVector(.4,-.2,.7);
        const FVector Mount(.1,Pitch,.3);const FString Xml=FString::Printf(TEXT("<sensor name='gimbal' type='imu'><pose>1 2 3 %.17g %.17g %.17g</pose></sensor>"),Mount.X,Mount.Y,Mount.Z);
        TestTrue(TEXT("Finite singular and near-singular mounts import"),USensorSdfLibrary::ParseSensor(Xml,Gimbal,C,D));
        const auto Expected=XoviumSensors::FluRotation(Gimbal.ParentMount.RotationFluRad)*XoviumSensors::FluRotation(Mount);
        TestTrue(TEXT("Composed mount preserves orientation through Euler singularities"),XoviumSensors::FluRotation(C.RotationFluRad).Equals(Expected,1.e-12));
        Gimbal.ParentMount.RotationFluRad=FVector::ZeroVector;
        TestTrue(TEXT("Direct singular mount imports"),USensorSdfLibrary::ParseSensor(Xml,Gimbal,C,D));
        TestTrue(TEXT("Yaw/roll coupling retained at exact ninety-degree pitch"),XoviumSensors::FluRotation(C.RotationFluRad).Equals(XoviumSensors::FluRotation(Mount),1.e-12));
    }
    O.ParentMount.bRigidlyAttached=false;TestFalse(TEXT("Articulated context rejected"),USensorSdfLibrary::ParseSensor(TEXT("<sensor name='x' type='imu'/>"),O,C,D));
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FSdfImportManager,"Xovium.Sensors.SdfImportManager",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FSdfImportManager::RunTest(const FString&)
{
    FSdfWorld W,Other;FSensorSdfImportOptions O;TArray<FString> Ids;TArray<FSensorSdfDiagnostic> D;
    const FString Imu=TEXT("<sensor name='imu' type='imu'><update_rate>100</update_rate><imu><linear_acceleration><z><noise type='gaussian'><mean>2</mean></noise></z></linear_acceleration><angular_velocity><y><noise type='gaussian'><mean>3</mean></noise></y></angular_velocity></imu></sensor>");
    const FString Pressure=TEXT("<sensor name='pressure' type='air_pressure'><update_rate>30</update_rate></sensor>");
    TestFalse(TEXT("Bad second definition cannot queue first"),W.Manager->ImportSdfSensors({Imu,TEXT("<bad/>")},O,false,Ids,D));TestFalse(TEXT("No partial transaction"),W.Manager->HasPendingChanges());TestTrue(TEXT("No IDs returned"),Ids.IsEmpty());
    TestTrue(TEXT("Valid batch queued"),W.Manager->ImportSdfSensors({Imu,Pressure},O,false,Ids,D));TestEqual(TEXT("Both IDs returned"),Ids.Num(),2);TestEqual(TEXT("No components before boundary"),W.Manager->GetAllSensors().Num(),0);
    TestFalse(TEXT("Queued ID cannot be duplicated"),W.Manager->ImportSdfSensors({Imu},O,false,Ids,D));W.Step(4000);TestEqual(TEXT("Both created at boundary"),W.Manager->GetAllSensors().Num(),2);
    auto* Sensor=W.Manager->GetSensor(TEXT("imu"));if(!TestNotNull(TEXT("Imported IMU"),Sensor))return false;
    const auto M=Sensor->GetSensorStatus().LastMeasurement;TestTrue(TEXT("Imported FLU z mean becomes FRD negative"),FMath::Abs(M.SpecificForceFrdMps2.Z+9.80665+2)<1.e-10);TestEqual(TEXT("Imported FLU y gyro mean becomes FRD negative"),M.AngularVelocityFrdRadps.Y,-3.);
    TestTrue(TEXT("Same model sensor IDs on another vehicle"),Other.Manager->ImportSdfSensors({Imu},O,false,Ids,D));Other.Step(4000);TestNotEqual(TEXT("Vehicle routing identities distinct"),Other.Manager->VehicleId,W.Manager->VehicleId);
    O.PhysicsRateHz=1000;TestFalse(TEXT("Caller cannot override provider rate"),W.Manager->ImportSdfSensors({TEXT("<sensor name='fast' type='imu'><update_rate>500</update_rate></sensor>")},O,false,Ids,D));
    const FString Key=TEXT("sdf-test-")+FGuid::NewGuid().ToString(EGuidFormats::Digits);W.Manager->SetProfileIdentity(Key,0);const FString Profile=W.Manager->GetProfilePath();
    TestTrue(TEXT("Imported configuration saved"),W.Manager->SaveSensorConfiguration());TestTrue(TEXT("Imported configuration reload queued"),W.Manager->LoadSensorConfiguration());W.Step(8000);
    Sensor=W.Manager->GetSensor(TEXT("imu"));if(TestNotNull(TEXT("Profile restores imported sensor"),Sensor)){TestTrue(TEXT("SDF metadata persisted"),Sensor->Configuration.Sdf.bImported);TestEqual(TEXT("Source type persisted"),Sensor->Configuration.Sdf.SourceType,FString(TEXT("imu")));TestEqual(TEXT("Noise mean persisted"),Sensor->Configuration.NoiseModels.FindChecked(TEXT("linear_acceleration.z")).Mean,-2.);}
    IFileManager::Get().Delete(*Profile);
    TestFalse(TEXT("Rejected replacement leaves active set"),W.Manager->ImportSdfSensors({Pressure,TEXT("<bad/>")},O,true,Ids,D));TestEqual(TEXT("Both active sensors preserved"),W.Manager->GetAllSensors().Num(),2);
    TestTrue(TEXT("Valid replacement queued"),W.Manager->ImportSdfSensors({Pressure},O,true,Ids,D));W.Step(12000);TestEqual(TEXT("Replacement set at boundary"),W.Manager->GetAllSensors().Num(),1);
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FSdfImportExamples,"Xovium.Sensors.SdfImportExamplesAndRanges",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FSdfImportExamples::RunTest(const FString&)
{
    FSensorSdfImportOptions O;FSimSensorConfiguration C;TArray<FSensorSdfDiagnostic> D;
    for(const auto* Kind:{TEXT("imu"),TEXT("camera"),TEXT("dvl")})
    {
        const FString Path=FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/sdf-"))+Kind+TEXT("-example.sdf");
        const bool Parsed=USensorSdfLibrary::ParseSensorFile(Path,O,C,D);TestTrue(FString(Kind)+TEXT(" shipped example: ")+SdfIssues(D),Parsed);
    }
    const FString Scan=TEXT("<update_rate>20</update_rate><lidar><scan><horizontal><samples>31</samples><resolution>1</resolution><min_angle>-.5</min_angle><max_angle>.8</max_angle></horizontal><vertical><samples>3</samples><min_angle>-.1</min_angle><max_angle>.2</max_angle></vertical></scan><range><min>.2</min><max>80</max></range><noise><type>gaussian</type><mean>.2</mean><stddev>.01</stddev></noise></lidar>");
    for(const auto* Type:{TEXT("lidar"),TEXT("ray"),TEXT("gpu_lidar"),TEXT("gpu_ray")})
    {
        const bool Parsed=USensorSdfLibrary::ParseSensor(FString(TEXT("<sensor name='scan' type='"))+Type+TEXT("'>")+Scan+TEXT("</sensor>"),O,C,D);
        TestTrue(FString(Type)+TEXT(" scan and range translation: ")+SdfIssues(D),Parsed);if(!Parsed)continue;
        TestEqual(TEXT("Horizontal rays"),C.HorizontalSamples,31);TestEqual(TEXT("Vertical rays"),C.VerticalSamples,3);TestEqual(TEXT("Range noise"),C.NoiseModels.FindChecked(TEXT("range")).Mean,.2);TestEqual(TEXT("Range max"),C.MaxRangeM,80.);
    }
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FSdfImportNavSat,"Xovium.Sensors.SdfImportNavSatPublication",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FSdfImportNavSat::RunTest(const FString&)
{
    FString Text;TSharedPtr<FJsonObject> Fixture;
    if(!TestTrue(TEXT("Actual Gazebo output fixture"),FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/gazebo-jetty-numeric.json")))&&FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),Fixture)))return false;
    for(const auto& Row:Fixture->GetArrayField(TEXT("navsat")))
    {
        const auto& V=Row->AsArray();FSdfWorld W;FSensorSdfImportOptions O;TArray<FString> Ids;TArray<FSensorSdfDiagnostic> D;
        auto N=[&](int32 I){return FString::Printf(TEXT("<noise type='gaussian'><mean>%.17g</mean></noise>"),V[I]->AsNumber());};
        const FString Xml=TEXT("<sensor name='navsat' type='navsat'><navsat><position_sensing><horizontal>")+N(6)+TEXT("</horizontal><vertical>")+N(7)+TEXT("</vertical></position_sensing><velocity_sensing><horizontal>")+N(8)+TEXT("</horizontal><vertical>")+N(9)+TEXT("</vertical></velocity_sensing></navsat></sensor>");
        if(!TestTrue(TEXT("SDF imports through manager"),W.Manager->ImportSdfSensors({Xml},O,false,Ids,D)))continue;
        FSensorPhysicsState S;S.TimeUs=4000;S.OriginLatitudeDeg=V[0]->AsNumber();S.OriginLongitudeDeg=V[1]->AsNumber();S.OriginAltitudeM=V[2]->AsNumber();S.VelocityNedMps=XoviumSensors::NedToEnu(FVector(V[3]->AsNumber(),V[4]->AsNumber(),V[5]->AsNumber()));W.Manager->SubmitPhysicsState(S);
        auto* Sensor=W.Manager->GetSensor(TEXT("navsat"));if(!TestNotNull(TEXT("Imported NavSat sampled"),Sensor))continue;const auto M=Sensor->GetSensorStatus().LastGps;
        TestTrue(TEXT("SDF horizontal noise matches Gazebo latitude degrees"),FMath::Abs(M.LatitudeDeg-V[10]->AsNumber())<1.e-10);TestTrue(TEXT("SDF horizontal noise matches Gazebo longitude wrapping"),FMath::Abs(M.LongitudeDeg-V[11]->AsNumber())<1.e-10);
        TestTrue(TEXT("SDF altitude matches within WGS84 conversion tolerance (1 micrometre)"),FMath::Abs(M.AltitudeM-V[12]->AsNumber())<1.e-6);
        TestTrue(TEXT("SDF ENU velocity noise has correct NED vertical sign"),XoviumSensors::NedToEnu(M.VelocityNedMps).Equals(FVector(V[13]->AsNumber(),V[14]->AsNumber(),V[15]->AsNumber()),1.e-10));TestEqual(TEXT("Physics boundary timestamp"),M.TimeUs,S.TimeUs);
    }
    return true;
}

#endif
