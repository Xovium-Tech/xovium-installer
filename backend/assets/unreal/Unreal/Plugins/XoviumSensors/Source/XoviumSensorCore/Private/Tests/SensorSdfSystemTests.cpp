#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "SensorSdfLibrary.h"
#include "SensorManagerComponent.h"
#include "SensorWorldSubsystem.h"
#include "SimSensorComponent.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"
#include "Serialization/JsonSerializer.h"
namespace
{
FString SystemXml(const TCHAR* Type,const FString& Body)
{
    const FString File=FString(Type).ToLower();
    return FString::Printf(TEXT("<plugin name='gz::sim::systems::%s' filename='gz-sim-%s-system'>%s</plugin>"),Type,*File,*Body);
}
FString AudioSource(const FString& Id,const FString& Pose=TEXT("0 0 0 0 0 0"))
{return TEXT("<source><id>")+Id+TEXT("</id><pose>")+Pose+TEXT("</pose><attenuation_function>linear</attenuation_function><attenuation_shape>sphere</attenuation_shape><inner_radius>1</inner_radius><falloff_distance>5</falloff_distance><volume_level>.8</volume_level><playing>true</playing><play_duration>10</play_duration></source>");}
FString DepthXml(const FString& Pose=TEXT("-.05 0 0 0 0 0"))
{return TEXT("<sensor name='depth' type='depth_camera'><pose>")+Pose+TEXT("</pose><update_rate>30</update_rate><camera><image><width>32</width><height>32</height><format>R_FLOAT32</format></image><clip><near>.03</near><far>10</far></clip></camera></sensor>");}
FString IssuesText(const TArray<FSensorSdfDiagnostic>& D){FString S;for(const auto& E:D)if(E.Severity==ESensorSdfSeverity::Error)S+=E.Path+TEXT(": ")+E.Message+TEXT("; ");return S;}
struct FSystemSdfWorld
{
    UWorld* W;USensorManagerComponent* M;USensorWorldSubsystem* Bus;
    FSystemSdfWorld()
    {
        const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
        W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);auto* A=W->SpawnActor<AActor>();auto* R=NewObject<USceneComponent>(A);A->SetRootComponent(R);R->RegisterComponent();
        M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();Bus=W->GetSubsystem<USensorWorldSubsystem>();
    }
    void Step(int64 Time){FSensorPhysicsState S;S.TimeUs=Time;M->SubmitPhysicsState(S);}
    ~FSystemSdfWorld(){W->DestroyWorld(false);}
};
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FSdfSystemTranslation,"Xovium.Sensors.SdfSystemTranslation",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FSdfSystemTranslation::RunTest(const FString&)
{
    FSensorSdfImportOptions O;FSimSensorConfiguration C;TArray<FSensorSdfDiagnostic> D;TArray<FSimSensorConfiguration> Many;
    auto Parse=[&](const FString& X){const bool B=USensorSdfLibrary::ParseSensor(X,O,C,D);TestTrue(TEXT("Definition translated: ")+IssuesText(D),B);return B;};
    const FString Env=TEXT("<sensor name='humidity' type='custom' gz:type='environmental_sensor/humidity'><update_rate>30</update_rate></sensor>");
    if(Parse(Env)){TestEqual(TEXT("Environmental kind"),C.Kind,ESimSensorKind::Environmental);TestEqual(TEXT("Suffix variable"),C.Environmental.ScalarVariable,FString(TEXT("humidity")));TestEqual(TEXT("Rate retained"),C.UpdateRateHz,30.);TestEqual(TEXT("Source world vector basis"),C.Environmental.VectorBasis,EEnvironmentalVectorBasis::GazeboLocal);}
    const FString Vector=TEXT("<sensor name='wind' type='custom' gz:type='environmental_sensor/wind'><output_format>vector3</output_format><transform_type>ADD_VELOCITY_LOCAL</transform_type><environment_variable_x>vx</environment_variable_x><frame_id>wind-frame</frame_id></sensor>");
    if(Parse(Vector)){TestEqual(TEXT("Velocity is subtracted despite source ADD name"),C.Environmental.Transform,EEnvironmentalTransform::SubtractVelocityLocal);TestEqual(TEXT("Partial vector X"),C.Environmental.VariableX,FString(TEXT("vx")));TestTrue(TEXT("Omitted vector axes stay zero"),C.Environmental.VariableY.IsEmpty()&&C.Environmental.VariableZ.IsEmpty());TestEqual(TEXT("Frame label"),C.Environmental.FrameId,FString(TEXT("wind-frame")));}
    const FString Audio=SystemXml(TEXT("LogicalAudioSensorPlugin"),AudioSource(TEXT("4294967295"))+TEXT("<microphone><id>4294967295</id><pose>2 0 0 0 0 0</pose><volume_threshold>.1</volume_threshold></microphone>"));
    O.IdPrefix=TEXT("unit/");O.ParentMount.PositionFluM=FVector(1,2,3);O.ParentMount.RotationFluRad=FVector(0,0,UE_DOUBLE_PI/2);
    TestTrue(TEXT("Audio plugin produces batch"),USensorSdfLibrary::ParseDefinitions(Audio,O,Many,D));TestEqual(TEXT("Separate source and microphone"),Many.Num(),2);
    if(Many.Num()==2){TestEqual(TEXT("Source uint32 ID preserved"),Many[0].SensorId,FString(TEXT("unit/source_4294967295")));TestEqual(TEXT("Microphone same numeric ID has separate identity"),Many[1].SensorId,FString(TEXT("unit/mic_4294967295")));TestTrue(TEXT("Audio mount composed"),Many[1].PositionFluM.Equals(FVector(1,4,3),1.e-12));TestTrue(TEXT("Source-only behavior"),Many[0].LogicalAudio.bEmit&&!Many[0].LogicalAudio.bDetect);TestTrue(TEXT("Detector-only behavior"),Many[1].LogicalAudio.bDetect&&!Many[1].LogicalAudio.bEmit);}
    TestFalse(TEXT("Single API cannot silently discard audio components"),USensorSdfLibrary::ParseSensor(Audio,O,C,D));O=FSensorSdfImportOptions();
    const FString Touch=SystemXml(TEXT("TouchPlugin"),TEXT("<target>ground</target><time>.02</time><enabled>true</enabled><collision>body</collision><collision>wing</collision><create_contact_sensor_for_collision>true</create_contact_sensor_for_collision>"));
    if(Parse(Touch)){TestTrue(TEXT("Touch armed"),C.Touch.bInitiallyArmed);TestEqual(TEXT("Touch duration"),C.Touch.DurationSeconds,.02);TestEqual(TEXT("Both collisions retained"),C.Contact.CollisionNames.Num(),2);TestEqual(TEXT("Touch uses physics rate"),C.UpdateRateHz,250.);}
    O.OpticalTactileDepthSensor=DepthXml().Replace(TEXT("<camera>"),TEXT("<topic>depth_topic</topic><frame_id>depth_frame</frame_id><camera>"));O.OpticalTactileSizeM=FVector(.005,.02,.02);
    const FString Tactile=SystemXml(TEXT("OpticalTactilePlugin"),TEXT("<enabled>false</enabled><visualization_resolution>15</visualization_resolution><extended_sensing>.003</extended_sensing><visualize_contacts>true</visualize_contacts>"));
    if(Parse(Tactile)){TestEqual(TEXT("Optical kind"),C.Kind,ESimSensorKind::OpticalTactile);TestEqual(TEXT("Depth rate"),C.UpdateRateHz,30.);TestEqual(TEXT("Source publication stride"),C.OpticalTactile.PixelStride,15);TestEqual(TEXT("Depth camera offset from explicit model binding"),C.OpticalTactile.CameraOffsetM,.05);TestFalse(TEXT("Plugin disabled"),C.bEnabled);TestEqual(TEXT("Metric depth camera width"),C.ImageWidth,32);TestEqual(TEXT("Depth topic retained"),C.Sdf.Properties.FindRef(TEXT("depth.topic")),FString(TEXT("depth_topic")));TestEqual(TEXT("Depth frame retained"),C.Sdf.Properties.FindRef(TEXT("depth.frame_id")),FString(TEXT("depth_frame")));}
    if(Parse(SystemXml(TEXT("OpticalTactilePlugin"),TEXT(""))))TestEqual(TEXT("Actual source default stride"),C.OpticalTactile.PixelStride,30);
    const TArray<FString> Invalid={Env.Replace(TEXT("humidity' type"),TEXT("humidity' bad='1' type")),Env.Replace(TEXT("/humidity'"),TEXT("/'")),Vector.Replace(TEXT("vector3"),TEXT("vector4")),Vector.Replace(TEXT("ADD_VELOCITY_LOCAL"),TEXT("BAD")),
        SystemXml(TEXT("LogicalAudioSensorPlugin"),AudioSource(TEXT("1"))+AudioSource(TEXT("1"))),SystemXml(TEXT("LogicalAudioSensorPlugin"),AudioSource(TEXT("4294967296"))),SystemXml(TEXT("LogicalAudioSensorPlugin"),AudioSource(TEXT(".5"))),SystemXml(TEXT("LogicalAudioSensorPlugin"),AudioSource(TEXT("1")).Replace(TEXT("linear"),TEXT("quadratic"))),SystemXml(TEXT("LogicalAudioSensorPlugin"),AudioSource(TEXT("1")).Replace(TEXT("<playing>true</playing>"),TEXT(""))),SystemXml(TEXT("LogicalAudioSensorPlugin"),AudioSource(TEXT("1")).Replace(TEXT("<play_duration>10"),TEXT("<play_duration>.5"))),
        Touch.Replace(TEXT("<time>.02</time>"),TEXT("")),Touch.Replace(TEXT("<time>.02"),TEXT("<time>-.02")),Touch.Replace(TEXT("ground"),TEXT("")),Touch.Replace(TEXT("TouchPlugin"),TEXT("OtherPlugin")),
        Tactile.Replace(TEXT("<visualization_resolution>15"),TEXT("<visualization_resolution>0")),Tactile.Replace(TEXT("<extended_sensing>.003"),TEXT("<extended_sensing>-1")),Tactile.Replace(TEXT("<enabled>false</enabled>"),TEXT("<enabled>false</enabled><unknown>1</unknown>"))};
    for(const auto& X:Invalid){Many.SetNum(1);Many[0].SensorId=TEXT("unchanged");TestFalse(TEXT("Invalid system definition rejected"),USensorSdfLibrary::ParseDefinitions(X,O,Many,D));TestEqual(TEXT("Output unchanged on failure"),Many.Num(),1);TestEqual(TEXT("Existing identity retained"),Many[0].SensorId,FString(TEXT("unchanged")));TestTrue(TEXT("Error is visible"),!IssuesText(D).IsEmpty());}
    O.OpticalTactileDepthSensor=DepthXml(TEXT("-.05 .01 0 0 0 0"));TestFalse(TEXT("Unsupported tactile lateral camera rejected"),USensorSdfLibrary::ParseSensor(Tactile,O,C,D));O.OpticalTactileDepthSensor.Reset();TestFalse(TEXT("Missing tactile depth binding rejected"),USensorSdfLibrary::ParseSensor(Tactile,O,C,D));
    O=FSensorSdfImportOptions();const FString Unbound=SystemXml(TEXT("TouchPlugin"),TEXT("<target>ground</target><time>1</time>"));TestFalse(TEXT("Missing model collision context rejected"),USensorSdfLibrary::ParseSensor(Unbound,O,C,D));O.ContactCollisions={TEXT("body")};TestTrue(TEXT("Explicit parent collision binding accepted"),USensorSdfLibrary::ParseSensor(Unbound,O,C,D));
    O=FSensorSdfImportOptions();O.OpticalTactileDepthSensor=DepthXml();O.OpticalTactileSizeM=FVector(.005,.02,.02);
    for(const TCHAR* Kind:{TEXT("environmental"),TEXT("logical-audio"),TEXT("touch"),TEXT("optical-tactile")})
    {
        FString Xml;const auto Path=FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/sdf-"))+Kind+TEXT("-example.sdf");
        TestTrue(TEXT("Shipped system example loads"),FFileHelper::LoadFileToString(Xml,*Path));
        TestTrue(FString(Kind)+TEXT(" example translates"),USensorSdfLibrary::ParseDefinitions(Xml,O,Many,D));
    }
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FSdfSystemRuntime,"Xovium.Sensors.SdfSystemRuntime",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FSdfSystemRuntime::RunTest(const FString&)
{
    FSystemSdfWorld W;FSensorSdfImportOptions O;TArray<FString> Ids;TArray<FSensorSdfDiagnostic> D;
    const FString Audio=SystemXml(TEXT("LogicalAudioSensorPlugin"),AudioSource(TEXT("1"))+TEXT("<microphone><id>0</id><pose>2 0 0 0 0 0</pose><volume_threshold>.1</volume_threshold></microphone>"));
    TestFalse(TEXT("Invalid batch queues no source"),W.M->ImportSdfSensors({Audio,TEXT("<bad/>")},O,false,Ids,D));TestFalse(TEXT("No pending mutation"),W.M->HasPendingChanges());
    TestTrue(TEXT("Audio source and microphone queue atomically"),W.M->ImportSdfSensors({Audio},O,false,Ids,D));TestEqual(TEXT("Both generated IDs returned"),Ids.Num(),2);TestEqual(TEXT("No components before boundary"),W.M->GetAllSensors().Num(),0);W.Step(4000);
    auto* Mic=W.M->GetSensor(TEXT("mic_0"));if(!TestNotNull(TEXT("Imported microphone"),Mic))return false;
    auto M=Mic->GetSensorStatus().LastLogicalAudio;TestEqual(TEXT("Imported source detected"),M.Detections.Num(),1);
    if(M.Detections.Num()==1){TestTrue(TEXT("Source linear attenuation .8*(5-2)/(5-1)"),FMath::Abs(M.Detections[0].Level-.6)<1.e-12);TestEqual(TEXT("Source route"),M.Detections[0].SourceId,FString(TEXT("source_1")));}
    TestEqual(TEXT("Timestamp at physics boundary"),M.TimeUs,int64(4000));TestFalse(TEXT("Imported ID collision cannot partially append"),W.M->ImportSdfSensors({Audio},O,false,Ids,D));
    const FString Key=TEXT("sdf-systems-")+FGuid::NewGuid().ToString(EGuidFormats::Digits);W.M->SetProfileIdentity(Key,0);TestTrue(TEXT("Save imported plugin configuration"),W.M->SaveSensorConfiguration());TestTrue(TEXT("Queue complete reload"),W.M->LoadSensorConfiguration());W.Step(8000);
    Mic=W.M->GetSensor(TEXT("mic_0"));if(TestNotNull(TEXT("Microphone restored"),Mic))TestEqual(TEXT("Plugin class metadata restored"),Mic->Configuration.Sdf.Properties.FindRef(TEXT("plugin.name")),FString(TEXT("gz::sim::systems::LogicalAudioSensorPlugin")));IFileManager::Get().Delete(*W.M->GetProfilePath());
    W.M->EnableSensor(TEXT("source_1"),false);W.Step(12000);TestTrue(TEXT("Disabled imported source silent"),Mic->GetSensorStatus().LastLogicalAudio.Detections.IsEmpty());W.M->RemoveSensor(TEXT("source_1"));W.Step(16000);TestNull(TEXT("Imported source removed"),W.M->GetSensor(TEXT("source_1")));
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FSdfModelMounts,"Xovium.Sensors.SdfModelMounts",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FSdfModelMounts::RunTest(const FString&)
{
    FSystemSdfWorld W;int64 Time=0;const FString Path=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("sdf-model-mount-")+FGuid::NewGuid().ToString(EGuidFormats::Digits)+TEXT(".json"));
    for(double Pitch:{-UE_DOUBLE_PI/2,-UE_DOUBLE_PI/2+1.e-9,UE_DOUBLE_PI/2-1.e-9,UE_DOUBLE_PI/2})for(bool Composed:{false,true})
    {
        const FVector Local(.2,Pitch,.8),Parent=Composed?FVector(.3,.4,.5):FVector::ZeroVector;
        const FString Json=FString::Printf(TEXT("{\"frame\":\"FLU\",\"units\":\"m\",\"links\":[{\"name\":\"base_link\",\"pose\":[0,0,0,%.17g,%.17g,%.17g]}],\"sensors\":[{\"id\":\"mount\",\"name\":\"mount\",\"type\":\"imu\",\"parent\":\"base_link\",\"pose\":[1,2,3,%.17g,%.17g,%.17g],\"rate_hz\":250,\"enabled\":true,\"parameters\":{}}]}"),Parent.X,Parent.Y,Parent.Z,Local.X,Local.Y,Local.Z);
        FFileHelper::SaveStringToFile(Json,*Path);TestTrue(TEXT("Model import"),W.M->LoadModel(Path));W.Step(Time+=4000);auto* S=W.M->GetSensor(TEXT("mount"));if(TestNotNull(TEXT("Model mounted IMU"),S))
        {const auto Q=XoviumSensors::FluRotation(Parent)*XoviumSensors::FluRotation(Local);TestTrue(TEXT("Model import preserves singular mount orientation"),XoviumSensors::FluRotation(S->Configuration.RotationFluRad).Equals(Q,1.e-12));TestTrue(TEXT("Model mount offset composed"),S->Configuration.PositionFluM.Equals(XoviumSensors::FluRotation(Parent).RotateVector(FVector(1,2,3)),1.e-12));}
        W.M->RemoveSensor(TEXT("mount"));W.Step(Time+=4000);
    }
    IFileManager::Get().Delete(*Path);return true;
}
#endif
