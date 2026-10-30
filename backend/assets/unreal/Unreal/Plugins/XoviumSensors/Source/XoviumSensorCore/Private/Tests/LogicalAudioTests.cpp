#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "LogicalAudioSensorComponent.h"
#include "SensorManagerComponent.h"
#include "SensorSdfLibrary.h"
#include "SensorWorldSubsystem.h"
#include "SensorDefinition.h"
#include "SensorJson.h"
#include "Engine/World.h"
#include "Engine/Engine.h"
#include "GameFramework/Actor.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"
#include "Serialization/JsonSerializer.h"
namespace
{
FVector AudioVector(const TArray<TSharedPtr<FJsonValue>>& V){return FVector(V[0]->AsNumber(),V[1]->AsNumber(),V[2]->AsNumber());}
TSharedPtr<FJsonObject> AudioReference()
{
    FString Text;TSharedPtr<FJsonObject> J;
    if(FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/gazebo-logical-audio-reference.json"))))FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),J);
    return J;
}
void AudioEvidence(const TCHAR* Name,const TSharedPtr<FJsonObject>& J)
{
    FString Text;FJsonSerializer::Serialize(J.ToSharedRef(),TJsonWriterFactory<>::Create(&Text));const auto Dir=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorBenchmarks"));IFileManager::Get().MakeDirectory(*Dir,true);FFileHelper::SaveStringToFile(Text,*FPaths::Combine(Dir,Name));
}
struct FAudioWorld
{
    UWorld* W;USensorManagerComponent* M;USensorWorldSubsystem* Bus;int64 Time=0;
    FAudioWorld()
    {
        const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
        W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);GEngine->CreateNewWorldContext(EWorldType::Game).SetCurrentWorld(W);Bus=W->GetSubsystem<USensorWorldSubsystem>();M=Manager();
    }
    USensorManagerComponent* Manager()
    {
        auto* A=W->SpawnActor<AActor>();auto* Root=NewObject<USceneComponent>(A);A->SetRootComponent(Root);Root->SetMobility(EComponentMobility::Movable);Root->RegisterComponent();
        auto* Result=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(Result);Result->RegisterComponent();return Result;
    }
    FSimSensorConfiguration Config(const TCHAR* Id,bool Emit=false)
    {auto C=XoviumSensors::Defaults(ESimSensorKind::LogicalAudio);C.SensorId=Id;C.SensorName=Id;C.UpdateRateHz=250;C.LogicalAudio.bEmit=Emit;C.LogicalAudio.bDetect=!Emit;return C;}
    void Add(const FSimSensorConfiguration& C){M->AddSensor(ULogicalAudioSensorComponent::StaticClass(),C);}
    void Step(){FSensorPhysicsState S;S.TimeUs=(Time+=4000);M->SubmitPhysicsState(S);}
    ULogicalAudioSensorComponent* Sensor(const TCHAR* Id){return Cast<ULogicalAudioSensorComponent>(M->GetSensor(Id));}
    const FLogicalAudioMeasurement& Read(const TCHAR* Id){return Sensor(Id)->GetNativeSensorStatus().LastLogicalAudio;}
    ~FAudioWorld(){GEngine->DestroyWorldContext(W);W->DestroyWorld(false);}
};
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAudioNumeric,"Xovium.Sensors.LogicalAudioGazeboReference",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FAudioNumeric::RunTest(const FString&)
{
    const auto J=AudioReference();if(!TestTrue(TEXT("Actual-source fixture"),J.IsValid()))return false;
    TestEqual(TEXT("Pinned gz-sim"),J->GetStringField(TEXT("gz_sim_version")),FString(TEXT("10.5.0")));
    double MaxError=0;int32 Compared=0,Normalizations=0;
    for(const auto& Value:J->GetArrayField(TEXT("numeric")))
    {
        const auto C=Value->AsObject();const auto Level=ULogicalAudioSensorComponent::CalculateLogicalAudioLevel(C->GetBoolField(TEXT("playing")),C->GetNumberField(TEXT("volume")),C->GetNumberField(TEXT("inner")),C->GetNumberField(TEXT("far")),AudioVector(C->GetArrayField(TEXT("source_ned"))),AudioVector(C->GetArrayField(TEXT("target_ned"))));
        const double Error=FMath::Abs(Level-C->GetNumberField(TEXT("level")));MaxError=FMath::Max(MaxError,Error);++Compared;
        TestTrue(TEXT("Actual Gazebo attenuation within 1e-12 normalized level"),Error<=1.e-12);
        TestEqual(TEXT("Actual Gazebo threshold classification"),ULogicalAudioSensorComponent::DetectLogicalAudio(Level,C->GetNumberField(TEXT("threshold"))),C->GetBoolField(TEXT("detected")));
    }
    for(const auto& Value:J->GetArrayField(TEXT("normalization")))
    {
        const auto& V=Value->AsArray();FLogicalAudioConfiguration C;C.InnerRadiusM=V[0]->AsNumber();C.FalloffDistanceM=V[1]->AsNumber();C.EmissionVolume=V[2]->AsNumber();FString Error;
        const bool Unchanged=C.InnerRadiusM==V[3]->AsNumber()&&C.FalloffDistanceM==V[4]->AsNumber()&&C.EmissionVolume==V[5]->AsNumber();
        TestEqual(TEXT("Native rejects source-normalized invalid input instead of silently clamping"),C.Validate(Error),Unchanged);++Normalizations;
    }
    TestEqual(TEXT("Numeric coverage"),Compared,2700);TestEqual(TEXT("Normalization coverage"),Normalizations,60);
    TestFalse(TEXT("Below absolute detection floor"),ULogicalAudioSensorComponent::DetectLogicalAudio(.000009999,0));TestTrue(TEXT("Threshold equality included"),ULogicalAudioSensorComponent::DetectLogicalAudio(.5,.5));
    auto Report=MakeShared<FJsonObject>();Report->SetNumberField(TEXT("numeric_cases"),Compared);Report->SetNumberField(TEXT("normalization_cases"),Normalizations);Report->SetNumberField(TEXT("maximum_level_error"),MaxError);Report->SetNumberField(TEXT("level_tolerance"),1.e-12);AudioEvidence(TEXT("logical-audio-comparison.json"),Report);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAudioTimeline,"Xovium.Sensors.LogicalAudioGazeboPlayback",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FAudioTimeline::RunTest(const FString&)
{
    const auto J=AudioReference();if(!J)return false;FAudioWorld W;const auto& Frames=J->GetArrayField(TEXT("timeline"));
    for(const auto& V:Frames[0]->AsObject()->GetArrayField(TEXT("sources")))
    {
        const auto S=V->AsObject();const FVector P=AudioVector(S->GetArrayField(TEXT("position_ned")));
        FSimSensorConfiguration C;FSensorSdfImportOptions O;TArray<FSensorSdfDiagnostic> D;
        const FString Xml=FString::Printf(TEXT("<plugin name='gz::sim::systems::LogicalAudioSensorPlugin' filename='gz-sim-logicalaudiosensorplugin-system'><source><id>%.0f</id><pose>%.17g %.17g %.17g 0 0 0</pose><attenuation_function>linear</attenuation_function><attenuation_shape>sphere</attenuation_shape><inner_radius>%.17g</inner_radius><falloff_distance>%.17g</falloff_distance><volume_level>%.17g</volume_level><playing>%s</playing><play_duration>%.0f</play_duration></source></plugin>"),S->GetNumberField(TEXT("id")),P.X,-P.Y,-P.Z,S->GetNumberField(TEXT("inner")),S->GetNumberField(TEXT("far")),S->GetNumberField(TEXT("volume")),S->GetBoolField(TEXT("playing"))?TEXT("true"):TEXT("false"),S->GetNumberField(TEXT("duration_s")));
        if(!TestTrue(TEXT("Import actual-source logical audio configuration"),USensorSdfLibrary::ParseSensor(Xml,O,C,D)))return false;
        // Preserve the fixture's original comparison identities and scoped labels.
        C.SensorId=FString::Printf(TEXT("%.0f"),S->GetNumberField(TEXT("id")));C.SensorName=S->GetStringField(TEXT("name"));W.Add(C);
    }
    auto* Detector=NewObject<ULogicalAudioSensorComponent>();Detector->Configuration=W.Config(TEXT("reference-mic"));Detector->Configuration.LogicalAudio.VolumeThreshold=.1;
    int32 FreshFrames=0,PausedFrames=0,Detections=0;double MaxError=0;
    for(const auto& V:Frames)
    {
        const auto F=V->AsObject();const auto Command=F->GetStringField(TEXT("command"));
        if(Command==TEXT("play")||Command==TEXT("play_stop"))TestTrue(TEXT("Play accepted"),W.Sensor(TEXT("1"))->PlayLogicalAudioSource());
        if(Command==TEXT("stop")||Command==TEXT("play_stop"))TestTrue(TEXT("Stop accepted"),W.Sensor(TEXT("1"))->StopLogicalAudioSource());
        const int64 Before=W.Bus->GetLogicalAudioSnapshotBuildCount();FSensorPhysicsState State;State.TimeUs=F->GetNumberField(TEXT("time_us"));W.M->SubmitPhysicsState(State);
        TestEqual(TEXT("Only fresh physics boundaries rebuild registry"),W.Bus->GetLogicalAudioSnapshotBuildCount()-Before,int64(F->GetBoolField(TEXT("paused"))?0:1));
        const auto& Snapshot=W.Bus->GetLogicalAudioSourceSnapshot();TestEqual(TEXT("Both registered sources"),Snapshot.Num(),2);
        for(const auto& SourceValue:F->GetArrayField(TEXT("sources")))
        {
            const auto S=SourceValue->AsObject();const auto Id=FString::Printf(TEXT("%.0f"),S->GetNumberField(TEXT("id")));const auto* Actual=Snapshot.FindByPredicate([&](const auto& R){return R.SourceId==Id;});if(!TestNotNull(TEXT("Source identity"),Actual))continue;
            TestEqual(TEXT("Actual plugin play state"),Actual->bPlaying,S->GetBoolField(TEXT("playing")));TestEqual(TEXT("Actual plugin play clock"),Actual->StartTimeUs,int64(S->GetNumberField(TEXT("start_us"))));TestTrue(TEXT("Actual source mounting position"),Actual->PositionNedM.Equals(AudioVector(S->GetArrayField(TEXT("position_ned"))),1.e-12));
        }
        State.PositionNedM=AudioVector(F->GetArrayField(TEXT("mic_ned")));FLogicalAudioMeasurement M;TestTrue(TEXT("Detector builds source-comparable typed frame"),Detector->BuildLogicalAudioFrame(State,Snapshot,M));
        const auto& Expected=F->GetArrayField(TEXT("detections"));TestEqual(TEXT("Actual transport detection count"),M.Detections.Num(),Expected.Num());
        for(const auto& D:Expected)
        {
            const auto R=D->AsObject();const auto* Actual=M.Detections.FindByPredicate([&](const auto& E){return E.Name==R->GetStringField(TEXT("source"));});if(!TestNotNull(TEXT("Source-scoped detection"),Actual))continue;
            const double Error=FMath::Abs(Actual->Level-R->GetNumberField(TEXT("level")));MaxError=FMath::Max(MaxError,Error);TestTrue(TEXT("Actual published level"),Error<=1.e-12);TestEqual(TEXT("Actual published timestamp"),M.TimeUs,int64(R->GetNumberField(TEXT("time_us"))));++Detections;
        }
        if(F->GetBoolField(TEXT("paused")))++PausedFrames;else ++FreshFrames;
    }
    TestEqual(TEXT("Fresh system frames"),FreshFrames,11);TestEqual(TEXT("Upstream paused repeat is recorded, not rescheduled natively"),PausedFrames,1);
    auto R=MakeShared<FJsonObject>();R->SetNumberField(TEXT("fresh_source_frames"),FreshFrames);R->SetNumberField(TEXT("upstream_paused_repeats"),PausedFrames);R->SetNumberField(TEXT("transport_detections"),Detections);R->SetNumberField(TEXT("maximum_level_error"),MaxError);AudioEvidence(TEXT("logical-audio-playback.json"),R);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAudioLifecycle,"Xovium.Sensors.LogicalAudioLifecycle",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FAudioLifecycle::RunTest(const FString&)
{
    FAudioWorld W;auto Source=W.Config(TEXT("source"),true);Source.PositionFluM=FVector(3,0,0);W.Add(Source);W.Add(W.Config(TEXT("mic")));W.Add(W.Config(TEXT("peer")));W.Step();
    TestTrue(TEXT("No initialization error for detector-only component"),W.Bus->LogicalAudioError.IsEmpty());TestEqual(TEXT("Detect source through CPU-only headless path"),W.Read(TEXT("mic")).Detections.Num(),1);TestFalse(TEXT("No per-sensor Tick"),W.Sensor(TEXT("source"))->PrimaryComponentTick.bCanEverTick);
    auto* S=W.Sensor(TEXT("source"));const auto Start=W.Read(TEXT("source")).SourceStartTimeUs;auto Changed=S->Configuration;Changed.LogicalAudio.EmissionVolume=.4;W.M->ConfigureSensor(TEXT("source"),Changed);W.Step();TestEqual(TEXT("Configuration preserves play clock"),W.Read(TEXT("source")).SourceStartTimeUs,Start);
    W.M->EnableSensor(TEXT("source"),false);W.Step();TestTrue(TEXT("Disabled emitter is silent"),W.Read(TEXT("mic")).Detections.IsEmpty());W.M->EnableSensor(TEXT("source"),true);W.Step();TestEqual(TEXT("Re-enabled source retains clock"),W.Read(TEXT("source")).SourceStartTimeUs,Start);
    TestTrue(TEXT("Stop queued"),S->StopLogicalAudioSource());W.Step();TestTrue(TEXT("Stopped source is silent"),W.Read(TEXT("mic")).Detections.IsEmpty());TestTrue(TEXT("Play queued"),S->PlayLogicalAudioSource());W.Step();TestEqual(TEXT("Restart records actual boundary"),W.Read(TEXT("source")).SourceStartTimeUs,W.Time);
    W.M->ResetSensor(TEXT("source"));W.Step();TestEqual(TEXT("Explicit reset restarts configured playing state"),W.Read(TEXT("source")).SourceStartTimeUs,W.Time);
    auto* Mic=W.Sensor(TEXT("mic"));const int64 Count=Mic->GetNativeSensorStatus().SampleCount;FSensorPhysicsState Repeated;Repeated.TimeUs=W.Time;W.M->SubmitPhysicsState(Repeated);TestEqual(TEXT("Pause does not publish duplicate frames"),Mic->GetNativeSensorStatus().SampleCount,Count);
    auto Bad=Changed;Bad.LogicalAudio.InnerRadiusM=Bad.LogicalAudio.FalloffDistanceM;TestFalse(TEXT("Invalid configuration rejected atomically"),W.M->ConfigureSensor(TEXT("source"),Bad));TestEqual(TEXT("Valid prior volume retained"),S->Configuration.LogicalAudio.EmissionVolume,.4);
    W.M->MoveSensor(TEXT("mic"),FVector(0,1,0),FVector(0,0,UE_DOUBLE_PI/2));W.Step();const auto& D=W.Read(TEXT("mic")).Detections[0];TestTrue(TEXT("FLU mount and local FRD output"),D.PositionFrdM.Equals(FVector(-1,3,0),1.e-9));TestTrue(TEXT("Mount changes distance"),FMath::IsNearlyEqual(D.DistanceM,FMath::Sqrt(10.),1.e-12));
    bool Edited=false;TMap<FString,double> Distances;auto H=W.Bus->OnNativeLogicalAudioMeasurement.AddLambda([&](const auto& M){if(M.SensorId==TEXT("mic")||M.SensorId==TEXT("peer")){Distances.Add(M.SensorId,M.Detections[0].DistanceM);if(!Edited){Edited=true;S->SetRelativeLocation(FVector(500,0,0));}}});W.Step();W.Bus->OnNativeLogicalAudioMeasurement.Remove(H);
    TestTrue(TEXT("First detector sees captured pose"),FMath::IsNearlyEqual(Distances[TEXT("mic")],FMath::Sqrt(10.),1.e-9));TestEqual(TEXT("Peer sees same source pose despite callback movement"),Distances[TEXT("peer")],3.);W.Step();TestEqual(TEXT("Next boundary sees changed pose"),W.Read(TEXT("peer")).Detections[0].DistanceM,5.);
    int32 Calls=0;H=W.Bus->OnNativeLogicalAudioMeasurement.AddLambda([&](const auto& M){if(M.SensorId==TEXT("mic")){++Calls;W.M->RemoveSensor(TEXT("source"));W.M->RemoveSensor(TEXT("mic"));}});W.Step();TestTrue(TEXT("Callback removal cancels source detection in later peer callback"),W.Read(TEXT("peer")).Detections.IsEmpty());W.Step();W.Step();TestEqual(TEXT("Removed detector publishes once"),Calls,1);TestNull(TEXT("Removed emitter destroyed"),W.M->GetSensor(TEXT("source")));TestTrue(TEXT("Source registration removed"),W.Bus->EnumerateLogicalAudioSources().IsEmpty());W.Bus->OnNativeLogicalAudioMeasurement.Remove(H);
    // Equal imported IDs on different vehicles must remain distinct sources.
    auto* Other=W.Manager();W.Add(Source);Other->AddSensor(ULogicalAudioSensorComponent::StaticClass(),Source);W.Step();FSensorPhysicsState State;State.TimeUs=W.Time;Other->SubmitPhysicsState(State);W.Step();State.TimeUs=W.Time;Other->SubmitPhysicsState(State);TestEqual(TEXT("Same model IDs routed by vehicle identity"),W.Read(TEXT("peer")).Detections.Num(),2);const auto& A=W.Read(TEXT("peer")).Detections;TestTrue(TEXT("Distinct vehicle routes"),A[0].SourceId==A[1].SourceId&&A[0].SourceVehicleId!=A[1].SourceVehicleId);
    // Remove a source owned by a manager that has not advanced this boundary.
    auto* Removed=Cast<ULogicalAudioSensorComponent>(Other->GetSensor(TEXT("source")));Other->RemoveSensor(TEXT("source"));TestFalse(TEXT("Pending removal rejects further play requests"),Removed->PlayLogicalAudioSource());W.Step();TestEqual(TEXT("Pending removal cancels cross-manager registration immediately"),W.Read(TEXT("peer")).Detections.Num(),1);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAudioConfiguration,"Xovium.Sensors.LogicalAudioConfiguration",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FAudioConfiguration::RunTest(const FString&)
{
    FAudioWorld W;auto* Definition=LoadObject<USensorDefinition>(nullptr,TEXT("/XoviumSensors/DA_GenericLogicalAudio.DA_GenericLogicalAudio"));if(!TestNotNull(TEXT("Logical audio definition"),Definition))return false;TestTrue(TEXT("Compiled Blueprint subclass"),Definition->SensorClass&&Definition->SensorClass->HasAnyClassFlags(CLASS_CompiledFromBlueprint));
    auto C=W.Config(TEXT("profile-audio"),true);C.LogicalAudio.bDetect=true;C.LogicalAudio.VolumeThreshold=.3;C.LogicalAudio.bPlayOnStart=false;C.LogicalAudio.EmissionVolume=.75;C.LogicalAudio.InnerRadiusM=.4;C.LogicalAudio.FalloffDistanceM=12;C.LogicalAudio.PlayDurationSeconds=3;C.LogicalAudio.FrameId=TEXT("audio-frame");C.PositionFluM=FVector(.2,.3,.4);C.DefinitionPath=Definition->GetPathName();W.M->AddSensor(Definition->SensorClass,C);W.Step();W.M->SetProfileIdentity(TEXT("audio-test-")+FGuid::NewGuid().ToString(),0);
    TestTrue(TEXT("Save complete configuration"),W.M->SaveSensorConfiguration());FString Profile;FFileHelper::LoadFileToString(Profile,*W.M->GetProfilePath());W.M->RemoveSensor(C.SensorId);W.Step();TestTrue(TEXT("Load complete configuration"),W.M->LoadSensorConfiguration());W.Step();auto* S=W.Sensor(TEXT("profile-audio"));if(!TestNotNull(TEXT("Restored instance"),S))return false;
    const auto& A=S->Configuration.LogicalAudio;TestTrue(TEXT("Complete profile round trip"),A.bDetect&&A.bEmit&&!A.bPlayOnStart&&A.VolumeThreshold==.3&&A.EmissionVolume==.75&&A.InnerRadiusM==.4&&A.FalloffDistanceM==12&&A.PlayDurationSeconds==3&&A.FrameId==TEXT("audio-frame")&&S->Configuration.PositionFluM==C.PositionFluM&&S->Configuration.DefinitionPath==C.DefinitionPath);
    for(const auto* Raw:{TEXT(R"({"playDurationSeconds":1.5})"),TEXT(R"({"playDurationSeconds":4294967296})"),TEXT(R"({"bEmit":1})"),TEXT(R"({"volumeThreshold":-1})"),TEXT(R"({"innerRadiusM":12,"falloffDistanceM":12})"),TEXT(R"({"unknown":0})"),TEXT(R"({"bEmit":true,"BEmit":false})")})
    {TSharedPtr<FJsonObject> J;auto Next=A;FString Error;const bool Valid=XoviumSensors::ParseUniqueJsonObject(Raw,J)&&Next.LoadJson(J,Error);TestFalse(TEXT("Reject invalid or duplicate audio JSON"),Valid);TestEqual(TEXT("Failed edit leaves prior duration"),Next.PlayDurationSeconds,A.PlayDurationSeconds);}
    TSharedPtr<FJsonObject> P;FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Profile),P);auto Config=P->GetArrayField(TEXT("sensors"))[0]->AsObject()->GetObjectField(TEXT("configuration"));Config->GetObjectField(TEXT("logicalAudio"))->SetNumberField(TEXT("playDurationSeconds"),1.5);FString Invalid;FJsonSerializer::Serialize(P.ToSharedRef(),TJsonWriterFactory<>::Create(&Invalid));FFileHelper::SaveStringToFile(Invalid,*W.M->GetProfilePath());TestFalse(TEXT("Profile rejects fractional duration before integer coercion"),W.M->LoadSensorConfiguration());W.Step();TestTrue(TEXT("Failed profile leaves instance intact"),W.M->GetSensor(C.SensorId)==S);IFileManager::Get().Delete(*W.M->GetProfilePath());
    const auto Path=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorProfiles"),FGuid::NewGuid().ToString()+TEXT(".json"));
    const auto Json=TEXT(R"JSON({"frame":"FLU","units":"m","links":[{"name":"base_link","pose":[0,0,0,0,0,0]}],"sensors":[{"id":"imported-audio","name":"Audio","type":"logical_audio","parent":"base_link","pose":[0.1,0.2,0.3,0,0,0],"rate_hz":30,"enabled":true,"parameters":{"detect":true,"volume_threshold":0.2,"emit":true,"playing":false,"volume":0.7,"inner_radius":0.5,"falloff_distance":8,"play_duration":2,"frame_id":"model-audio"}},{"id":"invalid-audio","name":"Invalid","type":"logical_audio","parent":"base_link","pose":[0,0,0,0,0,0],"rate_hz":30,"enabled":true,"parameters":{"attenuation_function":"quadratic"}}]})JSON");
    FFileHelper::SaveStringToFile(Json,*Path);TestTrue(TEXT("Project import runs"),W.M->LoadModel(Path));W.Step();auto* Imported=W.M->GetSensor(TEXT("imported-audio"));TestTrue(TEXT("Imported audio options"),Imported&&Imported->Configuration.LogicalAudio.bEmit&&Imported->Configuration.LogicalAudio.EmissionVolume==.7&&Imported->Configuration.LogicalAudio.PlayDurationSeconds==2&&Imported->Configuration.LogicalAudio.FrameId==TEXT("model-audio"));TestNull(TEXT("Unsupported audio option rejects whole sensor"),W.M->GetSensor(TEXT("invalid-audio")));TestTrue(TEXT("Diagnostic retained"),!W.M->ImportDiagnostics.IsEmpty());IFileManager::Get().Delete(*Path);
    auto Noise=C;Noise.NoiseStdDev=.1;FString Error;TestFalse(TEXT("Unsupported generic audio noise cannot be silently ignored"),Noise.Validate(Error));return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAudioBenchmark,"Xovium.Sensors.LogicalAudioSharedSnapshotBenchmark",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FAudioBenchmark::RunTest(const FString&)
{
    FAudioWorld W;TArray<USensorManagerComponent*> Managers{W.M};for(int32 I=1;I<4;++I)Managers.Add(W.Manager());
    for(auto* M:Managers)
    {
        M->SetPhysicsRateHz(1000);
        for(int32 I=0;I<8;++I){auto C=W.Config(*FString::Printf(TEXT("source-%d"),I),true);C.UpdateRateHz=10;C.PositionFluM=FVector(.1*I,.2*I,0);M->AddSensor(ULogicalAudioSensorComponent::StaticClass(),C);}
        for(int32 I=0;I<2;++I){auto C=W.Config(*FString::Printf(TEXT("mic-%d"),I));C.UpdateRateHz=100;M->AddSensor(ULogicalAudioSensorComponent::StaticClass(),C);}
    }
    for(int I=1;I<=2;++I){FSensorPhysicsState S;S.TimeUs=I*1000;for(auto* M:Managers)M->SubmitPhysicsState(S);}
    int64 Frames=0,Detections=0;TSet<FGuid> Vehicles;const auto H=W.Bus->OnNativeLogicalAudioMeasurement.AddLambda([&](const auto& M){if(M.bDetectEnabled){++Frames;Detections+=M.Detections.Num();Vehicles.Add(M.VehicleId);}});const auto Before=W.Bus->GetLogicalAudioSnapshotBuildCount();
    const double Start=FPlatformTime::Seconds();for(int I=3;I<=1002;++I){FSensorPhysicsState S;S.TimeUs=I*1000;for(auto* M:Managers)M->SubmitPhysicsState(S);}const double Wall=FPlatformTime::Seconds()-Start;W.Bus->OnNativeLogicalAudioMeasurement.Remove(H);
    TestEqual(TEXT("Four distinct vehicle routes"),Vehicles.Num(),4);TestEqual(TEXT("Eight 100Hz detectors"),Frames,int64(800));TestEqual(TEXT("All 32 source levels, individually published"),Detections,int64(25600));TestEqual(TEXT("One playback/pose snapshot per physics boundary"),W.Bus->GetLogicalAudioSnapshotBuildCount()-Before,int64(1000));
    auto R=MakeShared<FJsonObject>();R->SetNumberField(TEXT("vehicles"),4);R->SetNumberField(TEXT("sources"),32);R->SetNumberField(TEXT("detectors"),8);R->SetNumberField(TEXT("frames"),Frames);R->SetNumberField(TEXT("detections"),Detections);R->SetNumberField(TEXT("shared_snapshots"),W.Bus->GetLogicalAudioSnapshotBuildCount()-Before);R->SetNumberField(TEXT("wall_seconds"),Wall);R->SetStringField(TEXT("scope"),TEXT("One simulation second after registration; CPU registry/playback/typed publication only; excludes physics and PX4."));AudioEvidence(TEXT("logical-audio-benchmark.json"),R);return true;
}
#endif
