#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "CameraSensorComponent.h"
#include "SensorManagerComponent.h"
#include "SensorWorldSubsystem.h"
#include "Materials/Material.h"
#include "MaterialShared.h"
#include "Engine/World.h"
#include "Engine/Engine.h"
#include "GameFramework/Actor.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"
#include "Serialization/JsonSerializer.h"
#include "RHI.h"
#include "RHICommandList.h"
#include "RenderingThread.h"
namespace
{
struct FTriggerWorld
{
    UWorld* World;USensorManagerComponent* Manager;int64 Time=0;
    FTriggerWorld()
    {
        const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
        World=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);GEngine->CreateNewWorldContext(EWorldType::Game).SetCurrentWorld(World);Manager=AddManager();
    }
    USensorManagerComponent* AddManager()
    {auto* A=World->SpawnActor<AActor>();auto* R=NewObject<USceneComponent>(A);A->SetRootComponent(R);R->RegisterComponent();auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();return M;}
    void Step()
    {
        World->SendAllEndOfFrameUpdates();if(!GUsingNullRHI){ENQUEUE_RENDER_COMMAND(TriggerTestWait)([](FRHICommandListImmediate& R){R.SubmitAndBlockUntilGPUIdle();});FlushRenderingCommands();}
        FSensorPhysicsState S;S.TimeUs=(Time+=4000);Manager->SubmitPhysicsState(S);
    }
    void Until(int64 Target){while(Time<Target)Step();}
    void Pump(int Count=24){for(int I=0;I<Count;++I)Step();}
    FString Add(ESimSensorKind Kind,const TCHAR* Id)
    {auto C=XoviumSensors::Defaults(Kind);C.SensorId=Id;C.ImageWidth=32;C.ImageHeight=24;C.UpdateRateHz=1;C.Camera.bTriggered=true;C.WideAngle.EnvironmentSize=32;return Manager->AddSensor(Manager->ClassForKind(Kind),C);}
    USimSensorComponent* Get(const TCHAR* Id=TEXT("camera")){return Manager->GetSensor(Id);}
    ~FTriggerWorld(){GEngine->DestroyWorldContext(World);World->DestroyWorld(false);FlushRenderingCommands();}
};
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTriggerReference,"Xovium.Sensors.TriggeredGazeboReference",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FTriggerReference::RunTest(const FString&)
{
    FString Text;TSharedPtr<FJsonObject> J;TestTrue(TEXT("Actual source fixture present"),FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/gazebo-trigger-reference.json"))));
    if(!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),J)||!J)return false;
    TestEqual(TEXT("Pinned actual source"),J->GetStringField(TEXT("gz_sensors_version")),FString(TEXT("10.1.1")));TestEqual(TEXT("Source scenarios"),J->GetArrayField(TEXT("cases")).Num(),13);
    if(GUsingNullRHI){AddInfo(TEXT("Rendered source comparison requires GPU; lifecycle tests cover headless trigger scheduling."));return true;}
    FTriggerWorld W;W.Add(ESimSensorKind::Camera,TEXT("camera"));W.Step();auto* S=W.Get();int64 Expected=0;
    for(const auto& Value:J->GetArrayField(TEXT("cases")))
    {
        const auto C=Value->AsObject();const auto Name=C->GetStringField(TEXT("name"));const int64 Time=C->GetNumberField(TEXT("time_us"));
        if(Name==TEXT("inactive_forced_by_trigger"))break;
        W.Until(Time-4000);const int64 Before=S->GetTriggerStatus().Dispatched;
        if(Name==TEXT("false_event"))TestTrue(Name,S->TriggerCapture(false));
        if(Name==TEXT("true_event_bypasses_1hz"))TestTrue(Name,S->TriggerCapture(true));
        if(Name==TEXT("burst")){S->TriggerCapture(false);S->TriggerCapture(true);S->TriggerCapture(false);}
        W.Step();TestEqual(Name+TEXT(" source dispatch count"),S->GetTriggerStatus().Dispatched-Before,int64(C->GetIntegerField(TEXT("images"))));
        Expected+=C->GetIntegerField(TEXT("images"));W.Until(Time+20000);
        TestEqual(Name+TEXT(" complete immutable image count"),S->GetNativeSensorStatus().SampleCount,Expected);
        if(Expected)TestEqual(Name+TEXT(" actual source timestamp"),S->GetNativeSensorStatus().LastImage.TimeUs,int64(C->GetNumberField(TEXT("stamp_us"))));
    }
    TestEqual(TEXT("Three-event burst coalesces two"),S->GetTriggerStatus().Coalesced,int64(2));TestEqual(TEXT("No failed captures"),S->GetTriggerStatus().Failed,int64(0));
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTriggerLifecycle,"Xovium.Sensors.TriggeredLifecycle",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FTriggerLifecycle::RunTest(const FString&)
{
    FTriggerWorld W;W.Add(ESimSensorKind::Camera,TEXT("camera"));W.Step();auto* S=W.Get();
    TestFalse(TEXT("No spontaneous capture"),S->GetTriggerStatus().bCaptureInFlight);TestEqual(TEXT("No trigger no sample"),S->GetNativeSensorStatus().SampleCount,int64(0));
    auto Invalid=S->Configuration;Invalid.Kind=ESimSensorKind::Imu;FString Error;TestFalse(TEXT("Trigger mode rejected on noncamera"),Invalid.Validate(Error));
    TestFalse(TEXT("Negative timestamp rejected"),S->TriggerCapture(true,-2));TestFalse(TEXT("Group validation atomic"),W.Manager->TriggerSensors({TEXT("camera"),TEXT("missing")}));TestFalse(TEXT("Duplicate member rejected"),W.Manager->TriggerSensors({TEXT("camera"),TEXT("camera")}));
    TestTrue(TEXT("Future request accepted"),S->TriggerCapture(false,21000));W.Until(20000);TestEqual(TEXT("Not dispatched early"),S->GetTriggerStatus().Dispatched,int64(0));
    FSensorPhysicsState Paused;Paused.TimeUs=20000;W.Manager->SubmitPhysicsState(Paused);TestEqual(TEXT("Pause does not dispatch"),S->GetTriggerStatus().Dispatched,int64(0));
    W.Step();TestEqual(TEXT("Quantized to next 4ms boundary"),S->GetTriggerStatus().LastCaptureTimeUs,int64(24000));W.Pump();
    TestTrue(TEXT("Scheduled request"),S->TriggerCapture(true,W.Time+100000));W.Step();TestEqual(TEXT("Pending visible"),S->GetTriggerStatus().PendingRequests,int64(1));
    W.Manager->EnableSensor(TEXT("camera"),false);W.Step();TestEqual(TEXT("Disable cancels future request"),S->GetTriggerStatus().PendingRequests,int64(0));TestFalse(TEXT("Disabled trigger rejected unlike upstream force"),S->TriggerCapture(true));
    W.Manager->EnableSensor(TEXT("camera"),true);W.Step();TestEqual(TEXT("Enable does not trigger"),S->GetTriggerStatus().Dispatched,int64(1));
    S->TriggerCapture();W.Step();W.Pump();TestEqual(TEXT("Reenabled event dispatch"),S->GetTriggerStatus().Dispatched,int64(2));
    W.Manager->SetProfileIdentity(FString(TEXT("trigger-test-"))+FGuid::NewGuid().ToString(),0);TestTrue(TEXT("Save complete profile"),W.Manager->SaveSensorConfiguration());
    auto C=S->Configuration;C.Camera.bTriggered=false;TestTrue(TEXT("Leave trigger mode"),W.Manager->ConfigureSensor(TEXT("camera"),C));W.Step();
    TestTrue(TEXT("Load triggered profile"),W.Manager->LoadSensorConfiguration());W.Step();S=W.Get();TestTrue(TEXT("Trigger configuration round trip"),S->Configuration.Camera.bTriggered);TestEqual(TEXT("Requests not persisted"),S->GetTriggerStatus().Requests,int64(0));IFileManager::Get().Delete(*W.Manager->GetProfilePath());
    auto* Other=W.AddManager();auto Copy=S->Configuration;Other->AddSensor(Other->ClassForKind(Copy.Kind),Copy);FSensorPhysicsState State;State.TimeUs=W.Time;Other->SubmitPhysicsState(State);TestTrue(TEXT("Same ID on second vehicle"),Other->GetSensor(TEXT("camera"))!=nullptr);S->TriggerCapture();W.Step();TestEqual(TEXT("Trigger routing is vehicle scoped"),Other->GetSensor(TEXT("camera"))->GetTriggerStatus().Dispatched,int64(0));
    W.Manager->ResetSensor(TEXT("camera"));W.Step();TestEqual(TEXT("Reset clears trigger counters"),S->GetTriggerStatus().Requests,int64(0));TestFalse(TEXT("Reset cancels GPU readback"),S->GetTriggerStatus().bCaptureInFlight);
    S->TriggerCapture();W.Manager->RemoveSensor(TEXT("camera"));W.Step();TestNull(TEXT("Remove cancels queued capture"),W.Get());
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTriggerFamilies,"Xovium.Sensors.TriggeredCameraFamilies",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FTriggerFamilies::RunTest(const FString&)
{
#if WITH_EDITOR
    if(!GUsingNullRHI)if(auto* M=LoadObject<UMaterial>(nullptr,TEXT("/XoviumSensors/M_SensorSegmentationStencil.M_SensorSegmentationStencil"))){M->ForceRecompileForRendering();M->GetMaterialResource(GMaxRHIFeatureLevel)->FinishCompilation();FlushRenderingCommands();}
#endif
    FTriggerWorld W;TArray<FString> Ids;
    for(auto K:{ESimSensorKind::Camera,ESimSensorKind::DepthCamera,ESimSensorKind::RgbdCamera,ESimSensorKind::SegmentationCamera,ESimSensorKind::BoundingBoxCamera,ESimSensorKind::ThermalCamera,ESimSensorKind::WideAngleCamera})Ids.Add(W.Add(K,*XoviumSensors::KindName(K)));
    W.Step();TestTrue(TEXT("Seven-family synchronized request"),W.Manager->TriggerSensors(Ids,17000));W.Until(20000);const auto CaptureTime=W.Time;W.Pump();
    for(const auto& Id:Ids)
    {
        const auto* S=W.Manager->GetSensor(Id);if(!TestNotNull(Id,S))continue;const auto T=S->GetTriggerStatus();TestEqual(Id+TEXT(" same boundary"),T.LastCaptureTimeUs,CaptureTime);TestEqual(Id+TEXT(" one dispatch"),T.Dispatched,int64(1));TestFalse(Id+TEXT(" no leftover readback"),T.bCaptureInFlight);
        if(!GUsingNullRHI){TestEqual(Id+TEXT(" one image without a second trigger"),S->GetNativeSensorStatus().SampleCount,int64(1));TestEqual(Id+TEXT(" capture timestamp retained"),S->GetNativeSensorStatus().LastTimeUs,CaptureTime);TestEqual(Id+TEXT(" no failures: ")+S->GetNativeSensorStatus().Diagnostic,T.Failed,int64(0));}
        else{TestEqual(Id+TEXT(" explicit headless failure"),T.Failed,int64(1));TestEqual(Id+TEXT(" no placeholder image"),S->GetNativeSensorStatus().SampleCount,int64(0));}
    }
    W.Pump();for(const auto& Id:Ids)TestEqual(Id+TEXT(" no continuous captures"),W.Manager->GetSensor(Id)->GetTriggerStatus().Dispatched,int64(1));return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTriggerBusy,"Xovium.Sensors.TriggeredBusyGroup",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FTriggerBusy::RunTest(const FString&)
{
    if(GUsingNullRHI){AddInfo(TEXT("GPU readback synchronization test requires rendered execution."));return true;}
    FTriggerWorld W;W.Add(ESimSensorKind::Camera,TEXT("a"));W.Add(ESimSensorKind::DepthCamera,TEXT("b"));W.Step();W.Get(TEXT("a"))->TriggerCapture();W.Step();TestTrue(TEXT("First capture is in flight"),W.Get(TEXT("a"))->GetTriggerStatus().bCaptureInFlight);
    TestTrue(TEXT("Busy synchronized group queued"),W.Manager->TriggerSensors({TEXT("a"),TEXT("b")}));W.Step();W.Pump();
    const auto A=W.Get(TEXT("a"))->GetTriggerStatus(),B=W.Get(TEXT("b"))->GetTriggerStatus();TestEqual(TEXT("Busy group retained its common timestamp"),A.LastCaptureTimeUs,B.LastCaptureTimeUs);TestEqual(TEXT("A two deliveries"),W.Get(TEXT("a"))->GetNativeSensorStatus().SampleCount,int64(2));TestEqual(TEXT("B one delivery"),W.Get(TEXT("b"))->GetNativeSensorStatus().SampleCount,int64(1));
    W.Manager->TriggerSensors({TEXT("a"),TEXT("b")},W.Time+100000);W.Step();auto C=W.Get(TEXT("a"))->Configuration;C.Camera.NoiseStdDev=.01;W.Manager->ConfigureSensor(TEXT("a"),C);W.Step();TestEqual(TEXT("Edit cancels entire scheduled group"),W.Get(TEXT("b"))->GetTriggerStatus().PendingRequests,int64(0));TestEqual(TEXT("Peer sees cancellation"),W.Get(TEXT("b"))->GetTriggerStatus().Cancelled,int64(1));
    auto* Bus=W.World->GetSubsystem<USensorWorldSubsystem>();int Calls=0;
    const auto H=Bus->OnNativeImageMeasurement.AddLambda([&](const FImageMeasurement& M){if(M.SensorId==TEXT("a")){++Calls;W.Manager->RemoveSensor(TEXT("a"));}});
    W.Get(TEXT("a"))->TriggerCapture();W.Pump();TestEqual(TEXT("Removal during delivery callback"),Calls,1);TestNull(TEXT("Removed trigger source destroyed"),W.Get(TEXT("a")));Bus->OnNativeImageMeasurement.Remove(H);
    return true;
}
#endif
