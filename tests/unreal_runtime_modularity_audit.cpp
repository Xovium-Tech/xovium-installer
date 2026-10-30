// Audit-only probe. Compile in the isolated PX4Unreal module; do not install.
#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "SensorManagerComponent.h"
#include "SimSensorComponent.h"
#include "PX4SensorRouterComponent.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "RenderingThread.h"
#include "RHICommandList.h"
namespace
{
struct FAuditWorld
{
    UWorld* W;USensorManagerComponent* M;UPX4SensorRouterComponent* R;int64 Time=0;ue_px4::ManagedSensorFrame Frame;
    FAuditWorld()
    {
        auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
        W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);auto* A=W->SpawnActor<AActor>();auto* Root=NewObject<USceneComponent>(A);A->SetRootComponent(Root);Root->RegisterComponent();M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();R=NewObject<UPX4SensorRouterComponent>(A);A->AddInstanceComponent(R);R->RegisterComponent();R->InitializeRouting(M);
    }
    void Step()
    {
        W->SendAllEndOfFrameUpdates();if(!GUsingNullRHI){ENQUEUE_RENDER_COMMAND(ModularityAuditWait)([](FRHICommandListImmediate& C){C.SubmitAndBlockUntilGPUIdle();});FlushRenderingCommands();}
        FSensorPhysicsState S;S.TimeUs=(Time+=4000);M->SubmitPhysicsState(S);R->BuildFrame(Time,Frame);R->MarkFrameSent(Time);
    }
    void Pump(int N=25){for(int I=0;I<N;++I)Step();}
    ~FAuditWorld(){W->DestroyWorld(false);FlushRenderingCommands();}
};
const ESimSensorKind Kinds[]={ESimSensorKind::Imu,ESimSensorKind::Gps,ESimSensorKind::Barometer,ESimSensorKind::Camera,ESimSensorKind::Lidar};
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRuntimeModularityAudit,"Xovium.Audit.RuntimeModularity",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FRuntimeModularityAudit::RunTest(const FString&)
{
    if(GUsingNullRHI){AddError(TEXT("Run this audit with GPU rendering to include actual camera publication."));return false;}
    for(auto Kind:Kinds)
    {
        FAuditWorld W;auto C=XoviumSensors::Defaults(Kind);C.SensorId=TEXT("audit");C.UpdateRateHz=30;C.ImageWidth=32;C.ImageHeight=24;C.RealGps.bEnabled=false;C.HorizontalSamples=1;C.VerticalSamples=1;
        const FString Name=XoviumSensors::KindName(Kind);W.Pump(2);TestFalse(Name+TEXT(" add while simulation advances"),W.M->AddSensor(W.M->ClassForKind(Kind),C).IsEmpty());TestNull(Name+TEXT(" creation waits for boundary"),W.M->GetSensor(C.SensorId));W.Pump();
        auto* Sensor=W.M->GetSensor(C.SensorId);if(!TestNotNull(Name,Sensor))continue;TestTrue(Name+TEXT(" attached to vehicle root"),Sensor->GetAttachParent()==W.M->GetOwner()->GetRootComponent());TestTrue(Name+TEXT(" publishes"),Sensor->GetNativeSensorStatus().SampleCount>0);
        const int64 BeforeDisable=Sensor->GetNativeSensorStatus().SampleCount;TestTrue(Name+TEXT(" disable queued"),W.M->EnableSensor(C.SensorId,false));W.Pump();TestEqual(Name+TEXT(" disable stops publication"),Sensor->GetNativeSensorStatus().SampleCount,BeforeDisable);
        TestTrue(Name+TEXT(" enable queued"),W.M->EnableSensor(C.SensorId,true));W.Pump();TestTrue(Name+TEXT(" publication resumes"),Sensor->GetNativeSensorStatus().SampleCount>BeforeDisable);
        const FVector Mount(1,.2,.3);TestTrue(Name+TEXT(" reposition queued"),W.M->MoveSensor(C.SensorId,Mount,FVector(0,0,.1)));W.Step();TestTrue(Name+TEXT(" mount applied"),Sensor->Configuration.PositionFluM.Equals(Mount)&&Sensor->GetRelativeLocation().Equals(FVector(100,-20,30)));
        C=Sensor->Configuration;C.UpdateRateHz=50;C.SensorName=TEXT("edited in simulation");TestTrue(Name+TEXT(" configure/rate queued"),W.M->ConfigureSensor(C.SensorId,C));W.Pump();const int64 BeforeRate=Sensor->GetNativeSensorStatus().SampleCount;W.Pump(250);const int64 Samples=Sensor->GetNativeSensorStatus().SampleCount-BeforeRate;TestTrue(Name+TEXT(" actual 50 Hz publication over one sim second"),Samples>=49&&Samples<=51);
        auto Bad=C;Bad.UpdateRateHz=1001;TestFalse(Name+TEXT(" invalid configuration rejects"),W.M->ConfigureSensor(C.SensorId,Bad));W.Step();TestEqual(Name+TEXT(" rejected edit preserves rate"),Sensor->Configuration.UpdateRateHz,50.);
        FPX4SensorRoutingConfiguration Routes;Routes.bEnabled=true;Routes.Unavailable=EPX4UnavailableSensor::Suppress;int Channel=-1;
        if(Kind==ESimSensorKind::Imu){Routes.ImuId=C.SensorId;Channel=0;}if(Kind==ESimSensorKind::Gps){Routes.GpsId=C.SensorId;Channel=1;}if(Kind==ESimSensorKind::Barometer){Routes.BarometerId=C.SensorId;Channel=3;}if(Kind==ESimSensorKind::Lidar){Routes.DistanceId=C.SensorId;Channel=5;}
        if(Channel>=0)
        {
            TestTrue(Name+TEXT(" route connects at runtime"),W.R->ConfigureRouting(Routes));W.Pump();const auto Sent=W.R->GetRoutingStatus()[Channel].SentSamples;TestTrue(Name+TEXT(" measured samples forwarded"),Sent>0);
            Routes.bEnabled=false;TestTrue(Name+TEXT(" route disconnects without restart"),W.R->ConfigureRouting(Routes));W.Pump();TestEqual(Name+TEXT(" disconnected route stops managed forwarding"),W.R->GetRoutingStatus()[Channel].SentSamples,Sent);
            Routes.bEnabled=true;TestTrue(Name+TEXT(" route reconnects without restart"),W.R->ConfigureRouting(Routes));W.Pump();TestTrue(Name+TEXT(" reconnected route forwards fresh samples"),W.R->GetRoutingStatus()[Channel].SentSamples>Sent);
        }
        else{Routes.ImuId=C.SensorId;TestFalse(TEXT("Camera cannot masquerade as a PX4 IMU"),W.R->ConfigureRouting(Routes));}
        TestTrue(Name+TEXT(" remove queued"),W.M->RemoveSensor(C.SensorId));TestFalse(Name+TEXT(" removal immediately cancels publication permission"),W.M->CanPublish(Sensor));W.Pump();TestNull(Name+TEXT(" component removed at boundary"),W.M->GetSensor(C.SensorId));
        if(Channel>=0)TestEqual(Name+TEXT(" removed source suppressed"),W.R->GetRoutingStatus()[Channel].State,EPX4SensorRouteState::Suppressed);
        TestFalse(Name+TEXT(" same stable ID can be recreated"),W.M->AddSensor(W.M->ClassForKind(Kind),C).IsEmpty());W.Pump();TestTrue(Name+TEXT(" recreated sensor publishes"),W.M->GetSensor(C.SensorId)->GetNativeSensorStatus().SampleCount>0);
        if(Channel>=0)TestTrue(Name+TEXT(" same-ID recreation reconnects route"),W.R->GetRoutingStatus()[Channel].SentSamples>0);
        AddInfo(Name+FString::Printf(TEXT(": add/attach/disable/enable/move/configure/50-Hz/remove/recreate passed; measured %lld samples in one simulation second; PX4 route %s."),Samples,Channel>=0?TEXT("clear/reselect exercised in native router (no live receiver)"):TEXT("unsupported by design")));
    }
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FQueuedEditAudit,"Xovium.Audit.QueuedEditComposition",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FQueuedEditAudit::RunTest(const FString&)
{
    // Assert the expected public behavior. A failure is an audit finding, not
    // an instruction to change the implementation during this audit.
    FAuditWorld W;auto C=XoviumSensors::Defaults(ESimSensorKind::Imu);C.SensorId=TEXT("queued");W.M->AddSensor(W.M->ClassForKind(C.Kind),C);W.Step();
    const FVector Target(1,2,3);W.M->MoveSensor(C.SensorId,Target,FVector::ZeroVector);W.M->EnableSensor(C.SensorId,false);W.Step();
    TestFalse(TEXT("Disable applied"),W.M->GetSensor(C.SensorId)->Configuration.bEnabled);
    TestTrue(TEXT("Move followed by disable in the same boundary must preserve the move"),W.M->GetSensor(C.SensorId)->Configuration.PositionFluM.Equals(Target));
    return true;
}
#endif
