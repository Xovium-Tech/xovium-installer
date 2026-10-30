#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "PX4SensorRouterComponent.h"
#include "SensorManagerComponent.h"
#include "SimSensorComponent.h"
#include "Engine/World.h"
#include "Engine/Engine.h"
#include "Engine/StaticMesh.h"
#include "Engine/Texture2D.h"
#include "Components/StaticMeshComponent.h"
#include "Materials/Material.h"
#include "MaterialShared.h"
#include "GameFramework/Actor.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Misc/Base64.h"
#include "Serialization/JsonSerializer.h"
#include "RHI.h"
#include "RHICommandList.h"
#include "RenderingThread.h"
#if WITH_EDITOR
#include "Materials/MaterialExpressionTextureSampleParameter2D.h"
#endif
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRoutingFlowRendered,"Xovium.Sensors.Px4Routing.OpticalFlowRendered",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FRoutingFlowRendered::RunTest(const FString&)
{
    const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
    auto* World=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);GEngine->CreateNewWorldContext(EWorldType::Game).SetCurrentWorld(World);
    auto* A=World->SpawnActor<AActor>();auto* Root=NewObject<USceneComponent>(A);A->SetRootComponent(Root);Root->RegisterComponent();auto* Manager=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(Manager);Manager->RegisterComponent();
    auto* Router=NewObject<UPX4SensorRouterComponent>(A);A->AddInstanceComponent(Router);Router->RegisterComponent();Router->InitializeRouting(Manager);
    auto C=XoviumSensors::Defaults(ESimSensorKind::OpticalFlow);C.SensorId=TEXT("rendered-flow");C.RotationFluRad=FVector(0,UE_DOUBLE_PI/2,0);
#if WITH_EDITOR
    if(!GUsingNullRHI)
    {
        FString Text;TSharedPtr<FJsonObject> Ref;TArray<uint8> Mono;
        const bool Loaded=FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/px4-optical-flow-reference.json")))&&FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),Ref);
        if(Loaded)FBase64::Decode(Ref->GetArrayField(TEXT("cases"))[0]->AsObject()->GetArrayField(TEXT("frames"))[0]->AsObject()->GetStringField(TEXT("mono8_base64")),Mono);
        if(!TestEqual(TEXT("Authored reference texture loaded"),Mono.Num(),4096)){GEngine->DestroyWorldContext(World);World->DestroyWorld(false);return false;}
        auto* Texture=UTexture2D::CreateTransient(64,64,PF_B8G8R8A8);Texture->SRGB=false;auto* Pixels=static_cast<FColor*>(Texture->GetPlatformData()->Mips[0].BulkData.Lock(LOCK_READ_WRITE));for(int32 I=0;I<4096;++I)Pixels[I]=FColor(Mono[I],Mono[I],Mono[I],255);Texture->GetPlatformData()->Mips[0].BulkData.Unlock();Texture->UpdateResource();
        auto* Material=NewObject<UMaterial>();Material->SetShadingModel(MSM_Unlit);auto* Sample=NewObject<UMaterialExpressionTextureSampleParameter2D>(Material);Sample->ParameterName=TEXT("FlowTexture");Sample->Texture=Texture;Sample->SamplerType=SAMPLERTYPE_LinearColor;Material->GetExpressionCollection().AddExpression(Sample);Material->GetEditorOnlyData()->EmissiveColor.Expression=Sample;Material->ForceRecompileForRendering();Material->GetMaterialResource(GMaxRHIFeatureLevel)->FinishCompilation();
        auto* Ground=World->SpawnActor<AActor>();auto* Plane=NewObject<UStaticMeshComponent>(Ground);Ground->SetRootComponent(Plane);Plane->RegisterComponent();Plane->SetStaticMesh(LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube.Cube")));Plane->SetWorldLocation(FVector(0,0,-1000));Plane->SetWorldScale3D(FVector(4,4,.01));Plane->SetMaterial(0,Material);
    }
#endif
    TestFalse(TEXT("Native flow component queued"),Manager->AddSensor(USensorManagerComponent::ClassForKind(C.Kind),C).IsEmpty());
    FPX4SensorRoutingConfiguration Routes;Routes.bEnabled=true;Routes.OpticalFlowId=C.SensorId;
    int32 Routed=0,Usable=0;double SumX=0,SumY=0,Span=0;
    for(int32 Step=1;Step<=200;++Step)
    {
        World->SendAllEndOfFrameUpdates();if(!GUsingNullRHI){ENQUEUE_RENDER_COMMAND(RouteFlowWait)([](FRHICommandListImmediate& R){R.SubmitAndBlockUntilGPUIdle();});FlushRenderingCommands();}
        FSensorPhysicsState State;State.TimeUs=Step*4000;State.PositionNedM=FVector((Step-1)*.004*.5,(Step-1)*.004*.25,0);Manager->SubmitPhysicsState(State);
        if(Step==1)TestTrue(TEXT("Downward native sensor routes"),Router->ConfigureRouting(Routes));
        ue_px4::ManagedSensorFrame Frame;if(!Router->BuildFrame(State.TimeUs,Frame)){AddError(Router->LastError);continue;}
        Router->MarkFrameSent(State.TimeUs);
        if(Frame.has_optical_flow)
        {
            ++Routed;const auto& F=Frame.optical_flow;TestTrue(TEXT("Rendered source satisfies transport contract"),ue_px4::valid_optical_flow(F,State.TimeUs));TestTrue(TEXT("Asynchronous capture time precedes delivery"),F.time_us<uint64(State.TimeUs));
            if(F.quality>0){++Usable;SumX+=F.integrated_x_rad;SumY+=F.integrated_y_rad;Span+=F.integration_time_us*1.e-6;}
        }
    }
    if(GUsingNullRHI)
    {TestEqual(TEXT("Headless native camera emits no fabricated flow"),Routed,0);TestEqual(TEXT("Unavailable flow has no synthetic fallback"),Router->GetRoutingStatus()[6].State,EPX4SensorRouteState::Suppressed);}
    else
    {
        AddInfo(FString::Printf(TEXT("Rendered-to-PX4 flow: %d routed, %d usable; X %.9g, Y %.9g rad/s over %.6g s. Expected X -0.025, Y +0.05."),Routed,Usable,Span>0?SumX/Span:0,Span>0?SumY/Span:0,Span));
        TestTrue(TEXT("Rendered tracker feeds selected route"),Routed>=12&&Usable>=10&&Span>.5);
        // MAVLink contract: +body Y translation -> -flow X; +body X -> +flow Y.
        // Two simultaneous velocities exercise the signs independently of the
        // component's own quaternion conversion or synthetic bus fixtures.
        TestTrue(TEXT("Body Y translation gives negative flow X within 15 percent"),Span>0&&FMath::Abs(SumX/Span+.025)<.00375);
        TestTrue(TEXT("Body X translation gives positive flow Y within 15 percent"),Span>0&&FMath::Abs(SumY/Span-.05)<.0075);
    }
    Manager->RemoveSensor(C.SensorId);FSensorPhysicsState Final;Final.TimeUs=804000;Manager->SubmitPhysicsState(Final);ue_px4::ManagedSensorFrame Last;Router->BuildFrame(Final.TimeUs,Last);TestFalse(TEXT("Removing native source cancels cached route"),Last.has_optical_flow);
    GEngine->DestroyWorldContext(World);World->DestroyWorld(false);FlushRenderingCommands();return true;
}
#endif
