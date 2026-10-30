#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "Engine/World.h"
#include "Engine/StaticMesh.h"
#include "Engine/TextureRenderTarget2D.h"
#include "Components/StaticMeshComponent.h"
#include "Components/SceneCaptureComponent2D.h"
#include "Materials/Material.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "MaterialShared.h"
#include "GameFramework/Actor.h"
#include "SensorGpuReadback.h"
#include "ThermalSensorComponent.h"
#include "SensorManagerComponent.h"
#include "SensorWorldSubsystem.h"
#include "RHI.h"
#include "RHICommandList.h"
#include "RenderingThread.h"
#if WITH_EDITOR
#include "Materials/MaterialExpressionVectorParameter.h"
#endif

// The raw transport test isolates HDR encoding from the managed thermal sensor.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumThermalLinearTransport,"Xovium.Sensors.ThermalLinearGpuTransport",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumThermalLinearTransport::RunTest(const FString&)
{
    auto Invalid=StartSensorLinearReadback(nullptr,32,24,4000);
    TestTrue(TEXT("Invalid resource returns a completed failure"),Invalid->Ready.load()&&!Invalid->bSuccess);
    if(GUsingNullRHI){AddInfo(TEXT("Raw scene capture transport requires the rendered invocation."));return true;}
#if WITH_EDITOR
    const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
    auto* W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);
    auto* A=W->SpawnActor<AActor>();auto* Mesh=NewObject<UStaticMeshComponent>(A);A->SetRootComponent(Mesh);Mesh->RegisterComponent();
    Mesh->SetStaticMesh(LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube.Cube")));Mesh->SetWorldLocation(FVector(300,0,0));
    auto* Base=NewObject<UMaterial>(Mesh);Base->SetShadingModel(MSM_Unlit);
    auto* Value=NewObject<UMaterialExpressionVectorParameter>(Base);Value->ParameterName=TEXT("EncodedBytes");Value->DefaultValue=FLinearColor::Black;
    Base->GetExpressionCollection().AddExpression(Value);Base->GetEditorOnlyData()->EmissiveColor.Expression=Value;
    Base->ForceRecompileForRendering();Base->GetMaterialResource(GMaxRHIFeatureLevel)->FinishCompilation();FlushRenderingCommands();
    auto* Material=UMaterialInstanceDynamic::Create(Base,Mesh);Mesh->SetMaterial(0,Material);
    auto* Owner=W->SpawnActor<AActor>();auto* Camera=NewObject<USceneCaptureComponent2D>(Owner);Owner->SetRootComponent(Camera);
    Camera->bCaptureEveryFrame=false;Camera->bCaptureOnMovement=false;Camera->bAlwaysPersistRenderingState=false;
    Camera->CaptureSource=SCS_SceneColorHDRNoAlpha;Camera->FOVAngle=60;
    Camera->ShowFlags.SetAntiAliasing(false);Camera->ShowFlags.SetTemporalAA(false);Camera->ShowFlags.SetMotionBlur(false);
    Camera->ShowFlags.SetLighting(false);Camera->ShowFlags.SetEyeAdaptation(false);
    auto* Target=NewObject<UTextureRenderTarget2D>(Camera);Target->RenderTargetFormat=RTF_RGBA16f;Target->ClearColor=FLinearColor::Black;Target->TargetGamma=1.f;Target->InitAutoFormat(32,24);Camera->TextureTarget=Target;Camera->RegisterComponent();
    auto Complete=[&](const FSensorGpuFramePtr& Frame)
    {
        // Test synchronization only. Runtime transport remains asynchronous.
        ENQUEUE_RENDER_COMMAND(ThermalTransportTestWait)([](FRHICommandListImmediate& R){R.SubmitAndBlockUntilGPUIdle();});FlushRenderingCommands();PollSensorReadback(Frame);FlushRenderingCommands();
        return Frame->Ready.load()&&Frame->bSuccess;
    };
    for(int32 I=0;I<256;++I)
    {
        const FColor Bytes(I,(I*37)%256,255-I);
        Material->SetVectorParameterValue(TEXT("EncodedBytes"),FLinearColor(Bytes.R/255.f,Bytes.G/255.f,Bytes.B/255.f,1));
        W->SendAllEndOfFrameUpdates();Camera->CaptureScene();const int64 Time=(I+1)*4000;
        auto Frame=StartSensorLinearReadback(Target->GameThread_GetRenderTargetResource(),32,24,Time);
        if(!TestTrue(TEXT("Raw half-float GPU readback completes"),Complete(Frame)&&Frame->LinearColors.Num()==768))break;
        TestEqual(TEXT("Transport preserves capture timestamp"),Frame->TimeUs,Time);
        TestTrue(TEXT("Linear payload is distinct from depth and display color"),Frame->Colors.IsEmpty()&&Frame->DepthM.IsEmpty());
        const auto Pixel=Frame->LinearColors[12*32+16];
        TestEqual(FString::Printf(TEXT("R byte %d survives without exposure/gamma"),I),FMath::RoundToInt(Pixel.R*255.f),int32(Bytes.R));
        TestEqual(FString::Printf(TEXT("G byte %d survives without exposure/gamma"),I),FMath::RoundToInt(Pixel.G*255.f),int32(Bytes.G));
        TestEqual(FString::Printf(TEXT("B byte %d survives without exposure/gamma"),I),FMath::RoundToInt(Pixel.B*255.f),int32(Bytes.B));
    }
    auto Wrong=StartSensorReadback(Target->GameThread_GetRenderTargetResource(),32,24,5000,false);
    TestFalse(TEXT("Reject half-float target interpreted as BGRA bytes"),Complete(Wrong));
    TestTrue(TEXT("Wrong-format readback is completed, not permanently pending"),Wrong->Ready.load());
    auto WrongExtent=StartSensorLinearReadback(Target->GameThread_GetRenderTargetResource(),31,24,5000);
    TestFalse(TEXT("Reject mismatched target extent"),Complete(WrongExtent));
    Camera->CaptureScene();auto Before=StartSensorLinearReadback(Target->GameThread_GetRenderTargetResource(),32,24,6000);Complete(Before);
    auto* Manager=NewObject<USensorManagerComponent>(Owner);Owner->AddInstanceComponent(Manager);Manager->RegisterComponent();auto* Bus=W->GetSubsystem<USensorWorldSubsystem>();
    FThermalSurfaceConfiguration Surface;Surface.SourceId=TEXT("visible-heat");Surface.bUseHeatSignature=true;Surface.HeatSignature=FSoftObjectPath(TEXT("/XoviumSensors/T_SensorThermalRamp.T_SensorThermalRamp"));Bus->SetThermalSurface(A,Surface);
    auto C=XoviumSensors::Defaults(ESimSensorKind::ThermalCamera);C.SensorId=TEXT("preserve-rgb");C.ImageWidth=32;C.ImageHeight=24;C.MinRangeM=.1;C.MaxRangeM=20;C.Thermal.AmbientRangeK=4;Manager->AddSensor(UThermalSensorComponent::StaticClass(),C);
    for(const TCHAR* Path:{TEXT("/XoviumSensors/M_SensorSegmentationStencil.M_SensorSegmentationStencil"),TEXT("/XoviumSensors/M_SensorThermalSignature.M_SensorThermalSignature")})if(auto* M=LoadObject<UMaterial>(nullptr,Path)){M->ForceRecompileForRendering();M->GetMaterialResource(GMaxRHIFeatureLevel)->FinishCompilation();}
    for(int32 I=1;I<=20;++I){ENQUEUE_RENDER_COMMAND(ThermalPreservationWait)([](FRHICommandListImmediate& Commands){Commands.SubmitAndBlockUntilGPUIdle();});FlushRenderingCommands();FSensorPhysicsState State;State.TimeUs=I*4000;Manager->SubmitPhysicsState(State);}
    TestTrue(TEXT("Managed thermal captured actual UV surface"),Manager->GetSensor(C.SensorId)->GetNativeSensorStatus().LastThermal.Validate());TestTrue(TEXT("UV override restored visual material"),Mesh->GetMaterial(0)==Material);
    Camera->CaptureScene();auto After=StartSensorLinearReadback(Target->GameThread_GetRenderTargetResource(),32,24,9000);Complete(After);
    TestTrue(TEXT("Ordinary scene color stays exactly unchanged after thermal passes"),Before->LinearColors==After->LinearColors);
    W->DestroyWorld(false);FlushRenderingCommands();
#endif
    return true;
}
#endif
