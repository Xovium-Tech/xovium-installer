#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "Engine/World.h"
#include "Engine/StaticMesh.h"
#include "Engine/TextureRenderTarget2D.h"
#include "Components/StaticMeshComponent.h"
#include "Components/PointLightComponent.h"
#include "Components/SceneCaptureComponent2D.h"
#include "Materials/MaterialInterface.h"
#include "GameFramework/Actor.h"
#include "HAL/IConsoleManager.h"
#include "SensorGpuReadback.h"
#include "SegmentationSensorComponent.h"
#include "SensorManagerComponent.h"
#include "SensorWorldSubsystem.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "RHI.h"
#include "RHICommandList.h"
#include "RenderingThread.h"
#include "Materials/Material.h"
#include "MaterialShared.h"
#if WITH_EDITOR
#include "Materials/MaterialExpressionConstant.h"
#include "Materials/MaterialExpressionConstant3Vector.h"
#endif
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumSegmentationRenderPass,"Xovium.Sensors.SegmentationRenderPass",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumSegmentationRenderPass::RunTest(const FString&)
{
    auto* Material=LoadObject<UMaterialInterface>(nullptr,TEXT("/XoviumSensors/M_SensorSegmentationStencil.M_SensorSegmentationStencil"));if(!TestNotNull(TEXT("Shipped stencil decoding material"),Material))return false;if(GUsingNullRHI)return true;
#if WITH_EDITOR
    Material->GetMaterial()->ForceRecompileForRendering();Material->GetMaterial()->GetMaterialResource(GMaxRHIFeatureLevel)->FinishCompilation();
#endif
    TestTrue(TEXT("Post-process shader map is complete"),Material->GetMaterial()->GetMaterialResource(GMaxRHIFeatureLevel)->IsGameThreadShaderMapComplete());FlushRenderingCommands();
    auto* Mode=IConsoleManager::Get().FindConsoleVariable(TEXT("r.CustomDepth"));const int32 OldMode=Mode->GetInt();Mode->Set(3,ECVF_SetByCode);
    const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);auto* W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);
    auto Box=[&](FVector Position){auto* Actor=W->SpawnActor<AActor>();auto* Mesh=NewObject<UStaticMeshComponent>(Actor);Actor->SetRootComponent(Mesh);Mesh->RegisterComponent();Mesh->SetStaticMesh(LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube.Cube")));Mesh->SetWorldLocation(Position);return Mesh;};
    auto* Back=Box(FVector(500,0,0));Back->SetWorldScale3D(FVector(1,3,3));auto* Front=Box(FVector(300,0,0));Front->SetVisibility(false);
    auto* LightActor=W->SpawnActor<AActor>();auto* Light=NewObject<UPointLightComponent>(LightActor);LightActor->SetRootComponent(Light);Light->SetIntensity(50000);Light->SetAttenuationRadius(1000);Light->RegisterComponent();Light->SetWorldLocation(FVector(200,0,100));
    auto* Owner=W->SpawnActor<AActor>();auto* Camera=NewObject<USceneCaptureComponent2D>(Owner);Owner->SetRootComponent(Camera);Camera->RegisterComponent();Camera->bCaptureEveryFrame=false;Camera->bCaptureOnMovement=false;Camera->CaptureSource=SCS_FinalColorLDR;Camera->FOVAngle=60;Camera->ShowFlags.SetAntiAliasing(false);Camera->ShowFlags.SetTemporalAA(false);Camera->ShowFlags.SetMotionBlur(false);
    auto* Target=NewObject<UTextureRenderTarget2D>(Camera);Target->RenderTargetFormat=RTF_RGBA8;Target->TargetGamma=1.f;Target->InitAutoFormat(32,24);Camera->TextureTarget=Target;
    auto Capture=[&](){W->SendAllEndOfFrameUpdates();Camera->CaptureScene();auto Frame=StartSensorReadback(Target->GameThread_GetRenderTargetResource(),32,24,4000,false);ENQUEUE_RENDER_COMMAND(SegmentationTestWait)([](FRHICommandListImmediate& R){R.SubmitAndBlockUntilGPUIdle();});FlushRenderingCommands();PollSensorReadback(Frame);FlushRenderingCommands();TestTrue(TEXT("GPU mask readback completes"),Frame->Ready.load()&&Frame->bSuccess);return Frame->Colors;};
    const auto Original=Capture();TestTrue(TEXT("Original RGB contains lit geometry"),Original.Num()==768&&Original[12*32+16].R+Original[12*32+16].G+Original[12*32+16].B>3);Camera->bAlwaysPersistRenderingState=true;Camera->PostProcessSettings.AddBlendable(Material,1.f);Camera->PostProcessBlendWeight=1.f;Back->SetRenderCustomDepth(true);Back->SetCustomDepthStencilValue(42);auto Mask=Capture();if(Mask.Num()!=768){W->DestroyWorld(false);FlushRenderingCommands();Mode->Set(OldMode,ECVF_SetByCode);return false;}TestEqual(TEXT("Stencil value survives exact image bytes"),Mask[12*32+16].R,uint8(42));TestEqual(TEXT("Empty pixels have no label"),Mask[0].R,uint8(0));
    Front->SetVisibility(true);Mask=Capture();TestEqual(TEXT("Unlabeled foreground occludes labeled surface"),Mask[12*32+16].R,uint8(0));Front->SetRenderCustomDepth(true);Front->SetCustomDepthStencilValue(255);Mask=Capture();TestEqual(TEXT("Nearest labeled surface wins"),Mask[12*32+16].R,uint8(255));Front->SetCustomDepthStencilValue(1);Mask=Capture();TestEqual(TEXT("Low labels survive quantization"),Mask[12*32+16].R,uint8(1));
    Front->SetVisibility(false);Front->SetRenderCustomDepth(false);Front->SetCustomDepthStencilValue(0);Back->SetRenderCustomDepth(false);Back->SetCustomDepthStencilValue(0);Camera->PostProcessSettings.WeightedBlendables.Array.Reset();Camera->bAlwaysPersistRenderingState=false;const auto Restored=Capture();TestTrue(TEXT("Ordinary RGB capture remains byte identical after stencil work"),Original==Restored);
#if WITH_EDITOR
    {
        auto* TransparentBase=NewObject<UMaterial>(Back);TransparentBase->BlendMode=BLEND_Translucent;TransparentBase->SetShadingModel(MSM_Unlit);TransparentBase->TwoSided=true;
        auto* Tint=NewObject<UMaterialExpressionConstant3Vector>(TransparentBase);Tint->Constant=FLinearColor(.2,.6,.9);auto* Alpha=NewObject<UMaterialExpressionConstant>(TransparentBase);Alpha->R=.5f;
        TransparentBase->GetExpressionCollection().AddExpression(Tint);TransparentBase->GetExpressionCollection().AddExpression(Alpha);TransparentBase->GetEditorOnlyData()->EmissiveColor.Expression=Tint;TransparentBase->GetEditorOnlyData()->Opacity.Expression=Alpha;
        TransparentBase->ForceRecompileForRendering();TransparentBase->GetMaterialResource(GMaxRHIFeatureLevel)->FinishCompilation();FlushRenderingCommands();
        auto* Transparent=UMaterialInstanceDynamic::Create(TransparentBase,Back);Transparent->SetVectorParameterValue(TEXT("TintColorAndOpacity"),FLinearColor(.2,.6,.9,.5));Back->SetMaterial(0,Transparent);const auto Before=Capture();
        auto* Manager=NewObject<USensorManagerComponent>(Owner);Owner->AddInstanceComponent(Manager);Manager->RegisterComponent();FSensorLabelConfiguration Label;Label.ObjectKey=TEXT("transparent-back");Label.ClassId=43;W->GetSubsystem<USensorWorldSubsystem>()->SetVisualLabel(Back->GetOwner(),Label);
        auto C=XoviumSensors::Defaults(ESimSensorKind::SegmentationCamera);C.SensorId=TEXT("translucent-preservation");C.ImageWidth=32;C.ImageHeight=24;C.MinRangeM=.1;C.MaxRangeM=20;Manager->AddSensor(USegmentationSensorComponent::StaticClass(),C);
        for(int32 I=1;I<=20;++I){W->SendAllEndOfFrameUpdates();ENQUEUE_RENDER_COMMAND(TransparentTestWait)([](FRHICommandListImmediate& R){R.SubmitAndBlockUntilGPUIdle();});FlushRenderingCommands();FSensorPhysicsState State;State.TimeUs=I*4000;Manager->SubmitPhysicsState(State);}
        int32 Class=0,Instance=0;const auto& M=Manager->GetSensor(C.SensorId)->GetNativeSensorStatus().LastSegmentation;TestTrue(TEXT("Real translucent shader produces opaque class mask"),M.ReadLabel(16,12,Class,Instance)&&Class==43);TestTrue(TEXT("Original dynamic material reference restored"),Back->GetMaterial(0)==Transparent);const auto After=Capture();TestTrue(TEXT("Ordinary RGB with real translucency is byte identical after native label captures"),Before==After);TestTrue(TEXT("Colored translucent material is visible in the ordinary image"),Before.Num()==768&&Before[12*32+16].B>Before[12*32+16].R);
    }
#endif
    W->DestroyWorld(false);FlushRenderingCommands();Mode->Set(OldMode,ECVF_SetByCode);return true;
}
#endif
