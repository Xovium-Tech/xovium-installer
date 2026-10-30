#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "CameraSensorComponent.h"
#include "SensorManagerComponent.h"
#include "Engine/World.h"
#include "Engine/StaticMesh.h"
#include "Components/StaticMeshComponent.h"
#include "Components/PointLightComponent.h"
#include "GameFramework/Actor.h"
#include "RHI.h"
#include "RenderingThread.h"
#include "RHICommandList.h"
#include "Materials/Material.h"
#include "Materials/MaterialExpressionConstant3Vector.h"
#include "MaterialShared.h"
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FSdfCapture,"Xovium.Sensors.SdfImportedCapture",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FSdfCapture::RunTest(const FString&)
{
    const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
    auto* W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);auto* A=W->SpawnActor<AActor>();auto* Root=NewObject<USceneComponent>(A);A->SetRootComponent(Root);Root->RegisterComponent();auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();
    auto* Wall=W->SpawnActor<AActor>();auto* Mesh=NewObject<UStaticMeshComponent>(Wall);Wall->SetRootComponent(Mesh);Mesh->RegisterComponent();Mesh->SetStaticMesh(LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube.Cube")));Mesh->SetWorldLocation(FVector(500,0,0));Mesh->SetWorldScale3D(FVector(1,10,10));
    if(!GUsingNullRHI)
    {
        // A compiled emissive marker makes the single-trigger color assertion
        // independent of light/shader warmup in a newly constructed test world.
        auto* Material=NewObject<UMaterial>(Mesh);Material->SetShadingModel(MSM_Unlit);
        auto* Color=NewObject<UMaterialExpressionConstant3Vector>(Material);Color->Constant=FLinearColor(1,.01,.01);
        Material->GetExpressionCollection().AddExpression(Color);Material->GetEditorOnlyData()->EmissiveColor.Expression=Color;
        Material->ForceRecompileForRendering();Material->GetMaterialResource(GMaxRHIFeatureLevel)->FinishCompilation();Mesh->SetMaterial(0,Material);
    }
    auto* Lamp=W->SpawnActor<AActor>();auto* Light=NewObject<UPointLightComponent>(Lamp);Lamp->SetRootComponent(Light);Light->SetIntensity(50000);Light->SetAttenuationRadius(2000);Light->RegisterComponent();Light->SetWorldLocation(FVector(200,0,100));
    FSensorSdfImportOptions O;TArray<FString> Ids;TArray<FSensorSdfDiagnostic> D;
    const FString Settings=TEXT("<update_rate>30</update_rate><pose>0.5 0 0 0 0 0</pose><camera><image><width>32</width><height>32</height></image><horizontal_fov>1.2</horizontal_fov><clip><near>.2</near><far>20</far></clip><triggered>true</triggered></camera></sensor>");
    const bool Imported=M->ImportSdfSensors({TEXT("<sensor name='depth' type='depth_camera'>")+Settings,TEXT("<sensor name='rgb' type='camera'>")+Settings},O,false,Ids,D);
    if(!TestTrue(TEXT("Rendered definitions import as one transaction"),Imported)){W->DestroyWorld(false);return false;}
    W->SendAllEndOfFrameUpdates();FlushRenderingCommands();FSensorPhysicsState S;S.TimeUs=4000;M->SubmitPhysicsState(S);
    auto* Depth=Cast<UCameraSensorComponent>(M->GetSensor(TEXT("depth")));auto* Rgb=Cast<UCameraSensorComponent>(M->GetSensor(TEXT("rgb")));
    if(!TestTrue(TEXT("Imported rendering classes available"),Depth&&Rgb)){W->DestroyWorld(false);return false;}
    TestEqual(TEXT("SDF triggered capture waits for request"),Rgb->GetSensorStatus().SampleCount,int64(0));TestTrue(TEXT("Trigger imported group"),M->TriggerSensors(Ids));S.TimeUs=8000;M->SubmitPhysicsState(S);
    if(GUsingNullRHI){TestEqual(TEXT("Headless does not invent imported depth frames"),Depth->GetSensorStatus().SampleCount,int64(0));TestFalse(TEXT("Headless imported capture explains renderer requirement"),Depth->GetSensorStatus().Diagnostic.IsEmpty());}
    else
    {
        for(int32 I=0;I<12;++I){ENQUEUE_RENDER_COMMAND(SdfCaptureWait)([](FRHICommandListImmediate& R){R.SubmitAndBlockUntilGPUIdle();});FlushRenderingCommands();S.TimeUs+=4000;M->SubmitPhysicsState(S);}
        FLinearColor Color;double Distance=0;
        TestTrue(TEXT("Imported depth is a real GPU measurement"),Depth->ReadPixel(16,16,Color,Distance));TestTrue(TEXT("SDF mount reduces wall depth from 4.5 to 4.0 metres"),FMath::Abs(Distance-4)<.03);
        const bool Read=Rgb->ReadPixel(16,16,Color,Distance);TestTrue(TEXT("Imported RGB frame readable"),Read);
        AddInfo(FString::Printf(TEXT("Imported RGB marker pixel: %.6g %.6g %.6g"),Color.R,Color.G,Color.B));
        TestTrue(TEXT("Imported RGB preserves red marker color"),Read&&Color.R>.1&&Color.R>Color.G+Color.B);
        TestEqual(TEXT("Synchronized imported depth timestamp"),Depth->GetSensorStatus().LastImage.TimeUs,int64(8000));TestEqual(TEXT("Synchronized imported RGB timestamp"),Rgb->GetSensorStatus().LastImage.TimeUs,int64(8000));
        TestEqual(TEXT("Exactly one imported trigger frame"),Rgb->GetSensorStatus().SampleCount,int64(1));
    }
    M->RemoveSensor(TEXT("depth"));M->RemoveSensor(TEXT("rgb"));S.TimeUs+=4000;M->SubmitPhysicsState(S);TestTrue(TEXT("Imported render resources removed"),M->GetAllSensors().IsEmpty());W->DestroyWorld(false);FlushRenderingCommands();return true;
}
#endif
