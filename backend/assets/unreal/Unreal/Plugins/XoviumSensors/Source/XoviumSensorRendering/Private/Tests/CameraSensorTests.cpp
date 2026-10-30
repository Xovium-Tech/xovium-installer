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

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumCameraCapture, "Xovium.Sensors.CameraCapture", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FXoviumCameraCapture::RunTest(const FString&)
{
    const auto Init = UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
    auto* World=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);
    auto* Vehicle=World->SpawnActor<AActor>();
    auto* Root=NewObject<USceneComponent>(Vehicle); Vehicle->SetRootComponent(Root); Root->RegisterComponent();
    auto* Manager=NewObject<USensorManagerComponent>(Vehicle); Vehicle->AddInstanceComponent(Manager); Manager->RegisterComponent();
    auto* Wall=World->SpawnActor<AActor>(); auto* Mesh=NewObject<UStaticMeshComponent>(Wall); Wall->SetRootComponent(Mesh); Mesh->RegisterComponent();
    Mesh->SetStaticMesh(LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube.Cube")));
    Mesh->SetWorldLocation(FVector(500,0,0)); Mesh->SetWorldScale3D(FVector(1,10,10));
    auto* LightActor=World->SpawnActor<AActor>(); auto* Light=NewObject<UPointLightComponent>(LightActor); LightActor->SetRootComponent(Light);
    Light->SetIntensity(50000); Light->SetAttenuationRadius(2000); Light->RegisterComponent(); Light->SetWorldLocation(FVector(200,0,100));
    auto Config=XoviumSensors::Defaults(ESimSensorKind::DepthCamera); Config.SensorId=TEXT("depth"); Config.ImageWidth=Config.ImageHeight=32;
    Manager->AddSensor(UCameraSensorComponent::StaticClass(),Config);
    Config.Kind=ESimSensorKind::Camera; Config.SensorId=TEXT("rgb"); Manager->AddSensor(UCameraSensorComponent::StaticClass(),Config);
    World->SendAllEndOfFrameUpdates(); FlushRenderingCommands();
    FSensorPhysicsState State; State.TimeUs=4000; Manager->SubmitPhysicsState(State);
    auto* Depth=Cast<UCameraSensorComponent>(Manager->GetSensor(TEXT("depth")));
    auto* Rgb=Cast<UCameraSensorComponent>(Manager->GetSensor(TEXT("rgb")));
    if (GUsingNullRHI)
    {
        TestEqual(TEXT("Null RHI does not invent frames"),Depth->GetSensorStatus().SampleCount,int64(0));
        TestFalse(TEXT("Headless camera has diagnostic"),Depth->GetSensorStatus().Diagnostic.IsEmpty());
    }
    else
    {
        auto Pump=[&](int32 N){for(int32 I=0;I<N;++I){ENQUEUE_RENDER_COMMAND(CameraTestWait)([](FRHICommandListImmediate& R){R.SubmitAndBlockUntilGPUIdle();});FlushRenderingCommands();State.TimeUs+=4000;Manager->SubmitPhysicsState(State);}};
        TestEqual(TEXT("Asynchronous camera waits for its first real frame"),Rgb->GetSensorStatus().SampleCount,int64(0));Pump(10);
        FLinearColor Color; double Distance;
        TestTrue(TEXT("Depth image can be read"),Depth->ReadPixel(16,16,Color,Distance));
        TestTrue(TEXT("Depth in metres matches wall at 4.5 m"),FMath::Abs(Distance-4.5)<.03);
        TestTrue(TEXT("RGB image can be read"),Rgb->ReadPixel(16,16,Color,Distance));
        TestTrue(TEXT("RGB contains illuminated geometry"),Color.R+Color.G+Color.B>.01);
        TestEqual(TEXT("Frame timestamp is physics boundary"),Rgb->GetSensorStatus().LastImage.TimeUs,int64(4000));
        TestEqual(TEXT("Image has configured dimensions"),Rgb->GetSensorStatus().LastImage.Width,32);
        TestFalse(TEXT("Out-of-image reads rejected"),Rgb->ReadPixel(32,16,Color,Distance));
        Config.ImageWidth=16; Manager->ConfigureSensor(TEXT("rgb"),Config); State.TimeUs+=40000; Manager->SubmitPhysicsState(State);Pump(10);
        TestEqual(TEXT("Runtime resize recreates image"),Rgb->GetSensorStatus().LastImage.Width,16);
        Config.Kind=ESimSensorKind::DepthCamera;Manager->ConfigureSensor(TEXT("rgb"),Config);State.TimeUs+=40000;Manager->SubmitPhysicsState(State);Pump(10);
        TestTrue(TEXT("RGB/depth mode switch rebuilds compatible target"),Rgb->ReadPixel(8,16,Color,Distance)&&FMath::Abs(Distance-4.5)<.03);
        Config.Kind=ESimSensorKind::Camera;Manager->ConfigureSensor(TEXT("rgb"),Config);State.TimeUs+=40000;Manager->SubmitPhysicsState(State);Pump(10);
        TestTrue(TEXT("Switching back restores RGB capture"),Rgb->ReadPixel(8,16,Color,Distance)&&Color.R+Color.G+Color.B>.01);
    }
    World->DestroyWorld(false); FlushRenderingCommands(); return true;
}
#endif
