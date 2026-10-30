#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "CameraSensorComponent.h"
#include "SensorManagerComponent.h"
#include "SensorWorldSubsystem.h"
#include "Engine/World.h"
#include "Engine/Engine.h"
#include "Engine/StaticMesh.h"
#include "Components/StaticMeshComponent.h"
#include "GameFramework/Actor.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Misc/Crc.h"
#include "HAL/FileManager.h"
#include "HAL/PlatformTime.h"
#include "Serialization/JsonSerializer.h"
#include "RHI.h"
#include "RenderingThread.h"
#include "RHICommandList.h"
#include "Materials/Material.h"
#include "Materials/MaterialExpressionConstant3Vector.h"
#include "MaterialShared.h"
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRecordingRender,"Xovium.Sensors.Recording.RenderedStreams",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FRecordingRender::RunTest(const FString&)
{
    if(GUsingNullRHI){AddInfo(TEXT("GPU recording test requires rendered run; no fabricated headless images."));return true;}
    const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
    auto* W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);GEngine->CreateNewWorldContext(EWorldType::Game).SetCurrentWorld(W);auto* Bus=W->GetSubsystem<USensorWorldSubsystem>();TArray<USensorManagerComponent*> Managers;
    auto* Wall=W->SpawnActor<AActor>();auto* Mesh=NewObject<UStaticMeshComponent>(Wall);Wall->SetRootComponent(Mesh);Mesh->RegisterComponent();Mesh->SetStaticMesh(LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube.Cube")));Mesh->SetWorldLocation(FVector(500,0,0));Mesh->SetWorldScale3D(FVector(1,10,10));
    auto* Material=NewObject<UMaterial>(Mesh);Material->SetShadingModel(MSM_Unlit);auto* Color=NewObject<UMaterialExpressionConstant3Vector>(Material);Color->Constant=FLinearColor(1,.01,.01);Material->GetExpressionCollection().AddExpression(Color);Material->GetEditorOnlyData()->EmissiveColor.Expression=Color;Material->ForceRecompileForRendering();Material->GetMaterialResource(GMaxRHIFeatureLevel)->FinishCompilation();Mesh->SetMaterial(0,Material);
    auto* LidarMaterial=LoadObject<UMaterial>(nullptr,TEXT("/XoviumSensors/M_SensorLidarSurface.M_SensorLidarSurface"));
    if(!TestNotNull(TEXT("GPU lidar material exists"),LidarMaterial)){GEngine->DestroyWorldContext(W);W->DestroyWorld(false);return false;}
    LidarMaterial->ForceRecompileForRendering();LidarMaterial->GetMaterialResource(GMaxRHIFeatureLevel)->FinishCompilation();FlushRenderingCommands();
    for(int32 Vehicle=0;Vehicle<2;++Vehicle)
    {
        auto* A=W->SpawnActor<AActor>();auto* Root=NewObject<USceneComponent>(A);A->SetRootComponent(Root);Root->RegisterComponent();auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();Managers.Add(M);
        for(auto Kind:{ESimSensorKind::RgbdCamera,ESimSensorKind::GpuLidar})
        {
            auto C=XoviumSensors::Defaults(Kind);C.SensorId=XoviumSensors::KindName(Kind);C.UpdateRateHz=30;C.ImageWidth=64;C.ImageHeight=48;C.MinRangeM=.1;C.MaxRangeM=20;C.HorizontalFovRad=1.2;C.Camera.bPublishPointCloud=true;C.HorizontalSamples=32;C.VerticalSamples=4;C.HorizontalMinRad=-.4;C.HorizontalMaxRad=.4;C.VerticalMinRad=-.2;C.VerticalMaxRad=.2;C.GpuLidar.FaceSize=128;
            TestFalse(TEXT("Rendered sensor addition is valid"),M->AddSensor(USensorManagerComponent::ClassForKind(Kind),C).IsEmpty());
        }
    }
    const FString Dir=FPaths::ConvertRelativePathToFull(FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorBenchmarks/Recording")));IFileManager::Get().MakeDirectory(*Dir,true);FSensorRecordingOptions O;O.Directory=Dir;O.SessionName=TEXT("rendered-streams");TestTrue(TEXT("Rendered recording starts"),Bus->StartRecording(O));
    TArray<TSharedPtr<FJsonValue>> Frames;int32 RgbdFrames=0,LidarFrames=0;
    auto Bytes=[](const TArray<uint8>& Data){auto J=MakeShared<FJsonObject>();J->SetNumberField(TEXT("size"),Data.Num());J->SetNumberField(TEXT("crc32"),FCrc::MemCrc32(Data.GetData(),Data.Num()));return J;};
    auto Envelope=[](const FGuid& Vehicle,const FString& Id,int64 Time,const TCHAR* Type){auto J=MakeShared<FJsonObject>();J->SetStringField(TEXT("vehicle"),Vehicle.ToString(EGuidFormats::DigitsWithHyphens));J->SetStringField(TEXT("sensor_id"),Id);J->SetNumberField(TEXT("time_us"),Time);J->SetStringField(TEXT("type"),Type);return J;};
    auto RGB=Bus->OnNativeRgbdMeasurement.AddLambda([&](const FRgbdMeasurement& M){auto J=Envelope(M.VehicleId,M.SensorId,M.TimeUs,TEXT("RgbdMeasurement"));J->SetObjectField(TEXT("Color.Pixels"),Bytes(M.Color.Pixels));J->SetObjectField(TEXT("Depth.Pixels"),Bytes(M.Depth.Pixels));J->SetObjectField(TEXT("PointCloud.Data"),Bytes(M.PointCloud.Data));Frames.Add(MakeShared<FJsonValueObject>(J));++RgbdFrames;});
    auto Lidar=Bus->OnNativeLidarMeasurement.AddLambda([&](const FLidarMeasurement& M){auto J=Envelope(M.VehicleId,M.SensorId,M.TimeUs,TEXT("LidarMeasurement"));J->SetObjectField(TEXT("PointCloudData"),Bytes(M.PointCloudData));Frames.Add(MakeShared<FJsonValueObject>(J));++LidarFrames;});
    const double Started=FPlatformTime::Seconds();
    for(int32 I=1;I<=80;++I)
    {W->SendAllEndOfFrameUpdates();ENQUEUE_RENDER_COMMAND(RecordingWait)([](FRHICommandListImmediate& R){R.SubmitAndBlockUntilGPUIdle();});FlushRenderingCommands();FSensorPhysicsState S;S.TimeUs=I*4000;for(auto* M:Managers)M->SubmitPhysicsState(S);}
    for(auto* M:Managers)
    {
        auto* Camera=Cast<UCameraSensorComponent>(M->GetSensor(TEXT("rgbd_camera")));
        // Use kind enumeration so authored spelling changes cannot hide a missing capture.
        for(auto* Sensor:M->GetAllSensors())if(Sensor->Configuration.Kind==ESimSensorKind::RgbdCamera)Camera=Cast<UCameraSensorComponent>(Sensor);
        TestTrue(TEXT("Each vehicle has a real RGBD frame"),Camera&&Camera->GetSensorStatus().SampleCount>0);
        if(Camera){const auto& Frame=Camera->GetNativeSensorStatus().LastRgbd;const int32 Index=(24*64+32)*4;float Depth=0;if(Frame.Depth.Pixels.Num()>=Index+4)FMemory::Memcpy(&Depth,Frame.Depth.Pixels.GetData()+Index,4);TestTrue(TEXT("Recorded scene includes 4.5 metre wall"),FMath::Abs(Depth-4.5)<.03);}
    }
    TestTrue(TEXT("Two vehicles publish RGBD and GPU scans"),RgbdFrames>=4&&LidarFrames>=4);Bus->OnNativeRgbdMeasurement.Remove(RGB);Bus->OnNativeLidarMeasurement.Remove(Lidar);
    TestTrue(TEXT("Rendered stream recording closes without loss"),Bus->StopRecording());const auto Status=Bus->GetRecordingStatus();auto Out=MakeShared<FJsonObject>();Out->SetStringField(TEXT("path"),Status.Path);Out->SetArrayField(TEXT("frames"),Frames);Out->SetNumberField(TEXT("wall_seconds"),FPlatformTime::Seconds()-Started);Out->SetNumberField(TEXT("file_bytes"),Status.FileBytes);Out->SetNumberField(TEXT("peak_queue_bytes"),Status.PeakPendingBytes);FString Text;FJsonSerializer::Serialize(Out,TJsonWriterFactory<>::Create(&Text));FFileHelper::SaveStringToFile(Text,*FPaths::Combine(Dir,TEXT("rendered.json")));
    GEngine->DestroyWorldContext(W);W->DestroyWorld(false);FlushRenderingCommands();return true;
}
#endif
