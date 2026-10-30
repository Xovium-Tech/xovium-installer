#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "CameraSensorComponent.h"
#include "SensorManagerComponent.h"
#include "SensorWorldSubsystem.h"
#include "Engine/World.h"
#include "Engine/StaticMesh.h"
#include "Components/StaticMeshComponent.h"
#include "GameFramework/Actor.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"
#include "Serialization/JsonSerializer.h"
#include "RHI.h"
#include "RHICommandList.h"
#include "RenderingThread.h"
#include <limits>
namespace
{
TSharedPtr<FJsonObject> CameraReference()
{
    FString Text;TSharedPtr<FJsonObject> J;if(FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/gazebo-camera-reference.json"))))FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),J);return J;
}
float DepthAt(const FImageMeasurement& M,int32 I){float Value;FMemory::Memcpy(&Value,M.Pixels.GetData()+4*I,4);return Value;}
struct FCameraTestWorld
{
    UWorld* World;USensorManagerComponent* Manager;int64 Time=0;
    FCameraTestWorld()
    {
        const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);World=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);auto* A=World->SpawnActor<AActor>();auto* Root=NewObject<USceneComponent>(A);A->SetRootComponent(Root);Root->RegisterComponent();Manager=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(Manager);Manager->RegisterComponent();
    }
    void Step(bool Gpu=false){World->SendAllEndOfFrameUpdates();if(Gpu&&!GUsingNullRHI){ENQUEUE_RENDER_COMMAND(CameraCompareWait)([](FRHICommandListImmediate& C){C.SubmitAndBlockUntilGPUIdle();});FlushRenderingCommands();}FSensorPhysicsState S;S.TimeUs=(Time+=4000);Manager->SubmitPhysicsState(S);}
    ~FCameraTestWorld(){World->DestroyWorld(false);FlushRenderingCommands();}
};
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumCameraReference,"Xovium.Sensors.CameraGazeboFormatsCalibrationNoise",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumCameraReference::RunTest(const FString&)
{
    const auto Reference=CameraReference();if(!TestTrue(TEXT("Actual RGB/depth reference fixture exists"),Reference.IsValid()))return false;
    auto* Sensor=NewObject<UCameraSensorComponent>();auto& C=Sensor->Configuration;
    for(const auto& Case:Reference->GetArrayField(TEXT("cases")))
    {
        const auto J=Case->AsObject();const FString Mode=J->GetStringField(TEXT("mode"));const bool Depth=Mode.StartsWith(TEXT("depth"));C=XoviumSensors::Defaults(Depth?ESimSensorKind::DepthCamera:ESimSensorKind::Camera);C.SensorId=TEXT("reference-camera");C.ImageWidth=32;C.ImageHeight=24;C.HorizontalFovRad=UE_DOUBLE_PI/3;C.MinRangeM=.1;C.MaxRangeM=20;
        if(Mode.Contains(TEXT("intrinsics"))){C.Camera.bCustomIntrinsics=true;C.Camera.Intrinsics.Fx=40;C.Camera.Intrinsics.Fy=35;C.Camera.Intrinsics.Cx=13;C.Camera.Intrinsics.Cy=10;C.Camera.Intrinsics.Skew=2;}
        if(Mode.Contains(TEXT("projection"))){C.Camera.bCustomProjection=true;C.Camera.Projection.Fx=38;C.Camera.Projection.Fy=36;C.Camera.Projection.Cx=14;C.Camera.Projection.Cy=11;C.Camera.ProjectionTx=-3;C.Camera.ProjectionTy=2;}
        const auto K=Sensor->GetCameraCalibration();const auto& RefK=J->GetArrayField(TEXT("intrinsics"));const auto& RefP=J->GetArrayField(TEXT("projection"));
        TestTrue(TEXT("Gazebo intrinsics agree within float projection precision"),FMath::Abs(K.Intrinsics.Fx-RefK[0]->AsNumber())<5.e-6&&FMath::Abs(K.Intrinsics.Fy-RefK[4]->AsNumber())<5.e-6&&K.Intrinsics.Cx==RefK[2]->AsNumber()&&K.Intrinsics.Cy==RefK[5]->AsNumber());
        TestTrue(TEXT("Gazebo projection and stereo metadata"),FMath::Abs(K.Projection.Fx-RefP[0]->AsNumber())<5.e-6&&FMath::Abs(K.Projection.Fy-RefP[5]->AsNumber())<5.e-6&&FMath::Abs(K.Projection.Cx-RefP[2]->AsNumber())<5.e-6&&FMath::Abs(K.Projection.Cy-RefP[6]->AsNumber())<5.e-6&&K.ProjectionTx==RefP[3]->AsNumber()&&K.ProjectionTy==RefP[7]->AsNumber());
        C.Camera.NoiseMean=J->GetNumberField(TEXT("mean"));C.Camera.NoiseStdDev=J->GetNumberField(TEXT("stddev"));FImageMeasurement M;const auto& Data=J->GetArrayField(TEXT("data"));
        if(!Depth)
        {
            if(Mode==TEXT("mono8"))C.Camera.ColorFormat=ECameraPixelFormat::Mono8;if(Mode==TEXT("mono16"))C.Camera.ColorFormat=ECameraPixelFormat::Mono16;
            if(Mode==TEXT("BAYER_RGGB8"))C.Camera.ColorFormat=ECameraPixelFormat::BayerRggb8;if(Mode==TEXT("BAYER_BGGR8"))C.Camera.ColorFormat=ECameraPixelFormat::BayerBggr8;
            // Pinned Gazebo swaps the names of these two layouts. UE's typed
            // formats follow the advertised standard, so compare actual layouts.
            if(Mode==TEXT("BAYER_GBRG8"))C.Camera.ColorFormat=ECameraPixelFormat::BayerGrbg8;if(Mode==TEXT("BAYER_GRBG8"))C.Camera.ColorFormat=ECameraPixelFormat::BayerGbrg8;
            TArray<FColor> Colors;Colors.Init(FColor(124,170,203),32*24);Sensor->BuildColorImage(Colors,4000000,M);TestEqual(TEXT("Gazebo row stride"),M.RowStrideBytes,J->GetIntegerField(TEXT("step")));TestEqual(TEXT("Encoded byte count"),M.Pixels.Num(),Data.Num());
            if(C.Camera.NoiseStdDev==0){int32 Worst=0;for(int32 I=0;I<Data.Num();++I)Worst=FMath::Max(Worst,FMath::Abs(int32(M.Pixels[I])-int32(Data[I]->AsNumber())));TestTrue(FString::Printf(TEXT("%s encoded output within 1 byte (%d)"),*Mode,Worst),Worst<=1);}
            else
            {
                double Sum=0,Square=0;int64 N=0;for(int32 Frame=0;Frame<1000;++Frame){Sensor->BuildColorImage(Colors,4000000+Frame,M);for(int32 I=0;I<32*24;++I){const double Value=M.Pixels[I*3]/255.;Sum+=Value;Square+=Value*Value;++N;}}
                const auto Stats=J->GetObjectField(TEXT("noise_stats"));TestTrue(TEXT("Actual Ogre2 encoded RGB noise mean"),FMath::Abs(Sum/N-Stats->GetNumberField(TEXT("mean")))<.002);AddInfo(FString::Printf(TEXT("RGB noise variance UE=%g Gazebo=%g"),Square/N-FMath::Square(Sum/N),Stats->GetNumberField(TEXT("variance"))));TestTrue(TEXT("Actual nonlinear RGB noise variance"),FMath::Abs((Square/N-FMath::Square(Sum/N))/Stats->GetNumberField(TEXT("variance"))-1)<.15);
            }
        }
        else
        {
            TArray<float> Values;Values.Init(Mode==TEXT("depth_far")||Mode==TEXT("depth_near")||Mode==TEXT("depth_empty")?std::numeric_limits<float>::infinity():Mode==TEXT("depth_near_edge")?.095f:Mode.Contains(TEXT("far_edge"))?19.5f:Mode==TEXT("depth_negative_clip")?.15f:4.5f,32*24);Sensor->BuildDepthImage(Values,4000000,M);TestEqual(TEXT("Metric R32F row stride"),M.RowStrideBytes,J->GetIntegerField(TEXT("step")));
            if(C.Camera.NoiseStdDev==0)for(int32 I=0;I<Data.Num();++I){const float Actual=DepthAt(M,I);if(Data[I]->Type==EJson::String)TestTrue(TEXT("Ogre2 clipping infinity sign"),!FMath::IsFinite(Actual)&&(Actual<0)==(Data[I]->AsString()==TEXT("-inf")));else TestTrue(TEXT("Actual rendered metric depth/bias"),FMath::Abs(Actual-Data[I]->AsNumber())<1.e-5);}
            else
            {
                double Sum=0,Square=0;int64 N=0;for(int32 Frame=0;Frame<1000;++Frame){Sensor->BuildDepthImage(Values,Frame,M);for(int32 I=0;I<32*24;++I){const double Value=DepthAt(M,I)-4.5;Sum+=Value;Square+=Value*Value;++N;}}
                const auto Stats=J->GetObjectField(TEXT("noise_stats"));TestTrue(TEXT("Actual depth shader noise mean"),FMath::Abs(Sum/N-Stats->GetNumberField(TEXT("mean")))<.002);TestTrue(TEXT("Actual depth shader noise variance"),FMath::Abs((Square/N-FMath::Square(Sum/N))/Stats->GetNumberField(TEXT("variance"))-1)<.04);
            }
        }
        if(C.Camera.NoiseStdDev==0)TestEqual(TEXT("Capture timestamp retained by Blueprint processing node"),M.TimeUs,int64(4000000));
    }
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumCameraFrameLifecycle,"Xovium.Sensors.CameraImmutableFramesLifecycle",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumCameraFrameLifecycle::RunTest(const FString&)
{
    FCameraTestWorld W;auto C=XoviumSensors::Defaults(ESimSensorKind::DepthCamera);C.SensorId=TEXT("metric-camera");C.ImageWidth=32;C.ImageHeight=24;C.UpdateRateHz=30;C.MinRangeM=.1;C.MaxRangeM=20;
    auto* Wall=W.World->SpawnActor<AActor>();auto* Mesh=NewObject<UStaticMeshComponent>(Wall);Wall->SetRootComponent(Mesh);Mesh->RegisterComponent();Mesh->SetStaticMesh(LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube.Cube")));Mesh->SetWorldScale3D(FVector(1,20,20));Mesh->SetWorldLocation(FVector(500,0,0));W.Manager->AddSensor(UCameraSensorComponent::StaticClass(),C);W.Step(true);auto* Camera=CastChecked<UCameraSensorComponent>(W.Manager->GetSensor(C.SensorId));
    if(GUsingNullRHI){TestEqual(TEXT("Headless does not fabricate CPU camera bytes"),Camera->GetSensorStatus().LastImage.Pixels.Num(),0);return true;}
    auto Pump=[&](int32 N){for(int32 I=0;I<N;++I)W.Step(true);};Pump(20);auto Saved=Camera->GetSensorStatus().LastImage;const int32 Centre=12*32+16;
    TestEqual(TEXT("Complete immutable metric image"),Saved.Pixels.Num(),32*24*4);if(Saved.Pixels.IsEmpty())return false;TestTrue(TEXT("Real metric plane depth"),FMath::Abs(DepthAt(Saved,Centre)-4.5)<.001);TestTrue(TEXT("True capture/delivery timestamps"),Saved.TimeUs<Saved.DeliveryTimeUs&&Saved.TimeUs%4000==0);
    C.Camera.bCustomIntrinsics=true;C.Camera.Intrinsics.Fx=40;C.Camera.Intrinsics.Fy=35;C.Camera.Intrinsics.Cx=13;C.Camera.Intrinsics.Cy=10;C.Camera.Intrinsics.Skew=2;C.Camera.NoiseMean=.2;W.Manager->ConfigureSensor(C.SensorId,C);Pump(20);auto M=Camera->GetSensorStatus().LastImage;TestTrue(TEXT("Calibration/noise edits preserve GPU allocation"),M.Texture==Saved.Texture);TestTrue(TEXT("Metric noise mean changes actual output"),FMath::Abs(DepthAt(M,Centre)-4.7)<.001);TestTrue(TEXT("Previously delivered image unchanged"),FMath::Abs(DepthAt(Saved,Centre)-4.5)<.001);TestEqual(TEXT("Per-frame calibration accompanies data"),M.Calibration.Effective.Skew,2.);
    C.Camera.NoiseMean=0;Mesh->SetWorldRotation(FRotator(0,20,0));W.Manager->ConfigureSensor(C.SensorId,C);Pump(20);M=Camera->GetSensorStatus().LastImage;
    const FVector Ray=Camera->PixelRayFrd(16.5,12.5);const FVector PlaneNormal(FMath::Cos(UE_DOUBLE_PI/9),FMath::Sin(UE_DOUBLE_PI/9),0);const double Expected=(5*PlaneNormal.X-.5)/FVector::DotProduct(PlaneNormal,Ray);TestTrue(FString::Printf(TEXT("Actual custom projection matches calibrated ray (actual=%g expected=%g)"),DepthAt(M,Centre),Expected),FMath::Abs(DepthAt(M,Centre)-Expected)<.003);
    W.Manager->EnableSensor(C.SensorId,false);const int64 Count=Camera->GetSensorStatus().SampleCount;Pump(20);TestEqual(TEXT("Disable cancels pending frame"),Camera->GetSensorStatus().SampleCount,Count);W.Manager->EnableSensor(C.SensorId,true);Pump(20);TestTrue(TEXT("Re-enable delivers fresh frame"),Camera->GetSensorStatus().LastImage.TimeUs>M.TimeUs);
    C.ImageWidth=48;C.ImageHeight=16;C.Camera.bCustomIntrinsics=false;W.Manager->ConfigureSensor(C.SensorId,C);Pump(20);TestEqual(TEXT("Resize publishes new byte dimensions"),Camera->GetSensorStatus().LastImage.Pixels.Num(),48*16*4);
    Mesh->SetWorldRotation(FRotator::ZeroRotator);Mesh->SetWorldScale3D(FVector(.02,20,20));Mesh->SetWorldLocation(FVector(10.5,0,0));Pump(20);M=Camera->GetSensorStatus().LastImage;TestTrue(TEXT("Rendered surface at .095 m is too close (-infinity)"),!FMath::IsFinite(DepthAt(M,8*48+24))&&DepthAt(M,8*48+24)<0);
    Mesh->SetWorldLocation(FVector(6,0,0));Pump(20);M=Camera->GetSensorStatus().LastImage;TestTrue(TEXT("Geometry wholly before renderer near plane is absent (+infinity)"),!FMath::IsFinite(DepthAt(M,8*48+24))&&DepthAt(M,8*48+24)>0);
    Mesh->SetWorldLocation(FVector(3000,0,0));Pump(20);M=Camera->GetSensorStatus().LastImage;TestTrue(TEXT("Rendered geometry beyond far clip is absent (+infinity)"),!FMath::IsFinite(DepthAt(M,8*48+24))&&DepthAt(M,8*48+24)>0);
    W.Manager->SetProfileIdentity(TEXT("camera-immutable-test"),0);TestTrue(TEXT("Camera calibration profile saved"),W.Manager->SaveSensorConfiguration());TestTrue(TEXT("Camera profile replaces atomically"),W.Manager->LoadSensorConfiguration());Pump(20);Camera=CastChecked<UCameraSensorComponent>(W.Manager->GetSensor(C.SensorId));TestEqual(TEXT("Stored intrinsics retained while disabled"),Camera->Configuration.Camera.Intrinsics.Fx,40.);IFileManager::Get().Delete(*W.Manager->GetProfilePath());
    auto* Bus=W.World->GetSubsystem<USensorWorldSubsystem>();int32 Calls=0;auto Handle=Bus->OnNativeImageMeasurement.AddLambda([&](const auto& Packet){++Calls;W.Manager->RemoveSensor(Packet.SensorId);});Pump(30);TestEqual(TEXT("Removal during image callback cancels pending capture/publication"),Calls,1);Bus->OnNativeImageMeasurement.Remove(Handle);TestNull(TEXT("Camera removed at boundary"),W.Manager->GetSensor(C.SensorId));return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumCameraValidation,"Xovium.Sensors.CameraNoiseContinuityAndValidation",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumCameraValidation::RunTest(const FString&)
{
    FCameraTestWorld A,B;auto C=XoviumSensors::Defaults(ESimSensorKind::Camera);C.SensorId=TEXT("same-camera-id");C.ImageWidth=32;C.ImageHeight=24;C.Camera.NoiseMean=.02;C.Camera.NoiseStdDev=.1;
    for(auto* W:{&A,&B}){W->Manager->AddSensor(UCameraSensorComponent::StaticClass(),C);W->Step();}
    auto* First=CastChecked<UCameraSensorComponent>(A.Manager->GetSensor(C.SensorId));auto* Second=CastChecked<UCameraSensorComponent>(B.Manager->GetSensor(C.SensorId));TArray<FColor> Colors;Colors.Init(FColor(124,170,203),768);FImageMeasurement X,Y;
    First->BuildColorImage(Colors,4000,X);Second->BuildColorImage(Colors,4000,Y);TestTrue(TEXT("Same identity/seed reproduces image noise across vehicles"),X.Pixels==Y.Pixels);
    auto Edit=C;Edit.SensorName=TEXT("renamed");Edit.Seed=17;A.Manager->ConfigureSensor(C.SensorId,Edit);A.Step();First->BuildColorImage(Colors,8000,X);Second->BuildColorImage(Colors,8000,Y);TestTrue(TEXT("Image noise stream persists through ordinary configuration/seed edits"),X.Pixels==Y.Pixels);
    B.Manager->ConfigureSensor(C.SensorId,Edit);B.Step();A.Manager->ResetSensor(C.SensorId);B.Manager->ResetSensor(C.SensorId);A.Step();B.Step();First->BuildColorImage(Colors,12000,X);Second->BuildColorImage(Colors,12000,Y);TestTrue(TEXT("Explicit reset reproducibly adopts new seed"),X.Pixels==Y.Pixels);
    auto Bad=Edit;Bad.Camera.bCustomIntrinsics=true;Bad.Camera.Intrinsics.Fx=0;TestFalse(TEXT("Invalid focal length rejected atomically"),A.Manager->ConfigureSensor(C.SensorId,Bad));Bad=Edit;Bad.Camera.NoiseStdDev=-1;TestFalse(TEXT("Negative image deviation rejected"),A.Manager->ConfigureSensor(C.SensorId,Bad));Bad=Edit;Bad.Camera.ColorFormat=ECameraPixelFormat::Depth32f;TestFalse(TEXT("Color encoding mismatch rejected"),A.Manager->ConfigureSensor(C.SensorId,Bad));Bad=Edit;Bad.Camera.bCustomProjection=true;Bad.Camera.Projection.Skew=1;TestFalse(TEXT("Unsupported projection skew rejected"),A.Manager->ConfigureSensor(C.SensorId,Bad));
    TestFalse(TEXT("Images cannot be published outside scheduled callback"),First->PublishImageMeasurement(X));TestFalse(TEXT("Malformed color array rejected"),First->BuildColorImage({},4,X));
    auto* Depth=NewObject<UCameraSensorComponent>();Depth->Configuration=XoviumSensors::Defaults(ESimSensorKind::DepthCamera);Depth->Configuration.ImageWidth=3;Depth->Configuration.ImageHeight=1;Depth->Configuration.MinRangeM=.1;Depth->Configuration.MaxRangeM=20;TArray<float> Values{.095f,30.f,std::numeric_limits<float>::quiet_NaN()};Depth->BuildDepthImage(Values,4,X);TestTrue(TEXT("Too-close sample uses negative infinity"),DepthAt(X,0)<0&&!FMath::IsFinite(DepthAt(X,0)));TestTrue(TEXT("Far sample uses positive infinity"),DepthAt(X,1)>0&&!FMath::IsFinite(DepthAt(X,1)));TestTrue(TEXT("Invalid NaN remains explicit"),FMath::IsNaN(DepthAt(X,2)));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumCameraBenchmark,"Xovium.Sensors.CameraMultiVehicleGpu",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumCameraBenchmark::RunTest(const FString&)
{
    if(GUsingNullRHI){AddInfo(TEXT("Camera GPU benchmark requires rendered invocation."));return true;}
    FCameraTestWorld W;auto* Wall=W.World->SpawnActor<AActor>();auto* Mesh=NewObject<UStaticMeshComponent>(Wall);Wall->SetRootComponent(Mesh);Mesh->RegisterComponent();Mesh->SetStaticMesh(LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube.Cube")));Mesh->SetWorldLocation(FVector(500,0,0));Mesh->SetWorldScale3D(FVector(1,20,20));
    TArray<USensorManagerComponent*> Managers{W.Manager};for(int32 V=1;V<4;++V){auto* A=W.World->SpawnActor<AActor>();auto* R=NewObject<USceneComponent>(A);A->SetRootComponent(R);R->RegisterComponent();auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();Managers.Add(M);}
    for(auto* Manager:Managers)for(const auto Kind:{ESimSensorKind::Camera,ESimSensorKind::DepthCamera}){auto C=XoviumSensors::Defaults(Kind);C.SensorId=Kind==ESimSensorKind::Camera?TEXT("model-rgb"):TEXT("model-depth");C.ImageWidth=256;C.ImageHeight=192;C.UpdateRateHz=30;C.MinRangeM=.1;C.MaxRangeM=20;C.Camera.NoiseStdDev=.01;Manager->AddSensor(UCameraSensorComponent::StaticClass(),C);}
    int64 Packets=0,Bytes=0,MaxLatency=0,Skipped=0;TSet<FGuid> Vehicles;auto* Bus=W.World->GetSubsystem<USensorWorldSubsystem>();auto Handle=Bus->OnNativeImageMeasurement.AddLambda([&](const FImageMeasurement& M){++Packets;Bytes+=M.Pixels.Num();Vehicles.Add(M.VehicleId);MaxLatency=FMath::Max(MaxLatency,M.DeliveryTimeUs-M.TimeUs);Skipped=FMath::Max(Skipped,M.SkippedCaptures);});
    const double Start=FPlatformTime::Seconds();for(int32 Step=0;Step<250;++Step){W.Step(true);FSensorPhysicsState S;S.TimeUs=W.Time;for(int32 I=1;I<Managers.Num();++I)Managers[I]->SubmitPhysicsState(S);}const double Elapsed=FPlatformTime::Seconds()-Start;
    TestTrue(TEXT("Eight complete 30Hz camera streams with pipeline latency"),Packets>=224&&Packets<=240);TestEqual(TEXT("Stable model IDs isolated across four vehicle routes"),Vehicles.Num(),4);TestEqual(TEXT("Complete RGB8 and R32F byte payloads"),Bytes,Packets*256*192*7/2);TestTrue(TEXT("GPU delivery within two due intervals"),MaxLatency<=68000);
    auto J=MakeShared<FJsonObject>();J->SetNumberField(TEXT("vehicles"),4);J->SetNumberField(TEXT("cameras_per_vehicle"),2);J->SetNumberField(TEXT("width"),256);J->SetNumberField(TEXT("height"),192);J->SetNumberField(TEXT("rate_hz"),30);J->SetNumberField(TEXT("packets"),Packets);J->SetNumberField(TEXT("bytes"),Bytes);J->SetNumberField(TEXT("elapsed_seconds"),Elapsed);J->SetNumberField(TEXT("max_capture_delivery_latency_us"),MaxLatency);J->SetNumberField(TEXT("max_skipped_captures"),Skipped);J->SetStringField(TEXT("gpu"),GRHIAdapterName);J->SetStringField(TEXT("scope"),TEXT("Four vehicles, four RGB and four depth streams, native GPU rendering/readback, CPU shader-compatible noise, immutable full-frame publication. One simulated second. Test waits for GPU at each physics boundary for deterministic accounting; time includes waits, excludes physics/PX4 advancement. Production uses asynchronous readback."));
    FString Json;FJsonSerializer::Serialize(J,TJsonWriterFactory<>::Create(&Json));const auto Dir=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorBenchmarks"));IFileManager::Get().MakeDirectory(*Dir,true);FFileHelper::SaveStringToFile(Json,*FPaths::Combine(Dir,TEXT("camera-gpu.json")));AddInfo(FString::Printf(TEXT("Camera GPU: %lld packets, %lld bytes, %.4fs"),Packets,Bytes,Elapsed));Bus->OnNativeImageMeasurement.Remove(Handle);return true;
}
#endif
