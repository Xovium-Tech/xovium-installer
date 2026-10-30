#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "CameraSensorComponent.h"
#include "SensorManagerComponent.h"
#include "SensorWorldSubsystem.h"
#include "SensorDefinition.h"
#include "Engine/World.h"
#include "Engine/StaticMesh.h"
#include "Components/StaticMeshComponent.h"
#include "Components/PointLightComponent.h"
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
float RgbdDepth(const FImageMeasurement& M,int32 I){float D;FMemory::Memcpy(&D,M.Pixels.GetData()+4*I,4);return D;}
double JsonFloat(const TSharedPtr<FJsonValue>& V){if(V->Type!=EJson::String)return V->AsNumber();return V->AsString()==TEXT("-inf")?-std::numeric_limits<double>::infinity():V->AsString()==TEXT("inf")?std::numeric_limits<double>::infinity():std::numeric_limits<double>::quiet_NaN();}
struct FRgbdWorld
{
    UWorld* W;USensorManagerComponent* M;int64 Time=0;
    FRgbdWorld(){const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);auto* A=W->SpawnActor<AActor>();auto* R=NewObject<USceneComponent>(A);A->SetRootComponent(R);R->RegisterComponent();M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();}
    void Step(bool Gpu=false){W->SendAllEndOfFrameUpdates();if(Gpu&&!GUsingNullRHI){ENQUEUE_RENDER_COMMAND(RgbdWait)([](FRHICommandListImmediate& R){R.SubmitAndBlockUntilGPUIdle();});FlushRenderingCommands();}FSensorPhysicsState S;S.TimeUs=(Time+=4000);M->SubmitPhysicsState(S);}
    ~FRgbdWorld(){W->DestroyWorld(false);FlushRenderingCommands();}
};
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumRgbdReference,"Xovium.Sensors.RgbdGazeboImagesCloudsNoise",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumRgbdReference::RunTest(const FString&)
{
    FString Text;TSharedPtr<FJsonObject> Root;FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/gazebo-rgbd-reference.json")));FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),Root);if(!TestTrue(TEXT("Actual RGBD transport fixture exists"),Root.IsValid()))return false;
    for(const auto& Entry:Root->GetArrayField(TEXT("cases")))
    {
        const auto J=Entry->AsObject();const auto Mode=J->GetStringField(TEXT("mode"));const bool Rgbd=Mode.StartsWith(TEXT("rgbd"));auto* Sensor=NewObject<UCameraSensorComponent>();auto& C=Sensor->Configuration;C=XoviumSensors::Defaults(Rgbd?ESimSensorKind::RgbdCamera:ESimSensorKind::DepthCamera);C.SensorId=TEXT("rgbd-reference");C.ImageWidth=16;C.ImageHeight=12;C.HorizontalFovRad=UE_DOUBLE_PI/3;C.MinRangeM=.1;C.MaxRangeM=20;C.Camera.bPublishPointCloud=true;C.Camera.NoiseMean=J->GetNumberField(TEXT("mean"));C.Camera.NoiseStdDev=J->GetNumberField(TEXT("stddev"));C.Camera.OpticalFrameId=TEXT("test_optical");
        const bool Intrinsics=Mode.Contains(TEXT("intrinsics")),Projection=Mode.Contains(TEXT("projection"));if(Intrinsics){C.Camera.bCustomIntrinsics=true;auto& K=C.Camera.Intrinsics;K.Fx=20;K.Fy=17;K.Cx=6;K.Cy=5;K.Skew=1;}if(Projection){C.Camera.bCustomProjection=true;auto& K=C.Camera.Projection;K.Fx=19;K.Fy=18;K.Cx=7;K.Cy=5.5;C.Camera.ProjectionTx=-2;C.Camera.ProjectionTy=1;}
        C.Camera.bOverrideDepthNear=Mode.Contains(TEXT("depth_near"));C.Camera.DepthNearM=5;C.Camera.bOverrideDepthFar=Mode.Contains(TEXT("depth_far"));C.Camera.DepthFarM=4;
        TArray<float> Values;Values.Init(4.5f,192);TArray<FColor> Colors;Colors.Init(FColor(124,170,203),192);const auto& ExpectedDepth=J->GetArrayField(TEXT("depth"));
        if(Mode==TEXT("rgbd_empty")||Mode==TEXT("rgbd_far"))Values.Init(std::numeric_limits<float>::infinity(),192);
        else if(Mode==TEXT("rgbd_near"))Values.Init(.05f,192);
        else if(Mode==TEXT("rgbd_far_edge"))Values.Init(19.5f,192);
        else if(Mode==TEXT("rgbd_negative_clip"))Values.Init(.15f,192);
        else if(Mode==TEXT("rgbd_tilted")||Mode==TEXT("rgbd_moved")||Mode==TEXT("rgbd_rotated"))for(int32 I=0;I<192;++I)Values[I]=JsonFloat(ExpectedDepth[I]);
        FRgbdMeasurement Bundle;FImageMeasurement Depth;FOrganizedPointCloudMeasurement Cloud;
        auto Build=[&](int64 Time){if(Rgbd){if(!Sensor->BuildRgbdFrame(Colors,Values,Time,Bundle))return false;Depth=Bundle.Depth;Cloud=Bundle.PointCloud;return true;}return Sensor->BuildDepthImageAndCloud(Values,Time,Depth,Cloud);};
        TestTrue(TEXT("Blueprint RGBD/depth-cloud builder"),Build(4000000));TestTrue(TEXT("Organized cloud validates"),Cloud.Validate());TestEqual(TEXT("Actual packed point stride"),Cloud.PointStrideBytes,J->GetIntegerField(TEXT("point_step")));TestEqual(TEXT("Actual organized row stride"),Cloud.RowStrideBytes,J->GetIntegerField(TEXT("row_step")));
        if(C.Camera.NoiseStdDev==0)
        {
            const auto& Points=J->GetArrayField(TEXT("points_flu_rgb"));double Worst=0;int32 ColorWorst=0;bool InvalidAgree=true;double CustomDifference=0;
            for(int32 I=0;I<192;++I)
            {
                FVector P;FColor Color;const bool Valid=Cloud.ReadPoint(I%16,I/16,P,Color);const auto& Ref=Points[I]->AsArray();FVector Expected(JsonFloat(Ref[0]),-JsonFloat(Ref[1]),-JsonFloat(Ref[2]));
                if(Mode==TEXT("rgbd_depth_far_only_points")){InvalidAgree=InvalidAgree&&!Valid&&FMath::IsFinite(Expected.X)&&!FMath::IsFinite(P.X);continue;}
                if(!Expected.ContainsNaN())
                {
                    if(Projection){Expected.Y*=.9;Expected.Z*=.9;}
                    if(Intrinsics){CustomDifference=FMath::Max(CustomDifference,FVector::Dist(P,Expected));Expected=Sensor->PixelRayFrd(I%16+.5,I/16+.5)*Values[I];}
                    Worst=FMath::Max(Worst,FVector::Dist(P,Expected));
                }
                else InvalidAgree=InvalidAgree&&!Valid&&!FMath::IsFinite(P.X)&&((P.X<0)==(Expected.X<0));
                ColorWorst=FMath::Max(ColorWorst,FMath::Abs(int32(Color.R)-int32(Ref[3]->AsNumber())));ColorWorst=FMath::Max(ColorWorst,FMath::Abs(int32(Color.G)-int32(Ref[4]->AsNumber())));ColorWorst=FMath::Max(ColorWorst,FMath::Abs(int32(Color.B)-int32(Ref[5]->AsNumber())));
                if(!ExpectedDepth.IsEmpty()&&FMath::IsFinite(JsonFloat(ExpectedDepth[I])))Worst=FMath::Max(Worst,FMath::Abs(RgbdDepth(Depth,I)-JsonFloat(ExpectedDepth[I])));
                if(Rgbd){const auto& Rgb=J->GetArrayField(TEXT("color"));ColorWorst=FMath::Max(ColorWorst,FMath::Abs(int32(Bundle.Color.Pixels[I*3])-int32(Rgb[I*3]->AsNumber())));}
            }
            TestTrue(FString::Printf(TEXT("%s metric XYZ/depth tolerance (%g)"),*Mode,Worst),Worst<1.e-5);TestTrue(FString::Printf(TEXT("%s cloud/image colors within one byte (%d)"),*Mode,ColorWorst),ColorWorst<=1);TestTrue(TEXT("Invalid return sign/mask matches actual source, corrected subscriber-independent depth clips"),InvalidAgree);
            if(Intrinsics)TestTrue(TEXT("Captured upstream skew/frustum reconstruction deviation is explicit"),CustomDifference>.1);
        }
        else
        {
            double Sum=0,Square=0,CrossY=0,CrossZ=0,RgbSum=0,RgbSquare=0;int64 N=0;
            for(int32 Frame=0;Frame<1000;++Frame){Build(4000000+Frame);for(int32 I=0;I<192;++I){FVector P;FColor Color;Cloud.ReadPoint(I%16,I/16,P,Color);const auto Raw=Sensor->PixelRayFrd(I%16+.5,I/16+.5)*4.5;const double X=P.X-Raw.X,Y=-(P.Y-Raw.Y),Z=-(P.Z-Raw.Z),Red=Color.R/255.;Sum+=X;Square+=X*X;CrossY+=X*Y;CrossZ+=X*Z;RgbSum+=Red;RgbSquare+=Red*Red;++N;}}
            const auto Stats=J->GetObjectField(TEXT("noise_stats"));const double Variance=Square/N-FMath::Square(Sum/N);TestTrue(TEXT("Actual RGBD/depth point noise mean"),FMath::Abs(Sum/N-Stats->GetNumberField(TEXT("mean")))<.002);TestTrue(TEXT("Actual RGBD/depth point noise variance"),FMath::Abs(Variance/Stats->GetNumberField(TEXT("variance"))-1)<.04);TestTrue(TEXT("Upstream shared FLU xyz noise covariance"),FMath::Abs(CrossY/N-Stats->GetNumberField(TEXT("xy_moment")))<.0004&&FMath::Abs(CrossZ/N-Stats->GetNumberField(TEXT("xz_moment")))<.0004);
            TestTrue(TEXT("Actual cloud color noise/grayscale mean"),FMath::Abs(RgbSum/N-Stats->GetNumberField(TEXT("rgb_mean")))<.003);TestTrue(TEXT("Actual cloud color noise/grayscale variance"),FMath::Abs((RgbSquare/N-FMath::Square(RgbSum/N))/Stats->GetNumberField(TEXT("rgb_variance"))-1)<.15);
        }
        if(Rgbd)TestTrue(TEXT("One timestamp and intrinsics for complete RGBD frame"),Bundle.Color.TimeUs==Bundle.Depth.TimeUs&&Bundle.PointCloud.TimeUs==Bundle.Depth.TimeUs&&Bundle.Color.Calibration.Effective.Fx==Bundle.Depth.Calibration.Effective.Fx);
    }
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumRgbdLifecycle,"Xovium.Sensors.RgbdGpuAlignmentLifecycle",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumRgbdLifecycle::RunTest(const FString&)
{
    FRgbdWorld W;auto* Wall=W.W->SpawnActor<AActor>();auto* Mesh=NewObject<UStaticMeshComponent>(Wall);Wall->SetRootComponent(Mesh);Mesh->RegisterComponent();Mesh->SetStaticMesh(LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube.Cube")));Mesh->SetWorldLocation(FVector(500,0,0));Mesh->SetWorldScale3D(FVector(1,3,3));
    // Keep the deferred light sphere within the finite far plane; Unreal clips
    // an enclosing light volume otherwise, independently of RGBD pairing.
    auto* LightActor=W.W->SpawnActor<AActor>();auto* Light=NewObject<UPointLightComponent>(LightActor);LightActor->SetRootComponent(Light);Light->SetIntensity(50000);Light->SetAttenuationRadius(1000);Light->RegisterComponent();Light->SetWorldLocation(FVector(200,0,100));
    auto C=XoviumSensors::Defaults(ESimSensorKind::RgbdCamera);C.SensorId=TEXT("rgbd");C.ImageWidth=32;C.ImageHeight=24;C.UpdateRateHz=30;C.MinRangeM=.1;C.MaxRangeM=20;
    auto* Definition=LoadObject<USensorDefinition>(nullptr,TEXT("/XoviumSensors/DA_GenericRGBDCamera.DA_GenericRGBDCamera"));TestNotNull(TEXT("Shipped compiled RGBD Blueprint/definition"),Definition);W.M->AddSensor(Definition?Definition->SensorClass.Get():UCameraSensorComponent::StaticClass(),C);W.Step(true);auto* Sensor=CastChecked<UCameraSensorComponent>(W.M->GetSensor(C.SensorId));
    if(GUsingNullRHI){TestEqual(TEXT("Headless reports unavailable RGBD, not fabricated frames"),Sensor->GetSensorStatus().SampleCount,int64(0));TestFalse(TEXT("GPU requirement diagnostic"),Sensor->GetSensorStatus().Diagnostic.IsEmpty());return true;}
    auto Pump=[&](int32 N){for(int32 I=0;I<N;++I)W.Step(true);};Pump(20);auto Saved=Sensor->GetSensorStatus().LastRgbd;const int32 Centre=12*32+16;
    TestEqual(TEXT("Full RGB frame"),Saved.Color.Pixels.Num(),32*24*3);TestEqual(TEXT("Full metric depth frame"),Saved.Depth.Pixels.Num(),32*24*4);TestEqual(TEXT("Full organized cloud"),Saved.PointCloud.Data.Num(),32*24*16);if(Saved.Depth.Pixels.IsEmpty())return false;
    TestTrue(TEXT("RGBD capture timestamp precedes one shared delivery boundary"),Saved.TimeUs<Saved.DeliveryTimeUs&&Saved.Color.TimeUs==Saved.TimeUs&&Saved.Depth.TimeUs==Saved.TimeUs&&Saved.PointCloud.TimeUs==Saved.TimeUs&&Saved.PointCloud.DeliveryTimeUs==Saved.DeliveryTimeUs);

    FVector P;FColor Color;TestTrue(TEXT("Centre point is valid"),Saved.PointCloud.ReadPoint(16,12,P,Color));TestTrue(TEXT("Actual calibrated point/depth at wall"),FMath::Abs(P.X-4.5)<.001&&FMath::Abs(RgbdDepth(Saved.Depth,Centre)-4.5)<.001);TestTrue(TEXT("Point color matches the illuminated aligned RGB pixel"),Color.R+Color.G+Color.B>0&&Color.R==Saved.Color.Pixels[Centre*3]&&Color.G==Saved.Color.Pixels[Centre*3+1]&&Color.B==Saved.Color.Pixels[Centre*3+2]);TestFalse(TEXT("Corner has no geometry"),Saved.PointCloud.ReadPoint(0,0,P,Color));TestTrue(TEXT("Absent RGBD geometry uses range background"),Color==FColor::Black);
    C.Camera.bOverrideDepthFar=true;C.Camera.DepthFarM=4;W.M->ConfigureSensor(C.SensorId,C);Pump(20);auto M=Sensor->GetSensorStatus().LastRgbd;TestTrue(TEXT("Depth-only clipping keeps aligned scene color"),!FMath::IsFinite(RgbdDepth(M.Depth,Centre))&&M.Color.Pixels[Centre*3]+M.Color.Pixels[Centre*3+1]+M.Color.Pixels[Centre*3+2]>0);TestTrue(TEXT("Depth clip edits reuse both GPU targets"),M.Color.Texture==Saved.Color.Texture&&M.Depth.Texture==Saved.Depth.Texture);TestTrue(TEXT("Old delivered RGBD depth immutable"),FMath::Abs(RgbdDepth(Saved.Depth,Centre)-4.5)<.001);
    C.Camera.bOverrideDepthFar=false;C.Camera.bCustomIntrinsics=true;C.Camera.Intrinsics.Fx=40;C.Camera.Intrinsics.Fy=35;C.Camera.Intrinsics.Cx=13;C.Camera.Intrinsics.Cy=10;C.Camera.Intrinsics.Skew=2;Mesh->SetWorldScale3D(FVector(1,20,20));Mesh->SetWorldRotation(FRotator(0,20,0));W.M->ConfigureSensor(C.SensorId,C);Pump(20);M=Sensor->GetSensorStatus().LastRgbd;M.PointCloud.ReadPoint(16,12,P,Color);const FVector Ray=Sensor->PixelRayFrd(16.5,12.5),Normal(FMath::Cos(UE_DOUBLE_PI/9),FMath::Sin(UE_DOUBLE_PI/9),0);const double Expected=(5*Normal.X-.5)/FVector::DotProduct(Normal,Ray);TestTrue(TEXT("Actual rendered custom RGBD calibration and cloud align"),P.Equals(Ray*Expected,.003));
    W.M->EnableSensor(C.SensorId,false);const int64 Count=Sensor->GetSensorStatus().SampleCount;Pump(20);TestEqual(TEXT("Disable cancels the whole RGBD pair"),Sensor->GetSensorStatus().SampleCount,Count);W.M->EnableSensor(C.SensorId,true);Pump(20);TestTrue(TEXT("Re-enable captures fresh synchronized frames"),Sensor->GetSensorStatus().LastRgbd.TimeUs>M.TimeUs);
    C.UpdateRateHz=19;const int64 BeforeRate=Sensor->GetSensorStatus().SampleCount;W.M->ConfigureSensor(C.SensorId,C);Pump(250);TestEqual(TEXT("Nondivisor 19 Hz rate change delivers 18 pairs plus one in flight"),Sensor->GetSensorStatus().SampleCount-BeforeRate,int64(18));
    const int64 BeforePause=Sensor->GetSensorStatus().SampleCount;FSensorPhysicsState Paused;Paused.TimeUs=W.Time;for(int32 I=0;I<10;++I)W.M->SubmitPhysicsState(Paused);TestEqual(TEXT("Repeated paused boundary cannot publish RGBD"),Sensor->GetSensorStatus().SampleCount,BeforePause);
    C.ImageWidth=48;C.ImageHeight=16;C.Camera.bPublishPointCloud=false;W.M->ConfigureSensor(C.SensorId,C);Pump(20);M=Sensor->GetSensorStatus().LastRgbd;TestTrue(TEXT("Runtime resize and output selection apply together"),M.Color.Width==48&&M.Depth.Height==16&&!M.bHasPointCloud&&M.PointCloud.Data.IsEmpty());
    W.M->SetProfileIdentity(TEXT("rgbd-")+FGuid::NewGuid().ToString(),0);TestTrue(TEXT("Complete RGBD profile saved"),W.M->SaveSensorConfiguration());TestTrue(TEXT("RGBD profile loads atomically"),W.M->LoadSensorConfiguration());Pump(20);Sensor=CastChecked<UCameraSensorComponent>(W.M->GetSensor(C.SensorId));TestEqual(TEXT("Profile retains calibration"),Sensor->Configuration.Camera.Intrinsics.Fx,40.);IFileManager::Get().Delete(*W.M->GetProfilePath());
    C.Camera.bPublishPointCloud=true;W.M->ConfigureSensor(C.SensorId,C);Pump(20);auto* Bus=W.W->GetSubsystem<USensorWorldSubsystem>();int32 Frames=0,Clouds=0;auto A=Bus->OnNativeRgbdMeasurement.AddLambda([&](const FRgbdMeasurement& Packet){++Frames;W.M->RemoveSensor(Packet.SensorId);});auto B=Bus->OnNativeOrganizedPointCloudMeasurement.AddLambda([&](const auto&){++Clouds;});Pump(30);TestEqual(TEXT("Removal inside RGBD callback fires once"),Frames,1);TestEqual(TEXT("Removal cancels subsequent cloud publication"),Clouds,0);TestNull(TEXT("RGBD fully removed"),W.M->GetSensor(C.SensorId));Bus->OnNativeRgbdMeasurement.Remove(A);Bus->OnNativeOrganizedPointCloudMeasurement.Remove(B);
    C.Kind=ESimSensorKind::DepthCamera;C.SensorId=TEXT("depth-cloud");W.M->AddSensor(UCameraSensorComponent::StaticClass(),C);Pump(30);auto* DepthSensor=W.M->GetSensor(C.SensorId);const auto& DS=DepthSensor->GetNativeSensorStatus();TestTrue(TEXT("Native depth emits an organized cloud without an RGB capture"),DS.LastPointCloud.Validate()&&DS.LastPointCloud.TimeUs==DS.LastImage.TimeUs&&DS.LastPointCloud.Data.Num()==48*16*16);DS.LastPointCloud.ReadPoint(24,8,P,Color);TestTrue(TEXT("Depth cloud carries frame-normalized grayscale"),Color.R==Color.G&&Color.G==Color.B&&FMath::Abs(P.X-RgbdDepth(DS.LastImage,8*48+24))<1.e-6);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumRgbdValidation,"Xovium.Sensors.RgbdNoiseProfilesValidation",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumRgbdValidation::RunTest(const FString&)
{
    FRgbdWorld A,B;auto C=XoviumSensors::Defaults(ESimSensorKind::RgbdCamera);C.SensorId=TEXT("same-rgbd-id");C.ImageWidth=16;C.ImageHeight=12;C.Camera.NoiseStdDev=.1;
    for(auto* W:{&A,&B}){W->M->AddSensor(UCameraSensorComponent::StaticClass(),C);W->Step();}auto* First=CastChecked<UCameraSensorComponent>(A.M->GetSensor(C.SensorId));auto* Second=CastChecked<UCameraSensorComponent>(B.M->GetSensor(C.SensorId));TArray<float> Values;Values.Init(4.5f,192);TArray<FColor> Colors;Colors.Init(FColor(124,170,203),192);FRgbdMeasurement X,Y;
    First->BuildRgbdFrame(Colors,Values,4000,X);Second->BuildRgbdFrame(Colors,Values,4000,Y);TestTrue(TEXT("Seeded RGBD reproduces all image/cloud bytes"),X.Color.Pixels==Y.Color.Pixels&&X.Depth.Pixels==Y.Depth.Pixels&&X.PointCloud.Data==Y.PointCloud.Data);
    C.Seed=23;C.SensorName=TEXT("renamed");A.M->ConfigureSensor(C.SensorId,C);A.Step();First->BuildRgbdFrame(Colors,Values,8000,X);Second->BuildRgbdFrame(Colors,Values,8000,Y);TestTrue(TEXT("RGBD ordinary edits preserve random continuity"),X.PointCloud.Data==Y.PointCloud.Data);B.M->ConfigureSensor(C.SensorId,C);B.Step();A.M->ResetSensor(C.SensorId);B.M->ResetSensor(C.SensorId);A.Step();B.Step();First->BuildRgbdFrame(Colors,Values,12000,X);Second->BuildRgbdFrame(Colors,Values,12000,Y);TestTrue(TEXT("RGBD reset adopts seed reproducibly"),X.PointCloud.Data==Y.PointCloud.Data);
    auto OutputEdit=C;OutputEdit.Camera.bPublishPointCloud=false;A.M->ConfigureSensor(C.SensorId,OutputEdit);A.Step();First->BuildRgbdFrame(Colors,Values,16000,X);Second->BuildRgbdFrame(Colors,Values,16000,Y);TestTrue(TEXT("Cloud output selection does not change image noise or consume extra random state"),!X.bHasPointCloud&&X.Color.Pixels==Y.Color.Pixels&&X.Depth.Pixels==Y.Depth.Pixels);
    auto Bad=C;Bad.Camera.ColorFormat=ECameraPixelFormat::Mono8;TestFalse(TEXT("RGBD does not silently ignore unsupported mono format"),A.M->ConfigureSensor(C.SensorId,Bad));Bad=C;Bad.Camera.bOverrideDepthNear=Bad.Camera.bOverrideDepthFar=true;Bad.Camera.DepthNearM=10;Bad.Camera.DepthFarM=1;TestFalse(TEXT("Inverted separate depth limits rejected"),A.M->ConfigureSensor(C.SensorId,Bad));Bad=C;Bad.Camera.RangeBackgroundSrgb.X=2;TestFalse(TEXT("Invalid range background rejected"),A.M->ConfigureSensor(C.SensorId,Bad));
    X=Y;TestFalse(TEXT("Unscheduled RGBD publication rejected"),First->PublishRgbdMeasurement(X));X.Depth.TimeUs++;TestFalse(TEXT("Mismatched capture times rejected"),First->PublishRgbdMeasurement(X));X.PointCloud.Data.Pop();TestFalse(TEXT("Malformed cloud bytes rejected"),X.PointCloud.Validate());TestFalse(TEXT("Mismatched input image sizes rejected"),First->BuildRgbdFrame({},Values,4,X));return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumRgbdBenchmark,"Xovium.Sensors.RgbdMultiVehicleGpu",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumRgbdBenchmark::RunTest(const FString&)
{
    if(GUsingNullRHI){AddInfo(TEXT("RGBD GPU benchmark requires rendered invocation."));return true;}
    FRgbdWorld W;auto* Wall=W.W->SpawnActor<AActor>();auto* Mesh=NewObject<UStaticMeshComponent>(Wall);Wall->SetRootComponent(Mesh);Mesh->RegisterComponent();Mesh->SetStaticMesh(LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube.Cube")));Mesh->SetWorldLocation(FVector(500,0,0));Mesh->SetWorldScale3D(FVector(1,20,20));TArray<USensorManagerComponent*> Managers{W.M};for(int32 V=1;V<4;++V){auto* A=W.W->SpawnActor<AActor>();auto* R=NewObject<USceneComponent>(A);A->SetRootComponent(R);R->RegisterComponent();auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();Managers.Add(M);}
    for(auto* M:Managers){auto C=XoviumSensors::Defaults(ESimSensorKind::RgbdCamera);C.SensorId=TEXT("shared-model-rgbd");C.ImageWidth=256;C.ImageHeight=192;C.UpdateRateHz=30;C.MinRangeM=.1;C.MaxRangeM=20;C.Camera.NoiseStdDev=.01;M->AddSensor(UCameraSensorComponent::StaticClass(),C);}
    int64 Frames=0,Clouds=0,Bytes=0,MaxLatency=0,Skipped=0;TSet<FGuid> Vehicles;auto* Bus=W.W->GetSubsystem<USensorWorldSubsystem>();auto A=Bus->OnNativeRgbdMeasurement.AddLambda([&](const FRgbdMeasurement& R){++Frames;Bytes+=R.Color.Pixels.Num()+R.Depth.Pixels.Num()+R.PointCloud.Data.Num();Vehicles.Add(R.VehicleId);MaxLatency=FMath::Max(MaxLatency,R.DeliveryTimeUs-R.TimeUs);Skipped=FMath::Max(Skipped,R.SkippedCaptures);});auto B=Bus->OnNativeOrganizedPointCloudMeasurement.AddLambda([&](const auto&){++Clouds;});
    const double Start=FPlatformTime::Seconds();for(int32 Step=0;Step<250;++Step){W.Step(true);FSensorPhysicsState S;S.TimeUs=W.Time;for(int32 I=1;I<Managers.Num();++I)Managers[I]->SubmitPhysicsState(S);}const double Elapsed=FPlatformTime::Seconds()-Start;
    TestTrue(TEXT("Four complete 30Hz RGBD streams, one frame in flight"),Frames>=112&&Frames<=120);TestEqual(TEXT("Cloud bus shares every complete RGBD frame"),Clouds,Frames);TestEqual(TEXT("Four distinct routes with the same model sensor ID"),Vehicles.Num(),4);TestEqual(TEXT("Complete RGB/depth/XYZRGB payload bytes"),Bytes,Frames*256*192*23);TestTrue(TEXT("RGBD latency within two due intervals"),MaxLatency<=68000);
    auto J=MakeShared<FJsonObject>();J->SetNumberField(TEXT("vehicles"),4);J->SetNumberField(TEXT("rgbd_sensors_per_vehicle"),1);J->SetNumberField(TEXT("width"),256);J->SetNumberField(TEXT("height"),192);J->SetNumberField(TEXT("rate_hz"),30);J->SetNumberField(TEXT("frames"),Frames);J->SetNumberField(TEXT("clouds"),Clouds);J->SetNumberField(TEXT("bytes"),Bytes);J->SetNumberField(TEXT("elapsed_seconds"),Elapsed);J->SetNumberField(TEXT("max_capture_delivery_latency_us"),MaxLatency);J->SetNumberField(TEXT("max_skipped_captures"),Skipped);J->SetStringField(TEXT("gpu"),GRHIAdapterName);J->SetStringField(TEXT("scope"),TEXT("Four vehicle managers and four synchronized RGBD sensors (eight actual scene captures), calibrated organized clouds, coupled shader noise and typed publication. One simulated second. Includes test-only GPU waits at each physics boundary; excludes physics/PX4 advancement. Production readback is asynchronous."));FString Json;FJsonSerializer::Serialize(J,TJsonWriterFactory<>::Create(&Json));const auto Dir=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorBenchmarks"));IFileManager::Get().MakeDirectory(*Dir,true);FFileHelper::SaveStringToFile(Json,*FPaths::Combine(Dir,TEXT("rgbd-gpu.json")));AddInfo(FString::Printf(TEXT("RGBD GPU: %lld frames, %lld bytes, %.4fs"),Frames,Bytes,Elapsed));Bus->OnNativeRgbdMeasurement.Remove(A);Bus->OnNativeOrganizedPointCloudMeasurement.Remove(B);return true;
}
#endif
