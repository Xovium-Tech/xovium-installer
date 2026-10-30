#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "OpticalTactileSensorComponent.h"
#include "SensorManagerComponent.h"
#include "SensorSdfLibrary.h"
#include "SensorWorldSubsystem.h"
#include "SensorDefinition.h"
#include "Engine/World.h"
#include "Engine/StaticMesh.h"
#include "Components/StaticMeshComponent.h"
#include "GameFramework/Actor.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/JsonSerializer.h"
#include "HAL/PlatformTime.h"
#include "HAL/FileManager.h"
#include "RHI.h"
#include "RHICommandList.h"
#include "RenderingThread.h"
#include <limits>

namespace
{
struct FTactileWorld
{
    UWorld* World;USensorManagerComponent* Manager;int64 Time=0;
    FTactileWorld()
    {
        const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
        World=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);
        auto* Vehicle=World->SpawnActor<AActor>();auto* Root=NewObject<USceneComponent>(Vehicle);Vehicle->SetRootComponent(Root);Root->RegisterComponent();
        Manager=NewObject<USensorManagerComponent>(Vehicle);Vehicle->AddInstanceComponent(Manager);Manager->RegisterComponent();
    }
    void Step(bool FinishGpu=false)
    {
        World->SendAllEndOfFrameUpdates();
        if(FinishGpu&&!GUsingNullRHI){ENQUEUE_RENDER_COMMAND(TactileTestWait)([](FRHICommandListImmediate& R){R.SubmitAndBlockUntilGPUIdle();});FlushRenderingCommands();}
        FSensorPhysicsState S;S.TimeUs=(Time+=4000);Manager->SubmitPhysicsState(S);
    }
    ~FTactileWorld(){World->DestroyWorld(false);FlushRenderingCommands();}
};
TArray<FVector> FlatCloud(int32 W,int32 H,double Depth=.1)
{
    TArray<FVector> P;for(int32 Y=0;Y<H;++Y)for(int32 X=0;X<W;++X)P.Add(FVector(Depth,(X-W/2)*.01,(Y-H/2)*.01));return P;
}
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumTactileGazebo,"Xovium.Sensors.OpticalTactileGazeboComparison",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumTactileGazebo::RunTest(const FString&)
{
    FString Text;TSharedPtr<FJsonObject> J;FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/gazebo-optical-tactile-reference.json")));FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),J);
    if(!TestTrue(TEXT("Actual upstream optical tactile image fixture"),J.IsValid()))return false;
    auto* Sensor=NewObject<UOpticalTactileSensorComponent>();auto& C=Sensor->Configuration;C=XoviumSensors::Defaults(ESimSensorKind::OpticalTactile);C.OpticalTactile.SensorSizeM=FVector(.5,.2,.2);
    for(const auto& Case:J->GetArrayField(TEXT("cases")))
    {
        const auto A=Case->AsObject();const auto Mode=A->GetStringField(TEXT("mode"));const bool Rendered=Mode.StartsWith(TEXT("rendered_"));
        C.OpticalTactile.SensorSizeM=Rendered?FVector(1,20,20):FVector(.5,.2,.2);C.OpticalTactile.CameraOffsetM=Rendered?(Mode==TEXT("rendered_moved")?3:4):.02;C.ImageWidth=A->GetIntegerField(TEXT("width"));C.ImageHeight=A->GetIntegerField(TEXT("height"));C.OpticalTactile.PixelStride=A->GetIntegerField(TEXT("stride"));
        FSensorSdfImportOptions O;O.OpticalTactileSizeM=C.OpticalTactile.SensorSizeM;
        O.OpticalTactileDepthSensor=FString::Printf(TEXT("<sensor name='depth' type='depth_camera'><update_rate>30</update_rate><pose>%.17g 0 0 0 0 0</pose><camera><image><width>%d</width><height>%d</height></image></camera></sensor>"),-C.OpticalTactile.CameraOffsetM,C.ImageWidth,C.ImageHeight);
        TArray<FSensorSdfDiagnostic> D;const FString Xml=FString::Printf(TEXT("<plugin name='gz::sim::systems::OpticalTactilePlugin' filename='gz-sim-opticaltactileplugin-system'><visualization_resolution>%d</visualization_resolution></plugin>"),C.OpticalTactile.PixelStride);
        if(!TestTrue(TEXT("Import actual tactile scene parameters"),USensorSdfLibrary::ParseSensor(Xml,O,C,D)))continue;
        const auto& Raw=A->GetArrayField(TEXT("points_flu"));const auto& Normals=A->GetArrayField(TEXT("normals_flu"));TArray<FVector> P;
        const auto Number=[&](int32 I){return Raw[I]->IsNull()?std::numeric_limits<double>::infinity():Raw[I]->AsNumber();};
        for(int32 I=0;I<Raw.Num();I+=3)P.Add(FVector(Number(I),-Number(I+1),-Number(I+2)));
        FOpticalTactileMeasurement M;TestTrue(TEXT("Calculate organized tactile image"),Sensor->CalculateOpticalTactile(P,4000,M));TestTrue(TEXT("Output shape and validity mask consistent"),M.Validate());
        int32 Compared=0,UpstreamInvalid=0;
        for(int32 I=0;I<M.ValidPixels.Num();++I)
        {
            const bool Finite=!Normals[I*3]->IsNull()&&!Normals[I*3+1]->IsNull()&&!Normals[I*3+2]->IsNull();
            if(!Finite){++UpstreamInvalid;TestEqual(TEXT("Upstream invalid pixel is explicit mask zero"),M.ValidPixels[I],uint8(0));continue;}
            const FVector N(Normals[I*3]->AsNumber(),-Normals[I*3+1]->AsNumber(),-Normals[I*3+2]->AsNumber());
            if(!M.ValidPixels[I]){if(Mode!=TEXT("hole"))TestTrue(TEXT("Unmeasured pixels remain zero"),N.IsNearlyZero());continue;}
            TestTrue(TEXT("FRD normal agrees with actual Gazebo float algorithm to 3e-6"),N.Equals(M.NormalsFrd[I],3.e-6));++Compared;
        }
        if(Mode==TEXT("outside")||Mode==TEXT("rendered_empty"))TestEqual(TEXT("Outside volume yields no normals"),M.ValidPixelCount,0);else TestTrue(TEXT("Valid normals compared"),Compared>0);
        if(Mode==TEXT("hole")){const int32 Centre=3*C.ImageWidth+4;TestEqual(TEXT("UE additionally rejects invalid central location"),M.ValidPixels[Centre],uint8(0));}
        TestFalse(TEXT("Pinned upstream omits capture timestamp"),A->GetBoolField(TEXT("has_stamp")));TestEqual(TEXT("Upstream publishes three floats despite R_FLOAT32 label"),A->GetIntegerField(TEXT("step")),C.ImageWidth*12);
        AddInfo(FString::Printf(TEXT("%s: compared=%d upstream invalid=%d"),*Mode,Compared,UpstreamInvalid));
    }
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumTactileMath,"Xovium.Sensors.OpticalTactileNoiseAndValidation",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumTactileMath::RunTest(const FString&)
{
    FTactileWorld W;auto C=XoviumSensors::Defaults(ESimSensorKind::OpticalTactile);C.SensorId=TEXT("tactile-seeded");C.ImageWidth=9;C.ImageHeight=7;C.MaxRangeM=2;C.OpticalTactile.SensorSizeM=FVector(.5,.2,.2);C.OpticalTactile.DepthNoiseStdDevM=.001;
    W.Manager->AddSensor(UOpticalTactileSensorComponent::StaticClass(),C);W.Step();auto* A=CastChecked<UOpticalTactileSensorComponent>(W.Manager->GetSensor(C.SensorId));
    FTactileWorld W2;W2.Manager->AddSensor(UOpticalTactileSensorComponent::StaticClass(),C);W2.Step();auto* B=CastChecked<UOpticalTactileSensorComponent>(W2.Manager->GetSensor(C.SensorId));
    TArray<double> Noise;Noise.Init(.1,12000);auto Same=Noise;A->ApplyTactileDepthNoise(Noise);B->ApplyTactileDepthNoise(Same);TestTrue(TEXT("Identical seeds and IDs reproduce depth noise across vehicles"),Noise==Same);
    double Sum=0,Square=0;for(double V:Noise){Sum+=V-.1;Square+=FMath::Square(V-.1);}TestTrue(TEXT("Depth noise mean"),FMath::Abs(Sum/Noise.Num())<.00004);TestTrue(TEXT("Depth noise variance"),FMath::Abs(Square/Noise.Num()-1.e-6)<.06e-6);
    auto Edit=C;Edit.SensorName=TEXT("renamed");Edit.Seed=44;W.Manager->ConfigureSensor(C.SensorId,Edit);W.Step();Noise.Init(.1,63);Same=Noise;A->ApplyTactileDepthNoise(Noise);B->ApplyTactileDepthNoise(Same);TestTrue(TEXT("Configuration edit preserves RNG stream until reset"),Noise==Same);
    auto Bad=Edit;Bad.OpticalTactile.PixelStride=0;TestFalse(TEXT("Zero stride rejected atomically"),W.Manager->ConfigureSensor(C.SensorId,Bad));Bad=Edit;Bad.ImageWidth=2;TestFalse(TEXT("No interior pixels rejected"),W.Manager->ConfigureSensor(C.SensorId,Bad));Bad=Edit;Bad.UpdateRateHz=61;TestFalse(TEXT("Above camera resource limit rejected"),W.Manager->ConfigureSensor(C.SensorId,Bad));
    TArray<FVector> Points;TArray<double> Depth;Depth.Init(.1,63);TestTrue(TEXT("Pinhole metric reconstruction"),A->ReconstructDepthPoints(Depth,Points));TestTrue(TEXT("Centre principal ray forward"),Points[31].Equals(FVector(.1,0,0),1.e-12));
    Depth[31]=std::numeric_limits<double>::infinity();A->ReconstructDepthPoints(Depth,Points);FOpticalTactileMeasurement M;A->CalculateOpticalTactile(Points,4,M);TestTrue(TEXT("Infinity safely masked in public image"),M.Validate()&&M.ValidPixels[31]==0);Points=FlatCloud(9,7);Points[32]=Points[30];A->CalculateOpticalTactile(Points,4,M);TestEqual(TEXT("Degenerate derivative safely masked"),M.ValidPixels[31],uint8(0));
    TestFalse(TEXT("Unscheduled publication rejected"),A->PublishOpticalTactileMeasurement(M));
    W.Manager->SetProfileIdentity(TEXT("tactile-test"),0);TestTrue(TEXT("Complete tactile profile saved"),W.Manager->SaveSensorConfiguration());W.Manager->RemoveSensor(C.SensorId);W.Step();TestTrue(TEXT("Tactile profile reload"),W.Manager->LoadSensorConfiguration());W.Step();TestEqual(TEXT("Profile retains depth noise"),W.Manager->GetSensor(C.SensorId)->Configuration.OpticalTactile.DepthNoiseStdDevM,.001);IFileManager::Get().Delete(*W.Manager->GetProfilePath());
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumTactileCapture,"Xovium.Sensors.OpticalTactileGpuLifecycle",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumTactileCapture::RunTest(const FString&)
{
    FTactileWorld W;auto* Wall=W.World->SpawnActor<AActor>();auto* Mesh=NewObject<UStaticMeshComponent>(Wall);Wall->SetRootComponent(Mesh);Mesh->RegisterComponent();Mesh->SetStaticMesh(LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube.Cube")));Mesh->SetWorldLocation(FVector(500,0,0));Mesh->SetWorldScale3D(FVector(1,10,10));
    auto C=XoviumSensors::Defaults(ESimSensorKind::OpticalTactile);C.SensorId=TEXT("tactile-gpu");C.ImageWidth=C.ImageHeight=32;C.MinRangeM=.01;C.MaxRangeM=20;C.OpticalTactile.CameraOffsetM=4;C.OpticalTactile.SensorSizeM=FVector(1,20,20);
    auto* Definition=LoadObject<USensorDefinition>(nullptr,TEXT("/XoviumSensors/DA_GenericOpticalTactile.DA_GenericOpticalTactile"));TestNotNull(TEXT("Shipped optical tactile definition and Blueprint"),Definition);
    W.Manager->AddSensor(Definition?Definition->SensorClass.Get():UOpticalTactileSensorComponent::StaticClass(),C);W.Step(true);auto* Sensor=CastChecked<UOpticalTactileSensorComponent>(W.Manager->GetSensor(C.SensorId));
    if(GUsingNullRHI){TestEqual(TEXT("Headless does not fabricate tactile images"),Sensor->GetSensorStatus().SampleCount,int64(0));TestFalse(TEXT("GPU requirement diagnostic"),Sensor->GetSensorStatus().Diagnostic.IsEmpty());return true;}
    FString ReferenceText;TSharedPtr<FJsonObject> Reference;FFileHelper::LoadFileToString(ReferenceText,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/gazebo-optical-tactile-reference.json")));FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(ReferenceText),Reference);
    auto CompareRendered=[&](const TCHAR* Name,const FOpticalTactileMeasurement& Packet,int32 Pixel)
    {
        bool Found=false;if(Reference)for(const auto& Entry:Reference->GetArrayField(TEXT("cases")))
        {
            const auto J=Entry->AsObject();if(J->GetStringField(TEXT("mode"))!=Name)continue;Found=true;const auto& P=J->GetArrayField(TEXT("points_flu"));const auto& N=J->GetArrayField(TEXT("normals_flu"));const int32 I=(16*32+16)*3;
            TestTrue(TEXT("Rendered metric depth agrees with actual Ogre2 within 3cm pixel-centre tolerance"),FMath::Abs(Packet.PointsFrdM[Pixel].X-P[I]->AsNumber())<.03);
            TestTrue(TEXT("Rendered normals agree with actual Gazebo within 0.003 per axis"),Packet.NormalsFrd[Pixel].Equals(FVector(N[I]->AsNumber(),-N[I+1]->AsNumber(),-N[I+2]->AsNumber()),.003));
        }
        TestTrue(FString(TEXT("Actual rendered reference found: "))+Name,Found);
    };
    auto Pump=[&](int32 N){for(int32 I=0;I<N;++I)W.Step(true);};Pump(30);auto Status=Sensor->GetSensorStatus();auto M=Status.LastOpticalTactile;const int32 Centre=16*32+16;
    TestTrue(TEXT("Async GPU frames published through existing scheduler"),Status.SampleCount>=2);if(!TestTrue(TEXT("Real GPU image interior is valid"),M.ValidPixels.IsValidIndex(Centre)&&M.ValidPixels[Centre]))return false;
    TestTrue(TEXT("Actual wall metric point at 4.5m"),FMath::Abs(M.PointsFrdM[Centre].X-4.5)<.03);TestTrue(TEXT("Actual wall normal faces camera"),M.NormalsFrd[Centre].Equals(FVector(-1,0,0),.002));TestTrue(TEXT("Capture boundary retained across asynchronous delivery"),M.TimeUs%4000==0&&M.TimeUs<M.DeliveryTimeUs&&Status.LastTimeUs==M.TimeUs);
    CompareRendered(TEXT("rendered_flat"),M,Centre);
    const auto Saved=M;W.Manager->EnableSensor(C.SensorId,false);Pump(20);TestEqual(TEXT("Disabled sensor stops publishing"),Sensor->GetSensorStatus().SampleCount,Status.SampleCount);W.Manager->EnableSensor(C.SensorId,true);Pump(30);TestTrue(TEXT("Re-enable produces fresh capture"),Sensor->GetSensorStatus().LastTimeUs>Saved.TimeUs);
    C.PositionFluM=FVector(1,0,0);C.OpticalTactile.CameraOffsetM=3;W.Manager->ConfigureSensor(C.SensorId,C);Pump(30);M=Sensor->GetSensorStatus().LastOpticalTactile;TestTrue(TEXT("Moved camera sees closer surface"),FMath::Abs(M.PointsFrdM[Centre].X-3.5)<.03);TestTrue(TEXT("Previous image owns immutable CPU data"),FMath::Abs(Saved.PointsFrdM[Centre].X-4.5)<.03);
    CompareRendered(TEXT("rendered_moved"),M,Centre);
    C.PositionFluM=FVector::ZeroVector;C.OpticalTactile.CameraOffsetM=4;Mesh->SetWorldRotation(FRotator(0,20,0));W.Manager->ConfigureSensor(C.SensorId,C);Pump(30);M=Sensor->GetSensorStatus().LastOpticalTactile;TestTrue(TEXT("Tilted rendered plane has correct FRD normal"),M.NormalsFrd[Centre].Equals(FVector(-FMath::Cos(UE_DOUBLE_PI/9),-FMath::Sin(UE_DOUBLE_PI/9),0),.003));
    CompareRendered(TEXT("rendered_tilted"),M,Centre);
    C.ImageWidth=16;C.ImageHeight=24;C.RotationFluRad.Z=-UE_DOUBLE_PI/2;Mesh->SetWorldRotation(FRotator(0,90,0));Mesh->SetWorldLocation(FVector(0,500,0));W.Manager->ConfigureSensor(C.SensorId,C);Pump(30);M=Sensor->GetSensorStatus().LastOpticalTactile;TestTrue(TEXT("Runtime resize and rotated mount"),M.Width==16&&M.Height==24&&M.ValidPixelCount>0&&FMath::Abs(M.PointsFrdM[12*16+8].X-4.5)<.03);
    CompareRendered(TEXT("rendered_rotated"),M,12*16+8);
    Mesh->SetVisibility(false);Pump(30);TestEqual(TEXT("No visible surface yields valid empty normal image"),Sensor->GetSensorStatus().LastOpticalTactile.ValidPixelCount,0);
    auto* Bus=W.World->GetSubsystem<USensorWorldSubsystem>();int32 Calls=0;auto Handle=Bus->OnNativeOpticalTactileMeasurement.AddLambda([&](const auto& Packet){++Calls;W.Manager->RemoveSensor(Packet.SensorId);});Pump(30);TestEqual(TEXT("Removal from callback cancels future publication"),Calls,1);TestNull(TEXT("Sensor destroyed at boundary"),W.Manager->GetSensor(C.SensorId));Bus->OnNativeOpticalTactileMeasurement.Remove(Handle);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumTactileBenchmark,"Xovium.Sensors.OpticalTactileMultiVehicleGpu",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumTactileBenchmark::RunTest(const FString&)
{
    if(GUsingNullRHI){AddInfo(TEXT("GPU benchmark requires rendered test invocation; no GPU result recorded under null RHI."));return true;}
    FTactileWorld W;auto* Wall=W.World->SpawnActor<AActor>();auto* Mesh=NewObject<UStaticMeshComponent>(Wall);Wall->SetRootComponent(Mesh);Mesh->RegisterComponent();Mesh->SetStaticMesh(LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube.Cube")));Mesh->SetWorldLocation(FVector(500,0,0));Mesh->SetWorldScale3D(FVector(1,10,10));
    TArray<USensorManagerComponent*> Managers{W.Manager};for(int32 V=1;V<4;++V){auto* A=W.World->SpawnActor<AActor>();auto* R=NewObject<USceneComponent>(A);A->SetRootComponent(R);R->RegisterComponent();auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();Managers.Add(M);}
    auto C=XoviumSensors::Defaults(ESimSensorKind::OpticalTactile);C.MinRangeM=.01;C.MaxRangeM=20;C.OpticalTactile.CameraOffsetM=4;C.OpticalTactile.SensorSizeM=FVector(1,20,20);
    for(auto* Manager:Managers)for(int32 I=0;I<2;++I){C.SensorId=FString::Printf(TEXT("same-model-id-%d"),I);Manager->AddSensor(UOpticalTactileSensorComponent::StaticClass(),C);}
    int64 Packets=0,Pixels=0;TSet<FGuid> Vehicles;int64 MaxLatencyUs=0;auto* Bus=W.World->GetSubsystem<USensorWorldSubsystem>();auto Handle=Bus->OnNativeOpticalTactileMeasurement.AddLambda([&](const auto& M){++Packets;Pixels+=M.ValidPixelCount;Vehicles.Add(M.VehicleId);MaxLatencyUs=FMath::Max(MaxLatencyUs,M.DeliveryTimeUs-M.TimeUs);});
    const double Start=FPlatformTime::Seconds();for(int32 Step=0;Step<250;++Step){W.Step(true);FSensorPhysicsState S;S.TimeUs=W.Time;for(int32 I=1;I<Managers.Num();++I)Managers[I]->SubmitPhysicsState(S);}const double Elapsed=FPlatformTime::Seconds()-Start;
    TestTrue(TEXT("Eight actual streams at 30Hz, one-frame pipeline latency"),Packets>=224&&Packets<=240);TestEqual(TEXT("Same model IDs route to four vehicle identities"),Vehicles.Num(),4);TestEqual(TEXT("Every packet has dense 62x62 valid interior"),Pixels,Packets*62*62);TestTrue(TEXT("Pipeline delivery within two due intervals"),MaxLatencyUs<=68000);
    auto Result=MakeShared<FJsonObject>();Result->SetNumberField(TEXT("vehicles"),4);Result->SetNumberField(TEXT("sensors_per_vehicle"),2);Result->SetNumberField(TEXT("rate_hz"),30);Result->SetNumberField(TEXT("width"),64);Result->SetNumberField(TEXT("height"),64);Result->SetNumberField(TEXT("packets"),Packets);Result->SetNumberField(TEXT("valid_pixels"),Pixels);Result->SetNumberField(TEXT("elapsed_seconds"),Elapsed);Result->SetNumberField(TEXT("max_capture_delivery_latency_us"),MaxLatencyUs);Result->SetStringField(TEXT("gpu"),GRHIAdapterName);Result->SetStringField(TEXT("scope"),TEXT("One scene, four vehicle managers, eight real R32F GPU capture/readback/normal/bus streams. Test synchronizes GPU at each physics boundary for deterministic accounting; includes those waits, excludes physics advancement and PX4. Production readback never waits for GPU idle."));
    FString Json;FJsonSerializer::Serialize(Result,TJsonWriterFactory<>::Create(&Json));const auto Dir=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorBenchmarks"));IFileManager::Get().MakeDirectory(*Dir,true);FFileHelper::SaveStringToFile(Json,*FPaths::Combine(Dir,TEXT("optical-tactile-gpu.json")));AddInfo(FString::Printf(TEXT("Tactile GPU: %lld packets, %.4fs, max latency %lld us"),Packets,Elapsed,MaxLatencyUs));
    Bus->OnNativeOpticalTactileMeasurement.Remove(Handle);return true;
}
#endif
