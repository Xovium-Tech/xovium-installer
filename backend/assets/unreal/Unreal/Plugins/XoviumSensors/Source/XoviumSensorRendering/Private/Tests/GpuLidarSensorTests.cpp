#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "GpuLidarSensorComponent.h"
#include "SensorManagerComponent.h"
#include "SensorWorldSubsystem.h"
#include "SensorDefinition.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "Engine/TextureRenderTarget2D.h"
#include "GameFramework/Actor.h"
#include "ProceduralMeshComponent.h"
#include "Materials/Material.h"
#include "Materials/MaterialExpressionConstant3Vector.h"
#include "Components/SceneCaptureComponent2D.h"
#include "MaterialShared.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"
#include "Serialization/JsonSerializer.h"
#include "RHI.h"
#include "RHICommandList.h"
#include "RenderingThread.h"
#include <limits>
#include <cmath>
namespace
{
TSharedPtr<FJsonObject> Load(const TCHAR* Name)
{
    FString Text;TSharedPtr<FJsonObject> J;FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData"),Name));FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),J);return J;
}
FVector Vec(const TArray<TSharedPtr<FJsonValue>>& A){return FVector(A[0]->AsNumber(),A[1]->AsNumber(),A[2]->AsNumber());}
FQuat Quat(const TArray<TSharedPtr<FJsonValue>>& A){return FQuat(A[3]->AsNumber(),A[4]->AsNumber(),A[5]->AsNumber(),A[6]->AsNumber()).GetNormalized();}
double Number(const TSharedPtr<FJsonValue>& V)
{return V->Type==EJson::Number?V->AsNumber():V->AsString()==TEXT("nan")?std::numeric_limits<double>::quiet_NaN():V->AsString()==TEXT("-inf")?-std::numeric_limits<double>::infinity():std::numeric_limits<double>::infinity();}
FSimSensorConfiguration Config(const TSharedPtr<FJsonObject>& J)
{
    auto C=XoviumSensors::Defaults(ESimSensorKind::GpuLidar);C.SensorId=TEXT("gpu");C.Lidar.FrameId=TEXT("gpu-lidar-frame");
    C.HorizontalSamples=J->GetIntegerField(TEXT("h"));C.VerticalSamples=J->GetIntegerField(TEXT("v"));C.HorizontalMinRad=J->GetNumberField(TEXT("hmin"));C.HorizontalMaxRad=J->GetNumberField(TEXT("hmax"));C.VerticalMinRad=J->GetNumberField(TEXT("vmin"));C.VerticalMaxRad=J->GetNumberField(TEXT("vmax"));C.MinRangeM=J->GetNumberField(TEXT("min"));C.MaxRangeM=J->GetNumberField(TEXT("max"));C.GpuLidar.VisibilityMask=int64(J->GetNumberField(TEXT("mask")));return C;
}
struct FGpuWorld
{
    UWorld* W;USensorManagerComponent* M;USensorWorldSubsystem* Bus;FSensorPhysicsState State;
    FGpuWorld()
    {
        const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
        W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);GEngine->CreateNewWorldContext(EWorldType::Game).SetCurrentWorld(W);
        M=AddManager();Bus=W->GetSubsystem<USensorWorldSubsystem>();
    }
    USensorManagerComponent* AddManager()
    {auto* A=W->SpawnActor<AActor>();auto* Root=NewObject<USceneComponent>(A);A->SetRootComponent(Root);Root->RegisterComponent();auto* Manager=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(Manager);Manager->RegisterComponent();return Manager;}
    UProceduralMeshComponent* Box(const TSharedPtr<FJsonObject>& Mesh)
    {
        auto* A=W->SpawnActor<AActor>();auto* P=NewObject<UProceduralMeshComponent>(A);A->SetRootComponent(P);A->AddInstanceComponent(P);
        TArray<FVector> Vertices,Normals;TArray<FVector2D> UV;TArray<int32> Indices;
        for(const auto& Value:Mesh->GetArrayField(TEXT("vertices_flu"))){const auto& V=Value->AsArray();Vertices.Add(FVector(V[0]->AsNumber(),-V[1]->AsNumber(),V[2]->AsNumber())*100);Normals.Add(FVector(V[3]->AsNumber(),-V[4]->AsNumber(),V[5]->AsNumber()));UV.Add(FVector2D(V[6]->AsNumber(),V[7]->AsNumber()));}
        for(const auto& I:Mesh->GetArrayField(TEXT("indices")))Indices.Add(I->AsNumber());
        P->CreateMeshSection(0,Vertices,Indices,Normals,UV,TArray<FColor>(),TArray<FProcMeshTangent>(),false);P->RegisterComponent();return P;
    }
    void Step()
    {
        W->SendAllEndOfFrameUpdates();if(!GUsingNullRHI){ENQUEUE_RENDER_COMMAND(GpuLidarTestWait)([](FRHICommandListImmediate& R){R.SubmitAndBlockUntilGPUIdle();});FlushRenderingCommands();}
        State.TimeUs+=4000;M->SubmitPhysicsState(State);
    }
    void Pump(int32 Count=30){for(int32 I=0;I<Count;++I)Step();}
    UGpuLidarSensorComponent* Sensor(){return Cast<UGpuLidarSensorComponent>(M->GetSensor(TEXT("gpu")));}
    ~FGpuWorld(){GEngine->DestroyWorldContext(W);W->DestroyWorld(false);FlushRenderingCommands();}
};
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FGpuLidarNumeric,"Xovium.Sensors.GpuLidarNumericNoise",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FGpuLidarNumeric::RunTest(const FString&)
{
    auto Reference=Load(TEXT("gazebo-gpu-lidar-reference.json"));if(!TestTrue(TEXT("Pinned source outputs"),Reference.IsValid()))return false;
    int32 Compared=0;
    for(const auto& Value:Reference->GetArrayField(TEXT("cases")))
    {
        const auto Case=Value->AsObject();if(Case->GetNumberField(TEXT("hres"))!=1||Case->GetNumberField(TEXT("vres"))!=1)continue;
        auto* Sensor=NewObject<UGpuLidarSensorComponent>();Sensor->Configuration=Config(Case);
        for(const auto& Item:Case->GetArrayField(TEXT("frames")))
        {
            auto Frame=Item->AsObject();FSensorPhysicsState State;State.TimeUs=int64(Frame->GetNumberField(TEXT("time_us")));const auto& Pose=Frame->GetArrayField(TEXT("pose_ned"));State.PositionNedM=Vec(Pose);State.BodyFrdToNed=Quat(Pose);
            const auto& Raw=Frame->GetArrayField(TEXT("raw"));TArray<float> Ranges,Retro;for(int32 I=0;I<Raw.Num();I+=3){Ranges.Add(Number(Raw[I]));Retro.Add(Number(Raw[I+1]));}
            FLidarMeasurement M;if(!TestTrue(TEXT("Actual raw source channels become native typed scan"),Sensor->BuildGpuLidarMeasurement(State,Ranges,Retro,M,false)))continue;
            TestTrue(TEXT("GPU scan validates and matches active configuration"),M.Validate()&&M.MatchesConfiguration(Sensor->Configuration));TestEqual(TEXT("Actual capture time retained"),M.TimeUs,State.TimeUs);
            for(int32 I=0;I<Ranges.Num();++I){TestTrue(TEXT("Raw range retained"),M.RangesM[I]==XoviumSensors::ClampGpuLidarRange(Ranges[I],M.MinRangeM,M.MaxRangeM));++Compared;}
            const auto Before=M.RangesM;TestFalse(TEXT("Malformed raw scan rejected"),Sensor->BuildGpuLidarMeasurement(State,{},Retro,M));TestTrue(TEXT("Rejection preserves output"),Before==M.RangesM);
        }
    }
    TestTrue(TEXT("Actual GPU scan conversion coverage"),Compared>60000);
    FGpuWorld A,B;auto C=XoviumSensors::Defaults(ESimSensorKind::GpuLidar);C.SensorId=TEXT("gpu");C.bEnabled=false;C.HorizontalSamples=3;C.VerticalSamples=1;C.HorizontalMinRad=-.1;C.HorizontalMaxRad=.1;C.NoiseStdDev=.1;
    for(auto* World:{&A,&B}){World->M->AddSensor(UGpuLidarSensorComponent::StaticClass(),C);World->Step();}
    const TArray<float> Ranges={5,std::numeric_limits<float>::infinity(),5},Retro={0,0,0};FLidarMeasurement X,Y;
    A.Sensor()->BuildGpuLidarMeasurement(A.State,Ranges,Retro,X);B.Sensor()->BuildGpuLidarMeasurement(B.State,Ranges,Retro,Y);TestTrue(TEXT("Identities/seeds reproduce across vehicles"),X.RangesM==Y.RangesM);
    C.Seed=123;A.M->ConfigureSensor(C.SensorId,C);A.Step();A.Sensor()->BuildGpuLidarMeasurement(A.State,Ranges,Retro,X);B.Sensor()->BuildGpuLidarMeasurement(B.State,Ranges,Retro,Y);TestTrue(TEXT("Edits preserve noise state until reset"),X.RangesM==Y.RangesM);
    B.M->ConfigureSensor(C.SensorId,C);B.Step();for(auto* World:{&A,&B}){World->M->ResetSensor(C.SensorId);World->Step();}
    A.Sensor()->BuildGpuLidarMeasurement(A.State,Ranges,Retro,X);B.Sensor()->BuildGpuLidarMeasurement(B.State,{5,5,5},Retro,Y);TestTrue(TEXT("Misses consume the GPU noise stream"),X.RangesM[0]==Y.RangesM[0]&&X.RangesM[2]==Y.RangesM[2]&&std::isinf(X.RangesM[1]));return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FGpuLidarNoiseStats,"Xovium.Sensors.GpuLidarGazeboNoiseStatistics",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FGpuLidarNoiseStats::RunTest(const FString&)
{
    const auto Reference=Load(TEXT("gazebo-gpu-lidar-reference.json"));if(!Reference)return false;
    TArray<TSharedPtr<FJsonValue>> Evidence;
    for(const auto& Value:Reference->GetArrayField(TEXT("cases")))
    {
        const auto Case=Value->AsObject();if(!Case->HasField(TEXT("noise_stats")))continue;
        const auto Name=Case->GetStringField(TEXT("mode"));const auto Expected=Case->GetObjectField(TEXT("noise_stats"));
        FGpuWorld W;auto C=Config(Case);C.bEnabled=false;FSensorNoiseConfiguration Noise;Noise.Type=ESensorNoiseType::Gaussian;
        if(Name==TEXT("gaussian")||Name==TEXT("noise_empty")){Noise.Mean=.03;Noise.StdDev=.1;}
        else if(Name==TEXT("clamped_noise"))Noise.StdDev=5;
        else if(Name==TEXT("bias")){Noise.BiasMean=.4;Noise.StdDev=.1;}
        else if(Name==TEXT("bias_stddev_only"))Noise.BiasStdDev=.2;
        else if(Name==TEXT("dynamic_zero_dt")){Noise.DynamicBiasStdDev=.1;Noise.DynamicBiasCorrelationTime=10;}
        C.NoiseModels.Add(TEXT("range"),Noise);W.M->AddSensor(UGpuLidarSensorComponent::StaticClass(),C);W.Step();
        TArray<float> Raw,Retro;const auto Frame=Case->GetArrayField(TEXT("frames"))[0]->AsObject();const auto& Channels=Frame->GetArrayField(TEXT("raw"));
        for(int32 I=0;I<Channels.Num();I+=3){Raw.Add(Number(Channels[I]));Retro.Add(Number(Channels[I+1]));}
        double Sum=0,Sum2=0;int32 Count=0,Invalid=0,AtMin=0,AtMax=0;
        for(int32 F=0;F<Expected->GetIntegerField(TEXT("frames"));++F)
        {
            FLidarMeasurement M;if(!W.Sensor()->BuildGpuLidarMeasurement(W.State,Raw,Retro,M))return false;
            for(int32 I=0;I<Raw.Num();++I)
            {
                if(!FMath::IsFinite(M.RangesM[I])){++Invalid;continue;}
                const double Delta=M.RangesM[I]-Raw[I];Sum+=Delta;Sum2+=Delta*Delta;++Count;
                AtMin+=M.RangesM[I]<=C.MinRangeM+1.e-6;AtMax+=M.RangesM[I]>=C.MaxRangeM-1.e-6;
            }
        }
        const double Mean=Count?Sum/Count:0,Variance=Count?Sum2/Count-Mean*Mean:0;
        const double SourceMean=Expected->GetNumberField(TEXT("delta_mean")),SourceVariance=Expected->GetNumberField(TEXT("delta_variance"));
        const bool Clamped=Name==TEXT("clamped_noise"),SignedBias=Name==TEXT("bias");
        TestEqual(Name+TEXT(" source finite count"),Count,Expected->GetIntegerField(TEXT("finite_samples")));
        TestEqual(Name+TEXT(" source invalid count"),Invalid,Expected->GetIntegerField(TEXT("invalid_samples")));
        TestTrue(Name+TEXT(" range delta distribution mean"),FMath::Abs((SignedBias?FMath::Abs(Mean):Mean)-SourceMean)<(Clamped?.15:.005));
        TestTrue(Name+TEXT(" range delta distribution variance"),FMath::Abs(Variance-SourceVariance)<(Clamped?1.:.0007));
        if(Clamped){TestTrue(TEXT("Minimum clamp frequency"),FMath::Abs(AtMin-Expected->GetIntegerField(TEXT("at_min")))<300);TestTrue(TEXT("Maximum clamp frequency"),FMath::Abs(AtMax-Expected->GetIntegerField(TEXT("at_max")))<300);}
        if(Name==TEXT("bias_stddev_only")||Name==TEXT("dynamic_zero_dt"))TestTrue(TEXT("Inactive bias or zero-dt drift leaves raw source ranges exact"),Mean==0&&Variance==0);
        auto Row=MakeShared<FJsonObject>();Row->SetStringField(TEXT("case"),Name);Row->SetNumberField(TEXT("samples"),Count);Row->SetNumberField(TEXT("invalid"),Invalid);Row->SetNumberField(TEXT("delta_mean"),Mean);Row->SetNumberField(TEXT("delta_variance"),Variance);Row->SetNumberField(TEXT("at_min"),AtMin);Row->SetNumberField(TEXT("at_max"),AtMax);Evidence.Add(MakeShared<FJsonValueObject>(Row));
    }
    auto Report=MakeShared<FJsonObject>();Report->SetArrayField(TEXT("cases"),Evidence);FString Text;FJsonSerializer::Serialize(Report,TJsonWriterFactory<>::Create(&Text));
    const auto Dir=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorBenchmarks"));IFileManager::Get().MakeDirectory(*Dir,true);FFileHelper::SaveStringToFile(Text,*FPaths::Combine(Dir,TEXT("gpu-lidar-native-noise-comparison.json")));
    TestEqual(TEXT("All actual-source noise cases"),Evidence.Num(),6);return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FGpuLidarRendered,"Xovium.Sensors.GpuLidarGazeboRendered",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FGpuLidarRendered::RunTest(const FString&)
{
    if(GUsingNullRHI)
    {FGpuWorld W;auto C=XoviumSensors::Defaults(ESimSensorKind::GpuLidar);C.SensorId=TEXT("gpu");W.M->AddSensor(W.M->ClassForKind(C.Kind),C);W.Pump();TestTrue(TEXT("Headless reports unavailable GPU instead of invented returns"),W.Sensor()&&W.Sensor()->GetNativeSensorStatus().SampleCount==0&&W.Sensor()->GetNativeSensorStatus().Diagnostic.Contains(TEXT("headless")));return true;}
    auto Reference=Load(TEXT("gazebo-gpu-lidar-reference.json")),Mesh=Load(TEXT("gazebo-thermal-box-mesh.json"));if(!Reference||!Mesh)return false;
    auto* Material=LoadObject<UMaterial>(nullptr,TEXT("/XoviumSensors/M_SensorLidarSurface.M_SensorLidarSurface"));if(!TestNotNull(TEXT("Authored native LiDAR material"),Material))return false;
#if WITH_EDITOR
    Material->ForceRecompileForRendering();Material->GetMaterialResource(GMaxRHIFeatureLevel)->FinishCompilation();FlushRenderingCommands();
#endif
    int32 Frames=0,Total=0,Bad=0;double Worst=0;TArray<TSharedPtr<FJsonValue>> Evidence;
    for(const auto& Value:Reference->GetArrayField(TEXT("cases")))
    {
        const auto Case=Value->AsObject();const auto Name=Case->GetStringField(TEXT("mode"));if(Case->HasField(TEXT("noise_stats"))||Case->GetNumberField(TEXT("hres"))!=1||Case->GetNumberField(TEXT("vres"))!=1||Name==TEXT("unsupported_quantized"))continue;
        FGpuWorld W;TArray<UProceduralMeshComponent*> Boxes;TArray<UMaterialInterface*> Originals;const auto C=Config(Case);int32 F=0;
        for(const auto& Item:Case->GetArrayField(TEXT("frames")))
        {
            auto Frame=Item->AsObject();const auto& Objects=Frame->GetArrayField(TEXT("objects"));
            while(Boxes.Num()<Objects.Num()){auto* Box=W.Box(Mesh);Boxes.Add(Box);Originals.Add(Box->GetMaterial(0));}
            for(int32 I=0;I<Objects.Num();++I)
            {
                auto O=Objects[I]->AsObject();const auto& Pose=O->GetArrayField(TEXT("pose_ned"));auto* P=Boxes[I];P->SetWorldLocationAndRotation(XoviumSensors::NedToUnreal(Vec(Pose)),XoviumSensors::UnrealRotationToNed(Quat(Pose)));P->SetWorldScale3D(Vec(O->GetArrayField(TEXT("size"))));P->SetVisibility(O->GetBoolField(TEXT("visible")));
                FSensorLidarSurfaceConfiguration Surface;Surface.SourceId=FString::FromInt(I);Surface.LaserRetro=O->GetNumberField(TEXT("retro"));Surface.VisibilityMask=int64(O->GetNumberField(TEXT("mask")));TestTrue(TEXT("Authored surface queued"),W.Bus->SetLidarSurface(P->GetOwner(),Surface));
            }
            const auto& Pose=Frame->GetArrayField(TEXT("pose_ned"));W.State.PositionNedM=Vec(Pose);W.State.BodyFrdToNed=Quat(Pose);
            if(F++==0)W.M->AddSensor(UGpuLidarSensorComponent::StaticClass(),C);else W.M->ConfigureSensor(C.SensorId,C);W.Pump();
            auto* Sensor=W.Sensor();if(!TestNotNull(Name+TEXT(" native component"),Sensor))continue;
            const auto& Status=Sensor->GetNativeSensorStatus();const auto& M=Status.LastLidar;
            if(!TestTrue(Name+TEXT(" captured actual GPU scan: ")+Status.Diagnostic,M.Validate()&&M.bGpuRendered))continue;
            TestTrue(TEXT("GPU pose captured before asynchronous delivery"),M.PositionNedM.Equals(W.State.PositionNedM,1.e-9)&&M.SensorFrdToNed.Equals(W.State.BodyFrdToNed,1.e-9));TestTrue(TEXT("Capture and delivery are real physics boundaries"),M.TimeUs%4000==0&&M.DeliveryTimeUs>=M.TimeUs&&M.DeliveryTimeUs<=W.State.TimeUs);
            const auto& Raw=Frame->GetArrayField(TEXT("raw"));int32 Wrong=0,RetroWrong=0;double MaxError=0;
            for(int32 I=0;I<M.RangesM.Num();++I)
            {
                const double Expected=Number(Raw[I*3]),Actual=M.RangesM[I];const bool Finite=FMath::IsFinite(Expected)&&FMath::IsFinite(Actual);
                const double Error=Finite?FMath::Abs(Actual-Expected):0;MaxError=FMath::Max(MaxError,Error);
                // Unlike the analytic oracle, this path includes float vertex
                // transforms, raster depth and UE's reciprocal reconstruction.
                // Bound that chain in projected depth units, then propagate
                // through z = near / depth, with a 0.2 mm cross-renderer raster
                // budget. Keep invalid classifications exact.
                const double Tolerance=FMath::Max(.0002,8.*FLT_EPSILON*Expected*Expected/(C.MinRangeM/FMath::Sqrt(3.)));
                if(Finite?Error>Tolerance:Actual!=Expected)++Wrong;
                if(FMath::Abs(M.Intensities[I]-Number(Raw[I*3+1]))>2000./65535+.0001)++RetroWrong;
                ++Total;
            }
            for(int32 I=0;I<Boxes.Num();++I)TestTrue(TEXT("Sensor pass restores visible scene materials exactly"),Boxes[I]->GetMaterial(0)==Originals[I]);
            TestEqual(Name+TEXT(" GPU range agreement"),Wrong,0);TestEqual(Name+TEXT(" GPU reflectivity agreement"),RetroWrong,0);Bad+=Wrong+RetroWrong;Worst=FMath::Max(Worst,MaxError);++Frames;
            auto Row=MakeShared<FJsonObject>();Row->SetStringField(TEXT("case"),Name);Row->SetNumberField(TEXT("frame"),F-1);Row->SetNumberField(TEXT("range_failures"),Wrong);Row->SetNumberField(TEXT("retro_failures"),RetroWrong);Row->SetNumberField(TEXT("maximum_finite_error_m"),MaxError);Evidence.Add(MakeShared<FJsonValueObject>(Row));
            if(F==1&&(Name==TEXT("wall")||Name==TEXT("rotated_mount")))
            {
                FSensorGpuLidarLookup Lookup;FString Error;Lookup.Configure(C,Error);TArray<TSharedPtr<FJsonValue>> Samples;
                for(int32 I=0;I<M.RangesM.Num();++I)if(FMath::IsFinite(M.RangesM[I])&&FMath::IsFinite(Number(Raw[I*3])))
                {
                    const auto Tap=Lookup.GetTaps()[I];const auto Ray=W.State.BodyFrdToNed.RotateVector(Tap.PixelDirectionFrd);
                    const double Analytic=(3.9-W.State.PositionNedM.X)/Ray.X;
                    auto S=MakeShared<FJsonObject>();S->SetNumberField(TEXT("ray"),I);S->SetNumberField(TEXT("native_m"),M.RangesM[I]);S->SetNumberField(TEXT("source_m"),Number(Raw[I*3]));S->SetNumberField(TEXT("analytic_m"),Analytic);S->SetNumberField(TEXT("axial_native_cm"),M.RangesM[I]/Tap.AxialToRadial*100);S->SetNumberField(TEXT("axial_analytic_cm"),Analytic/Tap.AxialToRadial*100);Samples.Add(MakeShared<FJsonValueObject>(S));
                }
                Row->SetArrayField(TEXT("depth_precision_samples"),Samples);
            }
        }
    }
    auto Report=MakeShared<FJsonObject>();Report->SetNumberField(TEXT("frames"),Frames);Report->SetNumberField(TEXT("rays"),Total);Report->SetNumberField(TEXT("failures"),Bad);Report->SetNumberField(TEXT("maximum_finite_range_error_m"),Worst);Report->SetArrayField(TEXT("cases"),Evidence);
    FString Text;FJsonSerializer::Serialize(Report,TJsonWriterFactory<>::Create(&Text));const auto Dir=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorBenchmarks"));IFileManager::Get().MakeDirectory(*Dir,true);FFileHelper::SaveStringToFile(Text,*FPaths::Combine(Dir,TEXT("gpu-lidar-native-render-comparison.json")));TestTrue(TEXT("Actual rendered multi-scene comparison"),Frames>=90);return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumGpuLidarLifecycle,"Xovium.Sensors.GpuLidarConfigurationLifecycle",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumGpuLidarLifecycle::RunTest(const FString&)
{
    FGpuWorld W;auto C=XoviumSensors::Defaults(ESimSensorKind::GpuLidar);C.SensorId=TEXT("gpu");C.bEnabled=false;C.GpuLidar.FaceSize=256;C.GpuLidar.VisibilityMask=7;
    auto* Definition=LoadObject<USensorDefinition>(nullptr,TEXT("/XoviumSensors/DA_GenericGpuLidar.DA_GenericGpuLidar"));if(!TestNotNull(TEXT("GPU Blueprint definition"),Definition))return false;
    W.M->AddSensor(Definition->SensorClass,C);W.Step();auto* Sensor=W.Sensor();if(!TestNotNull(TEXT("Blueprint derives from native GPU component"),Sensor))return false;
    TestTrue(TEXT("Authored Blueprint compiled"),Sensor->GetClass()->HasAnyClassFlags(CLASS_CompiledFromBlueprint));TestFalse(TEXT("No individual sensor Tick"),Sensor->PrimaryComponentTick.bCanEverTick);
    auto Bad=C;Bad.GpuLidar.FaceSize=129;TestFalse(TEXT("Invalid allocation rejects atomically"),W.M->ConfigureSensor(C.SensorId,Bad));Bad=C;Bad.GpuLidar.VisibilityMask=-1;TestFalse(TEXT("Negative mask rejects"),W.M->ConfigureSensor(C.SensorId,Bad));Bad=C;Bad.GpuLidar.VisibilityMask=4294967296LL;TestFalse(TEXT("Overflow mask rejects"),W.M->ConfigureSensor(C.SensorId,Bad));Bad=C;Bad.UpdateRateHz=61;TestFalse(TEXT("GPU rate cap explicit"),W.M->ConfigureSensor(C.SensorId,Bad));Bad=C;Bad.MinRangeM=0;TestFalse(TEXT("Zero projection near rejected"),W.M->ConfigureSensor(C.SensorId,Bad));
    W.M->SetProfileIdentity(TEXT("gpu-lidar-test-")+FGuid::NewGuid().ToString(),0);TestTrue(TEXT("Complete GPU profile saves"),W.M->SaveSensorConfiguration());TestTrue(TEXT("Complete GPU profile loads transactionally"),W.M->LoadSensorConfiguration());W.Step();Sensor=W.Sensor();TestTrue(TEXT("GPU profile retains Blueprint and masks"),Sensor&&Sensor->GetClass()->HasAnyClassFlags(CLASS_CompiledFromBlueprint)&&Sensor->Configuration.GpuLidar.FaceSize==256&&Sensor->Configuration.GpuLidar.VisibilityMask==7);
    FString Profile;FFileHelper::LoadFileToString(Profile,*W.M->GetProfilePath());
    TestTrue(TEXT("Profile duplicate-key regression prepared"),Profile.ReplaceInline(TEXT("\"faceSize\""),TEXT("\"FaceSize\":128,\"faceSize\""))>0);
    FFileHelper::SaveStringToFile(Profile,*W.M->GetProfilePath());TestFalse(TEXT("Duplicate profile keys reject before converter overwrite"),W.M->LoadSensorConfiguration());TestFalse(TEXT("Invalid profile queues no partial replacement"),W.M->HasPendingChanges());TestEqual(TEXT("Invalid profile preserves active configuration"),W.Sensor()->Configuration.GpuLidar.FaceSize,256);
    IFileManager::Get().Delete(*W.M->GetProfilePath());
    const auto Mesh=Load(TEXT("gazebo-thermal-box-mesh.json"));if(!Mesh)return false;auto* Box=W.Box(Mesh);Box->SetWorldLocation(FVector(400,0,0));
    FSensorLidarSurfaceConfiguration Surface;Surface.SourceId=TEXT("surface");Surface.LaserRetro=800;Surface.VisibilityMask=7;TestTrue(TEXT("Surface edit queues"),W.Bus->SetLidarSurface(Box->GetOwner(),Surface));TestTrue(TEXT("Surface edit waits for boundary"),W.Bus->GetLidarSurfaceSnapshot().IsEmpty());W.Step();TestEqual(TEXT("Surface visible at boundary"),W.Bus->GetLidarSurfaceSnapshot().Num(),1);
    auto Invalid=Surface;Invalid.LaserRetro=std::numeric_limits<double>::infinity();TestFalse(TEXT("Nonfinite surface rejected"),W.Bus->SetLidarSurface(Box->GetOwner(),Invalid));TestEqual(TEXT("Rejected surface preserves active retro"),W.Bus->GetLidarSurfaceSnapshot()[0].Configuration.LaserRetro,800.);
    Invalid=Surface;Invalid.ComponentSelectors={TEXT("absent")};TestFalse(TEXT("Missing primitive selection rejected"),W.Bus->SetLidarSurface(Box->GetOwner(),Invalid));
    TestTrue(TEXT("Surface remove queues"),W.Bus->RemoveLidarSurface(Surface.SourceId,Box->GetOwner()));W.Step();TestTrue(TEXT("Surface removed at boundary"),W.Bus->GetLidarSurfaceSnapshot().IsEmpty());
    if(!GUsingNullRHI)
    {
        auto* Material=LoadObject<UMaterial>(nullptr,TEXT("/XoviumSensors/M_SensorLidarSurface.M_SensorLidarSurface"));
#if WITH_EDITOR
        if(Material){Material->ForceRecompileForRendering();Material->GetMaterialResource(GMaxRHIFeatureLevel)->FinishCompilation();}
#endif
        C.GpuLidar.FaceSize=128;C.HorizontalSamples=31;C.HorizontalMinRad=-.4;C.HorizontalMaxRad=.4;C.bEnabled=true;W.M->ConfigureSensor(C.SensorId,C);W.Pump();Sensor=W.Sensor();if(!TestTrue(TEXT("Enabled GPU captures"),Sensor&&Sensor->GetNativeSensorStatus().SampleCount>0))return false;
#if WITH_EDITOR
        auto* OffsetMaterial=NewObject<UMaterial>();OffsetMaterial->SetShadingModel(MSM_Unlit);auto* Offset=NewObject<UMaterialExpressionConstant3Vector>(OffsetMaterial);Offset->Constant=FLinearColor(0,0,20);OffsetMaterial->GetExpressionCollection().AddExpression(Offset);OffsetMaterial->GetEditorOnlyData()->WorldPositionOffset.Expression=Offset;
        OffsetMaterial->ForceRecompileForRendering();OffsetMaterial->GetMaterialResource(GMaxRHIFeatureLevel)->FinishCompilation();Box->SetMaterial(0,OffsetMaterial);W.Pump();
        TestTrue(TEXT("Material deformation approximation is explicit in typed measurement and panel"),Sensor->GetNativeSensorStatus().LastLidar.Diagnostic.Contains(TEXT("undisplaced"))&&Sensor->GetNativeSensorStatus().Diagnostic.Contains(TEXT("undisplaced")));
        TestTrue(TEXT("Material deformation warning never mutates the visible material"),Box->GetMaterial(0)==OffsetMaterial);
#endif
        const int64 Count=Sensor->GetNativeSensorStatus().SampleCount;W.M->EnableSensor(C.SensorId,false);W.Pump();TestEqual(TEXT("Disable cancels pending publication"),Sensor->GetNativeSensorStatus().SampleCount,Count);
        int32 Delivered=0;const auto Handle=W.Bus->OnNativeLidarMeasurement.AddLambda([&](const FLidarMeasurement& M){if(M.SensorId==C.SensorId){++Delivered;W.M->RemoveSensor(C.SensorId);}});
        W.M->EnableSensor(C.SensorId,true);W.Pump(50);TestEqual(TEXT("Removal during callback cancels subsequent captures"),Delivered,1);TestNull(TEXT("Removed GPU component unregistered"),W.M->GetSensor(C.SensorId));W.Bus->OnNativeLidarMeasurement.Remove(Handle);
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FGpuLidarBenchmark,"Xovium.Sensors.GpuLidarMultiVehicleBenchmark",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FGpuLidarBenchmark::RunTest(const FString&)
{
    if(GUsingNullRHI){AddInfo(TEXT("Native GPU LiDAR benchmark requires rendered invocation."));return true;}
    FGpuWorld W;const auto Mesh=Load(TEXT("gazebo-thermal-box-mesh.json"));if(!Mesh)return false;
    auto* Box=W.Box(Mesh);Box->SetWorldLocation(FVector(400,0,0));Box->SetWorldScale3D(FVector(.2,10,10));
    auto* Material=LoadObject<UMaterial>(nullptr,TEXT("/XoviumSensors/M_SensorLidarSurface.M_SensorLidarSurface"));if(!Material)return false;
#if WITH_EDITOR
    Material->ForceRecompileForRendering();Material->GetMaterialResource(GMaxRHIFeatureLevel)->FinishCompilation();FlushRenderingCommands();
#endif
    TArray<USensorManagerComponent*> Managers{W.M,W.AddManager(),W.AddManager(),W.AddManager()};
    auto C=XoviumSensors::Defaults(ESimSensorKind::GpuLidar);C.SensorId=TEXT("gpu");C.HorizontalSamples=61;C.VerticalSamples=5;C.HorizontalMinRad=-UE_DOUBLE_PI;C.HorizontalMaxRad=UE_DOUBLE_PI;C.VerticalMinRad=-.2;C.VerticalMaxRad=.2;C.GpuLidar.FaceSize=128;
    for(auto* Manager:Managers)for(const TCHAR* Id:{TEXT("gpu"),TEXT("gpu-2")}){auto Config=C;Config.SensorId=Id;Manager->AddSensor(UGpuLidarSensorComponent::StaticClass(),Config);}
    int64 Frames=0,Bytes=0,Latency=0,Skipped=0;TSet<FGuid> Vehicles;
    const auto Handle=W.Bus->OnNativeLidarMeasurement.AddLambda([&](const FLidarMeasurement& M){if(!M.bGpuRendered)return;++Frames;Bytes+=M.PointCloudData.Num();Latency=FMath::Max(Latency,M.DeliveryTimeUs-M.TimeUs);Skipped=FMath::Max(Skipped,M.SkippedCaptures);Vehicles.Add(M.VehicleId);TestTrue(TEXT("Every benchmark scan is complete"),M.Validate()&&M.RangesM.Num()==305);});
    const double Start=FPlatformTime::Seconds();
    for(int32 I=0;I<250;++I){W.Step();for(int32 V=1;V<Managers.Num();++V)Managers[V]->SubmitPhysicsState(W.State);}
    const double Elapsed=FPlatformTime::Seconds()-Start;
    TestTrue(TEXT("Eight bounded 20 Hz streams"),Frames>=144&&Frames<=160);TestEqual(TEXT("Identical model IDs route to four vehicles"),Vehicles.Num(),4);TestEqual(TEXT("Complete organized clouds"),Bytes,Frames*305*18);TestTrue(TEXT("Bounded delivery latency"),Latency<=52000);
    auto Report=MakeShared<FJsonObject>();Report->SetNumberField(TEXT("vehicles"),4);Report->SetNumberField(TEXT("sensors"),8);Report->SetNumberField(TEXT("rate_hz"),20);Report->SetNumberField(TEXT("rays_per_scan"),305);Report->SetNumberField(TEXT("face_size"),128);Report->SetNumberField(TEXT("frames"),Frames);Report->SetNumberField(TEXT("bytes"),Bytes);Report->SetNumberField(TEXT("max_latency_us"),Latency);Report->SetNumberField(TEXT("skipped"),Skipped);Report->SetNumberField(TEXT("wall_seconds"),Elapsed);Report->SetStringField(TEXT("gpu"),GRHIAdapterName);Report->SetStringField(TEXT("scope"),TEXT("One simulation second; eight panoramic sensors, four managers sharing model IDs, rigid rendered wall, native captures/readback and typed organized clouds. Includes test-only GPU waits at each physics boundary; excludes vehicle physics/PX4 advancement. Production capture never waits for GPU idle."));
    FString Text;FJsonSerializer::Serialize(Report,TJsonWriterFactory<>::Create(&Text));const auto Dir=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorBenchmarks"));IFileManager::Get().MakeDirectory(*Dir,true);FFileHelper::SaveStringToFile(Text,*FPaths::Combine(Dir,TEXT("gpu-lidar-native-benchmark.json")));W.Bus->OnNativeLidarMeasurement.Remove(Handle);
    TArray<USceneCaptureComponent2D*> Before;W.M->GetOwner()->GetComponents(Before);TArray<UObject*> Targets;for(auto* View:Before)Targets.Add(View->TextureTarget);
    C.UpdateRateHz=30;C.NoiseStdDev=.01;W.M->ConfigureSensor(C.SensorId,C);W.Pump();TArray<USceneCaptureComponent2D*> After;W.M->GetOwner()->GetComponents(After);
    TestTrue(TEXT("Rate/noise changes preserve capture objects"),Before==After);for(int32 I=0;I<After.Num();++I)TestTrue(TEXT("Rate/noise changes preserve render targets"),Targets[I]==After[I]->TextureTarget);
    C.GpuLidar.FaceSize=256;W.M->ConfigureSensor(C.SensorId,C);W.Pump();TestEqual(TEXT("Face resize produces fresh configuration"),W.Sensor()->GetNativeSensorStatus().LastLidar.RenderFaceSize,256);
    return true;
}
#endif
