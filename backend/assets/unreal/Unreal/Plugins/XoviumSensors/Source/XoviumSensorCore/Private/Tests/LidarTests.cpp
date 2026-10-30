#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "StandardSensorComponents.h"
#include "SensorManagerComponent.h"
#include "SensorWorldSubsystem.h"
#include "SensorDefinition.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Components/BoxComponent.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"
#include "Serialization/JsonSerializer.h"
#include <cmath>
#include <limits>
namespace
{
double JsonNumber(const TSharedPtr<FJsonValue>& V)
{
    if(V->Type==EJson::Number)return V->AsNumber();
    const auto S=V->AsString();return S==TEXT("nan")?std::numeric_limits<double>::quiet_NaN():S==TEXT("-inf")?-std::numeric_limits<double>::infinity():std::numeric_limits<double>::infinity();
}
bool SameNumber(double A,double B,double Tolerance)
{return std::isnan(B)?std::isnan(A):FMath::IsFinite(B)?FMath::IsFinite(A)&&FMath::Abs(A-B)<=Tolerance:A==B;}
FVector VectorJson(const TArray<TSharedPtr<FJsonValue>>& A){return FVector(A[0]->AsNumber(),A[1]->AsNumber(),A[2]->AsNumber());}
void PoseJson(const TArray<TSharedPtr<FJsonValue>>& A,FVector& P,FQuat& Q)
{P=VectorJson(A);Q=FQuat(A[3]->AsNumber(),A[4]->AsNumber(),A[5]->AsNumber(),A[6]->AsNumber()).GetNormalized();}
TSharedPtr<FJsonObject> Reference()
{
    FString Text;TSharedPtr<FJsonObject> J;
    FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/gazebo-cpu-lidar-reference.json")));
    FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),J);return J;
}
void SaveEvidence(const TCHAR* Name,const TSharedPtr<FJsonObject>& J)
{
    FString Text;FJsonSerializer::Serialize(J.ToSharedRef(),TJsonWriterFactory<>::Create(&Text));
    const auto Dir=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorBenchmarks"));IFileManager::Get().MakeDirectory(*Dir,true);FFileHelper::SaveStringToFile(Text,*FPaths::Combine(Dir,Name));
}
FSimSensorConfiguration CaseConfig(const TSharedPtr<FJsonObject>& J)
{
    auto C=XoviumSensors::Defaults(ESimSensorKind::Lidar);C.SensorId=TEXT("reference");C.Lidar.FrameId=TEXT("lidar-frame");C.UpdateRateHz=250;
    C.HorizontalSamples=J->GetIntegerField(TEXT("h"));C.VerticalSamples=J->GetIntegerField(TEXT("v"));
    C.HorizontalMinRad=J->GetNumberField(TEXT("hmin"));C.HorizontalMaxRad=J->GetNumberField(TEXT("hmax"));
    C.VerticalMinRad=J->GetNumberField(TEXT("vmin"));C.VerticalMaxRad=J->GetNumberField(TEXT("vmax"));
    C.MinRangeM=J->GetNumberField(TEXT("min"));C.MaxRangeM=J->GetNumberField(TEXT("max"));return C;
}
double AnalyticRange(const FSensorLidarRay& Ray,const FSensorPhysicsState& S,const TArray<TSharedPtr<FJsonValue>>& Objects)
{
    const FVector Start=S.PositionNedM+S.BodyFrdToNed.RotateVector(Ray.StartFrdM),End=S.PositionNedM+S.BodyFrdToNed.RotateVector(Ray.EndFrdM);
    double Best=std::numeric_limits<double>::infinity();
    for(const auto& Value:Objects)
    {
        auto O=Value->AsObject();FVector P;FQuat Q;PoseJson(O->GetArrayField(TEXT("pose_ned")),P,Q);
        const FVector LocalStart=Q.UnrotateVector(Start-P),Delta=Q.UnrotateVector(End-Start),Extent=VectorJson(O->GetArrayField(TEXT("size")))*.5;
        if(FMath::Abs(LocalStart.X)<Extent.X&&FMath::Abs(LocalStart.Y)<Extent.Y&&FMath::Abs(LocalStart.Z)<Extent.Z)continue;
        double Near=0,Far=1;bool Valid=true;
        for(int Axis=0;Axis<3;++Axis)
        {
            if(FMath::Abs(Delta[Axis])<1.e-14){if(FMath::Abs(LocalStart[Axis])>Extent[Axis])Valid=false;continue;}
            double A=(-Extent[Axis]-LocalStart[Axis])/Delta[Axis],B=(Extent[Axis]-LocalStart[Axis])/Delta[Axis];if(A>B)Swap(A,B);
            Near=FMath::Max(Near,A);Far=FMath::Min(Far,B);if(Near>Far)Valid=false;
        }
        if(Valid&&Near<=1&&Far>=0)Best=FMath::Min(Best,Ray.StartFrdM.Size()+Near*(End-Start).Size());
    }
    return Best;
}
struct FLidarWorld
{
    UWorld* W;USensorManagerComponent* M;int64 Time=0;
    FLidarWorld()
    {
        const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(true).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
        W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);M=Manager();
    }
    USensorManagerComponent* Manager()
    {
        auto* A=W->SpawnActor<AActor>();auto* R=NewObject<USceneComponent>(A);A->SetRootComponent(R);R->RegisterComponent();
        auto* Result=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(Result);Result->RegisterComponent();return Result;
    }
    UBoxComponent* Box(FVector P,FVector Size,FQuat Q=FQuat::Identity,AActor* Owner=nullptr)
    {
        auto* A=Owner?Owner:W->SpawnActor<AActor>();auto* B=NewObject<UBoxComponent>(A);A->AddInstanceComponent(B);if(!A->GetRootComponent())A->SetRootComponent(B);
        B->InitBoxExtent(Size*50);B->SetCollisionEnabled(ECollisionEnabled::QueryOnly);B->SetCollisionObjectType(ECC_WorldStatic);B->SetCollisionResponseToAllChannels(ECR_Block);B->RegisterComponent();
        B->SetWorldLocationAndRotation(XoviumSensors::NedToUnreal(P),XoviumSensors::UnrealRotationToNed(Q));return B;
    }
    void Step(){FSensorPhysicsState S;S.TimeUs=(Time+=4000);M->SubmitPhysicsState(S);}
    ULidarSensorComponent* Add(FSimSensorConfiguration C){const auto Id=M->AddSensor(ULidarSensorComponent::StaticClass(),C);Step();return Cast<ULidarSensorComponent>(M->GetSensor(Id));}
    ~FLidarWorld(){W->DestroyWorld(false);}
};
FSimSensorConfiguration OneRay()
{auto C=XoviumSensors::Defaults(ESimSensorKind::Lidar);C.SensorId=TEXT("laser");C.UpdateRateHz=250;C.HorizontalSamples=C.VerticalSamples=1;C.HorizontalMinRad=C.HorizontalMaxRad=C.VerticalMinRad=C.VerticalMaxRad=0;return C;}
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FCpuLidarReference,"Xovium.Sensors.CpuLidarGazeboReference",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FCpuLidarReference::RunTest(const FString&)
{
    const auto J=Reference();if(!TestTrue(TEXT("Actual source fixture"),J.IsValid()))return false;
    TestEqual(TEXT("Pinned source"),J->GetStringField(TEXT("gz_sensors_version")),FString(TEXT("10.1.1")));
    int32 NumericRays=0,PhysicsRays=0,PhysicsCases=0;double MaxRangeError=0,MaxNativeAnalyticError=0,MaxSourceAnalyticError=0;int32 SourceToleranceCases=0;TArray<TSharedPtr<FJsonValue>> Reports;
    for(const auto& Value:J->GetArrayField(TEXT("cases")))
    {
        const auto Case=Value->AsObject();if(Case->HasField(TEXT("noise_samples")))continue;
        const auto Name=Case->GetStringField(TEXT("name"));FLidarWorld W;auto* Sensor=NewObject<ULidarSensorComponent>(W.M->GetOwner());Sensor->RegisterComponent();Sensor->Configuration=CaseConfig(Case);
        FSensorPhysicsState S;S.TimeUs=4000;PoseJson(Case->GetArrayField(TEXT("sensor_pose_ned")),S.PositionNedM,S.BodyFrdToNed);
        TArray<FSensorLidarRay> Rays;if(!TestTrue(Name+TEXT(" rays"),Sensor->GenerateLidarRays(Rays)))continue;
        const auto& ExpectedRays=Case->GetArrayField(TEXT("rays_frd"));TestEqual(Name+TEXT(" ray count"),Rays.Num(),ExpectedRays.Num());
        TArray<FSensorLidarRayResult> Results;
        for(int32 I=0;I<Rays.Num();++I)
        {
            const auto& Pair=ExpectedRays[I]->AsArray();TestTrue(Name+TEXT(" minimum start"),Rays[I].StartFrdM.Equals(VectorJson(Pair[0]->AsArray()),1.e-12));TestTrue(Name+TEXT(" maximum end"),Rays[I].EndFrdM.Equals(VectorJson(Pair[1]->AsArray()),1.e-12));
            const auto& Input=Case->GetArrayField(TEXT("input"))[I]->AsArray();auto& R=Results.AddDefaulted_GetRef();R.bHit=true;R.Fraction=JsonNumber(Input[0]);R.Intensity=JsonNumber(Input[1]);
        }
        FLidarMeasurement M;if(!TestTrue(Name+TEXT(" measurement"),Sensor->BuildLidarMeasurement(S,Results,M)))continue;
        TestTrue(Name+TEXT(" valid"),M.Validate());TestTrue(Name+TEXT(" configuration matches"),M.MatchesConfiguration(Sensor->Configuration));
        TestEqual(Name+TEXT(" timestamp"),M.TimeUs,int64(Case->GetNumberField(TEXT("time_us"))));TestEqual(Name+TEXT(" frame"),M.FrameId,Case->GetStringField(TEXT("frame_id")));
        TestEqual(Name+TEXT(" cloud stride"),M.PointStep,Case->GetIntegerField(TEXT("point_step")));TestEqual(Name+TEXT(" organized row stride"),M.RowStep,Case->GetIntegerField(TEXT("row_step")));TestEqual(Name+TEXT(" dense"),M.bIsDense,Case->GetBoolField(TEXT("dense")));
        TestEqual(Name+TEXT(" horizontal step"),M.HorizontalStepRad,Case->GetNumberField(TEXT("angle_step")));TestEqual(Name+TEXT(" vertical step"),M.VerticalStepRad,Case->GetNumberField(TEXT("vertical_angle_step")));
        TestTrue(Name+TEXT(" sensor pose"),M.PositionNedM.Equals(S.PositionNedM,1.e-12)&&M.SensorFrdToNed.Equals(S.BodyFrdToNed,1.e-12));
        for(int32 I=0;I<Rays.Num();++I)
        {
            TestTrue(Name+FString::Printf(TEXT(" source range %d"),I),SameNumber(M.RangesM[I],JsonNumber(Case->GetArrayField(TEXT("ranges"))[I]),1.e-12));
            TestEqual(Name+TEXT(" intensity"),M.Intensities[I],JsonNumber(Case->GetArrayField(TEXT("intensities"))[I]));
            const auto& Point=Case->GetArrayField(TEXT("points_frd"))[I]->AsArray();float Packed[4];uint16 Ring;FMemory::Memcpy(Packed,M.PointCloudData.GetData()+I*18,16);FMemory::Memcpy(&Ring,M.PointCloudData.GetData()+I*18+16,2);
            for(int A=0;A<4;++A)TestTrue(Name+TEXT(" source packed point"),SameNumber(Packed[A],JsonNumber(Point[A]),1.e-6));TestEqual(Name+TEXT(" ring"),int32(Ring),int32(Point[4]->AsNumber()));
            FVector Safe;double Intensity;TestEqual(Name+TEXT(" safe Blueprint access"),Sensor->ReadLidarPoint(M,I%M.HorizontalSamples,I/M.HorizontalSamples,Safe,Intensity),M.Hits[I]);if(!M.Hits[I])TestTrue(TEXT("Invalid Blueprint point is zero"),Safe.IsZero());
            ++NumericRays;
        }
        if(Case->GetBoolField(TEXT("physics")))
        {
            ++PhysicsCases;
            for(const auto& Object:Case->GetArrayField(TEXT("objects"))){const auto O=Object->AsObject();FVector P;FQuat Q;PoseJson(O->GetArrayField(TEXT("pose_ned")),P,Q);W.Box(P,VectorJson(O->GetArrayField(TEXT("size"))),Q);}
            TestTrue(Name+TEXT(" native Chaos query"),Sensor->QueryLidarRays(S,Results));TestTrue(Name+TEXT(" native scan"),Sensor->BuildLidarMeasurement(S,Results,M));
            double CaseError=0;TArray<TSharedPtr<FJsonValue>> Deviations;
            for(int32 I=0;I<M.RangesM.Num();++I)
            {
                const double Expected=JsonNumber(Case->GetArrayField(TEXT("ranges"))[I]),Analytic=AnalyticRange(Rays[I],S,Case->GetArrayField(TEXT("objects")));
                TestTrue(Name+FString::Printf(TEXT(" Chaos analytic box range %d"),I),SameNumber(M.RangesM[I],Analytic,2.e-5));
                TestTrue(Name+FString::Printf(TEXT(" Bullet analytic box range %d"),I),SameNumber(Expected,Analytic,.005));
                TestTrue(Name+FString::Printf(TEXT(" Chaos vs Bullet range %d"),I),SameNumber(M.RangesM[I],Expected,.005));
                if(FMath::IsFinite(Expected)&&FMath::IsFinite(M.RangesM[I])&&FMath::IsFinite(Analytic))
                {
                    CaseError=FMath::Max(CaseError,FMath::Abs(M.RangesM[I]-Expected));MaxNativeAnalyticError=FMath::Max(MaxNativeAnalyticError,FMath::Abs(M.RangesM[I]-Analytic));MaxSourceAnalyticError=FMath::Max(MaxSourceAnalyticError,FMath::Abs(Expected-Analytic));
                    if(FMath::Abs(Expected-Analytic)>2.e-5){++SourceToleranceCases;auto D=MakeShared<FJsonObject>();D->SetNumberField(TEXT("ray"),I);D->SetNumberField(TEXT("analytic_m"),Analytic);D->SetNumberField(TEXT("native_m"),M.RangesM[I]);D->SetNumberField(TEXT("source_m"),Expected);Deviations.Add(MakeShared<FJsonValueObject>(D));}
                }
                ++PhysicsRays;
            }
            MaxRangeError=FMath::Max(MaxRangeError,CaseError);auto R=MakeShared<FJsonObject>();R->SetStringField(TEXT("case"),Name);R->SetNumberField(TEXT("rays"),M.RangesM.Num());R->SetNumberField(TEXT("maximum_error_m"),CaseError);R->SetArrayField(TEXT("source_ray_tolerance_differences"),Deviations);Reports.Add(MakeShared<FJsonValueObject>(R));
        }
    }
    TestEqual(TEXT("Ten actual Bullet/Chaos scenes"),PhysicsCases,10);TestTrue(TEXT("Hundreds of real physics rays"),PhysicsRays>300);
    auto R=MakeShared<FJsonObject>();R->SetNumberField(TEXT("numeric_rays"),NumericRays);R->SetNumberField(TEXT("physics_rays"),PhysicsRays);R->SetNumberField(TEXT("maximum_physics_range_error_m"),MaxRangeError);R->SetNumberField(TEXT("maximum_native_analytic_error_m"),MaxNativeAnalyticError);R->SetNumberField(TEXT("maximum_source_analytic_error_m"),MaxSourceAnalyticError);R->SetNumberField(TEXT("source_tolerance_differences"),SourceToleranceCases);R->SetArrayField(TEXT("physics_cases"),Reports);SaveEvidence(TEXT("cpu-lidar-comparison.json"),R);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FCpuLidarNoise,"Xovium.Sensors.CpuLidarNoise",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FCpuLidarNoise::RunTest(const FString&)
{
    auto J=Reference();if(!J)return false;TArray<TSharedPtr<FJsonValue>> Reports;
    for(const auto& Value:J->GetArrayField(TEXT("cases")))
    {
        const auto Case=Value->AsObject();if(!Case->HasField(TEXT("noise_samples")))continue;
        const auto Name=Case->GetStringField(TEXT("name"));auto C=CaseConfig(Case);C.bEnabled=false;C.Seed=1234;
        FSensorNoiseConfiguration N;N.Type=ESensorNoiseType::Gaussian;
        if(Name==TEXT("gaussian")){N.Mean=.03;N.StdDev=.1;}
        if(Name==TEXT("bias")){N.StdDev=.1;N.BiasMean=.4;}
        if(Name==TEXT("bias_stddev_only"))N.BiasStdDev=.2;
        if(Name==TEXT("dynamic_zero_dt")){N.DynamicBiasStdDev=.1;N.DynamicBiasCorrelationTime=10;}
        if(Name==TEXT("clamped_noise"))N.StdDev=5;
        if(Name==TEXT("unsupported_quantized"))N.Type=ESensorNoiseType::GaussianQuantized;
        C.NoiseModels.Add(TEXT("range"),N);
        const auto& Samples=Case->GetArrayField(TEXT("noise_samples"));double SourceMean=0,SourceVariance=0;for(const auto& V:Samples)SourceMean+=V->AsNumber()/Samples.Num();for(const auto& V:Samples)SourceVariance+=FMath::Square(V->AsNumber()-SourceMean)/Samples.Num();
        if(Name==TEXT("unsupported_quantized")){FString Error;TestFalse(TEXT("Unsupported source noise is explicitly rejected"),C.Validate(Error));TestTrue(TEXT("Source ignores unsupported quantization"),FMath::Abs(SourceMean-5.05)<1.e-10&&SourceVariance<1.e-20);continue;}
        FLidarWorld W;auto* Sensor=W.Add(C);if(!TestNotNull(Name+TEXT(" sensor"),Sensor))continue;
        TArray<double> Outputs;FSensorLidarRayResult Hit;Hit.bHit=true;Hit.Fraction=.5;FSensorPhysicsState S;S.TimeUs=4000;
        double Mean=0,Variance=0;FLidarMeasurement M;
        for(int32 I=0;I<Samples.Num();++I){S.TimeUs+=4000;Sensor->BuildLidarMeasurement(S,{Hit},M);if(!Sensor->ApplyLidarNoise(M))return false;Outputs.Add(M.RangesM[0]);Mean+=M.RangesM[0]/Samples.Num();}
        for(double X:Outputs)Variance+=FMath::Square(X-Mean)/Outputs.Num();
        if(Name==TEXT("bias_stddev_only")){TestTrue(TEXT("Source activation omission measured"),SourceVariance<1.e-20&&FMath::Abs(SourceMean-5.05)<1.e-10);TestTrue(TEXT("Native honors startup deviation alone"),FMath::Abs(Mean-5.05)>1.e-5&&Variance<1.e-20);}
        else if(Name==TEXT("bias"))TestTrue(TEXT("Signed startup bias magnitude agrees"),FMath::Abs(FMath::Abs(Mean-5.05)-FMath::Abs(SourceMean-5.05))<.006);
        else TestTrue(Name+TEXT(" actual-source mean"),FMath::Abs(Mean-SourceMean)<(Name==TEXT("clamped_noise")?.12:.006));
        TestTrue(Name+TEXT(" actual-source variance"),FMath::Abs(Variance-SourceVariance)<(Name==TEXT("clamped_noise")?.4:.0006));
        W.M->ResetSensor(C.SensorId);W.Step();for(int32 I=0;I<100;++I){Sensor->BuildLidarMeasurement(S,{Hit},M);Sensor->ApplyLidarNoise(M);TestEqual(Name+TEXT(" seeded reset repeats"),M.RangesM[0],Outputs[I]);}
        auto R=MakeShared<FJsonObject>();R->SetStringField(TEXT("case"),Name);R->SetNumberField(TEXT("source_mean_m"),SourceMean);R->SetNumberField(TEXT("native_mean_m"),Mean);R->SetNumberField(TEXT("source_variance_m2"),SourceVariance);R->SetNumberField(TEXT("native_variance_m2"),Variance);Reports.Add(MakeShared<FJsonValueObject>(R));
    }
    // Reconfiguration and malformed input must not reset or consume the seeded stream.
    FLidarWorld W;auto C=OneRay();C.bEnabled=false;C.NoiseStdDev=.1;C.Seed=42;auto* A=W.Add(C);auto* Other=W.Manager();Other->AddSensor(ULidarSensorComponent::StaticClass(),C);FSensorPhysicsState S;S.TimeUs=4000;Other->SubmitPhysicsState(S);auto* B=Cast<ULidarSensorComponent>(Other->GetSensor(C.SensorId));
    FSensorLidarRayResult Hit;Hit.bHit=true;Hit.Fraction=.5;FLidarMeasurement MA,MB;
    auto Sample=[&](){A->BuildLidarMeasurement(S,{Hit},MA);B->BuildLidarMeasurement(S,{Hit},MB);A->ApplyLidarNoise(MA);B->ApplyLidarNoise(MB);TestEqual(TEXT("Same ID/seed history is deterministic across vehicles"),MA.RangesM[0],MB.RangesM[0]);};Sample();
    C.SensorName=TEXT("renamed");C.Seed=99;C.Lidar.bPublishPointCloud=false;TestTrue(TEXT("Reconfigure queued"),W.M->ConfigureSensor(C.SensorId,C));W.Step();Sample();TestTrue(TEXT("Cloud optional, stream retained"),MA.PointCloudData.IsEmpty());
    auto Broken=MA;Broken.RangesM[0]=std::numeric_limits<double>::quiet_NaN();TestFalse(TEXT("Malformed scan rejected before noise"),A->ApplyLidarNoise(Broken));Sample();
    FSensorLidarRayResult Miss;A->BuildLidarMeasurement(S,{Miss},MA);TestTrue(TEXT("Miss noise stage valid"),A->ApplyLidarNoise(MA));Sample();
    C=OneRay();C.bEnabled=false;C.NoiseStdDev=.1;C.Seed=99;W.M->ResetSensor(C.SensorId);W.Step();A->BuildLidarMeasurement(S,{Hit},MA);A->ApplyLidarNoise(MA);B->BuildLidarMeasurement(S,{Hit},MB);B->ApplyLidarNoise(MB);TestNotEqual(TEXT("Changed seed takes effect at explicit reset"),MA.RangesM[0],MB.RangesM[0]);
    auto Report=MakeShared<FJsonObject>();Report->SetArrayField(TEXT("cases"),Reports);SaveEvidence(TEXT("cpu-lidar-noise.json"),Report);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FCpuLidarLifecycle,"Xovium.Sensors.CpuLidarLifecycle",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FCpuLidarLifecycle::RunTest(const FString&)
{
    FLidarWorld W;auto* Wall=W.Box(FVector(5,0,0),FVector(1,10,10));auto* Own=W.Box(FVector(2,0,0),FVector(1,1,1),FQuat::Identity,W.M->GetOwner());auto C=OneRay();auto* Sensor=W.Add(C);if(!TestNotNull(TEXT("Sensor created"),Sensor))return false;
    auto Read=[&](){return Sensor->GetNativeSensorStatus().LastLidar;};TestTrue(TEXT("Owner excluded by default"),FMath::IsNearlyEqual(Read().RangesM[0],4.5,1.e-5));TestFalse(TEXT("No individual tick"),Sensor->PrimaryComponentTick.bCanEverTick);
    C.Lidar.bIgnoreOwner=false;W.M->ConfigureSensor(C.SensorId,C);W.Step();TestTrue(TEXT("Owner collision selectable"),FMath::IsNearlyEqual(Read().RangesM[0],1.5,1.e-5));
    C.MinRangeM=3;W.M->ConfigureSensor(C.SensorId,C);W.Step();TestTrue(TEXT("Near obstruction does not hide wall beyond minimum"),FMath::IsNearlyEqual(Read().RangesM[0],4.5,1.e-5));
    C.MinRangeM=.1;C.Lidar.bIgnoreOwner=true;C.Lidar.CollisionChannel=ECC_Camera;Wall->SetCollisionResponseToChannel(ECC_Camera,ECR_Ignore);W.M->ConfigureSensor(C.SensorId,C);W.Step();TestFalse(TEXT("Collision channel filter"),Read().Hits[0]);TestTrue(TEXT("Miss is infinite"),std::isinf(Read().RangesM[0]));
    C.Lidar.CollisionChannel=ECC_Visibility;C.PositionFluM=FVector(1,0,0);W.M->ConfigureSensor(C.SensorId,C);W.Step();TestTrue(TEXT("Moved mount"),FMath::IsNearlyEqual(Read().RangesM[0],3.5,1.e-5));
    C.RotationFluRad=FVector(0,0,UE_DOUBLE_PI);W.M->ConfigureSensor(C.SensorId,C);W.Step();TestFalse(TEXT("Rotated mount"),Read().Hits[0]);
    C.RotationFluRad=FVector::ZeroVector;C.HorizontalMinRad=.3;C.HorizontalMaxRad=.8;W.M->ConfigureSensor(C.SensorId,C);W.Step();TestTrue(TEXT("Single sample uses minimum angle"),FMath::IsNearlyEqual(Read().RangesM[0],3.5/FMath::Cos(.3),1.e-5));
    const auto Count=Sensor->GetNativeSensorStatus().SampleCount;W.M->EnableSensor(C.SensorId,false);W.Step();W.Step();TestEqual(TEXT("Disabled stops scans"),Sensor->GetNativeSensorStatus().SampleCount,Count);W.M->EnableSensor(C.SensorId,true);W.Step();TestEqual(TEXT("Re-enable"),Sensor->GetNativeSensorStatus().SampleCount,Count+1);
    auto Invalid=C;Invalid.Lidar.CollisionChannel=ECC_MAX;TestFalse(TEXT("Invalid channel rejected atomically"),W.M->ConfigureSensor(C.SensorId,Invalid));TestEqual(TEXT("Active channel retained"),Sensor->Configuration.Lidar.CollisionChannel,C.Lidar.CollisionChannel);
    auto* Bus=W.W->GetSubsystem<USensorWorldSubsystem>();int32 Calls=0;auto Handle=Bus->OnNativeLidarMeasurement.AddLambda([&](const FLidarMeasurement& M){++Calls;W.M->RemoveSensor(M.SensorId);TestFalse(TEXT("Callback removal cancels subsequent publication"),Sensor->PublishLidarMeasurement(M));});W.Step();W.Step();TestEqual(TEXT("One callback before removal"),Calls,1);TestNull(TEXT("Removed component"),W.M->GetSensor(C.SensorId));Bus->OnNativeLidarMeasurement.Remove(Handle);
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FCpuLidarConfiguration,"Xovium.Sensors.CpuLidarConfiguration",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FCpuLidarConfiguration::RunTest(const FString&)
{
    FLidarWorld W;auto* Definition=LoadObject<USensorDefinition>(nullptr,TEXT("/XoviumSensors/DA_GenericRay.DA_GenericRay"));if(!TestNotNull(TEXT("Existing definition"),Definition))return false;
    TestTrue(TEXT("Existing compiled Blueprint class"),Definition->SensorClass&&Definition->SensorClass->HasAnyClassFlags(CLASS_CompiledFromBlueprint));auto C=OneRay();C.Lidar.FrameId=TEXT("scan-frame");C.Lidar.bPublishPointCloud=false;C.Lidar.bTraceComplex=false;C.Lidar.bIgnoreOwner=false;C.Lidar.CollisionChannel=ECC_Camera;FSensorNoiseConfiguration N;N.Type=ESensorNoiseType::Gaussian;N.Mean=.01;N.StdDev=.02;C.NoiseModels.Add(TEXT("range"),N);
    W.M->AddSensor(Definition->SensorClass,C);W.Step();W.M->SetProfileIdentity(FString(TEXT("lidar-test-"))+FGuid::NewGuid().ToString(),0);TestTrue(TEXT("Save"),W.M->SaveSensorConfiguration());
    FString Saved;FFileHelper::LoadFileToString(Saved,*W.M->GetProfilePath());TSharedPtr<FJsonObject> SavedJson;FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Saved),SavedJson);
    auto SavedConfig=SavedJson->GetArrayField(TEXT("sensors"))[0]->AsObject()->GetObjectField(TEXT("configuration"));
    for(const TCHAR* Bad:{TEXT(R"JSON({"collisionChannel":256})JSON"),TEXT(R"JSON({"collisionChannel":"ECC_MAX"})JSON"),TEXT(R"JSON({"bIgnoreOwner":1})JSON"),TEXT(R"JSON({"unknown":1})JSON"),TEXT(R"JSON({"frameId":1})JSON")})
    {
        TSharedPtr<FJsonObject> InvalidJson;FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(FString(Bad)),InvalidJson);SavedConfig->SetObjectField(TEXT("lidar"),InvalidJson);FString Mutated;FJsonSerializer::Serialize(SavedJson.ToSharedRef(),TJsonWriterFactory<>::Create(&Mutated));FFileHelper::SaveStringToFile(Mutated,*W.M->GetProfilePath());
        TestFalse(FString(TEXT("Malformed profile rejected before replacing sensors: "))+Bad,W.M->LoadSensorConfiguration());TestFalse(TEXT("Malformed profile queues nothing"),W.M->HasPendingChanges());TestNotNull(TEXT("Active sensor preserved"),W.M->GetSensor(C.SensorId));
    }
    FFileHelper::SaveStringToFile(Saved,*W.M->GetProfilePath());W.M->RemoveSensor(C.SensorId);W.Step();TestTrue(TEXT("Load"),W.M->LoadSensorConfiguration());W.Step();auto* Sensor=W.M->GetSensor(C.SensorId);TestTrue(TEXT("All lidar options round trip"),Sensor&&Sensor->Configuration.Lidar.FrameId==C.Lidar.FrameId&&!Sensor->Configuration.Lidar.bPublishPointCloud&&!Sensor->Configuration.Lidar.bTraceComplex&&!Sensor->Configuration.Lidar.bIgnoreOwner&&Sensor->Configuration.Lidar.CollisionChannel==ECC_Camera&&Sensor->Configuration.NoiseModels[TEXT("range")].Mean==.01);IFileManager::Get().Delete(*W.M->GetProfilePath());
    FString Error;auto Invalid=C;Invalid.NoiseModels[TEXT("range")].Precision=.1;TestFalse(TEXT("Unsupported quantization rejected"),Invalid.Validate(Error));Invalid=C;Invalid.HorizontalSamples=10000;TestFalse(TEXT("Ray workload limit"),Invalid.Validate(Error));
    const auto Path=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorProfiles"),FGuid::NewGuid().ToString()+TEXT(".json"));
    const FString Json=TEXT(R"JSON({"frame":"FLU","units":"m","links":[{"name":"base_link","pose":[0,0,0,0,0,0]}],"sensors":[{"id":"import-lidar","name":"Lidar","type":"lidar","parent":"base_link","pose":[0.1,0.2,0.3,0,0,0],"rate_hz":10,"enabled":true,"parameters":{"horizontal_samples":3,"vertical_samples":2,"min_range":0.2,"max_range":25,"frame_id":"import-frame","publish_point_cloud":false,"trace_complex":false,"ignore_owner":false,"collision_channel":4,"bias":0.02,"noise_stddev":0.01}},{"id":"invalid-lidar","name":"Invalid","type":"lidar","parent":"base_link","pose":[0,0,0,0,0,0],"rate_hz":10,"enabled":true,"parameters":{"unknown_field":1}}]})JSON");
    FFileHelper::SaveStringToFile(Json,*Path);TestTrue(TEXT("Model import"),W.M->LoadModel(Path));W.Step();auto* Imported=W.M->GetSensor(TEXT("import-lidar"));TestTrue(TEXT("Imported full range configuration"),Imported&&Imported->Configuration.HorizontalSamples==3&&Imported->Configuration.VerticalSamples==2&&Imported->Configuration.Lidar.FrameId==TEXT("import-frame")&&!Imported->Configuration.Lidar.bPublishPointCloud&&!Imported->Configuration.Lidar.bTraceComplex&&!Imported->Configuration.Lidar.bIgnoreOwner&&Imported->Configuration.Lidar.CollisionChannel==ECC_Camera&&Imported->Configuration.Bias==.02&&Imported->Configuration.NoiseStdDev==.01);TestNull(TEXT("Unknown import fields rejected"),W.M->GetSensor(TEXT("invalid-lidar")));TestFalse(TEXT("Import diagnostic"),W.M->ImportDiagnostics.IsEmpty());IFileManager::Get().Delete(*Path);
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FCpuLidarScheduling,"Xovium.Sensors.CpuLidarSchedulingBenchmark",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FCpuLidarScheduling::RunTest(const FString&)
{
    FLidarWorld W;W.Box(FVector(5,0,0),FVector(1,20,20));TArray<USensorManagerComponent*> Managers{W.M};for(int32 I=1;I<4;++I)Managers.Add(W.Manager());
    for(auto* Manager:Managers){Manager->SetPhysicsRateHz(1000);for(int32 I=0;I<3;++I){auto C=OneRay();C.SensorId=FString::Printf(TEXT("lidar-%d"),I);C.UpdateRateHz=I==0?250:I==1?100:30;C.HorizontalSamples=31;C.VerticalSamples=5;C.HorizontalMinRad=-.7;C.HorizontalMaxRad=.7;C.VerticalMinRad=-.2;C.VerticalMaxRad=.2;Manager->AddSensor(ULidarSensorComponent::StaticClass(),C);}}
    int64 Frames=0,Rays=0;TSet<FGuid> Vehicles;TMap<FString,int32> Counts;TMap<FString,int64> LastTimes;auto* Bus=W.W->GetSubsystem<USensorWorldSubsystem>();auto Handle=Bus->OnNativeLidarMeasurement.AddLambda([&](const FLidarMeasurement& M){++Frames;Rays+=M.RangesM.Num();Vehicles.Add(M.VehicleId);++Counts.FindOrAdd(M.SensorId);TestTrue(TEXT("Actual physics boundary timestamp"),M.TimeUs%1000==0);const FString Key=M.VehicleId.ToString()+M.SensorId;if(auto* Previous=LastTimes.Find(Key))TestTrue(TEXT("Fresh scan state"),M.TimeUs>*Previous);LastTimes.Add(Key,M.TimeUs);});
    const double Begin=FPlatformTime::Seconds();for(int I=1;I<=1000;++I){FSensorPhysicsState S;S.TimeUs=I*1000;for(auto* Manager:Managers){Manager->SubmitPhysicsState(S);Manager->SubmitPhysicsState(S);}}const double Wall=FPlatformTime::Seconds()-Begin;
    TestEqual(TEXT("250Hz"),Counts[TEXT("lidar-0")],1000);TestEqual(TEXT("100Hz"),Counts[TEXT("lidar-1")],400);TestEqual(TEXT("30Hz quantization"),Counts[TEXT("lidar-2")],120);TestEqual(TEXT("Independent vehicle identities"),Vehicles.Num(),4);TestEqual(TEXT("Ray total"),Rays,int64(235600));
    auto* Sensor=W.M->GetSensor(TEXT("lidar-0"));auto C=Sensor->Configuration;C.UpdateRateHz=100;W.M->ConfigureSensor(C.SensorId,C);const int64 Before=Sensor->GetNativeSensorStatus().SampleCount;for(int I=1001;I<=1100;++I){FSensorPhysicsState S;S.TimeUs=I*1000;W.M->SubmitPhysicsState(S);}TestEqual(TEXT("Rate change boundary"),Sensor->GetNativeSensorStatus().SampleCount-Before,int64(10));Bus->OnNativeLidarMeasurement.Remove(Handle);
    auto R=MakeShared<FJsonObject>();R->SetNumberField(TEXT("vehicles"),4);R->SetNumberField(TEXT("sensors"),12);R->SetNumberField(TEXT("frames"),1520);R->SetNumberField(TEXT("rays"),235600);R->SetNumberField(TEXT("wall_seconds"),Wall);R->SetStringField(TEXT("scope"),TEXT("One simulation second, 1000Hz shared state, 250/100/30Hz sensors, actual Chaos rays and typed scans/clouds; excludes dynamics and PX4."));SaveEvidence(TEXT("cpu-lidar-benchmark.json"),R);return true;
}
#endif
