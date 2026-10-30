#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/JsonSerializer.h"
#include "DvlSensorComponent.h"
#include "SensorManagerComponent.h"
#include "SensorWorldSubsystem.h"
#include "Components/BoxComponent.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "HAL/FileManager.h"

namespace
{
struct FDvlWorld
{
    UWorld* World;
    explicit FDvlWorld(bool Physics=false)
    {
        const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(Physics).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(Physics).CreateFXSystem(false);
        World=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);
    }
    USensorManagerComponent* Manager()
    {
        auto* A=World->SpawnActor<AActor>();auto* R=NewObject<USceneComponent>(A);A->SetRootComponent(R);R->RegisterComponent();
        auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();return M;
    }
    UBoxComponent* Box(FVector Position,FVector Extent)
    {
        auto* A=World->SpawnActor<AActor>();auto* B=NewObject<UBoxComponent>(A);A->SetRootComponent(B);A->AddInstanceComponent(B);
        B->InitBoxExtent(Extent);B->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);B->SetCollisionResponseToAllChannels(ECR_Block);B->RegisterComponent();B->SetWorldLocation(Position);return B;
    }
    ~FDvlWorld(){World->DestroyWorld(false);}
};
FVector Vector(const TSharedPtr<FJsonObject>& J,const TCHAR* Name)
{const auto& A=J->GetArrayField(Name);return FVector(A[0]->AsNumber(),A[1]->AsNumber(),A[2]->AsNumber());}
EDvlTrackingSwitch Switch(const FString& S){return S==TEXT("always")?EDvlTrackingSwitch::Always:S==TEXT("best")?EDvlTrackingSwitch::Best:EDvlTrackingSwitch::Never;}
FSensorNoiseConfiguration Noise(double Mean,double StdDev=0)
{FSensorNoiseConfiguration N;N.Type=ESensorNoiseType::Gaussian;N.Mean=Mean;N.StdDev=StdDev;return N;}
TArray<FDvlBeamTarget> Targets(const FDvlConfiguration& C,const FVector& Velocity=FVector::ZeroVector)
{
    TArray<FDvlBeamTarget> T;for (const auto& B:C.Beams){FDvlBeamTarget V;V.BeamId=B.Id;V.bHit=true;V.RangeM=80;V.PositionNedM=XoviumSensors::DvlBeamAxisFrd(B)*80;V.VelocityNedMps=Velocity;T.Add(V);}return T;
}
// Ogre2GpuRays::ConfigureCamera uses a 128-square cubemap for this fixture.
// A nearest texel can shift the ray by atan(sqrt(2)/128). Bound the resulting
// plane range error using d(range)/d(angle) = range*tan(angle). Unreal's
// exact collision intersections are checked separately below.
double RenderRangeTolerance(double Range,double Depth)
{
    const double AngleError=FMath::Atan(FMath::Sqrt(2.)/128.);
    const double Angle=FMath::Acos(FMath::Clamp(Depth/Range,0.,1.));
    return Range*FMath::Tan(Angle+AngleError)*AngleError+.002;
}
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumDvlComparison,"Xovium.Sensors.GazeboDvlComparison",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumDvlComparison::RunTest(const FString&)
{
    FString Text;TSharedPtr<FJsonObject> F;
    if(!TestTrue(TEXT("Actual rendered DVL fixture"),FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/gazebo-dvl-reference.json")))&&FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),F)))return false;
    for(const auto& Entry:F->GetArrayField(TEXT("scenarios")))
    {
        const auto J=Entry->AsObject();const FString Name=J->GetStringField(TEXT("name"));FDvlWorld W(true);auto* M=W.Manager();auto C=XoviumSensors::Defaults(ESimSensorKind::Dvl);C.SensorId=TEXT("dvl-reference");
        C.Dvl.BottomMode=Switch(J->GetStringField(TEXT("bottom_mode")));C.Dvl.WaterMode=Switch(J->GetStringField(TEXT("water_mode")));C.Dvl.ReferenceRpyFluRad=Vector(J,TEXT("reference"));
        const double BottomStd=J->GetNumberField(TEXT("bottom_stddev")),WaterStd=J->GetNumberField(TEXT("water_stddev"));
        C.NoiseModels.Add(TEXT("bottom"),Noise(J->GetNumberField(TEXT("bottom_mean")),BottomStd));C.NoiseModels.Add(TEXT("water_mass"),Noise(J->GetNumberField(TEXT("water_mean")),WaterStd));
        FSensorPhysicsState S;S.TimeUs=100000000;S.VelocityNedMps=XoviumSensors::NedToEnu(Vector(J,TEXT("velocity")));
        S.BodyFrdToNed=XoviumSensors::RpyRotation(FVector(UE_DOUBLE_PI,0,UE_DOUBLE_PI/2))*XoviumSensors::RpyRotation(Vector(J,TEXT("rpy")))*XoviumSensors::RpyRotation(FVector(UE_DOUBLE_PI,0,0));
        const int32 Patches=J->GetIntegerField(TEXT("patches"));const double Depth=J->GetNumberField(TEXT("depth"));const auto TargetV=Vector(J,TEXT("target_velocity")),TargetW=Vector(J,TEXT("target_angular"));
        const FVector Centers[]={FVector(-32.66,32.66,-Depth),FVector(32.66,32.66,-Depth),FVector(32.66,-32.66,-Depth)};
        for(int32 I=0;I<(Patches==4?1:Patches);++I)
        {
            const auto P=Patches==4?FVector(0,0,-Depth):Centers[I];auto* B=W.Box(FVector(P.Y,P.X,P.Z)*100-FVector(0,0,1),Patches==4?FVector(50000,50000,1):FVector(1000,1000,1));
            if(!TargetV.IsNearlyZero()||!TargetW.IsNearlyZero())
            {
                B->SetEnableGravity(false);B->SetSimulatePhysics(true);B->SetPhysicsLinearVelocity(FVector(TargetV.Y,TargetV.X,TargetV.Z)*100);B->SetPhysicsAngularVelocityInRadians(-FVector(TargetW.Y,TargetW.X,TargetW.Z));
            }
        }
        if(J->GetBoolField(TEXT("environment")))
        {
            FSensorVectorField Field;Field.bUniform=false;Field.OriginNedM=FVector(-1000,-1000,-1000);Field.SpacingM=FVector(2000,2000,2000);Field.TimesSeconds={0,1000};
            for(double Time:Field.TimesSeconds)for(double Z:{-1000.,1000.})for(int32 Y=0;Y<2;++Y)for(int32 X=0;X<2;++X)
                Field.Values.Add(XoviumSensors::NedToEnu(Vector(J,TEXT("current"))-Vector(J,TEXT("gradient"))*Z+Vector(J,TEXT("time_slope"))*Time));
            TestTrue(Name+TEXT(" environment accepted"),W.World->GetSubsystem<USensorWorldSubsystem>()->SetVectorField(TEXT("water_velocity"),Field));
        }
        TestFalse(Name+TEXT(" DVL queued"),M->AddSensor(UDvlSensorComponent::StaticClass(),C).IsEmpty());M->SubmitPhysicsState(S);auto* Sensor=M->GetSensor(C.SensorId);if(!TestNotNull(Name+TEXT(" DVL exists"),Sensor))continue;
        auto Out=Sensor->GetSensorStatus().LastDvl;const auto& Messages=J->GetArrayField(TEXT("messages"));TestEqual(Name+TEXT(" selected mode count"),Out.Estimates.Num(),Messages.Num());TestEqual(Name+TEXT(" actual physics timestamp"),Out.TimeUs,S.TimeUs);
        auto* Dvl=CastChecked<UDvlSensorComponent>(Sensor);auto Reflections=Dvl->QueryDvlTargets(S);
        if(Patches==4)
        {
            TArray<XoviumSensors::FDvlRay> Rays;FString Error;XoviumSensors::BuildDvlScan(C.Dvl,Rays,Error);
            for(int32 Beam=0;Beam<Reflections.Num();++Beam)
            {
                double Ideal=C.Dvl.MaximumRangeM+1;
                for(const auto& Ray:Rays)if(Ray.BeamIndex==Beam)
                {
                    const auto Direction=XoviumSensors::MountAttitude(S,C).RotateVector(Ray.DirectionFrd);
                    if(Direction.Z>0)Ideal=FMath::Min(Ideal,Depth/Direction.Z);
                }
                TestEqual(Name+TEXT(" analytical collision lock"),Reflections[Beam].bHit,Ideal<=C.Dvl.MaximumRangeM);
                if(Reflections[Beam].bHit)TestTrue(Name+TEXT(" analytical plane intersection within 0.1 mm"),FMath::Abs(Reflections[Beam].RangeM-Ideal)<.0001);
            }
        }
        if(Name==TEXT("moving_target"))
        {
            // Jetty PostUpdate projects an acoustic-local point through a
            // world-coordinate camera API; this scene loses target entity 100.
            // Keep that actual reference behavior explicit, while checking UE's
            // physical target velocity independently instead of copying the bug.
            for(int32 Beam=0;Beam<Reflections.Num();++Beam)
            {
                const auto& T=Reflections[Beam];const auto Physical=XoviumSensors::NedToEnu(TargetV)+FVector::CrossProduct(XoviumSensors::NedToEnu(TargetW),T.PositionNedM-FVector(0,0,Depth));
                TestTrue(TEXT("Moving collision point includes target angular velocity"),T.VelocityNedMps.Equals(Physical,1.e-5));
                const auto Axis=XoviumSensors::DvlBeamAxisFrd(C.Dvl.Beams[Beam]);const auto Relative=S.BodyFrdToNed.UnrotateVector(S.VelocityNedMps-Physical);
                TestTrue(TEXT("Published moving-target beam uses physical relative velocity"),Out.Estimates[0].Beams[Beam].VelocityReferenceFrdMps.Equals(Axis*FVector::DotProduct(Axis,Relative),1.e-5));
            }
            TestTrue(TEXT("Pinned Gazebo fixture exposes failed moving-target lookup"),Vector(Messages[0]->AsObject(),TEXT("velocity")).Equals(Vector(J,TEXT("velocity")),1.e-10));
            for(auto& T:Reflections)T.VelocityNedMps=FVector::ZeroVector;
            Out=Dvl->CalculateDvl(S,Reflections);
        }
        for(int32 I=0;I<FMath::Min(Out.Estimates.Num(),Messages.Num());++I)
        {
            const auto R=Messages[I]->AsObject();const auto& E=Out.Estimates[I];const bool Water=E.Mode==EDvlTrackingMode::WaterMass;
            const double VelocityTolerance=Water?1.e-8:FMath::Max(8*BottomStd,TargetW.IsNearlyZero()?1.e-8:.005);
            TestEqual(Name+TEXT(" velocity availability"),E.bHasVelocity,R->GetBoolField(TEXT("has_velocity")));TestEqual(Name+TEXT(" target availability"),E.bHasTarget,R->GetBoolField(TEXT("has_target")));
            auto CheckCov=[&](const TArray<double>& A,const TArray<TSharedPtr<FJsonValue>>& B)
            {
                if(!TestEqual(Name+TEXT(" covariance shape"),A.Num(),B.Num()))return;
                const double Signs[]={1,-1,-1};for(int32 K=0;K<A.Num();++K)TestTrue(Name+TEXT(" covariance in reference FRD"),FMath::Abs(A[K]-B[K]->AsNumber()*Signs[K/3]*Signs[K%3])<1.e-10);
            };
            if(E.bHasVelocity){TestTrue(Name+FString::Printf(TEXT(" reconstructed velocity UE=%s GZ=%s"),*E.VelocityReferenceFrdMps.ToString(),*XoviumSensors::FluToFrd(Vector(R,TEXT("velocity"))).ToString()),E.VelocityReferenceFrdMps.Equals(XoviumSensors::FluToFrd(Vector(R,TEXT("velocity"))),VelocityTolerance));CheckCov(E.VelocityCovariance,R->GetArrayField(TEXT("covariance")));}
            if(E.bHasTarget){TestTrue(Name+FString::Printf(TEXT(" range within Ogre2 cubemap bound UE=%.9f GZ=%.9f"),E.TargetRangeM,R->GetNumberField(TEXT("range"))),FMath::Abs(E.TargetRangeM-R->GetNumberField(TEXT("range")))<(Water?1.e-8:RenderRangeTolerance(E.TargetRangeM,Depth)));TestTrue(Name+TEXT(" range variance"),FMath::Abs(E.TargetRangeVarianceM2-R->GetNumberField(TEXT("range_variance")))<1.e-8);}
            const auto& Beams=R->GetArrayField(TEXT("beams"));TestEqual(Name+TEXT(" beam count"),E.Beams.Num(),Beams.Num());
            for(int32 K=0;K<FMath::Min(E.Beams.Num(),Beams.Num());++K)
            {
                const auto B=Beams[K]->AsObject();const auto& U=E.Beams[K];TestEqual(Name+TEXT(" beam lock"),U.bLocked,B->GetBoolField(TEXT("locked")));TestEqual(Name+TEXT(" beam identity"),U.BeamId,B->GetIntegerField(TEXT("id")));
                if(U.bLocked){TestTrue(Name+FString::Printf(TEXT(" beam %d velocity UE=%s GZ=%s"),K,*U.VelocityReferenceFrdMps.ToString(),*XoviumSensors::FluToFrd(Vector(B,TEXT("velocity"))).ToString()),U.VelocityReferenceFrdMps.Equals(XoviumSensors::FluToFrd(Vector(B,TEXT("velocity"))),VelocityTolerance));TestTrue(Name+FString::Printf(TEXT(" beam %d range UE=%.9f GZ=%.9f"),K,U.RangeM,B->GetNumberField(TEXT("range"))),FMath::Abs(U.RangeM-B->GetNumberField(TEXT("range")))<(Water?1.e-8:RenderRangeTolerance(U.RangeM,Depth)));CheckCov(U.VelocityCovariance,B->GetArrayField(TEXT("covariance")));}
            }
        }
    }
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumVectorFields,"Xovium.Sensors.VectorFieldInterpolationAndTransactions",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumVectorFields::RunTest(const FString&)
{
    FSensorVectorField F;F.bUniform=false;F.TimesSeconds={0,10};F.OriginNedM=FVector::ZeroVector;F.SpacingM=FVector(2,4,8);
    for(double T:F.TimesSeconds)for(int32 Z=0;Z<2;++Z)for(int32 Y=0;Y<2;++Y)for(int32 X=0;X<2;++X)F.Values.Add(FVector(2*X+T,8*Y-T,24*Z+2*T));
    FString Error;TestTrue(TEXT("Valid sampled vector field"),F.Validate(Error));TestTrue(TEXT("Trilinear space / linear time"),F.Sample(FVector(1,2,4),5).Equals(FVector(6,-1,22),1.e-12));
    TestTrue(TEXT("Outside field yields Gazebo zero fallback"),F.Sample(FVector(3,0,0),5).IsZero());TestTrue(TEXT("Outside time yields zero fallback"),F.Sample(FVector(1,2,4),11).IsZero());
    auto Bad=F;Bad.Dimensions=FIntVector(MAX_int32,MAX_int32,MAX_int32);TestFalse(TEXT("Huge dimensions rejected without overflow"),Bad.Validate(Error));Bad=F;Bad.TimesSeconds={10,0};TestFalse(TEXT("Time order validated"),Bad.Validate(Error));Bad=F;Bad.Values.Pop();TestFalse(TEXT("Incomplete grid rejected"),Bad.Validate(Error));
    FDvlWorld W;auto* M=W.Manager();auto* B=W.World->GetSubsystem<USensorWorldSubsystem>();TestTrue(TEXT("Grid transaction accepted"),B->SetVectorField(TEXT("water"),F));TestFalse(TEXT("Grid invisible until boundary"),B->HasVectorField(TEXT("water")));
    FSensorPhysicsState S;S.TimeUs=4000;M->SubmitPhysicsState(S);FVector Value;TestTrue(TEXT("Committed grid available"),B->SampleVectorField(TEXT("water"),FVector(1,2,4),5,Value));TestTrue(TEXT("Committed grid values"),Value.Equals(FVector(6,-1,22),1.e-12));
    B->RemoveVectorField(TEXT("water"));M->SubmitPhysicsState(S);TestTrue(TEXT("Pause preserves active field"),B->HasVectorField(TEXT("water")));S.TimeUs+=4000;M->SubmitPhysicsState(S);TestFalse(TEXT("Field removed at new boundary"),B->HasVectorField(TEXT("water")));return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumDvlNoise,"Xovium.Sensors.DvlNoiseStatisticsAndContinuity",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumDvlNoise::RunTest(const FString&)
{
    FString Text;TSharedPtr<FJsonObject> Fixture,Stats;
    if(!TestTrue(TEXT("Actual Gazebo DVL noise fixture"),FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/gazebo-dvl-reference.json")))&&FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),Fixture)))return false;
    for(const auto& Entry:Fixture->GetArrayField(TEXT("scenarios")))if(Entry->AsObject()->GetStringField(TEXT("name"))==TEXT("bottom_covariance"))Stats=Entry->AsObject()->GetObjectField(TEXT("noise_stats"));
    if(!TestTrue(TEXT("Measured distribution present"),Stats.IsValid()))return false;
    FDvlWorld W;auto* M=W.Manager();auto* Other=W.Manager();auto C=XoviumSensors::Defaults(ESimSensorKind::Dvl);C.SensorId=TEXT("noise-dvl");C.NoiseModels.Add(TEXT("bottom"),Noise(0,.02));
    M->AddSensor(UDvlSensorComponent::StaticClass(),C);Other->AddSensor(UDvlSensorComponent::StaticClass(),C);FSensorPhysicsState S;S.TimeUs=4000;M->SubmitPhysicsState(S);Other->SubmitPhysicsState(S);
    auto* A=CastChecked<UDvlSensorComponent>(M->GetSensor(C.SensorId));auto* B=CastChecked<UDvlSensorComponent>(Other->GetSensor(C.SensorId));const auto T=Targets(C.Dvl);
    const int32 Count=Stats->GetIntegerField(TEXT("count"));TestEqual(TEXT("Ten thousand actual Gazebo noise observations"),Count,10000);
    FVector Mean=FVector::ZeroVector,First;double Rss[9]={};TArray<double> ExpectedCov;bool Identical=true;
    for(int32 I=0;I<Count;++I)
    {
        const auto Estimate=A->CalculateDvl(S,T).Estimates[0];const auto Value=Estimate.VelocityReferenceFrdMps;
        Identical &= Value==B->CalculateDvl(S,T).Estimates[0].VelocityReferenceFrdMps;
        if(I==0){First=Value;ExpectedCov=Estimate.VelocityCovariance;}
        const auto Delta=Value-Mean;Mean+=Delta/(I+1);const auto After=Value-Mean;
        for(int32 Row=0;Row<3;++Row)for(int32 Col=0;Col<3;++Col)Rss[3*Row+Col]+=Delta[Row]*After[Col];
    }
    TestTrue(TEXT("Identical histories/seeds reproduce all DVL samples"),Identical);
    const auto ReferenceMean=XoviumSensors::FluToFrd(Vector(Stats,TEXT("mean")));const auto& RefCov=Stats->GetArrayField(TEXT("covariance"));const double Signs[]={1,-1,-1};
    for(int32 Row=0;Row<3;++Row)
    {
        TestTrue(TEXT("DVL noise mean within five standard errors of Gazebo"),FMath::Abs(Mean[Row]-ReferenceMean[Row])<5*FMath::Sqrt(2*ExpectedCov[4*Row]/Count));
        for(int32 Col=0;Col<3;++Col)
        {
            const int32 I=3*Row+Col;const double Observed=Rss[I]/(Count-1),Reference=RefCov[I]->AsNumber()*Signs[Row]*Signs[Col];
            const double StandardError=FMath::Sqrt((ExpectedCov[4*Row]*ExpectedCov[4*Col]+FMath::Square(ExpectedCov[I]))/(Count-1));
            TestTrue(TEXT("DVL sample covariance agrees with published covariance"),FMath::Abs(Observed-ExpectedCov[I])<5*StandardError);
            TestTrue(TEXT("DVL sample covariance agrees with actual Gazebo distribution"),FMath::Abs(Observed-Reference)<5*FMath::Sqrt(2.)*StandardError);
        }
    }
    C.NoiseModels[TEXT("bottom")].Mean=.1;M->ConfigureSensor(C.SensorId,C);S.TimeUs+=4000;M->SubmitPhysicsState(S);
    const auto Shift=A->CalculateDvl(S,T).Estimates[0].VelocityReferenceFrdMps-B->CalculateDvl(S,T).Estimates[0].VelocityReferenceFrdMps;
    TestTrue(TEXT("DVL noise edit preserves the next random draw"),Shift.Equals(FVector(0,0,.1/FMath::Cos(UE_DOUBLE_PI/6)),1.e-10));
    C.NoiseModels[TEXT("bottom")].Mean=0;M->ConfigureSensor(C.SensorId,C);M->ResetSensor(C.SensorId);S.TimeUs+=4000;M->SubmitPhysicsState(S);
    TestTrue(TEXT("Explicit reset replays first DVL sample"),A->CalculateDvl(S,T).Estimates[0].VelocityReferenceFrdMps==First);
    FSensorVectorField Water;W.World->GetSubsystem<USensorWorldSubsystem>()->SetVectorField(TEXT("water_velocity"),Water);
    C.Dvl.BottomMode=EDvlTrackingSwitch::Never;C.Dvl.WaterMode=EDvlTrackingSwitch::Always;C.NoiseModels.Add(TEXT("water_mass"),Noise(3));M->ConfigureSensor(C.SensorId,C);S.TimeUs+=4000;M->SubmitPhysicsState(S);
    TestTrue(TEXT("Default Jetty water behavior discards noise result"),A->CalculateDvl(S,T).Estimates[0].VelocityReferenceFrdMps.IsNearlyZero(1.e-10));
    C.Dvl.bApplyWaterNoise=true;M->ConfigureSensor(C.SensorId,C);S.TimeUs+=4000;M->SubmitPhysicsState(S);
    TestTrue(TEXT("Explicit corrected water-noise extension applies mean"),A->CalculateDvl(S,T).Estimates[0].VelocityReferenceFrdMps.Equals(FVector(0,0,3/FMath::Cos(UE_DOUBLE_PI/6)),1.e-10));
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumDvlLifecycle,"Xovium.Sensors.DvlLifecycleMountsAndProfiles",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumDvlLifecycle::RunTest(const FString&)
{
    FDvlWorld W;auto* M=W.Manager();auto* Other=W.Manager();auto* Bus=W.World->GetSubsystem<USensorWorldSubsystem>();FSensorVectorField Water;Water.UniformValue=FVector(.5,.2,.1);Bus->SetVectorField(TEXT("water_velocity"),Water);
    auto C=XoviumSensors::Defaults(ESimSensorKind::Dvl);C.SensorId=TEXT("model-dvl-id");C.UpdateRateHz=250;C.NoiseStdDev=0;C.Dvl.BottomMode=EDvlTrackingSwitch::Never;C.Dvl.WaterMode=EDvlTrackingSwitch::Always;
    M->AddSensor(UDvlSensorComponent::StaticClass(),C);Other->AddSensor(UDvlSensorComponent::StaticClass(),C);FSensorPhysicsState S;S.TimeUs=4000;S.VelocityNedMps=FVector(2,3,4);M->SubmitPhysicsState(S);Other->SubmitPhysicsState(S);
    auto* D=Cast<UDvlSensorComponent>(M->GetSensor(C.SensorId));if(!TestNotNull(TEXT("DVL component"),D))return false;
    TestTrue(TEXT("Water measures relative flow"),D->GetSensorStatus().LastDvl.Estimates[0].VelocityReferenceFrdMps.Equals(S.VelocityNedMps-Water.UniformValue,1.e-10));
    TestNotEqual(TEXT("Shared model ID routes by vehicle too"),D->GetSensorStatus().LastDvl.VehicleId,Other->GetSensor(C.SensorId)->GetSensorStatus().LastDvl.VehicleId);
    C.PositionFluM=FVector(2,0,0);C.RotationFluRad.Z=UE_DOUBLE_PI/2;M->ConfigureSensor(C.SensorId,C);S.AngularVelocityNedRadps=FVector(0,0,3);S.TimeUs+=4000;M->SubmitPhysicsState(S);
    TestTrue(TEXT("Mounted DVL offset and orientation"),D->GetSensorStatus().LastDvl.Estimates[0].VelocityReferenceFrdMps.Equals(FVector(-8.8,1.5,3.9),1.e-9));
    M->EnableSensor(C.SensorId,false);S.TimeUs+=4000;M->SubmitPhysicsState(S);const auto Count=D->GetSensorStatus().SampleCount;S.TimeUs+=4000;M->SubmitPhysicsState(S);TestEqual(TEXT("Disabled DVL does not sample"),D->GetSensorStatus().SampleCount,Count);
    M->EnableSensor(C.SensorId,true);S.TimeUs+=4000;M->SubmitPhysicsState(S);TestEqual(TEXT("Re-enabled DVL samples fresh state"),D->GetSensorStatus().SampleCount,Count+1);
    auto Bad=C;Bad.Dvl.Beams[1].Id=Bad.Dvl.Beams[0].Id;TestFalse(TEXT("Duplicate beam IDs rejected atomically"),M->ConfigureSensor(C.SensorId,Bad));TestFalse(TEXT("Bad beams not queued"),M->HasPendingChanges());Bad=C;Bad.Dvl.Resolution=1.e-9;TestFalse(TEXT("Excessive ray workload rejected"),M->ConfigureSensor(C.SensorId,Bad));Bad=C;Bad.Dvl.WaterBins=1;TestFalse(TEXT("Invalid bin variance denominator rejected"),M->ConfigureSensor(C.SensorId,Bad));
    M->SetProfileIdentity(TEXT("dvl-profile-test"),0);TestTrue(TEXT("DVL profile save"),M->SaveSensorConfiguration());TestTrue(TEXT("DVL profile load"),M->LoadSensorConfiguration());S.TimeUs+=4000;M->SubmitPhysicsState(S);D=Cast<UDvlSensorComponent>(M->GetSensor(C.SensorId));TestEqual(TEXT("Full beam configuration round trips"),D->Configuration.Dvl.Beams[2].RotationRad,C.Dvl.Beams[2].RotationRad);IFileManager::Get().Delete(*M->GetProfilePath());
    C=D->Configuration;C.Dvl.BottomMode=EDvlTrackingSwitch::Always;C.Dvl.WaterMode=EDvlTrackingSwitch::Never;C.PositionFluM=C.RotationFluRad=FVector::ZeroVector;M->ConfigureSensor(C.SensorId,C);S.TimeUs+=4000;M->SubmitPhysicsState(S);
    auto T=Targets(C.Dvl,FVector(1,0,0));S.VelocityNedMps=FVector(3,2,1);S.AngularVelocityNedRadps=FVector::ZeroVector;
    auto Reading=D->CalculateDvl(S,T);TestTrue(TEXT("Moving reflection targets are subtracted"),Reading.Estimates[0].VelocityReferenceFrdMps.Equals(FVector(2,2,1),1.e-10));T[0].bHit=false;T[1].bHit=false;TestFalse(TEXT("Two beams do not invent a 3D velocity"),D->CalculateDvl(S,T).Estimates[0].bHasVelocity);
    for(auto& B:C.Dvl.Beams)B.TiltRad=0;M->ConfigureSensor(C.SensorId,C);S.TimeUs+=4000;M->SubmitPhysicsState(S);TestFalse(TEXT("Rank-deficient beams report unobservable velocity"),D->CalculateDvl(S,Targets(C.Dvl)).Estimates[0].bHasVelocity);
    int32 Calls=0;const auto Handle=Bus->OnNativeDvlMeasurement.AddLambda([&](const FDvlMeasurement& V){if(V.VehicleId==M->VehicleId){++Calls;M->RemoveSensor(V.SensorId);}});S.TimeUs+=4000;M->SubmitPhysicsState(S);S.TimeUs+=4000;M->SubmitPhysicsState(S);TestEqual(TEXT("Removal during callback publishes once"),Calls,1);TestNull(TEXT("Removal destroys DVL registration"),M->GetSensor(C.SensorId));Bus->OnNativeDvlMeasurement.Remove(Handle);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumDvlBenchmark,"Xovium.Sensors.DvlCollisionBenchmark",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumDvlBenchmark::RunTest(const FString&)
{
    FDvlWorld W(true);W.Box(FVector(0,0,-8001),FVector(50000,50000,1));auto* Bus=W.World->GetSubsystem<USensorWorldSubsystem>();FSensorVectorField Field;Field.UniformValue=FVector(.4,.1,0);Bus->SetVectorField(TEXT("water_velocity"),Field);
    constexpr int32 Vehicles=4,PerVehicle=2,Steps=5000;TArray<USensorManagerComponent*> Managers;
    auto C=XoviumSensors::Defaults(ESimSensorKind::Dvl);C.Dvl.WaterMode=EDvlTrackingSwitch::Always;C.UpdateRateHz=30;
    TArray<XoviumSensors::FDvlRay> Rays;FString Error;TestTrue(TEXT("Benchmark scan valid"),XoviumSensors::BuildDvlScan(C.Dvl,Rays,Error));
    for(int32 V=0;V<Vehicles;++V)
    {
        auto* M=W.Manager();M->SetPhysicsRateHz(1000);Managers.Add(M);
        for(int32 I=0;I<PerVehicle;++I){C.SensorId=FString::Printf(TEXT("shared-model-dvl-%d"),I);C.PositionFluM=FVector(.1*I,0,0);M->AddSensor(UDvlSensorComponent::StaticClass(),C);}
    }
    int64 Count=0;bool AllValid=true;TSet<FGuid> Routes;
    const auto Handle=Bus->OnNativeDvlMeasurement.AddLambda([&](const FDvlMeasurement& D){++Count;Routes.Add(D.VehicleId);AllValid &= D.Validate()&&D.Estimates.Num()==2&&D.Estimates[0].bHasVelocity&&D.Estimates[1].bHasVelocity;});
    FSensorPhysicsState S;S.VelocityNedMps=FVector(2,1,0);const double Start=FPlatformTime::Seconds();
    for(int32 I=1;I<=Steps;++I){S.TimeUs=I*1000;for(int32 V=0;V<Vehicles;++V){S.PositionNedM=FVector(V*10,0,0);Managers[V]->SubmitPhysicsState(S);}}
    const double Elapsed=FPlatformTime::Seconds()-Start;Bus->OnNativeDvlMeasurement.Remove(Handle);
    TestEqual(TEXT("Four DVL vehicle routes"),Routes.Num(),Vehicles);TestEqual(TEXT("30 Hz DVL deliveries over five seconds"),Count,int64(Vehicles*PerVehicle*150));TestTrue(TEXT("All bottom/water estimates valid"),AllValid);
    auto Result=MakeShared<FJsonObject>();Result->SetNumberField(TEXT("vehicles"),Vehicles);Result->SetNumberField(TEXT("sensors_per_vehicle"),PerVehicle);Result->SetNumberField(TEXT("rate_hz"),30);Result->SetNumberField(TEXT("rays_per_sample"),Rays.Num());Result->SetNumberField(TEXT("water_bins_per_beam"),C.Dvl.WaterBins);Result->SetNumberField(TEXT("samples"),Count);Result->SetNumberField(TEXT("elapsed_seconds"),Elapsed);Result->SetNumberField(TEXT("microseconds_per_sample"),Elapsed*1.e6/Count);Result->SetStringField(TEXT("scope"),TEXT("Actual Chaos collision cone queries, bottom/water SVD, noise, manager scheduling and typed bus; prescribed 1000 Hz states. Excludes physics advancement and rendering."));
    FString Json;FJsonSerializer::Serialize(Result,TJsonWriterFactory<>::Create(&Json));const auto Dir=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorBenchmarks"));IFileManager::Get().MakeDirectory(*Dir,true);
    TestTrue(TEXT("DVL benchmark saved"),FFileHelper::SaveStringToFile(Json,*FPaths::Combine(Dir,TEXT("dvl-collision.json"))));AddInfo(FString::Printf(TEXT("DVL collision benchmark: %lld packets, %.6f s, %.3f us/sample"),static_cast<long long>(Count),Elapsed,Elapsed*1.e6/Count));return true;
}
#endif
