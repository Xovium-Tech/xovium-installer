#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "DvlSensorComponent.h"
#include "EnvironmentalDatasetAsset.h"
#include "SensorManagerComponent.h"
#include "SensorWorldSubsystem.h"
#include "SensorDefinition.h"
#include "SensorJson.h"
#include "Components/BoxComponent.h"
#include "Physics/Experimental/PhysScene_Chaos.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"
#include "Serialization/JsonSerializer.h"

namespace
{
FVector V(const TSharedPtr<FJsonObject>& J,const TCHAR* Key)
{const auto& A=J->GetArrayField(Key);return FVector(A[0]->AsNumber(),A[1]->AsNumber(),A[2]->AsNumber());}
void Evidence(const TCHAR* Name,const TSharedPtr<FJsonObject>& J)
{FString Text;FJsonSerializer::Serialize(J.ToSharedRef(),TJsonWriterFactory<>::Create(&Text));const auto Dir=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorBenchmarks"));IFileManager::Get().MakeDirectory(*Dir,true);FFileHelper::SaveStringToFile(Text,*FPaths::Combine(Dir,Name));}
FSensorEnvironmentalDataset ReadDataset(const TSharedPtr<FJsonObject>& J,double Heading)
{
    FSensorEnvironmentalDataset D;D.bStaticTime=J->GetBoolField(TEXT("static_time"));D.Reference.GazeboHeadingRad=Heading;
    switch(J->GetIntegerField(TEXT("reference")))
    {
        case 1:D.Reference.Coordinates=J->GetBoolField(TEXT("degrees_metadata"))?EEnvironmentalCoordinates::GeodeticDegrees:EEnvironmentalCoordinates::GeodeticRadians;break;
        case 2:D.Reference.Coordinates=EEnvironmentalCoordinates::Ecef;break;
        case 3:D.Reference.Coordinates=EEnvironmentalCoordinates::WorldEnu;break;
        case 4:D.Reference.Coordinates=EEnvironmentalCoordinates::GazeboLocal;break;
        default:checkNoEntry();
    }
    for(const auto& Entry:J->GetArrayField(TEXT("variables")))
    {
        const auto F=Entry->AsObject();auto& Field=D.Variables.AddDefaulted_GetRef();Field.Name=F->GetStringField(TEXT("name"));Field.Units=TEXT("m/s");
        for(const auto& Value:F->GetArrayField(TEXT("points")))
        {const auto P=Value->AsObject();auto& Point=Field.Field.Points.AddDefaulted_GetRef();Point.TimeSeconds=P->GetNumberField(TEXT("time"));Point.Coordinates=V(P,TEXT("coordinates"));Point.Value=P->GetNumberField(TEXT("value"));}
    }
    return D;
}
FSensorEnvironmentalDataset Uniform(bool Independent=false,bool Static=false)
{
    FSensorEnvironmentalDataset D;D.Reference.Coordinates=EEnvironmentalCoordinates::WorldEnu;D.bStaticTime=Static;
    const TCHAR* Names[]={TEXT("u"),TEXT("v"),TEXT("w")};
    for(int32 Axis=0;Axis<3;++Axis)
    {
        auto& Field=D.Variables.AddDefaulted_GetRef();Field.Name=Names[Axis];Field.Units=TEXT("m/s");
        TArray<double> Times=Static?TArray<double>{0}:Independent&&Axis==2?TArray<double>{0,2,4}:TArray<double>{0,1,2};
        for(double Time:Times)for(double X:{-1000.,1000.})for(double Y:{-1000.,1000.})for(double Z:{-1000.,1000.})
        {auto& P=Field.Field.Points.AddDefaulted_GetRef();P.TimeSeconds=Time;P.Coordinates=FVector(X,Y,Z);P.Value=Axis+1+Time*Time;}
    }
    return D;
}
struct FWorld
{
    UWorld* W;USensorWorldSubsystem* Bus;USensorManagerComponent* M;int64 Time=0;
    explicit FWorld(bool Physics=false)
    {
        const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(Physics).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(Physics).CreateFXSystem(false);
        W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);GEngine->CreateNewWorldContext(EWorldType::Game).SetCurrentWorld(W);Bus=W->GetSubsystem<USensorWorldSubsystem>();M=Manager();
    }
    USensorManagerComponent* Manager()
    {
        auto* A=W->SpawnActor<AActor>();auto* Root=NewObject<USceneComponent>(A);A->SetRootComponent(Root);Root->RegisterComponent();
        auto* Manager=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(Manager);Manager->RegisterComponent();return Manager;
    }
    FSimSensorConfiguration Config(const TCHAR* Id)
    {auto C=XoviumSensors::Defaults(ESimSensorKind::Dvl);C.SensorId=Id;C.UpdateRateHz=250;C.NoiseStdDev=0;C.Dvl.WaterSource=EDvlWaterSource::EnvironmentalDataset;C.Dvl.BottomMode=EDvlTrackingSwitch::Never;C.Dvl.WaterMode=EDvlTrackingSwitch::Always;return C;}
    void Step(){FSensorPhysicsState S;S.TimeUs=(Time+=4000);M->SubmitPhysicsState(S);}
    UDvlSensorComponent* Sensor(const FString& Id){return Cast<UDvlSensorComponent>(M->GetSensor(Id));}
    ~FWorld(){GEngine->DestroyWorldContext(W);W->DestroyWorld(false);}
};
TArray<FDvlBeamTarget> EmptyTargets(const FDvlConfiguration& C)
{TArray<FDvlBeamTarget> Targets;for(const auto& Beam:C.Beams){FDvlBeamTarget T;T.BeamId=Beam.Id;Targets.Add(T);}return Targets;}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDvlEnvironmentalReference,"Xovium.Sensors.DvlEnvironmentalGazeboReference",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FDvlEnvironmentalReference::RunTest(const FString&)
{
    FString Text;TSharedPtr<FJsonObject> Fixture;
    if(!TestTrue(TEXT("Actual DVL table fixture"),FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/gazebo-dvl-environment-reference.json")))&&FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),Fixture)))return false;
    int32 Compared=0,Rejected=0,SafeFailures=0,ExplicitDeviations=0;double MaximumError=0;
    for(const auto& Entry:Fixture->GetArrayField(TEXT("scenarios")))
    {
        const auto J=Entry->AsObject();const auto Name=J->GetStringField(TEXT("name"));FWorld W;auto C=W.Config(TEXT("dvl-table"));
        const auto& Names=J->GetArrayField(TEXT("variables"));C.Dvl.WaterDataset.VariableX=Names[0]->AsString();C.Dvl.WaterDataset.VariableY=Names[1]->AsString();C.Dvl.WaterDataset.VariableZ=Names[2]->AsString();
        if(!J->GetBoolField(TEXT("config_accepted")))
        {FString Error;TestFalse(Name+TEXT(" rejected atomically"),C.Validate(Error));++Rejected;continue;}
        auto Data=ReadDataset(J->GetObjectField(TEXT("dataset")),J->GetNumberField(TEXT("heading_rad")));
        TestTrue(Name+TEXT(" shared dataset accepted"),W.Bus->SetEnvironmentalDataset(C.Dvl.WaterDataset.DatasetId,Data));
        if(!TestFalse(Name+TEXT(" create DVL: ")+W.M->LastError,W.M->AddSensor(UDvlSensorComponent::StaticClass(),C).IsEmpty()))continue;
        FSensorPhysicsState S;const auto Origin=V(J,TEXT("origin_deg_m"));S.OriginLatitudeDeg=Origin.X;S.OriginLongitudeDeg=Origin.Y;S.OriginAltitudeM=Origin.Z;
        S.PositionNedM=XoviumSensors::NedToEnu(V(J,TEXT("position")));S.CenterOfMassNedM=S.PositionNedM;S.VelocityNedMps=XoviumSensors::NedToEnu(V(J,TEXT("velocity")));
        S.BodyFrdToNed=XoviumSensors::RpyRotation(FVector(UE_DOUBLE_PI,0,UE_DOUBLE_PI/2))*XoviumSensors::RpyRotation(V(J,TEXT("rpy")))*XoviumSensors::RpyRotation(FVector(UE_DOUBLE_PI,0,0));
        int64 Previous=-1;bool Rewound=false;
        for(const auto& Step:J->GetArrayField(TEXT("steps")))
        {
            const auto Q=Step->AsObject();S.TimeUs=FMath::RoundToInt64(Q->GetNumberField(TEXT("time"))*1.e6);
            if(S.TimeUs<Previous)Rewound=true;
            if(Rewound){++ExplicitDeviations;continue;} // Native fresh-state contract rejects rewind; tested directly below.
            if(Q->GetBoolField(TEXT("replacement")))TestTrue(Name+TEXT(" queue replacement"),W.Bus->SetEnvironmentalDataset(C.Dvl.WaterDataset.DatasetId,ReadDataset(J->GetObjectField(TEXT("replacement")),J->GetNumberField(TEXT("heading_rad")))));
            auto* Before=W.Sensor(C.SensorId);const int64 Count=Before?Before->GetNativeSensorStatus().SampleCount:0;
            W.M->SubmitPhysicsState(S);auto* Sensor=W.Sensor(C.SensorId);if(!TestNotNull(Name+TEXT(" native sensor"),Sensor))break;
            const bool Fresh=S.TimeUs!=Previous;
            if(!Fresh)TestEqual(Name+TEXT(" repeated states do not publish"),Sensor->GetNativeSensorStatus().SampleCount,Count);
            else TestEqual(Name+TEXT(" actual boundary timestamp"),Sensor->GetNativeSensorStatus().LastTimeUs,S.TimeUs);
            const auto Native=Sensor->CalculateDvl(S,EmptyTargets(C.Dvl));
            if(!TestTrue(Name+TEXT(" valid native estimate"),Native.Validate()&&Native.Estimates.Num()==1&&Native.Estimates[0].bHasVelocity))break;
            const auto& Out=Native.Estimates[0];TestTrue(Name+TEXT(" revision reported"),Out.WaterDataset.bBound&&Out.WaterDataset.DatasetRevision.IsValid());
            if(!Q->GetStringField(TEXT("exception")).IsEmpty()){++SafeFailures;Previous=S.TimeUs;continue;}
            // Independent Y/Z source cursors are unsafe; native deliberately uses its own Z cursor.
            // Repeated terminal timestamps also deliberately reuse the native boundary's cursor.
            if((Name==TEXT("independent_timelines")&&S.TimeUs>0)||(Name==TEXT("y_only_terminal_exhaustion")&&!Fresh))
            {++ExplicitDeviations;Previous=S.TimeUs;continue;}
            const auto& Messages=Q->GetArrayField(TEXT("messages"));const auto Expected=Messages.Last()->AsObject();
            const auto ExpectedVelocity=XoviumSensors::FluToFrd(V(Expected,TEXT("velocity")));
            const double Error=(Out.VelocityReferenceFrdMps-ExpectedVelocity).GetAbsMax();MaximumError=FMath::Max(MaximumError,Error);
            TestTrue(Name+TEXT(" actual source water velocity within 1e-8 m/s"),Error<=1.e-8);
            TestTrue(Name+TEXT(" source water range"),FMath::Abs(Out.TargetRangeM-Expected->GetNumberField(TEXT("range")))<1.e-8);
            const auto& Beams=Expected->GetArrayField(TEXT("beams"));TestEqual(Name+TEXT(" beam count"),Out.Beams.Num(),Beams.Num());
            for(int32 I=0;I<FMath::Min(Out.Beams.Num(),Beams.Num());++I)
            {
                const auto B=Beams[I]->AsObject();TestTrue(Name+TEXT(" source beam velocity"),Out.Beams[I].VelocityReferenceFrdMps.Equals(XoviumSensors::FluToFrd(V(B,TEXT("velocity"))),1.e-8));
                const auto& Cov=B->GetArrayField(TEXT("covariance"));const double Sign[]={1,-1,-1};
                for(int32 K=0;K<9;++K)TestTrue(Name+TEXT(" source bin covariance"),FMath::Abs(Out.Beams[I].VelocityCovariance[K]-Sign[K/3]*Sign[K%3]*Cov[K]->AsNumber())<1.e-8);
            }
            if(Name==TEXT("invalid_replacement_retains_old")||Name==TEXT("variable_case_sensitive"))TestEqual(Name+TEXT(" invalid replacement diagnosed"),Out.WaterDataset.bUsingPreviousDataset,S.TimeUs>=1000000);
            ++Compared;Previous=S.TimeUs;
        }
        if(J->HasField(TEXT("process_failure")))
        {
            S.TimeUs=2000000;W.M->SubmitPhysicsState(S);auto* Sensor=W.Sensor(C.SensorId);
            TestTrue(TEXT("Terminal foreign-cursor crash is safely handled natively"),Sensor&&Sensor->GetNativeSensorStatus().LastDvl.Validate()&&Sensor->GetNativeSensorStatus().LastDvl.Estimates[0].bHasVelocity);++SafeFailures;
        }
    }
    TestEqual(TEXT("All safe source water outputs accounted for"),Compared,85);TestEqual(TEXT("Explicit cursor contract differences"),ExplicitDeviations,6);
    TestEqual(TEXT("All-empty source configuration rejected"),Rejected,1);TestEqual(TEXT("Three source exceptions and one source crash handled safely"),SafeFailures,4);
    auto R=MakeShared<FJsonObject>();R->SetNumberField(TEXT("compared_water_messages"),Compared);R->SetNumberField(TEXT("maximum_velocity_error_mps"),MaximumError);R->SetNumberField(TEXT("rejected_configurations"),Rejected);R->SetNumberField(TEXT("safe_source_failure_cases"),SafeFailures);R->SetNumberField(TEXT("explicit_cursor_contract_deviations"),ExplicitDeviations);Evidence(TEXT("dvl-environment-comparison.json"),R);return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDvlEnvironmentalSafety,"Xovium.Sensors.DvlEnvironmentalCursorSafety",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FDvlEnvironmentalSafety::RunTest(const FString&)
{
    FString Error;auto Data=Uniform(true);TSharedPtr<const FCompiledSensorEnvironmentalDataset> Compiled;
    TestTrue(TEXT("Independent timelines compiled"),FCompiledSensorEnvironmentalDataset::Compile(Data,Compiled,Error));FDvlEnvironmentalConfiguration C;FDvlEnvironmentalBinding Binding;Binding.Bind(C,Compiled);
    FSensorPhysicsState S;FVector Value;int32 Missing=0;S.TimeUs=1500000;
    TestTrue(TEXT("Independent cursor lookup"),Binding.Sample(S,FVector::ZeroVector,Value,Missing,Error));TestTrue(TEXT("Each axis interpolates its own time slices"),Value.Equals(FVector(4.5,3.5,-6),1.e-12));TestEqual(TEXT("All axes available"),Missing,0);
    S.TimeUs=2000000;Binding.Sample(S,FVector::ZeroVector,Value,Missing,Error);TestTrue(TEXT("Terminal lookup uses its owning grid"),Value.Equals(FVector(6,5,-7),1.e-12));
    Binding.Sample(S,FVector::ZeroVector,Value,Missing,Error);TestTrue(TEXT("Repeated queries reuse the boundary cursor"),Value.Equals(FVector(6,5,-7),1.e-12));
    S.TimeUs=2500000;Binding.Sample(S,FVector::ZeroVector,Value,Missing,Error);TestTrue(TEXT("Exhausted Y cannot invalidate live Z"),Value.Equals(FVector(0,0,-10),1.e-12));TestEqual(TEXT("Only exhausted axes fall back"),Missing,2);
    S.TimeUs=1000000;const auto Before=Value;TestFalse(TEXT("Rewind requires explicit reset"),Binding.Sample(S,FVector::ZeroVector,Value,Missing,Error));TestEqual(TEXT("Rejected lookup retains output"),Value,Before);
    Binding.Reset();C.VariableX.Reset();C.VariableY.Reset();Binding.Bind(C,Compiled);S.TimeUs=1500000;TestTrue(TEXT("Z-only source failure is safe"),Binding.Sample(S,FVector::ZeroVector,Value,Missing,Error));TestTrue(TEXT("Z-only data uses Z cursor"),Value.Equals(FVector(0,0,-6),1.e-12));TestEqual(TEXT("Absent axes are intentional zeros"),Missing,0);
    auto Static=Uniform(false,true);TestTrue(TEXT("Static field compiled"),FCompiledSensorEnvironmentalDataset::Compile(Static,Compiled,Error));C=FDvlEnvironmentalConfiguration();Binding.Bind(C,Compiled);S.TimeUs=100000000;
    Binding.Sample(S,FVector::ZeroVector,Value,Missing,Error);TestTrue(TEXT("Source-compatible single-slice fallback"),Value.IsZero());TestEqual(TEXT("Fallback diagnostics count all configured axes"),Missing,3);TestTrue(TEXT("Ignored static metadata is visible"),Binding.GetStatus().bIgnoringStaticTime);
    C.bRespectDatasetMetadata=true;Binding.Bind(C,Compiled);Binding.Sample(S,FVector::ZeroVector,Value,Missing,Error);TestTrue(TEXT("Explicit native static metadata extension"),Value.Equals(FVector(2,1,-3),1.e-12));TestFalse(TEXT("Extension no longer ignores metadata"),Binding.GetStatus().bIgnoringStaticTime);
    auto Bad=Static;Bad.Variables[2].Name=TEXT("W");TSharedPtr<const FCompiledSensorEnvironmentalDataset> Invalid;FCompiledSensorEnvironmentalDataset::Compile(Bad,Invalid,Error);const auto Revision=Binding.GetStatus().DatasetRevision;
    Binding.Bind(C,Invalid);TestTrue(TEXT("Case-sensitive missing variable retains owned old data"),Binding.GetStatus().bUsingPreviousDataset);TestEqual(TEXT("Retained revision"),Binding.GetStatus().DatasetRevision,Revision);
    Compiled.Reset();Binding.Sample(S,FVector::ZeroVector,Value,Missing,Error);TestTrue(TEXT("Old data remains alive after registry owner releases it"),Value.Equals(FVector(2,1,-3),1.e-12));
    Binding.Bind(C,nullptr);TestFalse(TEXT("Explicit removal clears binding"),Binding.GetStatus().bBound);TestFalse(TEXT("Removed data cannot be sampled"),Binding.Sample(S,FVector::ZeroVector,Value,Missing,Error));
    C.VariableZ=TEXT("W");Binding.Bind(C,Invalid);TestTrue(TEXT("Changed case-sensitive binding resolves new variable"),Binding.GetStatus().bBound);
    auto WrongUnits=Static;WrongUnits.Variables[0].Units=TEXT("Pa");FCompiledSensorEnvironmentalDataset::Compile(WrongUnits,Compiled,Error);
    C=FDvlEnvironmentalConfiguration();TestFalse(TEXT("Pressure data cannot masquerade as water velocity"),C.ValidateVariables(*Compiled,Error));
    auto Degrees=Uniform();Degrees.Reference.Coordinates=EEnvironmentalCoordinates::GeodeticDegrees;
    S=FSensorPhysicsState();S.OriginLatitudeDeg=47;S.OriginLongitudeDeg=8;S.OriginAltitudeM=500;S.TimeUs=500000;
    for(auto& Field:Degrees.Variables)for(auto& P:Field.Field.Points)
        P.Coordinates=FVector(47+P.Coordinates.X*.001,8+P.Coordinates.Y*.001,500+P.Coordinates.Z*.1);
    TestTrue(TEXT("Geodetic degree current compiled"),FCompiledSensorEnvironmentalDataset::Compile(Degrees,Compiled,Error));
    Binding.Bind(C,Compiled);Binding.Sample(S,FVector::ZeroVector,Value,Missing,Error);
    TestTrue(TEXT("Source-compatible radian query misses actual degree grid"),Value.IsZero());TestEqual(TEXT("Degree mismatch fallbacks visible"),Missing,3);TestTrue(TEXT("Ignored degree metadata visible"),Binding.GetStatus().bIgnoringAngleUnits);
    C.bRespectDatasetMetadata=true;Binding.Bind(C,Compiled);Binding.Sample(S,FVector::ZeroVector,Value,Missing,Error);
    TestTrue(TEXT("Native metadata extension uses degree coordinates and ENU values"),Value.Equals(FVector(2.5,1.5,-3.5),1.e-12));TestEqual(TEXT("Degree grid supported under explicit extension"),Missing,0);
    auto Status=Binding.GetStatus();TestTrue(TEXT("Valid table status"),Status.Validate());Status.TimeSupportedAxes.Z=2;TestFalse(TEXT("Invalid axis support rejected"),Status.Validate());
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDvlEnvironmentalLifecycle,"Xovium.Sensors.DvlEnvironmentalLifecycle",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FDvlEnvironmentalLifecycle::RunTest(const FString&)
{
    FWorld W;auto C=W.Config(TEXT("shared-id"));C.Dvl.bApplyWaterNoise=true;C.NoiseStdDev=.01;C.Seed=99;
    auto Data=Uniform();for(auto& F:Data.Variables)for(auto& P:F.Field.Points)P.TimeSeconds*=10;
    TestTrue(TEXT("Shared dataset queued"),W.Bus->SetEnvironmentalDataset(C.Dvl.WaterDataset.DatasetId,Data));
    auto* Twin=W.Manager();W.M->AddSensor(UDvlSensorComponent::StaticClass(),C);Twin->AddSensor(UDvlSensorComponent::StaticClass(),C);
    auto Step=[&]{W.Step();FSensorPhysicsState S;S.TimeUs=W.Time;Twin->SubmitPhysicsState(S);};
    Step();auto* Sensor=W.Sensor(C.SensorId);auto* Peer=Cast<UDvlSensorComponent>(Twin->GetSensor(C.SensorId));if(!TestNotNull(TEXT("Managed table DVL"),Sensor)||!TestNotNull(TEXT("Second vehicle with same ID"),Peer))return false;
    auto Velocity=[&](UDvlSensorComponent* P){return P->GetNativeSensorStatus().LastDvl.Estimates[0].VelocityReferenceFrdMps;};
    TestTrue(TEXT("Stable per-instance routes"),Sensor->GetNativeSensorStatus().LastDvl.VehicleId!=Peer->GetNativeSensorStatus().LastDvl.VehicleId);
    TestTrue(TEXT("Identical histories/seeds reproduce noisy estimates"),Velocity(Sensor).Equals(Velocity(Peer),0));
    const auto Revision=Sensor->GetWaterDatasetStatus().DatasetRevision;TestEqual(TEXT("Vehicles share immutable compiled data"),Peer->GetWaterDatasetStatus().DatasetRevision,Revision);
    const auto Count=Sensor->GetNativeSensorStatus().SampleCount;FSensorPhysicsState Repeated;Repeated.TimeUs=W.Time;W.M->SubmitPhysicsState(Repeated);TestEqual(TEXT("Pause/repeat does not sample"),Sensor->GetNativeSensorStatus().SampleCount,Count);
    auto Changed=C;Changed.Seed=101;TestTrue(TEXT("Seed configuration queued without reset"),W.M->ConfigureSensor(C.SensorId,Changed));Step();TestTrue(TEXT("Configuration preserves random state until reset"),Velocity(Sensor).Equals(Velocity(Peer),0));TestEqual(TEXT("Configuration preserves dataset revision"),Sensor->GetWaterDatasetStatus().DatasetRevision,Revision);
    auto Missing=Data;Missing.Variables.RemoveAt(2);TestTrue(TEXT("Invalid-for-DVL dataset is a valid registry transaction"),W.Bus->SetEnvironmentalDataset(C.Dvl.WaterDataset.DatasetId,Missing));
    TestFalse(TEXT("Replacement waits for boundary"),Sensor->GetWaterDatasetStatus().bUsingPreviousDataset);Step();TestTrue(TEXT("Invalid replacement retains old data with diagnostic"),Sensor->GetWaterDatasetStatus().bUsingPreviousDataset&&!Sensor->GetWaterDatasetStatus().Diagnostic.IsEmpty());TestEqual(TEXT("Retains owned valid revision"),Sensor->GetWaterDatasetStatus().DatasetRevision,Revision);
    Changed=Sensor->Configuration;Changed.UpdateRateHz=100;TestTrue(TEXT("Rate edits remain valid while retaining a previous dataset"),W.M->ConfigureSensor(C.SensorId,Changed));Step();TestEqual(TEXT("New rate applied"),Sensor->Configuration.UpdateRateHz,100.);
    auto Bad=Changed;Bad.Dvl.WaterDataset.VariableZ=TEXT("absent");TestFalse(TEXT("Invalid new variable rejected atomically"),W.M->ConfigureSensor(C.SensorId,Bad));TestEqual(TEXT("Binding unchanged after rejected config"),Sensor->Configuration.Dvl.WaterDataset.VariableZ,Changed.Dvl.WaterDataset.VariableZ);
    auto New=Data;for(auto& F:New.Variables)for(auto& P:F.Field.Points)P.Value+=10;W.Bus->SetEnvironmentalDataset(C.Dvl.WaterDataset.DatasetId,New);Step();TestFalse(TEXT("Valid replacement clears retention warning"),Sensor->GetWaterDatasetStatus().bUsingPreviousDataset);TestTrue(TEXT("Valid replacement gets new revision"),Sensor->GetWaterDatasetStatus().DatasetRevision!=Revision);
    TestTrue(TEXT("Disable queued"),W.M->EnableSensor(C.SensorId,false));Step();const auto DisabledCount=Sensor->GetNativeSensorStatus().SampleCount;for(int32 I=0;I<4;++I)Step();TestEqual(TEXT("Disabled DVL does not publish"),Sensor->GetNativeSensorStatus().SampleCount,DisabledCount);
    W.M->EnableSensor(C.SensorId,true);W.M->ResetSensor(C.SensorId);Step();TestTrue(TEXT("Reset/re-enable restores sampling"),Sensor->GetNativeSensorStatus().SampleCount>0);
    W.Bus->RemoveEnvironmentalDataset(C.Dvl.WaterDataset.DatasetId);for(int32 I=0;I<4;++I)Step();TestFalse(TEXT("Removal marks water data unavailable"),Sensor->GetNativeSensorStatus().LastDvl.Estimates[0].bDataAvailable);
    W.Bus->SetEnvironmentalDataset(C.Dvl.WaterDataset.DatasetId,New);for(int32 I=0;I<4;++I)Step();TestTrue(TEXT("Dataset can be restored without recreating sensor"),Sensor->GetNativeSensorStatus().LastDvl.Estimates[0].bDataAvailable);
    int32 RemovedPublications=0;const auto Handle=W.Bus->OnNativeDvlMeasurement.AddLambda([&](const FDvlMeasurement& M){if(M.VehicleId==W.M->VehicleId&&M.SensorId==C.SensorId){++RemovedPublications;W.M->RemoveSensor(M.SensorId);}});
    for(int32 I=0;I<8;++I)Step();TestEqual(TEXT("Exactly one publication initiates callback removal"),RemovedPublications,1);TestNull(TEXT("Callback removal destroys component safely"),W.Sensor(C.SensorId));TestNotNull(TEXT("Other vehicle identity remains active"),Twin->GetSensor(C.SensorId));W.Bus->OnNativeDvlMeasurement.Remove(Handle);return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDvlEnvironmentalFiles,"Xovium.Sensors.DvlEnvironmentalFilesProfiles",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FDvlEnvironmentalFiles::RunTest(const FString&)
{
    FWorld W;const auto Directory=FPaths::ConvertRelativePathToFull(FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorProfiles")));IFileManager::Get().MakeDirectory(*Directory,true);
    const auto File=FPaths::Combine(Directory,FGuid::NewGuid().ToString()+TEXT("-dvl.csv"));
    FString Csv=TEXT("t,x,y,z,u,v,w\n");for(double Time:{0.,10.})for(double X:{-1000.,1000.})for(double Y:{-1000.,1000.})for(double Z:{-1000.,1000.})Csv+=FString::Printf(TEXT("%.0f,%.0f,%.0f,%.0f,1,2,3\n"),Time,X,Y,Z);
    if(!TestTrue(TEXT("CSV data file created"),FFileHelper::SaveStringToFile(Csv,*File)))return false;
    auto* Definition=LoadObject<USensorDefinition>(nullptr,TEXT("/XoviumSensors/DA_GenericDVL.DA_GenericDVL"));if(!TestNotNull(TEXT("Existing DVL Blueprint definition"),Definition))return false;
    auto C=W.Config(TEXT("csv-dvl"));C.Dvl.WaterDataset.DatasetFile=File;C.Dvl.WaterDataset.FileFormat=EEnvironmentalFileFormat::Csv;C.DefinitionPath=Definition->GetPathName();C.Seed=42;
    if(!TestFalse(TEXT("CSV file prepared before creation"),W.M->AddSensor(Definition->SensorClass,C).IsEmpty()))return false;
    auto Peer=C;Peer.SensorId=TEXT("csv-peer");W.M->AddSensor(Definition->SensorClass,Peer);W.Step();auto* Sensor=W.Sensor(C.SensorId);if(!TestNotNull(TEXT("Blueprint DVL instance"),Sensor))return false;
    const auto& E=Sensor->GetNativeSensorStatus().LastDvl.Estimates[0];TestTrue(TEXT("CSV velocity columns are ENU, estimate is sensor FRD"),E.VelocityReferenceFrdMps.Equals(FVector(-2,-1,3),1.e-10));
    const auto Revision=E.WaterDataset.DatasetRevision;TestEqual(TEXT("Same file/options share immutable data"),W.Sensor(Peer.SensorId)->GetWaterDatasetStatus().DatasetRevision,Revision);
    C.PositionFluM=FVector(.2,.3,-.4);C.RotationFluRad=FVector(.1,-.2,.3);C.UpdateRateHz=100;C.Dvl.WaterDataset.bRespectDatasetMetadata=true;C.Dvl.WaterDataset.Csv.bStaticTime=true;
    TestTrue(TEXT("Complete native metadata and mount update"),W.M->ConfigureSensor(C.SensorId,C));W.Step();W.M->SetProfileIdentity(TEXT("dvl-environment-")+FGuid::NewGuid().ToString(),0);TestTrue(TEXT("Complete profile saved"),W.M->SaveSensorConfiguration());
    const auto ProfilePath=W.M->GetProfilePath();FString Profile;FFileHelper::LoadFileToString(Profile,*ProfilePath);W.M->RemoveSensor(C.SensorId);W.Step();TestTrue(TEXT("Profile prevalidated"),W.M->LoadSensorConfiguration());W.Step();Sensor=W.Sensor(C.SensorId);if(!Sensor)return false;
    const auto& Restored=Sensor->Configuration;TestTrue(TEXT("Profile restores class, source, CSV options, mount and seed"),Restored.Dvl.WaterSource==EDvlWaterSource::EnvironmentalDataset&&Restored.Dvl.WaterDataset.DatasetFile==File&&Restored.Dvl.WaterDataset.FileFormat==EEnvironmentalFileFormat::Csv&&Restored.Dvl.WaterDataset.Csv.bStaticTime&&Restored.Dvl.WaterDataset.bRespectDatasetMetadata&&Restored.RotationFluRad==C.RotationFluRad&&Restored.PositionFluM==C.PositionFluM&&Restored.Seed==42&&Restored.DefinitionPath==C.DefinitionPath&&Sensor->GetClass()->HasAnyClassFlags(CLASS_CompiledFromBlueprint));
    for(const TCHAR* Invalid:{TEXT(R"({"waterSource":256})"),TEXT(R"({"waterSource":"Bad"})"),TEXT(R"({"waterDataset":{"fileFormat":1}})"),TEXT(R"({"waterDataset":{"bRespectDatasetMetadata":1}})"),TEXT(R"({"waterDataset":{"csv":{"coordinates":256}}})"),TEXT(R"({"waterDataset":{"unknown":1}})"),TEXT(R"({"waterSource":"VectorField","WaterSource":"EnvironmentalDataset"})")})
    {auto Next=C.Dvl;TSharedPtr<FJsonObject> Json;FString Error;TestFalse(TEXT("Strict nested DVL configuration"),XoviumSensors::ParseUniqueJsonObject(Invalid,Json)&&Next.LoadJson(Json,Error));TestEqual(TEXT("Failed parse is atomic"),Next.WaterSource,C.Dvl.WaterSource);}
    TSharedPtr<FJsonObject> P;FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Profile),P);P->GetArrayField(TEXT("sensors"))[0]->AsObject()->GetObjectField(TEXT("configuration"))->GetObjectField(TEXT("dvl"))->GetObjectField(TEXT("waterDataset"))->SetNumberField(TEXT("fileFormat"),256);
    FString BadProfile;FJsonSerializer::Serialize(P.ToSharedRef(),TJsonWriterFactory<>::Create(&BadProfile));FFileHelper::SaveStringToFile(BadProfile,*W.M->GetProfilePath());TestFalse(TEXT("Malformed nested profile rejected before enum narrowing"),W.M->LoadSensorConfiguration());W.Step();TestTrue(TEXT("Rejected profile preserves active component"),W.Sensor(C.SensorId)==Sensor);
    auto Bad=Restored;Bad.Dvl.WaterDataset.DatasetFile=File+TEXT(".missing");TestFalse(TEXT("Missing file rejected atomically"),W.M->ConfigureSensor(C.SensorId,Bad));
    FFileHelper::SaveStringToFile(TEXT("t,x,y,z,u,v,w\n0,0,0,0,NaN,1,2\n"),*File);TestFalse(TEXT("Invalid replacement contents rejected before application"),W.M->ConfigureSensor(C.SensorId,Restored));
    FFileHelper::SaveStringToFile(Csv.Replace(TEXT(",1,2,3\n"),TEXT(",4,5,6\n")),*File);TestTrue(TEXT("Valid changed file prepared atomically"),W.M->ConfigureSensor(C.SensorId,Restored));W.Step();TestTrue(TEXT("Changed content has a new revision"),Sensor->GetWaterDatasetStatus().DatasetRevision!=Revision);
    const auto Model=File+TEXT(".project.json");const auto ModelText=FString::Printf(TEXT(R"JSON({"name":"DVL import","frame":"FLU","units":"m","links":[{"name":"base_link","pose":[0,0,0,0,0,0]}],"joints":[],"sensors":[{"id":"imported-dvl","name":"DVL","type":"dvl","parent":"base_link","pose":[0,0,0,0,0,0],"rate_hz":30,"enabled":true,"parameters":{"dvl":{"waterSource":"EnvironmentalDataset","bottomMode":"Never","waterMode":"Always","waterDataset":{"datasetFile":"%s","fileFormat":"Csv"}}}}]})JSON"),*FPaths::GetCleanFilename(File));
    FFileHelper::SaveStringToFile(ModelText,*Model);TestTrue(TEXT("Selected model import"),W.M->LoadModel(Model));W.Step();auto* Imported=W.Sensor(TEXT("imported-dvl"));TestTrue(TEXT("Model-relative DVL table path resolved and sampled"),Imported&&Imported->Configuration.Dvl.WaterDataset.DatasetFile==File&&Imported->GetNativeSensorStatus().LastDvl.Estimates[0].bHasVelocity);
    IFileManager::Get().Delete(*File);IFileManager::Get().Delete(*Model);IFileManager::Get().Delete(*ProfilePath);return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDvlEnvironmentalBenchmark,"Xovium.Sensors.DvlEnvironmentalSharedDatasetBenchmark",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FDvlEnvironmentalBenchmark::RunTest(const FString&)
{
    FWorld W;TArray<USensorManagerComponent*> Managers{W.M};for(int32 I=1;I<4;++I)Managers.Add(W.Manager());
    auto Data=Uniform();for(auto& F:Data.Variables)for(auto& P:F.Field.Points)P.TimeSeconds*=10;W.Bus->SetEnvironmentalDataset(TEXT("water_velocity"),Data);
    for(auto* Manager:Managers)for(int32 I=0;I<8;++I){auto C=W.Config(*FString::Printf(TEXT("dvl-%d"),I));C.UpdateRateHz=100;Manager->AddSensor(UDvlSensorComponent::StaticClass(),C);}
    const double Start=FPlatformTime::Seconds();FSensorPhysicsState S;
    for(int32 Step=1;Step<=1000;++Step){S.TimeUs=int64(Step)*4000;for(auto* Manager:Managers)Manager->SubmitPhysicsState(S);}
    const double Elapsed=FPlatformTime::Seconds()-Start;int64 Count=0;const auto Revision=W.Bus->GetEnvironmentalDataset(TEXT("water_velocity"))->GetInfo().Revision;
    for(auto* Manager:Managers)for(auto* Base:Manager->GetAllSensors())
    {auto* Sensor=CastChecked<UDvlSensorComponent>(Base);Count+=Sensor->GetNativeSensorStatus().SampleCount;TestEqual(TEXT("All consumers share the compiled dataset"),Sensor->GetWaterDatasetStatus().DatasetRevision,Revision);TestTrue(TEXT("Water estimate remains available"),Sensor->GetNativeSensorStatus().LastDvl.Estimates[0].bHasVelocity);}
    TestEqual(TEXT("4 vehicles / 32 DVLs / 400 scheduled samples"),Count,int64(12800));
    auto R=MakeShared<FJsonObject>();R->SetNumberField(TEXT("vehicles"),4);R->SetNumberField(TEXT("sensors"),32);R->SetNumberField(TEXT("physics_hz"),250);R->SetNumberField(TEXT("steps"),1000);R->SetNumberField(TEXT("samples"),Count);R->SetNumberField(TEXT("wall_seconds"),Elapsed);R->SetStringField(TEXT("scope"),TEXT("Headless shared-table DVL sampling/SVD/scheduling; no rendered-flight performance claim."));Evidence(TEXT("dvl-environment-benchmark.json"),R);return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDvlEnvironmentalMotion,"Xovium.Sensors.DvlEnvironmentalCoupledChaosMotion",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FDvlEnvironmentalMotion::RunTest(const FString&)
{
    FWorld W(true);
    auto Box=[&](AActor* Actor,FVector Position,FVector Extent,FVector Velocity,FVector Angular)
    {
        auto* B=NewObject<UBoxComponent>(Actor);Actor->SetRootComponent(B);Actor->AddInstanceComponent(B);B->InitBoxExtent(Extent);
        B->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);B->SetCollisionResponseToAllChannels(ECR_Block);B->RegisterComponent();B->SetWorldLocation(Position);
        B->SetEnableGravity(false);B->SetLinearDamping(0);B->SetAngularDamping(0);B->SetSimulatePhysics(true);B->SetPhysicsLinearVelocity(Velocity);B->SetPhysicsAngularVelocityInRadians(Angular);return B;
    };
    auto* Body=Box(W.M->GetOwner(),FVector::ZeroVector,FVector(20),FVector(150,50,-20),FVector(0,0,.02));
    auto* Floor=Box(W.W->SpawnActor<AActor>(),FVector(0,0,-8000),FVector(50000,50000,100),FVector(50,-20,10),FVector(0,0,.03));
    auto C=W.Config(TEXT("moving-table-dvl"));C.Dvl.BottomMode=EDvlTrackingSwitch::Always;C.PositionFluM=FVector(.3,-.2,.1);C.RotationFluRad=FVector(.05,-.07,.1);C.Dvl.ReferenceRpyFluRad=FVector(.1,.2,.3);
    W.Bus->SetEnvironmentalDataset(C.Dvl.WaterDataset.DatasetId,Uniform());W.M->AddSensor(UDvlSensorComponent::StaticClass(),C);
    double MaxWaterError=0,MaxPointVelocityError=0,MaxBeamError=0;int32 Compared=0;
    for(int32 Step=1;Step<=200;++Step)
    {
        Body->WakeAllRigidBodies();Floor->WakeAllRigidBodies();const FVector Gravity=FVector::ZeroVector;auto* Scene=W.W->GetPhysicsScene();
        Scene->SetUpForFrame(&Gravity,.004,0,.004,.004,1,false);Scene->StartFrame();Scene->WaitPhysScenes();Scene->EndFrame();
        FSensorPhysicsState S;S.TimeUs=int64(Step)*4000;S.PhysicsStepSeconds=.004;S.PositionNedM=XoviumSensors::UnrealToNed(Body->GetComponentLocation());S.CenterOfMassNedM=XoviumSensors::UnrealToNed(Body->GetCenterOfMass());
        S.BodyFrdToNed=XoviumSensors::UnrealRotationToNed(Body->GetComponentQuat());S.VelocityNedMps=XoviumSensors::UnrealToNed(Body->GetPhysicsLinearVelocity());S.AngularVelocityNedRadps=XoviumSensors::UnrealAxialToNed(Body->GetPhysicsAngularVelocityInRadians());
        W.M->SubmitPhysicsState(S);auto* Sensor=W.Sensor(C.SensorId);if(!TestNotNull(TEXT("Coupled motion sensor"),Sensor))break;
        const auto& M=Sensor->GetNativeSensorStatus().LastDvl;if(!TestTrue(TEXT("Both tracking modes remain observable"),M.Estimates.Num()==2&&M.Estimates[0].bHasVelocity&&M.Estimates[1].bHasVelocity))break;
        TestEqual(TEXT("Coupled sample uses completed Chaos boundary"),M.TimeUs,S.TimeUs);
        const auto Mount=XoviumSensors::MountPosition(S,C);
        const auto Q=XoviumSensors::MountAttitude(S,C),Ref=XoviumSensors::FluRotationToFrd(XoviumSensors::RpyRotation(C.Dvl.ReferenceRpyFluRad));
        const auto PhysicalMountVelocity=XoviumSensors::UnrealToNed(Body->GetPhysicsLinearVelocityAtPoint(XoviumSensors::NedToUnreal(Mount)));
        const double Time=S.TimeUs*1.e-6;const auto Water=XoviumSensors::NedToEnu(FVector(1+Time,2+Time,3+Time));
        const auto ExpectedWater=Ref.UnrotateVector(Q.UnrotateVector(PhysicalMountVelocity-Water));MaxWaterError=FMath::Max(MaxWaterError,(ExpectedWater-M.Estimates[1].VelocityReferenceFrdMps).GetAbsMax());
        const auto Targets=Sensor->QueryDvlTargets(S);const auto TargetVelocity=XoviumSensors::UnrealToNed(Floor->GetPhysicsLinearVelocity()),TargetAngular=XoviumSensors::UnrealAxialToNed(Floor->GetPhysicsAngularVelocityInRadians()),TargetCom=XoviumSensors::UnrealToNed(Floor->GetCenterOfMass());
        for(int32 I=0;I<Targets.Num();++I)
        {
            const auto& T=Targets[I];TestTrue(TEXT("Beam hits actual moving physical body"),T.bHit&&T.TargetComponent==Floor->GetPathName());
            const auto PointVelocity=TargetVelocity+FVector::CrossProduct(TargetAngular,T.PositionNedM-TargetCom);MaxPointVelocityError=FMath::Max(MaxPointVelocityError,(PointVelocity-T.VelocityNedMps).GetAbsMax());
            const auto Axis=XoviumSensors::DvlBeamAxisFrd(C.Dvl.Beams[I]);const auto ExpectedBeam=Ref.UnrotateVector(Axis)*FVector::DotProduct(Q.UnrotateVector(PhysicalMountVelocity-PointVelocity),Axis);
            MaxBeamError=FMath::Max(MaxBeamError,(ExpectedBeam-M.Estimates[0].Beams[I].VelocityReferenceFrdMps).GetAbsMax());
        }
        ++Compared;
    }
    TestEqual(TEXT("Completed coupled motion boundaries"),Compared,200);TestTrue(TEXT("Sensor and target actually moved under Chaos"),Body->GetComponentLocation().X>100&&Floor->GetComponentLocation().X>30);
    TestTrue(TEXT("Time-varying current and physical mounting velocity within 1e-5 m/s"),MaxWaterError<1.e-5);TestTrue(TEXT("Target angular lever arm within 1e-5 m/s"),MaxPointVelocityError<1.e-5);TestTrue(TEXT("Measured bottom beam speed within 1e-5 m/s"),MaxBeamError<1.e-5);
    auto R=MakeShared<FJsonObject>();R->SetNumberField(TEXT("completed_physics_boundaries"),Compared);R->SetNumberField(TEXT("maximum_water_error_mps"),MaxWaterError);R->SetNumberField(TEXT("maximum_target_point_error_mps"),MaxPointVelocityError);R->SetNumberField(TEXT("maximum_bottom_beam_error_mps"),MaxBeamError);R->SetStringField(TEXT("scope"),TEXT("Actual native Chaos motion and independent physical point-velocity checks with a time-varying shared water table. Upstream moving-target entity-lookup deviation remains documented; no claim that the erroneous Gazebo bottom output is reproduced."));Evidence(TEXT("dvl-environment-motion.json"),R);return true;
}
#endif
