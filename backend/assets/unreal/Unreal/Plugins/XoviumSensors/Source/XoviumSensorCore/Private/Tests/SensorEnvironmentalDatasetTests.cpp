#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "SensorEnvironmentalDataset.h"
#include "SensorManagerComponent.h"
#include "SensorWorldSubsystem.h"
#include "ImuSensorComponent.h"
#include "Engine/World.h"
#include "Engine/Engine.h"
#include "GameFramework/Actor.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"
#include "Serialization/JsonSerializer.h"
#include <limits>
namespace
{
FSensorEnvironmentalDataset TestDataset(double Value=1)
{
    FSensorEnvironmentalDataset D;D.bStaticTime=true;auto& V=D.Variables.AddDefaulted_GetRef();V.Name=TEXT("temperature");V.Units=TEXT("K");
    for(double Time:{0.,5.})for(double X:{-10.,10.})for(double Y:{-10.,10.})for(double Z:{-10.,10.})
    {auto& P=V.Field.Points.AddDefaulted_GetRef();P.TimeSeconds=Time;P.Coordinates=FVector(X,Y,Z);P.Value=Value;}
    auto Copy=V;Copy.Name=TEXT("Temperature");for(auto& P:Copy.Field.Points)P.Value=Value+100;D.Variables.Add(MoveTemp(Copy));return D;
}
struct FDatasetWorld
{
    UWorld* W;USensorWorldSubsystem* Bus;USensorManagerComponent *M,*Other;int64 Time=0;
    FDatasetWorld()
    {
        const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
        W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);
        GEngine->CreateNewWorldContext(EWorldType::Game).SetCurrentWorld(W);Bus=W->GetSubsystem<USensorWorldSubsystem>();M=Manager();Other=Manager();
    }
    USensorManagerComponent* Manager()
    {
        auto* A=W->SpawnActor<AActor>();auto* Root=NewObject<USceneComponent>(A);A->SetRootComponent(Root);Root->RegisterComponent();
        auto* Result=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(Result);Result->RegisterComponent();return Result;
    }
    void Step(){FSensorPhysicsState S;S.TimeUs=(Time+=4000);M->SubmitPhysicsState(S);Other->SubmitPhysicsState(S);}
    ~FDatasetWorld(){GEngine->DestroyWorldContext(W);W->DestroyWorld(false);}
};
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FEnvironmentalCoordinatesReference,"Xovium.Sensors.EnvironmentalCoordinatesGazeboReference",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FEnvironmentalCoordinatesReference::RunTest(const FString&)
{
    FString Text;TSharedPtr<FJsonObject> Reference;
    if(!FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/gazebo-environmental-reference.json"))))return false;
    if(!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),Reference))return false;
    auto Vec=[](const TArray<TSharedPtr<FJsonValue>>& A){return FVector(A[0]->AsNumber(),A[1]->AsNumber(),A[2]->AsNumber());};
    const EEnvironmentalCoordinates Frames[]={EEnvironmentalCoordinates::GazeboLocal,EEnvironmentalCoordinates::WorldEnu,EEnvironmentalCoordinates::Ecef,EEnvironmentalCoordinates::GeodeticRadians,EEnvironmentalCoordinates::GeodeticDegrees};
    int32 Cases=0,MissingOriginCases=0;double MaxMetricError=0,MaxAngleError=0,MaxAltitudeError=0;
    for(const auto& Value:Reference->GetArrayField(TEXT("coordinates")))
    {
        const auto J=Value->AsObject();
        // The simulator always supplies a validated WGS84 origin. The source's
        // absent-origin fallback (raw XYZ even for ECEF) is recorded separately.
        if(!J->GetBoolField(TEXT("origin_present"))){++MissingOriginCases;continue;}
        const FVector Origin=Vec(J->GetArrayField(TEXT("origin_deg_m"))),Position=Vec(J->GetArrayField(TEXT("world_position"))),Expected=Vec(J->GetArrayField(TEXT("result")));
        FSensorPhysicsState State;State.OriginLatitudeDeg=Origin.X;State.OriginLongitudeDeg=Origin.Y;State.OriginAltitudeM=Origin.Z;
        FEnvironmentalFieldReference Frame;Frame.GazeboHeadingRad=J->GetNumberField(TEXT("heading_rad"));Frame.Coordinates=Frames[int32(J->GetNumberField(TEXT("reference")))];
        const FVector P=XoviumSensors::GazeboLocalToNed(Position,Frame.GazeboHeadingRad);FVector Actual;FString Error;
        TestTrue(TEXT("Gazebo local coordinate round trip"),XoviumSensors::NedToGazeboLocal(P,Frame.GazeboHeadingRad).Equals(Position,1.e-10));
        if(!TestTrue(TEXT("Convert mounted position to field coordinates"),Frame.LookupCoordinates(State,P,Actual,Error)))continue;
        if(Frame.Coordinates==EEnvironmentalCoordinates::GeodeticDegrees||Frame.Coordinates==EEnvironmentalCoordinates::GeodeticRadians)
        {
            const double Scale=Frame.Coordinates==EEnvironmentalCoordinates::GeodeticRadians?180/UE_DOUBLE_PI:1;
            const double AngleError=FMath::Max(FMath::Abs(Actual.X-Expected.X),FMath::Abs(Actual.Y-Expected.Y))*Scale;
            const double AltitudeError=FMath::Abs(Actual.Z-Expected.Z);MaxAngleError=FMath::Max(MaxAngleError,AngleError);MaxAltitudeError=FMath::Max(MaxAltitudeError,AltitudeError);
            TestTrue(TEXT("WGS84 angular comparison within 1e-8 degree"),AngleError<=1.e-8);
            TestTrue(TEXT("Stable native geodetic altitude within 0.5 mm of source Bowring projection"),AltitudeError<=.0005);
        }
        else
        {
            const double Difference=(Actual-Expected).GetAbsMax();MaxMetricError=FMath::Max(MaxMetricError,Difference);
            TestTrue(TEXT("Metric field coordinates within 1 micrometre of source"),Difference<=1.e-6);
        }
        ++Cases;
    }
    TestEqual(TEXT("Actual georeferenced utility cases"),Cases,240);TestEqual(TEXT("Audited absent-origin cases, not native equivalence claims"),MissingOriginCases,240);
    auto Report=MakeShared<FJsonObject>();Report->SetNumberField(TEXT("compared_coordinates"),Cases);Report->SetNumberField(TEXT("source_absent_origin_cases_audited"),MissingOriginCases);
    Report->SetNumberField(TEXT("maximum_metric_error_m"),MaxMetricError);Report->SetNumberField(TEXT("maximum_angle_error_deg"),MaxAngleError);Report->SetNumberField(TEXT("maximum_altitude_error_m"),MaxAltitudeError);
    Report->SetStringField(TEXT("projection"),TEXT("Shared preserved Real GPS WGS84 conversion; source uses its rounded polar radius and Bowring altitude. No raw-XYZ ECEF fallback when georeference is invalid."));
    FJsonSerializer::Serialize(Report,TJsonWriterFactory<>::Create(&Text));const auto Dir=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorBenchmarks"));IFileManager::Get().MakeDirectory(*Dir,true);FFileHelper::SaveStringToFile(Text,*FPaths::Combine(Dir,TEXT("environmental-coordinates-comparison.json")));
    FEnvironmentalFieldReference Frame;FSensorPhysicsState State;State.OriginLatitudeDeg=100;FVector Out(1,2,3);FString Error;
    TestFalse(TEXT("Invalid world georeference is rejected"),Frame.LookupCoordinates(State,FVector::ZeroVector,Out,Error));TestTrue(TEXT("Failed conversion is atomic"),Out==FVector(1,2,3));
    State=FSensorPhysicsState();Frame.Coordinates=EEnvironmentalCoordinates::WorldNed;
    TestTrue(TEXT("Native NED grid remains supported"),Frame.LookupCoordinates(State,FVector(4,5,6),Out,Error));TestTrue(TEXT("Native NED position"),Out==FVector(4,5,6));return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FEnvironmentalDatasetLifecycle,"Xovium.Sensors.EnvironmentalDatasetBoundaryLifecycle",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FEnvironmentalDatasetLifecycle::RunTest(const FString&)
{
    FDatasetWorld W;const FName Id=TEXT("weather");auto Input=TestDataset();
    TestTrue(TEXT("Valid dataset accepted"),W.Bus->SetEnvironmentalDataset(Id,Input));
    TestTrue(TEXT("Replacement is pending"),W.Bus->HasPendingEnvironment());TestFalse(TEXT("Not visible before physics boundary"),W.Bus->GetEnvironmentalDataset(Id).IsValid());
    W.Step();const auto Original=W.Bus->GetEnvironmentalDataset(Id);if(!TestTrue(TEXT("Committed on next completed boundary"),Original.IsValid()))return false;
    TestFalse(TEXT("Pending state cleared"),W.Bus->HasPendingEnvironment());const auto Info=W.Bus->EnumerateEnvironmentalDatasets();TestEqual(TEXT("Single registered dataset"),Info.Num(),1);
    TestTrue(TEXT("Dataset metadata identifies revision"),Info[0].DatasetId==Id&&Info[0].Revision.IsValid()&&Info[0].VariableNames.Num()==2&&Info[0].StoredPointCount==32);
    const auto* Lower=Original->FindVariable(TEXT("temperature"));const auto* Upper=Original->FindVariable(TEXT("Temperature"));
    TestTrue(TEXT("Case-sensitive variables survive Blueprint-facing arrays"),Lower&&Upper&&Lower!=Upper);TestNull(TEXT("Unknown case is unavailable"),Original->FindVariable(TEXT("TEMPERATURE")));
    double Value=0;TestTrue(TEXT("Scalar lookup"),Lower->Field->LookUp(Lower->Field->CreateSession(),FVector::ZeroVector,Value));TestEqual(TEXT("Lowercase value"),Value,1.);
    TestTrue(TEXT("Distinct case lookup"),Upper->Field->LookUp(Upper->Field->CreateSession(),FVector::ZeroVector,Value));TestEqual(TEXT("Uppercase value"),Value,101.);
    Input.Variables[1].Name=Input.Variables[0].Name;TestFalse(TEXT("Exact duplicate name rejects entire dataset"),W.Bus->SetEnvironmentalDataset(Id,Input));
    W.Step();TestTrue(TEXT("Invalid replacement leaves original revision"),W.Bus->GetEnvironmentalDataset(Id)==Original);
    Input=TestDataset(2);TestTrue(TEXT("Valid replacement queued"),W.Bus->SetEnvironmentalDataset(Id,Input));
    Input.Variables[0].Field.Points[0].Value=std::numeric_limits<double>::infinity();TestFalse(TEXT("Later invalid edit cannot replace queued valid data"),W.Bus->SetEnvironmentalDataset(Id,Input));
    FSensorPhysicsState Paused;Paused.TimeUs=W.Time;W.M->SubmitPhysicsState(Paused);TestTrue(TEXT("Paused boundary does not commit edits"),W.Bus->GetEnvironmentalDataset(Id)==Original);
    W.Step();const auto Second=W.Bus->GetEnvironmentalDataset(Id);TestTrue(TEXT("Valid queued data committed"),Second!=Original);
    TestTrue(TEXT("Old shared dataset remains readable for existing readers"),Lower->Field->LookUp(Lower->Field->CreateSession(),FVector::ZeroVector,Value));TestEqual(TEXT("Old value immutable"),Value,1.);
    auto C=XoviumSensors::Defaults(ESimSensorKind::Imu);C.SensorId=TEXT("dataset-observer");W.M->AddSensor(UImuSensorComponent::StaticClass(),C);W.Other->AddSensor(UImuSensorComponent::StaticClass(),C);W.Step();
    bool Queued=false;int32 Calls=0;const auto Handle=W.Bus->OnNativeImuMeasurement.AddLambda([&](const auto&)
    {
        ++Calls;TestTrue(TEXT("Every callback in boundary sees same revision"),W.Bus->GetEnvironmentalDataset(Id)==Second);
        if(!Queued){Queued=true;W.Bus->RemoveEnvironmentalDataset(Id);}
    });W.Step();W.Bus->OnNativeImuMeasurement.Remove(Handle);
    TestEqual(TEXT("Both vehicle callbacks ran"),Calls,2);TestTrue(TEXT("Removal remains pending for entire boundary"),W.Bus->GetEnvironmentalDataset(Id)==Second);
    W.Step();TestFalse(TEXT("Removal committed on next fresh boundary"),W.Bus->GetEnvironmentalDataset(Id).IsValid());
    for(int32 I=0;I<16;++I)TestTrue(TEXT("Dataset capacity accepted"),W.Bus->SetEnvironmentalDataset(FName(*FString::Printf(TEXT("field-%d"),I)),TestDataset()));
    TestFalse(TEXT("Dataset capacity includes pending additions"),W.Bus->SetEnvironmentalDataset(TEXT("overflow"),TestDataset()));
    TestTrue(TEXT("Removal frees pending capacity"),W.Bus->RemoveEnvironmentalDataset(TEXT("field-0")));TestTrue(TEXT("Replacement within budget accepted"),W.Bus->SetEnvironmentalDataset(TEXT("replacement"),TestDataset()));
    W.Step();TestEqual(TEXT("Bounded registry committed"),W.Bus->EnumerateEnvironmentalDatasets().Num(),16);
    W.Bus->Deinitialize();TestTrue(TEXT("Teardown releases registry and pending edits"),W.Bus->EnumerateEnvironmentalDatasets().IsEmpty()&&!W.Bus->HasPendingEnvironment());return true;
}
#endif
