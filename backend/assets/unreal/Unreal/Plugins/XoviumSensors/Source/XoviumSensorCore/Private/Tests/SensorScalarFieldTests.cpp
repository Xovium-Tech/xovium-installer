#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "SensorScalarField.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"
#include "Serialization/JsonSerializer.h"
#include <limits>

namespace
{
FVector FieldVector(const TArray<TSharedPtr<FJsonValue>>& V)
{return FVector(V[0]->AsNumber(),V[1]->AsNumber(),V[2]->AsNumber());}
TSharedPtr<FJsonObject> FieldReference()
{
    FString Text;TSharedPtr<FJsonObject> J;
    if(FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/gazebo-environmental-reference.json"))))
        FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),J);
    return J;
}
void FieldEvidence(const TCHAR* Name,const TSharedPtr<FJsonObject>& J)
{
    FString Text;FJsonSerializer::Serialize(J.ToSharedRef(),TJsonWriterFactory<>::Create(&Text));
    const auto Dir=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorBenchmarks"));
    IFileManager::Get().MakeDirectory(*Dir,true);FFileHelper::SaveStringToFile(Text,*FPaths::Combine(Dir,Name));
}
FSensorScalarField FieldInput(const TSharedPtr<FJsonObject>& J)
{
    FSensorScalarField Input;
    for(const auto& Row:J->GetArrayField(TEXT("points")))
    {
        const auto& A=Row->AsArray();auto& P=Input.Points.AddDefaulted_GetRef();
        P.TimeSeconds=A[0]->AsNumber();P.Coordinates=FVector(A[1]->AsNumber(),A[2]->AsNumber(),A[3]->AsNumber());P.Value=A[4]->AsNumber();
    }
    return Input;
}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FEnvironmentalGridReference,"Xovium.Sensors.EnvironmentalGridGazeboReference",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FEnvironmentalGridReference::RunTest(const FString&)
{
    const auto Reference=FieldReference();if(!TestTrue(TEXT("Actual-source environmental fixture"),Reference.IsValid()))return false;
    TestEqual(TEXT("Pinned grid source"),Reference->GetStringField(TEXT("gz_math_version")),FString(TEXT("9.3.0")));
    int32 Queries=0,Sequences=0,Unavailable=0,Nonfinite=0;double MaxError=0;
    for(const auto& Item:Reference->GetArrayField(TEXT("grids")))
    {
        const auto Grid=Item->AsObject();const FString Name=Grid->GetStringField(TEXT("name"));
        const auto Input=FieldInput(Grid);TSharedPtr<const FCompiledSensorScalarField> Field;FString Error;
        if(!TestTrue(*Name,FCompiledSensorScalarField::Compile(Input,Field,Error)))continue;
        const int32 Duplicates=(Name==TEXT("duplicate_last_wins")||Name==TEXT("unordered_input")||Name==TEXT("signed_zero_time"))?1:0;
        TestEqual(TEXT("Duplicate-position accounting"),Field->GetDuplicatePointCount(),Duplicates);
        TestEqual(TEXT("Sparse storage counts input points, not the Cartesian product"),Field->GetStoredPointCount(),Input.Points.Num()-Duplicates);
        auto Check=[&](const TSharedPtr<FJsonObject>& Q,FSensorScalarFieldSession& Session,const FVector& Position)
        {
            TestEqual(*(Name+TEXT(" cursor availability")),Field->IsValid(Session),Q->GetBoolField(TEXT("session")));
            double Actual=1234567;const bool Available=Field->LookUp(Session,Position,Actual);
            const auto& Expected=Q->Values.FindChecked(TEXT("value"));
            TestEqual(*(Name+TEXT(" field availability")),Available,Expected->Type==EJson::Number);
            if(Expected->Type==EJson::Number)
            {
                const double Difference=FMath::Abs(Actual-Expected->AsNumber());MaxError=FMath::Max(MaxError,Difference);
                TestTrue(*(Name+TEXT(" actual source interpolation within 1e-10 field units")),Difference<=1.e-10);
            }
            else
            {
                ++Unavailable;if(Expected->Type==EJson::String)++Nonfinite;
                TestEqual(TEXT("Unavailable lookup preserves caller output"),Actual,1234567.);
            }
        };
        for(const auto& Value:Grid->GetArrayField(TEXT("queries")))
        {
            const auto Q=Value->AsObject();auto Session=Field->CreateSession();
            if(!Q->GetBoolField(TEXT("static")))Field->StepTo(Session,Q->GetNumberField(TEXT("time")));
            Check(Q,Session,FieldVector(Q->GetArrayField(TEXT("position"))));++Queries;
        }
        auto Session=Field->CreateSession();
        for(const auto& Value:Grid->GetArrayField(TEXT("sequential")))
        {
            const auto Q=Value->AsObject();Field->StepTo(Session,Q->GetNumberField(TEXT("time")));
            Check(Q,Session,FVector(0,2,0));++Sequences;
        }
    }
    TestEqual(TEXT("Independent space/time queries"),Queries,12600);TestEqual(TEXT("Stateful cursor steps"),Sequences,126);
    auto Report=MakeShared<FJsonObject>();Report->SetNumberField(TEXT("grid_queries"),Queries);Report->SetNumberField(TEXT("cursor_steps"),Sequences);
    Report->SetNumberField(TEXT("unavailable_queries"),Unavailable);Report->SetNumberField(TEXT("upstream_nonfinite_rejected"),Nonfinite);
    Report->SetNumberField(TEXT("maximum_field_error"),MaxError);Report->SetNumberField(TEXT("field_tolerance"),1.e-10);
    FieldEvidence(TEXT("environmental-grid-comparison.json"),Report);return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FEnvironmentalGridOwnership,"Xovium.Sensors.EnvironmentalGridRevisionAndValidation",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FEnvironmentalGridOwnership::RunTest(const FString&)
{
    const auto Reference=FieldReference();if(!Reference)return false;
    auto Input=FieldInput(Reference->GetArrayField(TEXT("grids"))[0]->AsObject());
    TSharedPtr<const FCompiledSensorScalarField> Field,Other;FString Error;
    TestTrue(TEXT("Compile original"),FCompiledSensorScalarField::Compile(Input,Field,Error));
    TestTrue(TEXT("Compile another revision"),FCompiledSensorScalarField::Compile(Input,Other,Error));
    if(!Field||!Other)return false;
    auto A=Field->CreateSession(),B=Field->CreateSession();double Value=0;
    TestFalse(TEXT("Other field rejects foreign session"),Other->LookUp(A,FVector(0,2,0),Value));
    TestTrue(TEXT("Original session remains valid"),Field->IsValid(A));
    TestTrue(TEXT("A advances to final timestamp once"),Field->StepTo(A,5));
    TestTrue(TEXT("A can read final timestamp"),Field->LookUp(A,FVector(0,2,0),Value));TestEqual(TEXT("Final value"),Value,49.);
    TestFalse(TEXT("A is exhausted on next step"),Field->StepTo(A,5));
    TestFalse(TEXT("Exhaustion is permanent until reset"),Field->StepTo(A,0));
    TestTrue(TEXT("Independent consumer B remains valid"),Field->StepTo(B,1));
    TestTrue(TEXT("B lookup"),Field->LookUp(B,FVector(0,2,0),Value));TestEqual(TEXT("B retains independent time"),Value,21.);
    const auto Original=Field;
    for(const double Bad:{std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()})
    {
        auto Invalid=Input;Invalid.Points[0].Value=Bad;
        TestFalse(TEXT("Reject nonfinite sample value"),FCompiledSensorScalarField::Compile(Invalid,Field,Error));
        TestTrue(TEXT("Failed replacement preserves live field"),Field==Original);
        Invalid=Input;Invalid.Points[0].Coordinates.X=Bad;
        TestFalse(TEXT("Reject nonfinite position"),FCompiledSensorScalarField::Compile(Invalid,Field,Error));
        Invalid=Input;Invalid.Points[0].TimeSeconds=Bad;
        TestFalse(TEXT("Reject nonfinite timestamp"),FCompiledSensorScalarField::Compile(Invalid,Field,Error));
    }
    TestFalse(TEXT("Reject empty dataset"),FCompiledSensorScalarField::Compile(FSensorScalarField(),Field,Error));
    FSensorScalarField TooManyTimes;
    for(int32 I=0;I<=FCompiledSensorScalarField::MaxTimeSlices;++I){auto& P=TooManyTimes.Points.AddDefaulted_GetRef();P.TimeSeconds=I;}
    TestFalse(TEXT("Time slice budget enforced before compilation"),FCompiledSensorScalarField::Compile(TooManyTimes,Field,Error));
    TestTrue(TEXT("All failures leave original field installed"),Field==Original);
    for(auto& P:Input.Points)P.Value=-999;
    TestTrue(TEXT("Input mutation does not change compiled shared data"),Field->LookUp(B,FVector(0,2,0),Value));TestEqual(TEXT("Immutable data retained"),Value,21.);
    auto Foreign=Field->CreateSession();TestFalse(TEXT("Cross-field step rejects cursor"),Other->StepTo(Foreign,1));
    TestFalse(TEXT("Rejected cursor is invalidated"),Field->IsValid(Foreign));
    auto Rewind=Field->CreateSession();Field->StepTo(Rewind,2);
    TestFalse(TEXT("Rewind before current slice requires reset"),Field->StepTo(Rewind,1));
    Rewind=Field->CreateSession();TestTrue(TEXT("Explicit reset restores cursor"),Field->StepTo(Rewind,1));
    Value=2468;TestFalse(TEXT("Invalid lookup rejected"),Field->LookUp(Rewind,FVector(std::numeric_limits<double>::infinity(),0,0),Value));
    TestEqual(TEXT("Invalid lookup leaves output unchanged"),Value,2468.);return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FEnvironmentalGridSparseBenchmark,"Xovium.Sensors.EnvironmentalGridSparseBenchmark",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FEnvironmentalGridSparseBenchmark::RunTest(const FString&)
{
    // Two slices with 3000 distinct coordinates on every axis would require
    // 54 billion cells if the sparse input were expanded to a dense grid.
    FSensorScalarField Input;
    for(double Time:{0.,5.})for(int32 I=0;I<3000;++I)
    {auto& P=Input.Points.AddDefaulted_GetRef();P.TimeSeconds=Time;P.Coordinates=FVector(I,2*I,3*I);P.Value=I+2*Time;}
    TSharedPtr<const FCompiledSensorScalarField> Field;FString Error;const double Start=FPlatformTime::Seconds();
    if(!TestTrue(TEXT("Large sparse field fits without dense expansion"),FCompiledSensorScalarField::Compile(Input,Field,Error)))return false;
    const double CompileSeconds=FPlatformTime::Seconds()-Start;
    TestEqual(TEXT("Sparse storage is proportional to samples"),Field->GetStoredPointCount(),6000);
    TArray<FSensorScalarFieldSession> Sessions;
    for(int32 I=0;I<100;++I)Sessions.Add(Field->CreateSession());
    int32 Reads=0;double MaxError=0;const double QueryStart=FPlatformTime::Seconds();
    for(int32 Step=0;Step<1000;++Step)for(int32 Consumer=0;Consumer<Sessions.Num();++Consumer)
    {
        const double Time=Step*.004;const int32 I=(Step+Consumer)%3000;
        const bool Advanced=Field->StepTo(Sessions[Consumer],Time);double Value=0;
        if(Advanced&&Field->LookUp(Sessions[Consumer],FVector(I,2*I,3*I),Value))++Reads;
        MaxError=FMath::Max(MaxError,FMath::Abs(Value-(I+2*Time)));
    }
    const double QuerySeconds=FPlatformTime::Seconds()-QueryStart;
    TestEqual(TEXT("100 consumers share immutable field"),Reads,100000);TestTrue(TEXT("Independent synchronized field cursors"),MaxError<1.e-10);
    auto Report=MakeShared<FJsonObject>();Report->SetNumberField(TEXT("consumers"),100);Report->SetNumberField(TEXT("stored_points"),6000);
    Report->SetNumberField(TEXT("lookups"),Reads);Report->SetNumberField(TEXT("compile_seconds"),CompileSeconds);Report->SetNumberField(TEXT("lookup_seconds"),QuerySeconds);
    Report->SetStringField(TEXT("scope"),TEXT("Shared field compilation and CPU lookups only; excludes sensor scheduling, physics, rendering and PX4."));
    FieldEvidence(TEXT("environmental-grid-benchmark.json"),Report);return true;
}
#endif
