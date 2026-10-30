#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "EnvironmentalDatasetAsset.h"
#include "EnvironmentalSensorComponent.h"
#include "SensorWorldSubsystem.h"
#include "SensorManagerComponent.h"
#include "SensorDefinition.h"
#include "SensorJson.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"
#include "Serialization/JsonSerializer.h"

namespace
{
TSharedPtr<FJsonObject> CsvReference()
{FString Text;TSharedPtr<FJsonObject> J;if(FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/gazebo-environmental-csv-reference.json"))))FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),J);return J;}
FEnvironmentalCsvOptions CsvOptions(const TSharedPtr<FJsonObject>& J)
{const auto& A=J->GetArrayField(TEXT("columns"));FEnvironmentalCsvOptions C;C.TimeColumn=A[0]->AsString();C.XColumn=A[1]->AsString();C.YColumn=A[2]->AsString();C.ZColumn=A[3]->AsString();return C;}
void CsvEvidence(const TCHAR* Name,const TSharedPtr<FJsonObject>& J)
{FString Text;FJsonSerializer::Serialize(J.ToSharedRef(),TJsonWriterFactory<>::Create(&Text));const auto Dir=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorBenchmarks"));IFileManager::Get().MakeDirectory(*Dir,true);FFileHelper::SaveStringToFile(Text,*FPaths::Combine(Dir,Name));}
struct FCsvWorld
{
 UWorld* W;USensorWorldSubsystem* Bus;USensorManagerComponent* M;int64 Time=0;
 FCsvWorld(){auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);GEngine->CreateNewWorldContext(EWorldType::Game).SetCurrentWorld(W);Bus=W->GetSubsystem<USensorWorldSubsystem>();auto* A=W->SpawnActor<AActor>();auto* Root=NewObject<USceneComponent>(A);A->SetRootComponent(Root);Root->RegisterComponent();M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();}
 void Step(){FSensorPhysicsState S;S.TimeUs=(Time+=4000);S.PositionNedM=FVector(.25,.5,-.75);M->SubmitPhysicsState(S);}
 ~FCsvWorld(){GEngine->DestroyWorldContext(W);W->DestroyWorld(false);}
};
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FEnvironmentalCsvReference,"Xovium.Sensors.EnvironmentalCsvGazeboReference",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FEnvironmentalCsvReference::RunTest(const FString&)
{
 auto J=CsvReference();if(!TestTrue(TEXT("Actual CSV fixture"),J.IsValid()))return false;int32 Accepted=0,Rejected=0,Queries=0;double MaxError=0;
 for(const auto& Entry:J->GetArrayField(TEXT("csv")))
 {
  auto Case=Entry->AsObject();const auto Name=Case->GetStringField(TEXT("name"));auto Options=CsvOptions(Case);FSensorEnvironmentalDataset Data;FString Error;TSharedPtr<const FCompiledSensorEnvironmentalDataset> Compiled;
  const bool Result=XoviumSensors::ParseEnvironmentalDatasetCsv(Case->GetStringField(TEXT("csv")),Options,Data,Error,&Compiled);
  TestEqual(Name+TEXT(" native acceptance"),Result,Case->GetBoolField(TEXT("accept_native")));
  if(!Result){++Rejected;TestTrue(Name+TEXT(" explicit diagnostic"),!Error.IsEmpty());TestTrue(Name+TEXT(" no partially parsed dataset"),Data.Variables.IsEmpty()&&!Compiled);continue;}
  ++Accepted;const auto& Fields=Case->GetArrayField(TEXT("source_fields"));TestEqual(Name+TEXT(" field count"),Compiled->GetInfo().VariableNames.Num(),Fields.Num());
  for(const auto& FieldEntry:Fields)
  {
   auto Field=FieldEntry->AsObject();const auto* Native=Compiled->FindVariable(Field->GetStringField(TEXT("name")));if(!TestNotNull(Name+TEXT(" exact source field name"),Native))continue;
   TestTrue(TEXT("CSV has unspecified units as in source"),Native->Units.IsEmpty());
   for(const auto& QueryEntry:Field->GetArrayField(TEXT("queries")))
   {
    auto Q=QueryEntry->AsObject();const auto& A=Q->GetArrayField(TEXT("query"));auto Session=Native->Field->CreateSession();const bool Valid=A[4]->AsBool()||Native->Field->StepTo(Session,A[0]->AsNumber());double Value=0;
    TestEqual(Name+TEXT(" cursor validity"),Valid,Q->GetBoolField(TEXT("session")));bool Available=Valid&&Native->Field->LookUp(Session,FVector(A[1]->AsNumber(),A[2]->AsNumber(),A[3]->AsNumber()),Value);TestEqual(Name+TEXT(" lookup availability"),Available,Q->Values[TEXT("value")]->Type!=EJson::Null);
    if(Available){const double Difference=FMath::Abs(Value-Q->GetNumberField(TEXT("value")));MaxError=FMath::Max(MaxError,Difference);TestTrue(Name+TEXT(" CSV source value within 1e-10"),Difference<=1.e-10);}++Queries;
   }
  }
 }
 TestEqual(TEXT("Accepted valid source datasets"),Accepted,18);TestEqual(TEXT("Rejected malformed or ambiguous datasets"),Rejected,15);TestEqual(TEXT("CSV field queries"),Queries,1728);
 auto Report=MakeShared<FJsonObject>();Report->SetNumberField(TEXT("accepted_source_datasets"),Accepted);Report->SetNumberField(TEXT("rejected_malformed_datasets"),Rejected);Report->SetNumberField(TEXT("field_queries"),Queries);Report->SetNumberField(TEXT("maximum_value_error"),MaxError);CsvEvidence(TEXT("environmental-csv-comparison.json"),Report);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FEnvironmentalCsvValidation,"Xovium.Sensors.EnvironmentalCsvStrictValidation",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FEnvironmentalCsvValidation::RunTest(const FString&)
{
 FEnvironmentalCsvOptions Options;FSensorEnvironmentalDataset Original;FString Error;TSharedPtr<const FCompiledSensorEnvironmentalDataset> Compiled;
 TestTrue(TEXT("Initial parsed dataset"),XoviumSensors::ParseEnvironmentalDatasetCsv(TEXT("t,x,y,z,value\n0,0,0,0,2\n"),Options,Original,Error,&Compiled));const auto Revision=Compiled->GetInfo().Revision;
 for(const TCHAR* Number:{TEXT(""),TEXT("NaN"),TEXT("Inf"),TEXT("1e999"),TEXT("2junk"),TEXT("0x1p2"),TEXT("1.2.3"),TEXT("+-1"),TEXT("1e"),TEXT("1e+"),TEXT("1e+-2"),TEXT("."),TEXT("+")})
 {
  const auto Text=FString(TEXT("t,x,y,z,value\n0,0,0,0,"))+Number+TEXT("\n");TestFalse(TEXT("Strict complete decimal value"),XoviumSensors::ParseEnvironmentalDatasetCsv(Text,Options,Original,Error,&Compiled));TestEqual(TEXT("Failure preserves dataset"),Original.Variables[0].Field.Points[0].Value,2.);TestEqual(TEXT("Failure preserves compiled revision"),Compiled->GetInfo().Revision,Revision);
 }
 for(const TCHAR* Number:{TEXT("-2"),TEXT("+2."),TEXT(".2"),TEXT("2e-3"),TEXT(" 2 \r")})TestTrue(TEXT("Valid signed decimal/scientific values"),XoviumSensors::ParseEnvironmentalDatasetCsv(FString(TEXT("t,x,y,z,value\n0,0,0,0,"))+Number+TEXT("\n"),Options,Original,Error));
 for(const TCHAR* Invalid:{TEXT(R"({"timeColumn":"x"})"),TEXT(R"({"coordinates":256})"),TEXT(R"({"bStaticTime":1})"),TEXT(R"({"staticTime":true,"bStaticTime":false})"),TEXT(R"({"unknown":0})"),TEXT(R"({"gazeboHeadingRad":"1"})")})
 {auto Next=Options;TSharedPtr<FJsonObject> J;TestTrue(TEXT("Options fixture JSON"),XoviumSensors::ParseUniqueJsonObject(Invalid,J));TestFalse(TEXT("Reject invalid CSV options atomically"),Next.LoadJson(J,Error));TestEqual(TEXT("Retain original coordinate reference"),Next.Coordinates,Options.Coordinates);}
 FSimSensorConfiguration C=XoviumSensors::Defaults(ESimSensorKind::Environmental);
 for(const TCHAR* Invalid:{TEXT(R"({"fileFormat":256})"),TEXT(R"({"fileFormat":"CSV"})"),TEXT(R"({"fileFormat":"Csv"})"),TEXT(R"({"csv":{"coordinates":1}})")}){auto Next=C.Environmental;TSharedPtr<FJsonObject> J;XoviumSensors::ParseUniqueJsonObject(Invalid,J);TestFalse(TEXT("Strict nested configuration"),Next.LoadJson(J,Error));}
 return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FEnvironmentalCsvRuntime,"Xovium.Sensors.EnvironmentalCsvFilesProfilesAndReload",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FEnvironmentalCsvRuntime::RunTest(const FString&)
{
 auto Reference=CsvReference();if(!Reference)return false;const auto Text=Reference->GetArrayField(TEXT("csv"))[0]->AsObject()->GetStringField(TEXT("csv"));FCsvWorld W;
 const auto Directory=FPaths::ConvertRelativePathToFull(FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorProfiles")));IFileManager::Get().MakeDirectory(*Directory,true);const auto File=FPaths::Combine(Directory,FGuid::NewGuid().ToString()+TEXT("-fields.csv"));FFileHelper::SaveStringToFile(Text,*File);
 auto C=XoviumSensors::Defaults(ESimSensorKind::Environmental);C.SensorId=TEXT("csv-probe");C.UpdateRateHz=250;C.Environmental.DatasetAsset.Reset();C.Environmental.DatasetFile=File;C.Environmental.FileFormat=EEnvironmentalFileFormat::Csv;C.Environmental.Csv.bStaticTime=true;C.Environmental.ScalarVariable=TEXT("value");
 auto* Definition=LoadObject<USensorDefinition>(nullptr,TEXT("/XoviumSensors/DA_GenericEnvironmental.DA_GenericEnvironmental"));if(!TestNotNull(TEXT("Environmental Blueprint definition"),Definition))return false;
 TestFalse(TEXT("CSV Blueprint instance prepared"),W.M->AddSensor(Definition->SensorClass,C).IsEmpty());auto Peer=C;Peer.SensorId=TEXT("csv-peer");W.M->AddSensor(Definition->SensorClass,Peer);W.Step();auto* Sensor=W.M->GetSensor(C.SensorId);if(!TestNotNull(TEXT("CSV sensor instantiated"),Sensor))return false;
 TestEqual(TEXT("Source ENU position lookup"),Sensor->GetNativeSensorStatus().LastEnvironmental.ScalarValue,23.25);TestTrue(TEXT("Source CSV units unspecified"),Sensor->GetNativeSensorStatus().LastEnvironmental.Units.IsEmpty());const auto Revision=Sensor->GetNativeSensorStatus().LastEnvironmental.DatasetRevision;
 TestEqual(TEXT("Same CSV/options share compiled revision"),W.M->GetSensor(Peer.SensorId)->GetNativeSensorStatus().LastEnvironmental.DatasetRevision,Revision);
 FEnvironmentalCsvOptions Options=C.Environmental.Csv;TestTrue(TEXT("Shared world file prepared"),W.Bus->LoadEnvironmentalDatasetFile(TEXT("csv-world"),File,EEnvironmentalFileFormat::Csv,Options));TestTrue(TEXT("World source waits for physics boundary"),!W.Bus->GetEnvironmentalDataset(TEXT("csv-world")));W.Step();TestEqual(TEXT("File sensors and world data share content"),W.Bus->GetEnvironmentalDataset(TEXT("csv-world"))->GetInfo().Revision,Revision);
 auto Shared=C;Shared.SensorId=TEXT("csv-shared");Shared.Environmental.DatasetId=TEXT("csv-world");Shared.Environmental.DatasetFile.Reset();Shared.Environmental.FileFormat=EEnvironmentalFileFormat::Json;W.M->AddSensor(Definition->SensorClass,Shared);W.Step();TestEqual(TEXT("Shared data publishes same mounted reading"),W.M->GetSensor(Shared.SensorId)->GetNativeSensorStatus().LastEnvironmental.ScalarValue,23.25);
 auto Changed=Options;Changed.Coordinates=EEnvironmentalCoordinates::WorldNed;TSharedPtr<const FCompiledSensorEnvironmentalDataset> Other;FString Error;TestTrue(TEXT("Alternate options compile"),XoviumSensors::LoadEnvironmentalDataset(File,FString(),Other,Error,&Changed));TestTrue(TEXT("CSV options participate in cache identity"),Other->GetInfo().Revision!=Revision);
 W.M->SetProfileIdentity(TEXT("csv-")+FGuid::NewGuid().ToString(),0);TestTrue(TEXT("Save CSV profile"),W.M->SaveSensorConfiguration());FString Profile;FFileHelper::LoadFileToString(Profile,*W.M->GetProfilePath());W.M->RemoveSensor(C.SensorId);W.Step();TestTrue(TEXT("Load complete CSV profile"),W.M->LoadSensorConfiguration());W.Step();Sensor=W.M->GetSensor(C.SensorId);if(!Sensor)return false;
 TestTrue(TEXT("Profile preserves format/options/Blueprint"),Sensor->Configuration.Environmental.FileFormat==EEnvironmentalFileFormat::Csv&&Sensor->Configuration.Environmental.Csv.bStaticTime&&Sensor->Configuration.Environmental.Csv.Coordinates==EEnvironmentalCoordinates::WorldEnu&&Sensor->GetClass()->HasAnyClassFlags(CLASS_CompiledFromBlueprint));
 FFileHelper::SaveStringToFile(Text+TEXT("0,0\n"),*File);TestFalse(TEXT("Malformed runtime replacement rejected"),W.M->ConfigureSensor(C.SensorId,Sensor->Configuration));TestFalse(TEXT("Malformed profile dependency rejected"),W.M->LoadSensorConfiguration());TestFalse(TEXT("Malformed world replacement rejected"),W.Bus->LoadEnvironmentalDatasetFile(TEXT("csv-world"),File,EEnvironmentalFileFormat::Csv,Options));W.Step();TestEqual(TEXT("Prior immutable sensor data remains usable"),Sensor->GetNativeSensorStatus().LastEnvironmental.ScalarValue,23.25);TestEqual(TEXT("Prior world revision retained"),W.Bus->GetEnvironmentalDataset(TEXT("csv-world"))->GetInfo().Revision,Revision);
 const auto ChangedText=Text.Replace(TEXT(",20,100"),TEXT(",30,100"));FFileHelper::SaveStringToFile(ChangedText,*File);TestTrue(TEXT("Valid world reload queued"),W.Bus->LoadEnvironmentalDatasetFile(TEXT("csv-world"),File,EEnvironmentalFileFormat::Csv,Options));TestEqual(TEXT("Reload is boundary transactional"),W.Bus->GetEnvironmentalDataset(TEXT("csv-world"))->GetInfo().Revision,Revision);W.Step();TestTrue(TEXT("World reload changes revision"),W.Bus->GetEnvironmentalDataset(TEXT("csv-world"))->GetInfo().Revision!=Revision);TestTrue(TEXT("Shared consumer follows replacement"),W.M->GetSensor(Shared.SensorId)->GetNativeSensorStatus().LastEnvironmental.ScalarValue>23.25);TestEqual(TEXT("File consumer retains prepared revision"),Sensor->GetNativeSensorStatus().LastEnvironmental.DatasetRevision,Revision);
 FFileHelper::SaveStringToFile(Text,*File);
 TSharedPtr<FJsonObject> J;FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Profile),J);J->GetArrayField(TEXT("sensors"))[0]->AsObject()->GetObjectField(TEXT("configuration"))->GetObjectField(TEXT("environmental"))->SetNumberField(TEXT("fileFormat"),256);FString BadProfile;FJsonSerializer::Serialize(J.ToSharedRef(),TJsonWriterFactory<>::Create(&BadProfile));FFileHelper::SaveStringToFile(BadProfile,*W.M->GetProfilePath());TestFalse(TEXT("Raw profile rejects enum narrowing"),W.M->LoadSensorConfiguration());
 const auto Model=FPaths::ChangeExtension(File,TEXT("project.json"));const auto ModelText=FString::Printf(TEXT(R"JSON({"frame":"FLU","units":"m","links":[{"name":"base_link","pose":[0,0,0,0,0,0]}],"sensors":[{"id":"csv-model","name":"CSV","type":"environmental_sensor","parent":"base_link","pose":[0,0,0,0,0,0],"rate_hz":30,"enabled":true,"parameters":{"dataset_file":"%s","dataset_format":"Csv","environment_variable":"value","csv":{"bStaticTime":true,"coordinates":"WorldEnu"}}}]})JSON"),*FPaths::GetCleanFilename(File));FFileHelper::SaveStringToFile(ModelText,*Model);TestTrue(TEXT("Model-relative CSV import"),W.M->LoadModel(Model));W.Step();auto* Imported=W.M->GetSensor(TEXT("csv-model"));TestTrue(TEXT("Imported mapping publishes"),Imported&&Imported->Configuration.Environmental.DatasetFile==File&&Imported->Configuration.Environmental.FileFormat==EEnvironmentalFileFormat::Csv&&Imported->GetNativeSensorStatus().LastEnvironmental.ScalarValue==23.25);
 FSensorEnvironmentalDataset Parsed;TestTrue(TEXT("Blueprint CSV authoring node"),UEnvironmentalDatasetLibrary::ParseEnvironmentalCsv(Text,Options,Parsed,Error));TestEqual(TEXT("Blueprint field count"),Parsed.Variables.Num(),2);
 IFileManager::Get().Delete(*File);IFileManager::Get().Delete(*Model);IFileManager::Get().Delete(*W.M->GetProfilePath());return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FEnvironmentalCsvPreload,"Xovium.Sensors.EnvironmentalCsvPreloadGazeboReference",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FEnvironmentalCsvPreload::RunTest(const FString&)
{
 auto Reference=CsvReference();if(!Reference)return false;FCsvWorld W;FString Error;int32 Systems=0,Queries=0;double MaxError=0;
 const auto Directory=FPaths::ConvertRelativePathToFull(FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorProfiles")));IFileManager::Get().MakeDirectory(*Directory,true);const auto File=FPaths::Combine(Directory,FGuid::NewGuid().ToString()+TEXT("-preload.csv"));
 for(const auto& Entry:Reference->GetArrayField(TEXT("preloads")))
 {
  auto Case=Entry->AsObject();auto Expected=Case->GetObjectField(TEXT("initial"));if(!Expected->GetBoolField(TEXT("loaded")))continue;
  const auto Name=Case->GetStringField(TEXT("name"));const auto Requested=Case->GetObjectField(TEXT("requested"));auto Options=CsvOptions(Requested);const auto Frame=Requested->GetStringField(TEXT("spatial_reference"));Options.bStaticTime=Requested->GetBoolField(TEXT("static_time"));
  const auto Units=Requested->GetStringField(TEXT("angular_units"));Options.Coordinates=Frame==TEXT("ecef")?EEnvironmentalCoordinates::Ecef:Frame==TEXT("spherical")?(Units==TEXT("degrees")?EEnvironmentalCoordinates::GeodeticDegrees:EEnvironmentalCoordinates::GeodeticRadians):EEnvironmentalCoordinates::WorldEnu;
  const int32 SourceFrame=Frame==TEXT("ecef")?2:Frame==TEXT("spherical")?1:3;
  TestEqual(TEXT("Actual preload position reference"),int32(Expected->GetNumberField(TEXT("reference"))),SourceFrame);TestEqual(TEXT("Actual preload angular units"),int32(Expected->GetNumberField(TEXT("units"))),Units==TEXT("degrees")?1:0);TestEqual(TEXT("Actual preload static-time selection"),Expected->GetBoolField(TEXT("static_time")),Options.bStaticTime);
  auto Check=[&](const TSharedPtr<FJsonObject>& Source)
  {
   const auto Native=W.Bus->GetEnvironmentalDataset(TEXT("preload"));if(!TestTrue(TEXT("World preload committed"),Native.IsValid()))return;
   TestEqual(TEXT("Native configured reference retained"),Native->GetInfo().Reference.Coordinates,Options.Coordinates);TestEqual(TEXT("Native configured time mode retained"),Native->GetInfo().bStaticTime,Options.bStaticTime);
   for(const auto& F:Source->GetArrayField(TEXT("fields")))
   {
    const auto Field=F->AsObject();const auto* Compiled=Native->FindVariable(Field->GetStringField(TEXT("name")));if(!TestNotNull(TEXT("Actual preload field exists natively"),Compiled))continue;
    for(const auto& V:Field->GetArrayField(TEXT("queries")))
    {
     const auto Q=V->AsObject();const auto& A=Q->GetArrayField(TEXT("query"));auto Session=Compiled->Field->CreateSession();const bool Valid=A[4]->AsBool()||Compiled->Field->StepTo(Session,A[0]->AsNumber());double Value=0;const bool Available=Valid&&Compiled->Field->LookUp(Session,FVector(A[1]->AsNumber(),A[2]->AsNumber(),A[3]->AsNumber()),Value);
     TestEqual(TEXT("Loaded-system lookup availability"),Available,Q->Values[TEXT("value")]->Type!=EJson::Null);if(Available){const double E=FMath::Abs(Value-Q->GetNumberField(TEXT("value")));MaxError=FMath::Max(MaxError,E);TestTrue(TEXT("Loaded-system value within 1e-10"),E<=1.e-10);}++Queries;
    }
   }
  };
  FFileHelper::SaveStringToFile(Case->GetStringField(TEXT("csv")),*File);TestTrue(TEXT("Native preload API prepares source input"),W.Bus->LoadEnvironmentalDatasetFile(TEXT("preload"),File,EEnvironmentalFileFormat::Csv,Options));W.Step();Check(Expected);++Systems;
  if(Case->HasField(TEXT("after_reload")))
  {
   Options.bStaticTime=true;FFileHelper::SaveStringToFile(Case->GetStringField(TEXT("reload_csv")),*File);TestTrue(TEXT("Native reload prepares actual source replacement"),W.Bus->LoadEnvironmentalDatasetFile(TEXT("preload"),File,EEnvironmentalFileFormat::Csv,Options));W.Step();Check(Case->GetObjectField(TEXT("after_reload")));
  }
 }
 TestEqual(TEXT("All successful actual preload configurations"),Systems,8);TestEqual(TEXT("Initial and reloaded source queries"),Queries,864);
 IFileManager::Get().Delete(*File);auto Report=MakeShared<FJsonObject>();Report->SetNumberField(TEXT("loaded_system_cases"),Systems);Report->SetNumberField(TEXT("field_queries"),Queries);Report->SetNumberField(TEXT("maximum_value_error"),MaxError);Report->SetStringField(TEXT("scope"),TEXT("Identical CSV text and explicit column/reference/time options through native world file-loading API; actual source Preload loads/reloads. SDF plugin XML parsing remains with the full importer."));CsvEvidence(TEXT("environmental-csv-preload-comparison.json"),Report);return true;
}
#endif
