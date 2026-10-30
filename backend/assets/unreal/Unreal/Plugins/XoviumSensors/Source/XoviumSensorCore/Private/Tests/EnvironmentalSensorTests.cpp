#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "EnvironmentalSensorComponent.h"
#include "EnvironmentalDatasetAsset.h"
#include "SensorManagerComponent.h"
#include "SensorSdfLibrary.h"
#include "SensorWorldSubsystem.h"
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
FVector EnvVector(const TArray<TSharedPtr<FJsonValue>>& A){return FVector(A[0]->AsNumber(),A[1]->AsNumber(),A[2]->AsNumber());}
FQuat EnvQuat(const TArray<TSharedPtr<FJsonValue>>& A){return FQuat(A[0]->AsNumber(),A[1]->AsNumber(),A[2]->AsNumber(),A[3]->AsNumber());}
TSharedPtr<FJsonObject> EnvReference()
{
    FString Text;TSharedPtr<FJsonObject> J;
    if(FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/gazebo-environmental-reference.json"))))FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),J);return J;
}
void EnvEvidence(const TCHAR* Name,const TSharedPtr<FJsonObject>& J)
{
    FString Text;FJsonSerializer::Serialize(J.ToSharedRef(),TJsonWriterFactory<>::Create(&Text));const auto Dir=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorBenchmarks"));IFileManager::Get().MakeDirectory(*Dir,true);FFileHelper::SaveStringToFile(Text,*FPaths::Combine(Dir,Name));
}
FSensorEnvironmentalDataset EnvDataset(const TSharedPtr<FJsonObject>& J)
{
    FSensorEnvironmentalDataset D;D.bStaticTime=J->GetBoolField(TEXT("static"));D.Reference.Coordinates=EEnvironmentalCoordinates::GazeboLocal;
    for(const auto& V:J->GetArrayField(TEXT("fields")))
    {
        const auto Field=V->AsObject();auto& Variable=D.Variables.AddDefaulted_GetRef();Variable.Name=Field->GetStringField(TEXT("name"));
        for(const auto& Point:Field->GetArrayField(TEXT("points")))
        {const auto& A=Point->AsArray();auto& P=Variable.Field.Points.AddDefaulted_GetRef();P.TimeSeconds=A[0]->AsNumber();P.Coordinates=FVector(A[1]->AsNumber(),A[2]->AsNumber(),A[3]->AsNumber());P.Value=A[4]->AsNumber();}
    }
    return D;
}
struct FEnvWorld
{
    UWorld* W;USensorWorldSubsystem* Bus;USensorManagerComponent* M;int64 Time=0;
    FEnvWorld()
    {
        const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
        W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);GEngine->CreateNewWorldContext(EWorldType::Game).SetCurrentWorld(W);Bus=W->GetSubsystem<USensorWorldSubsystem>();M=Manager();
    }
    USensorManagerComponent* Manager()
    {
        auto* A=W->SpawnActor<AActor>();auto* Root=NewObject<USceneComponent>(A);A->SetRootComponent(Root);Root->SetMobility(EComponentMobility::Movable);Root->RegisterComponent();
        auto* Manager=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(Manager);Manager->RegisterComponent();return Manager;
    }
    FSimSensorConfiguration Config(const TCHAR* Id)
    {auto C=XoviumSensors::Defaults(ESimSensorKind::Environmental);C.SensorId=Id;C.SensorName=Id;C.UpdateRateHz=250;C.Environmental.DatasetAsset.Reset();return C;}
    UEnvironmentalSensorComponent* Sensor(const TCHAR* Id){return Cast<UEnvironmentalSensorComponent>(M->GetSensor(Id));}
    void Step(){FSensorPhysicsState State;State.TimeUs=(Time+=4000);M->SubmitPhysicsState(State);}
    ~FEnvWorld(){GEngine->DestroyWorldContext(W);W->DestroyWorld(false);}
};
FSensorEnvironmentalDataset EnvExample()
{
    FString Text,Error;FSensorEnvironmentalDataset D;
    FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/environmental-example.json")));
    XoviumSensors::ParseEnvironmentalDatasetJson(Text,D,Error);return D;
}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FEnvironmentalTransforms,"Xovium.Sensors.EnvironmentalVectorGazeboReference",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FEnvironmentalTransforms::RunTest(const FString&)
{
    const auto J=EnvReference();if(!J)return false;int32 Cases=0;double MaxError=0;
    const EEnvironmentalTransform Modes[]={EEnvironmentalTransform::SubtractVelocityLocal,EEnvironmentalTransform::SubtractVelocityGlobal,EEnvironmentalTransform::Local,EEnvironmentalTransform::Global};
    for(const auto& Value:J->GetArrayField(TEXT("transforms")))
    {
        const auto R=Value->AsObject();const auto Mode=Modes[int32(R->GetNumberField(TEXT("type")))];const auto Q=XoviumSensors::GazeboRotationToNed(EnvQuat(R->GetArrayField(TEXT("quaternion_xyzw"))));
        const auto Velocity=XoviumSensors::GazeboLocalToNed(EnvVector(R->GetArrayField(TEXT("velocity"))));FVector Native;
        TestTrue(TEXT("Transform source vector"),UEnvironmentalSensorComponent::CalculateEnvironmentalVector(EnvVector(R->GetArrayField(TEXT("reading"))),Velocity,Q,EEnvironmentalVectorBasis::GazeboLocal,0,Mode,Native));
        const auto RawExpected=EnvVector(R->GetArrayField(TEXT("result")));
        const auto Expected=(Mode==EEnvironmentalTransform::Local||Mode==EEnvironmentalTransform::SubtractVelocityLocal)?XoviumSensors::FluToFrd(RawExpected):XoviumSensors::GazeboLocalToNed(RawExpected);
        const double Error=(Native-Expected).GetAbsMax();MaxError=FMath::Max(MaxError,Error);TestTrue(TEXT("Actual Gazebo transform within 1e-12 vector units"),Error<=1.e-12);++Cases;
    }
    TestEqual(TEXT("All source frame/velocity transformations"),Cases,24);
    auto Report=MakeShared<FJsonObject>();Report->SetNumberField(TEXT("source_transforms"),Cases);Report->SetNumberField(TEXT("maximum_vector_error"),MaxError);EnvEvidence(TEXT("environmental-vector-comparison.json"),Report);return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FEnvironmentalSystem,"Xovium.Sensors.EnvironmentalSystemGazeboReference",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FEnvironmentalSystem::RunTest(const FString&)
{
    const auto J=EnvReference();if(!J)return false;int32 Frames=0,Messages=0,QuantizedSkips=0;double MaxError=0;
    for(const auto& Value:J->GetArrayField(TEXT("systems")))
    {
        const auto R=Value->AsObject();const auto Name=R->GetStringField(TEXT("name"));FEnvWorld W;
        if(!R->GetBoolField(TEXT("missing_environment")))TestTrue(TEXT("Install actual source field data"),W.Bus->SetEnvironmentalDataset(TEXT("environment"),EnvDataset(R)));
        FSimSensorConfiguration C;FSensorSdfImportOptions Options;TArray<FSensorSdfDiagnostic> Issues;
        const FString Xml=TEXT("<sensor name='reference-probe' type='custom' gz:type='environmental_sensor/temperature'><update_rate>1</update_rate>")+R->GetStringField(TEXT("options_xml"))+TEXT("</sensor>");
        if(!TestTrue(TEXT("Import actual source environmental XML"),USensorSdfLibrary::ParseSensor(Xml,Options,C,Issues)))continue;
        TestEqual(TEXT("Imported authored rate retained"),C.UpdateRateHz,1.);
        // The upstream system bypasses its declared rate. Use the existing
        // explicit replay override to compare all source physics boundaries.
        C.UpdateRateHz=250;
        const auto& SourceFrames=R->GetArrayField(TEXT("frames"));
        for(const auto& F:SourceFrames)if(!F->AsObject()->GetArrayField(TEXT("messages")).IsEmpty()){C.Environmental.FrameId=F->AsObject()->GetArrayField(TEXT("messages"))[0]->AsObject()->GetStringField(TEXT("frame_id"));break;}
        TestFalse(TEXT("Create environmental component"),W.M->AddSensor(UEnvironmentalSensorComponent::StaticClass(),C).IsEmpty());
        FSensorPhysicsState Initial;Initial.TimeUs=0;W.M->SubmitPhysicsState(Initial);auto* Sensor=W.Sensor(TEXT("reference-probe"));if(!TestNotNull(TEXT("Created native component"),Sensor))continue;
        TArray<FEnvironmentalMeasurement> NativeMessages;const auto Handle=W.Bus->OnNativeEnvironmentalMeasurement.AddLambda([&](const auto& M){NativeMessages.Add(M);});
        for(const auto& F:SourceFrames)
        {
            const auto Frame=F->AsObject();FSensorPhysicsState State;State.TimeUs=Frame->GetNumberField(TEXT("time_us"));
            State.PositionNedM=XoviumSensors::GazeboLocalToNed(EnvVector(Frame->GetArrayField(TEXT("position"))));State.BodyFrdToNed=XoviumSensors::GazeboRotationToNed(EnvQuat(Frame->GetArrayField(TEXT("quaternion_xyzw"))));State.VelocityNedMps=XoviumSensors::GazeboLocalToNed(EnvVector(Frame->GetArrayField(TEXT("velocity"))));
            NativeMessages.Reset();W.M->SubmitPhysicsState(State);const auto& Source=Frame->GetArrayField(TEXT("messages"));
            // This fixture includes a 1-microsecond source boundary. The native
            // 250Hz scheduler correctly suppresses it even for a static field.
            const bool Quantized=State.TimeUs==5000001;
            if(Quantized&&!Source.IsEmpty())++QuantizedSkips;
            TestEqual(*(Name+TEXT(" actual system publication/availability")),NativeMessages.Num(),Quantized?0:Source.Num());
            if(!NativeMessages.IsEmpty()&&!Source.IsEmpty())
            {
                const auto Expected=Source[0]->AsObject();const auto& M=NativeMessages[0];const FVector Raw=EnvVector(Expected->GetArrayField(TEXT("value")));
                const FVector ExpectedValue=C.Environmental.Output==EEnvironmentalOutput::Scalar?Raw:(C.Environmental.Transform==EEnvironmentalTransform::Local||C.Environmental.Transform==EEnvironmentalTransform::SubtractVelocityLocal)?XoviumSensors::FluToFrd(Raw):XoviumSensors::GazeboLocalToNed(Raw);
                const FVector Actual=C.Environmental.Output==EEnvironmentalOutput::Scalar?FVector(M.ScalarValue,0,0):M.VectorValue;const double Error=(Actual-ExpectedValue).GetAbsMax();MaxError=FMath::Max(MaxError,Error);
                TestTrue(TEXT("Actual source Double/Vector3d values"),Error<=1.e-10);TestEqual(TEXT("Actual source timestamp"),M.TimeUs,int64(Expected->GetNumberField(TEXT("time_us"))));TestEqual(TEXT("Actual source frame ID"),M.FrameId,Expected->GetStringField(TEXT("frame_id")));TestEqual(TEXT("Managed route"),M.VehicleId,W.M->VehicleId);++Messages;
            }
            ++Frames;
        }
        W.Bus->OnNativeEnvironmentalMeasurement.Remove(Handle);
        if(Name==TEXT("missing_field")||Name==TEXT("missing_environment"))TestTrue(TEXT("Unavailable source gets visible diagnostic"),!Sensor->GetNativeSensorStatus().Diagnostic.IsEmpty());
    }
    TestEqual(TEXT("Nine complete source timelines"),Frames,99);TestEqual(TEXT("Documented native rate suppression"),QuantizedSkips,1);
    auto Report=MakeShared<FJsonObject>();Report->SetNumberField(TEXT("source_system_frames"),Frames);Report->SetNumberField(TEXT("typed_messages_compared"),Messages);Report->SetNumberField(TEXT("maximum_value_error"),MaxError);Report->SetNumberField(TEXT("native_rate_suppressed_source_messages"),QuantizedSkips);Report->SetStringField(TEXT("timing_difference"),TEXT("Gazebo bypasses the configured 1Hz rate; native replay uses 250Hz to compare fresh source frames, suppressing the 1us static-field repeat. Separate scheduling tests verify configured native rates."));EnvEvidence(TEXT("environmental-system-comparison.json"),Report);return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FEnvironmentalLifecycle,"Xovium.Sensors.EnvironmentalRuntimeLifecycle",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FEnvironmentalLifecycle::RunTest(const FString&)
{
    FEnvWorld W;auto D=EnvExample();TestTrue(TEXT("World dataset accepted"),W.Bus->SetEnvironmentalDataset(TEXT("environment"),D));auto C=W.Config(TEXT("probe"));
    W.M->AddSensor(UEnvironmentalSensorComponent::StaticClass(),C);auto Peer=C;Peer.SensorId=TEXT("peer");W.M->AddSensor(UEnvironmentalSensorComponent::StaticClass(),Peer);W.Step();auto* S=W.Sensor(TEXT("probe"));if(!S)return false;
    TestEqual(TEXT("Real spatial field at origin"),S->GetNativeSensorStatus().LastEnvironmental.ScalarValue,293.15);TestFalse(TEXT("No individual tick"),S->PrimaryComponentTick.bCanEverTick);
    W.M->MoveSensor(C.SensorId,FVector(200,0,100),FVector(0,0,1));W.Step();TestTrue(TEXT("FLU mount samples shifted temperature field"),FMath::IsNearlyEqual(S->GetNativeSensorStatus().LastEnvironmental.ScalarValue,292.51,1.e-10));
    W.M->EnableSensor(C.SensorId,false);W.Step();const auto Count=S->GetNativeSensorStatus().SampleCount;W.Step();TestEqual(TEXT("Disabled sensor produces no frames"),S->GetNativeSensorStatus().SampleCount,Count);W.M->EnableSensor(C.SensorId,true);W.Step();TestEqual(TEXT("Re-enable samples next fresh state"),S->GetNativeSensorStatus().SampleCount,Count+1);
    const auto Revision=S->GetNativeSensorStatus().LastEnvironmental.DatasetRevision;
    bool Replaced=false;int32 Subscribers=0;const auto H=W.Bus->OnNativeEnvironmentalMeasurement.AddLambda([&](const auto& M)
    {
        ++Subscribers;TestEqual(TEXT("One dataset revision for entire sampling boundary"),M.DatasetRevision,Revision);
        if(!Replaced){Replaced=true;auto Next=D;for(auto& Point:Next.Variables[0].Field.Points)Point.Value+=10;W.Bus->SetEnvironmentalDataset(TEXT("environment"),Next);}
    });W.Step();W.Bus->OnNativeEnvironmentalMeasurement.Remove(H);TestEqual(TEXT("Both sensors sample old revision"),Subscribers,2);W.Step();TestTrue(TEXT("Replacement committed next boundary"),S->GetNativeSensorStatus().LastEnvironmental.DatasetRevision!=Revision);TestTrue(TEXT("New field is used"),FMath::IsNearlyEqual(S->GetNativeSensorStatus().LastEnvironmental.ScalarValue,302.51,1.e-10));
    auto Invalid=S->Configuration;Invalid.Environmental.ScalarVariable=TEXT("Temperature");TestFalse(TEXT("Invalid active variable selection rejected"),W.M->ConfigureSensor(C.SensorId,Invalid));TestEqual(TEXT("Rejected edit preserves configuration"),S->Configuration.Environmental.ScalarVariable,FString(TEXT("temperature")));
    W.Bus->RemoveEnvironmentalDataset(TEXT("environment"));W.Step();const auto MissingCount=S->GetNativeSensorStatus().SampleCount;W.Step();TestEqual(TEXT("Missing data does not publish fabricated zeros"),S->GetNativeSensorStatus().SampleCount,MissingCount);TestTrue(TEXT("Missing dataset diagnostic"),S->GetNativeSensorStatus().Diagnostic.Contains(TEXT("unavailable")));
    W.Bus->SetEnvironmentalDataset(TEXT("environment"),D);W.Step();TestEqual(TEXT("Reconnection automatically resumes"),S->GetNativeSensorStatus().SampleCount,MissingCount+1);
    auto Vector=S->Configuration;Vector.PositionFluM=FVector(1,0,0);Vector.RotationFluRad=FVector::ZeroVector;Vector.Environmental.Output=EEnvironmentalOutput::Vector3;Vector.Environmental.VariableX=TEXT("wind_north");Vector.Environmental.VariableY=TEXT("wind_east");Vector.Environmental.VariableZ=TEXT("wind_down");Vector.Environmental.Transform=EEnvironmentalTransform::SubtractVelocityLocal;TestTrue(TEXT("Vector reconfiguration accepted"),W.M->ConfigureSensor(C.SensorId,Vector));
    FSensorPhysicsState Motion;Motion.TimeUs=(W.Time+=4000);Motion.VelocityNedMps=FVector(2,0,0);Motion.AngularVelocityNedRadps=FVector(0,0,3);W.M->SubmitPhysicsState(Motion);
    TestTrue(TEXT("Mounted velocity includes angular offset before subtraction"),S->GetNativeSensorStatus().LastEnvironmental.VectorValue.Equals(FVector(2,-2.0002,0),1.e-10));
    Invalid=Vector;Invalid.Environmental.VariableX=TEXT("temperature");TestFalse(TEXT("Mixed physical units rejected"),W.M->ConfigureSensor(C.SensorId,Invalid));
    W.M->MoveSensor(C.SensorId,FVector(1.e6,0,0),FVector::ZeroVector);W.Step();const auto Outside=S->GetNativeSensorStatus().SampleCount;W.Step();TestEqual(TEXT("Outside support suppresses publication"),S->GetNativeSensorStatus().SampleCount,Outside);TestTrue(TEXT("Outside support diagnostic"),S->GetNativeSensorStatus().Diagnostic.Contains(TEXT("outside")));
    W.M->MoveSensor(C.SensorId,FVector::ZeroVector,FVector::ZeroVector);W.Step();TestEqual(TEXT("Returning to support resumes"),S->GetNativeSensorStatus().SampleCount,Outside+1);
    int32 RemovedCalls=0;const auto Remove=W.Bus->OnNativeEnvironmentalMeasurement.AddLambda([&](const auto& M){if(M.SensorId==C.SensorId){++RemovedCalls;W.M->RemoveSensor(C.SensorId);}});W.Step();W.Step();W.Step();W.Bus->OnNativeEnvironmentalMeasurement.Remove(Remove);TestEqual(TEXT("Callback removal cancels future publication"),RemovedCalls,1);TestNull(TEXT("Removed component destroyed"),W.M->GetSensor(C.SensorId));return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FEnvironmentalRateNoise,"Xovium.Sensors.EnvironmentalSchedulingAndNoise",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FEnvironmentalRateNoise::RunTest(const FString&)
{
    FEnvWorld W;W.M->SetPhysicsRateHz(1000);auto* Other=W.Manager();Other->SetPhysicsRateHz(1000);W.Bus->SetEnvironmentalDataset(TEXT("environment"),EnvExample());
    for(int32 Rate:{250,100,30}){auto C=W.Config(*FString::Printf(TEXT("rate-%d"),Rate));C.UpdateRateHz=Rate;W.M->AddSensor(UEnvironmentalSensorComponent::StaticClass(),C);}
    auto C=W.Config(TEXT("identical-seed"));C.UpdateRateHz=1000;C.NoiseStdDev=.2;C.Bias=.1;C.Seed=519;
    W.M->AddSensor(UEnvironmentalSensorComponent::StaticClass(),C);Other->AddSensor(UEnvironmentalSensorComponent::StaticClass(),C);TArray<double> Sequence;TArray<FGuid> Routes;
    const auto Handle=W.Bus->OnNativeEnvironmentalMeasurement.AddLambda([&](const auto& M){if(M.SensorId==C.SensorId)Routes.AddUnique(M.VehicleId);});
    for(int32 I=0;I<1000;++I)
    {
        FSensorPhysicsState S;S.TimeUs=I*1000;W.M->SubmitPhysicsState(S);Other->SubmitPhysicsState(S);
        const auto A=W.M->GetSensor(C.SensorId)->GetNativeSensorStatus().LastEnvironmental.ScalarValue,B=Other->GetSensor(C.SensorId)->GetNativeSensorStatus().LastEnvironmental.ScalarValue;
        TestEqual(TEXT("Identical history/configuration/seed gives identical measurements"),A,B);Sequence.Add(A);
    }
    W.Bus->OnNativeEnvironmentalMeasurement.Remove(Handle);TestEqual(TEXT("Same model ID on two vehicles has distinct routes"),Routes.Num(),2);
    for(int32 Rate:{250,100,30})TestEqual(TEXT("Configured rate honored"),W.M->GetSensor(FString::Printf(TEXT("rate-%d"),Rate))->GetNativeSensorStatus().SampleCount,int64(Rate));
    auto* Noise=W.M->GetSensor(C.SensorId);const auto Before=Noise->GetNativeSensorStatus().SampleCount;FSensorPhysicsState Paused;Paused.TimeUs=999000;W.M->SubmitPhysicsState(Paused);TestEqual(TEXT("Pause never repeats a measurement"),Noise->GetNativeSensorStatus().SampleCount,Before);
    W.M->ResetSensor(C.SensorId);for(int32 I=0;I<100;++I){FSensorPhysicsState S;S.TimeUs=1000000+I*1000;W.M->SubmitPhysicsState(S);TestEqual(TEXT("Explicit reset reproduces seeded sequence"),Noise->GetNativeSensorStatus().LastEnvironmental.ScalarValue,Sequence[I]);}
    auto RateChange=W.Sensor(TEXT("rate-30"))->Configuration;RateChange.UpdateRateHz=250;TestTrue(TEXT("Runtime rate change accepted"),W.M->ConfigureSensor(RateChange.SensorId,RateChange));const auto Prior=W.Sensor(TEXT("rate-30"))->GetNativeSensorStatus().SampleCount;
    for(int32 I=0;I<1000;++I){FSensorPhysicsState S;S.TimeUs=1100000+I*1000;W.M->SubmitPhysicsState(S);}TestEqual(TEXT("Changed rate applied without restart"),W.Sensor(TEXT("rate-30"))->GetNativeSensorStatus().SampleCount-Prior,int64(250));
    RateChange.UpdateRateHz=1001;TestFalse(TEXT("Above physics budget rejected"),W.M->ConfigureSensor(RateChange.SensorId,RateChange));
    double Sum=0,Sum2=0;for(double V:Sequence){Sum+=V;Sum2+=V*V;}const double Mean=Sum/Sequence.Num(),Variance=Sum2/Sequence.Num()-Mean*Mean;
    TestTrue(TEXT("Native noise mean/bias"),FMath::Abs(Mean-293.25)<.025);TestTrue(TEXT("Native noise variance"),FMath::Abs(Variance-.04)<.008);
    auto Report=MakeShared<FJsonObject>();Report->SetNumberField(TEXT("native_noise_samples"),Sequence.Num());Report->SetNumberField(TEXT("mean"),Mean);Report->SetNumberField(TEXT("variance"),Variance);Report->SetStringField(TEXT("scope"),TEXT("Optional native seeded noise extension; upstream environmental system has no noise model."));EnvEvidence(TEXT("environmental-noise.json"),Report);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FEnvironmentalFilesProfiles,"Xovium.Sensors.EnvironmentalFilesProfilesBlueprints",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FEnvironmentalFilesProfiles::RunTest(const FString&)
{
    FEnvWorld W;FString Example;const auto ExamplePath=FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/environmental-example.json"));FFileHelper::LoadFileToString(Example,*ExamplePath);
    auto* Definition=LoadObject<USensorDefinition>(nullptr,TEXT("/XoviumSensors/DA_GenericEnvironmental.DA_GenericEnvironmental"));
    if(!TestNotNull(TEXT("Environmental definition"),Definition))return false;TestTrue(TEXT("Blueprint subclass compiled"),Definition->SensorClass&&Definition->SensorClass->HasAnyClassFlags(CLASS_CompiledFromBlueprint));
    auto* Asset=LoadObject<UEnvironmentalDatasetAsset>(nullptr,TEXT("/XoviumSensors/DA_ExampleEnvironment.DA_ExampleEnvironment"));if(!TestNotNull(TEXT("Authored spatial example dataset asset"),Asset))return false;
    TestEqual(TEXT("Asset contains scalar and three vector columns"),Asset->Dataset.Variables.Num(),4);
    const auto AssetId=W.M->AddFromDefinition(Definition);W.Step();auto* AssetSensor=W.M->GetSensor(AssetId);if(!TestNotNull(TEXT("Blueprint sensor instantiated"),AssetSensor))return false;
    TestTrue(TEXT("Default asset publishes real field data"),AssetSensor->GetNativeSensorStatus().SampleCount==1&&FMath::IsNearlyEqual(AssetSensor->GetNativeSensorStatus().LastEnvironmental.ScalarValue,293.15,1.e-10));
    const auto Directory=FPaths::ConvertRelativePathToFull(FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorProfiles")));IFileManager::Get().MakeDirectory(*Directory,true);
    const auto File=FPaths::Combine(Directory,FGuid::NewGuid().ToString()+TEXT("-environment.json"));if(!TestTrue(TEXT("Write absolute file-backed dataset"),FFileHelper::SaveStringToFile(Example,*File)))return false;
    auto C=W.Config(TEXT("file-probe"));C.Environmental.DatasetFile=File;C.Environmental.Output=EEnvironmentalOutput::Vector3;C.Environmental.VariableX=TEXT("wind_north");C.Environmental.VariableY=TEXT("wind_east");C.Environmental.VariableZ=TEXT("wind_down");C.Environmental.VectorBasis=EEnvironmentalVectorBasis::WorldNed;C.Environmental.Transform=EEnvironmentalTransform::SubtractVelocityLocal;C.Environmental.FrameId=TEXT("airflow");C.PositionFluM=FVector(2,3,4);C.RotationFluRad=FVector(.1,.2,.3);C.DefinitionPath=Definition->GetPathName();C.Seed=94;C.NoiseStdDev=.01;C.Bias=.05;
    const auto FileId=W.M->AddSensor(Definition->SensorClass,C);if(!TestFalse(TEXT("File-backed sensor prepared: ")+W.M->LastError,FileId.IsEmpty()))return false;
    auto Peer=C;Peer.SensorId=TEXT("file-peer");if(!TestFalse(TEXT("Peer file-backed sensor prepared"),W.M->AddSensor(Definition->SensorClass,Peer).IsEmpty()))return false;W.Step();
    auto* Sensor=W.M->GetSensor(C.SensorId);if(!TestNotNull(TEXT("File sensor created"),Sensor))return false;
    const auto Revision=Sensor->GetNativeSensorStatus().LastEnvironmental.DatasetRevision;
    TestEqual(TEXT("Identical source content shares one compiled dataset"),Revision,W.M->GetSensor(Peer.SensorId)->GetNativeSensorStatus().LastEnvironmental.DatasetRevision);
    auto Changed=C;Changed.UpdateRateHz=100;Changed.PositionFluM.X=5;TestTrue(TEXT("Resource-preserving rate/mount edit"),W.M->ConfigureSensor(C.SensorId,Changed));W.Step();TestEqual(TEXT("Unchanged file does not rebuild field"),Sensor->GetNativeSensorStatus().LastEnvironmental.DatasetRevision,Revision);
    W.M->SetProfileIdentity(TEXT("environment-")+FGuid::NewGuid().ToString(),0);TestTrue(TEXT("Complete profile saved"),W.M->SaveSensorConfiguration());FString Profile;FFileHelper::LoadFileToString(Profile,*W.M->GetProfilePath());
    W.M->RemoveSensor(C.SensorId);W.Step();TestTrue(TEXT("Complete profile prevalidated"),W.M->LoadSensorConfiguration());W.Step();Sensor=W.M->GetSensor(C.SensorId);if(!Sensor)return false;
    const auto& Restored=Sensor->Configuration;TestTrue(TEXT("Profile restores class/reference/mount/output/noise"),Restored.Environmental.DatasetFile==File&&Restored.Environmental.Output==C.Environmental.Output&&Restored.Environmental.Transform==C.Environmental.Transform&&Restored.Environmental.FrameId==TEXT("airflow")&&Restored.Environmental.VariableZ==TEXT("wind_down")&&Restored.PositionFluM==Changed.PositionFluM&&Restored.Seed==94&&Restored.NoiseStdDev==.01&&Restored.Bias==.05&&Restored.DefinitionPath==C.DefinitionPath&&Sensor->GetClass()->HasAnyClassFlags(CLASS_CompiledFromBlueprint));
    auto Bad=Restored;Bad.Environmental.DatasetFile=File+TEXT(".missing");TestFalse(TEXT("Missing file rejected before configuration applies"),W.M->ConfigureSensor(C.SensorId,Bad));TestEqual(TEXT("Original source reference retained"),Sensor->Configuration.Environmental.DatasetFile,File);
    for(const auto* Invalid:{TEXT(R"({"output":1})"),TEXT(R"({"transform":"Bogus"})"),TEXT(R"({"vectorBasis":256})"),TEXT(R"({"vectorHeadingRad":"0"})"),TEXT(R"({"unknown":1})"),TEXT(R"({"output":"Scalar","Output":"Vector3"})")})
    {auto Next=C.Environmental;TSharedPtr<FJsonObject> J;FString Error;TestFalse(TEXT("Strict configuration JSON rejects coercions/duplicates"),XoviumSensors::ParseUniqueJsonObject(Invalid,J)&&Next.LoadJson(J,Error));TestEqual(TEXT("Failed JSON edit is atomic"),Next.Output,C.Environmental.Output);}
    TSharedPtr<FJsonObject> P;FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Profile),P);
    P->GetArrayField(TEXT("sensors"))[0]->AsObject()->GetObjectField(TEXT("configuration"))->GetObjectField(TEXT("environmental"))->SetNumberField(TEXT("output"),256);
    FString InvalidProfile;FJsonSerializer::Serialize(P.ToSharedRef(),TJsonWriterFactory<>::Create(&InvalidProfile));FFileHelper::SaveStringToFile(InvalidProfile,*W.M->GetProfilePath());TestFalse(TEXT("Profile rejects narrowed invalid enums before converter"),W.M->LoadSensorConfiguration());W.Step();TestTrue(TEXT("Failed profile transaction retains active objects"),W.M->GetSensor(C.SensorId)==Sensor);
    FFileHelper::SaveStringToFile(TEXT(R"({"version":1,"variables":[{"name":"temperature","points":[[0,0,0,0,"1"]]}]})"),*File);TestFalse(TEXT("Malformed replacement file rejected without partial apply"),W.M->ConfigureSensor(C.SensorId,Restored));
    TSharedPtr<FJsonObject> Updated;FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Example),Updated);
    for(const auto& Variable:Updated->GetArrayField(TEXT("variables")))if(Variable->AsObject()->GetStringField(TEXT("name"))==TEXT("wind_north"))
    {
        auto Rows=Variable->AsObject()->GetArrayField(TEXT("points"));
        for(auto& Row:Rows){auto Points=Row->AsArray();Points[4]=MakeShared<FJsonValueNumber>(Points[4]->AsNumber()+2);Row=MakeShared<FJsonValueArray>(MoveTemp(Points));}
        Variable->AsObject()->SetArrayField(TEXT("points"),Rows);
    }
    FString UpdatedText;FJsonSerializer::Serialize(Updated.ToSharedRef(),TJsonWriterFactory<>::Create(&UpdatedText));FFileHelper::SaveStringToFile(UpdatedText,*File);
    const auto BeforeReload=Sensor->GetNativeSensorStatus().LastEnvironmental.DatasetRevision;
    TestTrue(TEXT("Valid changed contents prepared"),W.M->ConfigureSensor(C.SensorId,Restored));TestEqual(TEXT("File replacement waits for boundary"),Sensor->GetNativeSensorStatus().LastEnvironmental.DatasetRevision,BeforeReload);
    W.Step();W.Step();W.Step();TestTrue(TEXT("Changed file creates a new immutable revision"),Sensor->GetNativeSensorStatus().LastEnvironmental.DatasetRevision!=BeforeReload);
    TestEqual(TEXT("Peer retains its prepared revision until configured"),W.M->GetSensor(Peer.SensorId)->GetNativeSensorStatus().LastEnvironmental.DatasetRevision,BeforeReload);
    FFileHelper::SaveStringToFile(Example,*File);
    auto Relative=Restored;Relative.Environmental.DatasetFile=File;const auto ProjectDirectory=FPaths::ConvertRelativePathToFull(FPaths::ProjectDir());FPaths::MakePathRelativeTo(Relative.Environmental.DatasetFile,*ProjectDirectory);
    TestTrue(TEXT("Project-relative file reference supported"),W.M->ConfigureSensor(C.SensorId,Relative));W.Step();W.Step();W.Step();TestEqual(TEXT("Restored content reuses retained compiled data"),Sensor->GetNativeSensorStatus().LastEnvironmental.DatasetRevision,BeforeReload);
    auto Data=EnvExample();const int32 Before=Data.Variables.Num();FString Error;
    for(const auto* Invalid:{TEXT(R"({"version":1,"version":2,"variables":[]})"),TEXT(R"({"version":1,"unknown":0,"variables":[]})"),TEXT(R"({"version":1,"staticTime":1,"variables":[]})"),TEXT(R"({"version":1,"variables":[{"name":"x","points":[[0,0,0,0,1]]},{"name":"x","points":[[0,0,0,0,2]]}]})")})
    {TestFalse(TEXT("Strict dataset parser rejects malformed content"),XoviumSensors::ParseEnvironmentalDatasetJson(Invalid,Data,Error));TestEqual(TEXT("Invalid dataset does not partially overwrite output"),Data.Variables.Num(),Before);}
    const auto Model=FPaths::ChangeExtension(File,TEXT("project.json"));
    const FString ModelText=FString::Printf(TEXT(R"JSON({"frame":"FLU","units":"m","links":[{"name":"base_link","pose":[0,0,0,0,0,0]}],"sensors":[{"id":"model-environment","name":"Environmental","type":"environmental_sensor","parent":"base_link","pose":[0.1,0.2,0.3,0,0,0],"rate_hz":30,"enabled":true,"parameters":{"dataset_file":"%s","environment_variable":"temperature","frame_id":"model-frame"}},{"id":"invalid-environment","name":"Invalid","type":"environmental_sensor","parent":"base_link","pose":[0,0,0,0,0,0],"rate_hz":30,"enabled":true,"parameters":{"unknown":1}}]})JSON"),*FPaths::GetCleanFilename(File));
    FFileHelper::SaveStringToFile(ModelText,*Model);TestTrue(TEXT("Selected-model environment import"),W.M->LoadModel(Model));W.Step();auto* Imported=W.M->GetSensor(TEXT("model-environment"));
    TestTrue(TEXT("Model-relative dataset reference resolved"),Imported&&Imported->Configuration.Environmental.DatasetFile==File&&Imported->Configuration.Environmental.DatasetAsset.IsEmpty()&&Imported->Configuration.Environmental.FrameId==TEXT("model-frame")&&Imported->GetNativeSensorStatus().SampleCount>0);
    TestNull(TEXT("Unknown model parameter rejects full sensor"),W.M->GetSensor(TEXT("invalid-environment")));TestTrue(TEXT("Import diagnostic retained"),!W.M->ImportDiagnostics.IsEmpty());
    IFileManager::Get().Delete(*File);IFileManager::Get().Delete(*Model);IFileManager::Get().Delete(*W.M->GetProfilePath());return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FEnvironmentalBenchmark,"Xovium.Sensors.EnvironmentalSharedDatasetBenchmark",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FEnvironmentalBenchmark::RunTest(const FString&)
{
    FEnvWorld W;TArray<USensorManagerComponent*> Managers{W.M};for(int32 I=1;I<4;++I)Managers.Add(W.Manager());W.Bus->SetEnvironmentalDataset(TEXT("environment"),EnvExample());
    for(auto* Manager:Managers)
    {
        Manager->SetPhysicsRateHz(1000);
        for(int32 I=0;I<16;++I)
        {
            auto C=W.Config(*FString::Printf(TEXT("environment-%d"),I));C.UpdateRateHz=100;C.PositionFluM=FVector(I,I*2,I*3);
            if(I>=8){C.Environmental.Output=EEnvironmentalOutput::Vector3;C.Environmental.VariableX=TEXT("wind_north");C.Environmental.VariableY=TEXT("wind_east");C.Environmental.VariableZ=TEXT("wind_down");C.Environmental.Transform=EEnvironmentalTransform::SubtractVelocityLocal;}
            Manager->AddSensor(UEnvironmentalSensorComponent::StaticClass(),C);
        }
    }
    FSensorPhysicsState Initial;for(auto* Manager:Managers)Manager->SubmitPhysicsState(Initial);
    int32 Frames=0,Scalars=0,Vectors=0;TSet<FGuid> Revisions,Vehicles;
    const auto Handle=W.Bus->OnNativeEnvironmentalMeasurement.AddLambda([&](const auto& M){++Frames;(M.Output==EEnvironmentalOutput::Scalar?Scalars:Vectors)++;Revisions.Add(M.DatasetRevision);Vehicles.Add(M.VehicleId);});
    const double Start=FPlatformTime::Seconds();for(int32 I=1;I<=1000;++I){FSensorPhysicsState S;S.TimeUs=I*1000;S.PositionNedM=FVector(I*.01,0,0);S.VelocityNedMps=FVector(10,0,0);for(auto* Manager:Managers)Manager->SubmitPhysicsState(S);}const double Seconds=FPlatformTime::Seconds()-Start;W.Bus->OnNativeEnvironmentalMeasurement.Remove(Handle);
    TestEqual(TEXT("All scalar/vector frames at configured rate"),Frames,6400);TestEqual(TEXT("Scalar frames"),Scalars,3200);TestEqual(TEXT("Vector frames"),Vectors,3200);TestEqual(TEXT("One shared immutable dataset"),Revisions.Num(),1);TestEqual(TEXT("Four distinct vehicle instances"),Vehicles.Num(),4);
    auto Report=MakeShared<FJsonObject>();Report->SetNumberField(TEXT("vehicles"),4);Report->SetNumberField(TEXT("sensors"),64);Report->SetNumberField(TEXT("sensor_rate_hz"),100);Report->SetNumberField(TEXT("physics_rate_hz"),1000);Report->SetNumberField(TEXT("frames"),Frames);Report->SetNumberField(TEXT("shared_dataset_revisions"),Revisions.Num());Report->SetNumberField(TEXT("wall_seconds"),Seconds);Report->SetStringField(TEXT("scope"),TEXT("One simulation second after registration; moving mounts, 32 scalar/32 vector probes, shared field interpolation and typed publication. Excludes actual physics advancement, rendering and PX4."));EnvEvidence(TEXT("environmental-runtime-benchmark.json"),Report);return true;
}
#endif
