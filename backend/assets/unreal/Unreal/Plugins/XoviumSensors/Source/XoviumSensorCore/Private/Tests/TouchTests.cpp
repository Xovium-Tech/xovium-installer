#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "TouchSensorComponent.h"
#include "SensorManagerComponent.h"
#include "SensorSdfLibrary.h"
#include "SensorWorldSubsystem.h"
#include "SensorJson.h"
#include "Engine/World.h"
#include "Engine/Engine.h"
#include "GameFramework/Actor.h"
#include "Components/BoxComponent.h"
#include "Physics/Experimental/PhysScene_Chaos.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"
#include "Serialization/JsonSerializer.h"
namespace
{
struct FTouchWorld
{
    UWorld* W;USensorManagerComponent* M;USensorWorldSubsystem* Bus;UBoxComponent* Body;UBoxComponent* Floor;int64 TimeUs=0;
    UBoxComponent* Box(AActor* A,const TCHAR* Name,FVector Position,FVector Extent,bool Dynamic)
    {
        auto* B=NewObject<UBoxComponent>(A,FName(Name));A->SetRootComponent(B);A->AddInstanceComponent(B);B->InitBoxExtent(Extent);
        B->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);B->SetCollisionObjectType(Dynamic?ECC_PhysicsBody:ECC_WorldStatic);B->SetCollisionResponseToAllChannels(ECR_Block);B->RegisterComponent();B->SetWorldLocation(Position);
        if(Dynamic){B->SetSimulatePhysics(true);B->SetMassOverrideInKg(NAME_None,2,true);}return B;
    }
    FTouchWorld()
    {
        const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(true).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(true).CreateFXSystem(false);
        W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);GEngine->CreateNewWorldContext(EWorldType::Game).SetCurrentWorld(W);
        Floor=Box(W->SpawnActor<AActor>(),TEXT("touch_target"),FVector(0,0,-10),FVector(1000,1000,10),false);
        auto* Owner=W->SpawnActor<AActor>();Body=Box(Owner,TEXT("sensor_body"),FVector(0,0,10.2),FVector(10),true);
        M=Manager(Owner);Bus=W->GetSubsystem<USensorWorldSubsystem>();
    }
    USensorManagerComponent* Manager(AActor* Owner)
    {auto* R=NewObject<USensorManagerComponent>(Owner);Owner->AddInstanceComponent(R);R->RegisterComponent();return R;}
    FSensorPhysicsState Step()
    {
        Body->WakeAllRigidBodies();const FVector Gravity(0,0,-980.665);auto* P=W->GetPhysicsScene();P->SetUpForFrame(&Gravity,.004,0,.004,.004,1,false);P->StartFrame();P->WaitPhysScenes();P->EndFrame();
        FSensorPhysicsState S;S.TimeUs=(TimeUs+=4000);S.PhysicsStepSeconds=.004;S.PositionNedM=XoviumSensors::UnrealToNed(Body->GetComponentLocation());M->SubmitPhysicsState(S);return S;
    }
    FSimSensorConfiguration Config(const TCHAR* Id=TEXT("touch"))
    {auto C=XoviumSensors::Defaults(ESimSensorKind::Touch);C.SensorId=Id;C.Touch.DurationSeconds=.01;C.Touch.bInitiallyArmed=true;C.UpdateRateHz=.01;return C;}
    UTouchSensorComponent* Sensor(const TCHAR* Id=TEXT("touch")){return Cast<UTouchSensorComponent>(M->GetSensor(Id));}
    ~FTouchWorld(){GEngine->DestroyWorldContext(W);W->DestroyWorld(false);}
};
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTouchSourceComparison,"Xovium.Sensors.TouchGazeboReference",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FTouchSourceComparison::RunTest(const FString&)
{
    FString Text;TSharedPtr<FJsonObject> Root;
    if(!TestTrue(TEXT("Actual Gazebo TouchPlugin fixture"),FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/gazebo-touch-reference.json")))&&FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),Root)))return false;
    TestEqual(TEXT("Pinned system release"),Root->GetStringField(TEXT("gz_sim_version")),FString(TEXT("10.5.0")));
    int32 Cases=0,Steps=0,Events=0,Rejected=0;
    for(const auto& Value:Root->GetArrayField(TEXT("cases")))
    {
        const auto C=Value->AsObject();FTouchConfiguration Config;Config.TargetSubstring=C->GetStringField(TEXT("target_filter"));Config.DurationSeconds=C->GetNumberField(TEXT("duration_seconds"));Config.bInitiallyArmed=C->GetBoolField(TEXT("initial_enabled"));
        const auto Name=C->GetStringField(TEXT("name"));FString Error;
        if(Config.DurationSeconds<0){TestFalse(TEXT("Native rejects unsafe negative source duration"),Config.Validate(Error));++Rejected;continue;}
        FSimSensorConfiguration Imported;FSensorSdfImportOptions Options;Options.ContactCollisions={TEXT("sensor_surface"),TEXT("second_surface")};TArray<FSensorSdfDiagnostic> Issues;
        const auto Binding=C->GetStringField(TEXT("selected_collision"));
        const FString Xml=FString::Printf(TEXT("<plugin name='gz::sim::systems::TouchPlugin' filename='gz-sim-touchplugin-system'><target>%s</target><time>%.17g</time><enabled>%s</enabled>%s</plugin>"),*Config.TargetSubstring,Config.DurationSeconds,Config.bInitiallyArmed?TEXT("true"):TEXT("false"),*(Binding.IsEmpty()?FString():TEXT("<collision>")+Binding+TEXT("</collision>")));
        if(!TestTrue(TEXT("Import source TouchPlugin parameters"),USensorSdfLibrary::ParseSensor(Xml,Options,Imported,Issues)))continue;
        Config=Imported.Touch;
        TestTrue(TEXT("Source configuration supported"),Config.Validate(Error));FTouchTracker Tracker;Tracker.Reset(Config.bInitiallyArmed);++Cases;
        const auto Selected=C->GetStringField(TEXT("selected_collision"));
        for(const auto& Item:C->GetArrayField(TEXT("steps")))
        {
            const auto S=Item->AsObject();const auto Target=S->GetStringField(TEXT("target_path"));const int32 Command=S->GetIntegerField(TEXT("command"));
            if(Command==1||Command==2)Tracker.Arm(Command==1);else if(Command==3)Tracker.Arm(Config.bInitiallyArmed);
            const int32 Contacts=S->GetIntegerField(TEXT("target_contacts"));bool Touching=false;
            for(int32 Body=0;Body<2;++Body)
            {
                const FString Local=Body==0?TEXT("sensor_surface"):TEXT("second_surface");
                const FString Own=TEXT("world/touch_reference/model/vehicle/link/body/collision/")+Local;
                if(!Selected.IsEmpty()&&Selected!=Local&&Selected!=Own)continue;
                const bool HasTarget=Contacts&&((Contacts!=3&&Body==0)||Contacts==2||(Contacts==3&&Body==1));
                const bool HasOther=S->GetBoolField(TEXT("other_contact"))&&Body==0;
                Touching|=(HasTarget&&(Own.Contains(Config.TargetSubstring,ESearchCase::CaseSensitive)||Target.Contains(Config.TargetSubstring,ESearchCase::CaseSensitive)))
                    ||(HasOther&&(Own.Contains(Config.TargetSubstring,ESearchCase::CaseSensitive)||FString(TEXT("world/touch_reference/collision/unrelated")).Contains(Config.TargetSubstring,ESearchCase::CaseSensitive)));
            }
            const auto& Actual=S->GetArrayField(TEXT("events"));const bool Event=Tracker.Advance(int64(S->GetNumberField(TEXT("time_us"))),Config.DurationSeconds,Touching,S->GetBoolField(TEXT("paused")));
            TestEqual(Name+TEXT(" actual transport event at ")+FString::Printf(TEXT("%.0f"),S->GetNumberField(TEXT("time_us"))),Event,Actual.Num()==1);
            for(const auto& E:Actual)TestTrue(TEXT("Gazebo publishes only Boolean true"),E->AsBool());
            if(Event){++Events;TestFalse(TEXT("Completion disarms without another event"),Tracker.bArmed);}++Steps;
        }
    }
    TestEqual(TEXT("Valid source scenarios"),Cases,18);TestEqual(TEXT("Rejected source input"),Rejected,1);
    auto Report=MakeShared<FJsonObject>();Report->SetNumberField(TEXT("cases"),Cases);Report->SetNumberField(TEXT("steps"),Steps);Report->SetNumberField(TEXT("events"),Events);Report->SetNumberField(TEXT("rejected_negative_duration"),Rejected);Report->SetNumberField(TEXT("event_timing_tolerance_us"),0);
    FString Json;FJsonSerializer::Serialize(Report,TJsonWriterFactory<>::Create(&Json));const auto Dir=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorBenchmarks"));IFileManager::Get().MakeDirectory(*Dir,true);FFileHelper::SaveStringToFile(Json,*FPaths::Combine(Dir,TEXT("touch-comparison.json")));return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTouchChaosLifecycle,"Xovium.Sensors.TouchChaosLifecycleAndBoundaryEvents",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FTouchChaosLifecycle::RunTest(const FString&)
{
    FTouchWorld W;auto C=W.Config();TestEqual(TEXT("Add native Touch"),W.M->AddSensor(UTouchSensorComponent::StaticClass(),C),C.SensorId);
    TArray<FTouchMeasurement> Events;const auto Handle=W.Bus->OnNativeTouchMeasurement.AddLambda([&](const FTouchMeasurement& M){if(M.bTriggered)Events.Add(M);});
    for(int32 I=0;I<100;++I)W.Step();auto* Sensor=W.Sensor();if(!TestNotNull(TEXT("Touch instance"),Sensor))return false;
    TestEqual(TEXT("One event despite 100-second heartbeat period"),Events.Num(),1);
    if(!Events.IsEmpty()){const auto& E=Events[0];TestTrue(TEXT("Actual Chaos target and valid typed metadata"),E.bDataAvailable&&E.bInContact&&E.Validate());TestTrue(TEXT("Actual boundary precedes next heartbeat"),E.TimeUs<1000000);TestTrue(TEXT("Timestamp at completed physics boundary"),E.TimeUs%4000==0);TestTrue(TEXT("Source strict duration"),E.ContactDurationSeconds>C.Touch.DurationSeconds);TestEqual(TEXT("Stable route"),E.VehicleId,W.M->VehicleId);TestEqual(TEXT("Stable string ID"),E.SensorId,C.SensorId);}
    TestFalse(TEXT("No actor tick"),Sensor->PrimaryComponentTick.bCanEverTick);TestEqual(TEXT("One initial heartbeat plus one event"),Sensor->GetSensorStatus().SampleCount,int64(2));
    TestTrue(TEXT("Rearm is queued"),Sensor->SetTouchArmed(true));TestFalse(TEXT("No immediate arm mutation"),Sensor->GetTouchState().bArmed);W.Step();TestTrue(TEXT("Arm applied at boundary"),Sensor->GetTouchState().bArmed);
    W.Body->SetEnableGravity(false);W.Body->SetWorldLocation(FVector(0,0,300),false,nullptr,ETeleportType::TeleportPhysics);W.Body->SetPhysicsLinearVelocity(FVector::ZeroVector);
    W.Step();W.Step();TestFalse(TEXT("Brief separation interrupts continuous touch"),Sensor->GetTouchState().bInContact);TestEqual(TEXT("Contact timer cleared"),Sensor->GetTouchState().TouchStartUs,int64(0));
    W.Body->SetWorldLocation(FVector(0,0,10.2),false,nullptr,ETeleportType::TeleportPhysics);W.Body->SetEnableGravity(true);
    for(int32 I=0;I<60;++I)W.Step();TestEqual(TEXT("Rearmed contact produces one second event"),Events.Num(),2);
    TestTrue(TEXT("Disable queued"),W.M->EnableSensor(C.SensorId,false));W.Step();const auto Count=Sensor->GetSensorStatus().SampleCount;for(int32 I=0;I<10;++I)W.Step();TestEqual(TEXT("Disabled never publishes"),Sensor->GetSensorStatus().SampleCount,Count);
    W.M->EnableSensor(C.SensorId,true);W.M->ResetSensor(C.SensorId);for(int32 I=0;I<30;++I)W.Step();TestEqual(TEXT("Reset restores initially armed default"),Events.Num(),3);
    W.M->ArmTouchSensor(C.SensorId,true);const auto RemoveHandle=W.Bus->OnNativeTouchMeasurement.AddLambda([&](const FTouchMeasurement& M){if(M.bTriggered)W.M->RemoveSensor(M.SensorId);});
    for(int32 I=0;I<30;++I)W.Step();TestNull(TEXT("Removal during event callback cancels and destroys"),W.Sensor());TestEqual(TEXT("One final event before removal"),Events.Num(),4);
    TestFalse(TEXT("Removed identity rejects arm"),W.M->ArmTouchSensor(C.SensorId,true));W.Bus->OnNativeTouchMeasurement.Remove(Handle);W.Bus->OnNativeTouchMeasurement.Remove(RemoveHandle);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTouchConfigurationTest,"Xovium.Sensors.TouchConfigurationProfilesAndRoutes",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FTouchConfigurationTest::RunTest(const FString&)
{
    FTouchWorld W;auto C=W.Config();C.Touch.bInitiallyArmed=false;C.UpdateRateHz=100;C.Contact.CollisionNames={W.Body->GetPathName()};C.PositionFluM=FVector(1,2,3);C.RotationFluRad=FVector(.2,-.1,.4);W.M->SetProfileIdentity(TEXT("touch-profile-automation"),0);
    W.M->AddSensor(UTouchSensorComponent::StaticClass(),C);TestTrue(TEXT("Can queue arm after pending creation"),W.M->ArmTouchSensor(C.SensorId,true));W.Step();auto* Sensor=W.Sensor();TestTrue(TEXT("Pending creation arm applied in order"),Sensor->GetTouchState().bArmed);
    auto Bad=C;Bad.Touch.DurationSeconds=-1;TestFalse(TEXT("Reject negative duration"),W.M->ConfigureSensor(C.SensorId,Bad));Bad=C;Bad.Touch.TargetSubstring=TEXT("");TestFalse(TEXT("Reject empty match-all target"),W.M->ConfigureSensor(C.SensorId,Bad));Bad=C;Bad.NoiseStdDev=1;TestFalse(TEXT("Reject fabricated Boolean noise"),W.M->ConfigureSensor(C.SensorId,Bad));TestFalse(TEXT("Invalid changes do not queue"),W.M->HasPendingChanges());
    for(const auto& Text:{TEXT("{\"durationSeconds\":-1}"),TEXT("{\"durationSeconds\":\"1\"}"),TEXT("{\"bInitiallyArmed\":1}"),TEXT("{\"unknown\":true}"),TEXT("{\"targetSubstring\":\"a\",\"TargetSubstring\":\"b\"}")})
    {TSharedPtr<FJsonObject> J;FTouchConfiguration V=C.Touch;FString Error;const bool Parsed=XoviumSensors::ParseUniqueJsonObject(Text,J);TestFalse(TEXT("Strict touch input rejects atomically"),Parsed&&V.LoadJson(J,Error));TestEqual(TEXT("Failure retains duration"),V.DurationSeconds,C.Touch.DurationSeconds);TestEqual(TEXT("Failure retains target"),V.TargetSubstring,C.Touch.TargetSubstring);}
    TestTrue(TEXT("Save complete managed Touch profile"),W.M->SaveSensorConfiguration());C.Touch.DurationSeconds=5;W.M->ConfigureSensor(C.SensorId,C);W.Step();TestTrue(TEXT("Load profile queued atomically"),W.M->LoadSensorConfiguration());TestEqual(TEXT("Old configuration until boundary"),W.Sensor()->Configuration.Touch.DurationSeconds,5.);W.Step();Sensor=W.Sensor();TestEqual(TEXT("Duration restored"),Sensor->Configuration.Touch.DurationSeconds,.01);TestTrue(TEXT("Mount restored"),Sensor->Configuration.PositionFluM.Equals(FVector(1,2,3),0));TestEqual(TEXT("Full collision path preserved"),Sensor->Configuration.Contact.CollisionNames[0],W.Body->GetPathName());TestFalse(TEXT("Profile restores configured initial arm, not transient runtime arm"),Sensor->GetTouchState().bArmed);
    FString Profile;FFileHelper::LoadFileToString(Profile,*W.M->GetProfilePath());TSharedPtr<FJsonObject> Json;XoviumSensors::ParseUniqueJsonObject(Profile,Json);Json->GetArrayField(TEXT("sensors"))[0]->AsObject()->GetObjectField(TEXT("configuration"))->GetObjectField(TEXT("touch"))->SetStringField(TEXT("durationSeconds"),TEXT("invalid"));FJsonSerializer::Serialize(Json.ToSharedRef(),TJsonWriterFactory<>::Create(&Profile));FFileHelper::SaveStringToFile(Profile,*W.M->GetProfilePath());TestFalse(TEXT("Malformed profile rejected before replacement"),W.M->LoadSensorConfiguration());TestEqual(TEXT("Active sensor preserved"),W.Sensor(),Sensor);IFileManager::Get().Delete(*W.M->GetProfilePath());
    auto* Second=W.Manager(W.Floor->GetOwner());auto Other=W.Config();Other.Touch.TargetSubstring=TEXT("sensor_body");Other.UpdateRateHz=250;W.M->ArmTouchSensor(C.SensorId,true);Second->AddSensor(UTouchSensorComponent::StaticClass(),Other);TSet<FGuid> Vehicles;
    const auto H=W.Bus->OnNativeTouchMeasurement.AddLambda([&](const FTouchMeasurement& M){if(M.bTriggered&&M.SensorId==C.SensorId)Vehicles.Add(M.VehicleId);});
    for(int32 I=0;I<100;++I){auto S=W.Step();S.PositionNedM=XoviumSensors::UnrealToNed(W.Floor->GetComponentLocation());Second->SubmitPhysicsState(S);}
    TestEqual(TEXT("Same model sensor ID routes two vehicle instances"),Vehicles.Num(),2);W.Bus->OnNativeTouchMeasurement.Remove(H);return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTouchBenchmark,"Xovium.Sensors.TouchSharedPhysicsBenchmark",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FTouchBenchmark::RunTest(const FString&)
{
    FTouchWorld W;constexpr int32 Vehicles=4,PerVehicle=16,Steps=1000;TArray<USensorManagerComponent*> Managers{W.M};TArray<UBoxComponent*> Bodies{W.Body};
    for(int32 I=1;I<Vehicles;++I){auto* A=W.W->SpawnActor<AActor>();Bodies.Add(W.Box(A,TEXT("body"),FVector(I*100,0,10.2),FVector(10),true));Managers.Add(W.Manager(A));}
    for(auto* Manager:Managers)for(int32 I=0;I<PerVehicle;++I){auto C=W.Config();C.SensorId=FString::Printf(TEXT("touch-%d"),I);C.UpdateRateHz=250;Manager->AddSensor(UTouchSensorComponent::StaticClass(),C);}
    int32 Events=0;TSet<FString> Routes;const auto H=W.Bus->OnNativeTouchMeasurement.AddLambda([&](const FTouchMeasurement& M){if(M.bTriggered){++Events;Routes.Add(M.VehicleId.ToString()+M.SensorId);}});
    const double Begin=FPlatformTime::Seconds();
    for(int32 I=0;I<Steps;++I){const auto S=W.Step();for(int32 V=1;V<Vehicles;++V){auto State=S;State.PositionNedM=XoviumSensors::UnrealToNed(Bodies[V]->GetComponentLocation());Managers[V]->SubmitPhysicsState(State);}}
    const double Elapsed=FPlatformTime::Seconds()-Begin;TestEqual(TEXT("Each sensor fires once"),Events,Vehicles*PerVehicle);TestEqual(TEXT("Shared model IDs retain separate routes"),Routes.Num(),Vehicles*PerVehicle);
    for(auto* Manager:Managers)for(auto* Sensor:Manager->GetAllSensors())TestEqual(TEXT("Coincident event does not duplicate periodic publication"),Sensor->GetSensorStatus().SampleCount,int64(Steps));
    auto Report=MakeShared<FJsonObject>();Report->SetNumberField(TEXT("vehicles"),Vehicles);Report->SetNumberField(TEXT("sensors_per_vehicle"),PerVehicle);Report->SetNumberField(TEXT("physics_hz"),250);Report->SetNumberField(TEXT("steps"),Steps);Report->SetNumberField(TEXT("events"),Events);Report->SetNumberField(TEXT("wall_seconds"),Elapsed);Report->SetStringField(TEXT("scope"),TEXT("64 Touch components and four physical bodies, including shared Chaos capture and 250 Hz typed status; headless integration benchmark, not rendered flight performance."));
    FString Json;FJsonSerializer::Serialize(Report,TJsonWriterFactory<>::Create(&Json));const auto Dir=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorBenchmarks"));IFileManager::Get().MakeDirectory(*Dir,true);FFileHelper::SaveStringToFile(Json,*FPaths::Combine(Dir,TEXT("touch-benchmark.json")));W.Bus->OnNativeTouchMeasurement.Remove(H);return true;
}
#endif
