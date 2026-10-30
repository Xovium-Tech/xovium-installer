#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Components/BoxComponent.h"
#include "PhysicsEngine/BodyInstance.h"
#include "Physics/Experimental/PhysScene_Chaos.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"
#include "ContactPhysicsCollector.h"
#include "StandardSensorComponents.h"
#include "SensorManagerComponent.h"
#include "SensorWorldSubsystem.h"
#include "SensorDefinition.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"
#include "Serialization/JsonSerializer.h"

namespace
{
struct FContactWorld
{
    UWorld* World;UBoxComponent* Body;AActor* FloorActor;USensorManagerComponent* Manager;USensorManagerComponent* FloorManager;double Dt;int64 TimeUs=0;
    UBoxComponent* Box(AActor* A,const TCHAR* Name,FVector Position,FVector Extent,bool Dynamic,double Mass=2)
    {
        auto* B=NewObject<UBoxComponent>(A,FName(Name));if(!A->GetRootComponent())A->SetRootComponent(B);A->AddInstanceComponent(B);B->InitBoxExtent(Extent);B->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);B->SetCollisionObjectType(Dynamic?ECC_PhysicsBody:ECC_WorldStatic);B->SetCollisionResponseToAllChannels(ECR_Block);B->RegisterComponent();B->SetWorldLocation(Position);
        if(Dynamic){B->SetSimulatePhysics(true);B->SetMassOverrideInKg(NAME_None,Mass,true);}return B;
    }
    explicit FContactWorld(double Step=.004,double Mass=2,bool Multiple=false):Dt(Step)
    {
        const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(true).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(true).CreateFXSystem(false);
        World=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);FloorActor=World->SpawnActor<AActor>();
        if(Multiple){Box(FloorActor,TEXT("Left"),FVector(-8,0,-10),FVector(4,1000,10),false);Box(FloorActor,TEXT("Right"),FVector(8,0,-10),FVector(4,1000,10),false);}
        else Box(FloorActor,TEXT("Surface"),FVector(0,0,-10),FVector(1000,1000,10),false);
        auto* Owner=World->SpawnActor<AActor>();Body=Box(Owner,TEXT("Box"),FVector(0,0,10.2),FVector(10),true,Mass);Body->ComponentTags.Add(TEXT("body-contact"));
        auto MakeManager=[&](AActor* A){auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();M->SetPhysicsRateHz(1/Dt);return M;};Manager=MakeManager(Owner);FloorManager=MakeManager(FloorActor);
    }
    FSensorPhysicsState Step(FVector ForceNed=FVector::ZeroVector,bool Wake=true)
    {
        if(Wake)Body->WakeAllRigidBodies();if(!ForceNed.IsZero())Body->AddForce(XoviumSensors::NedToUnreal(ForceNed));
        const FVector Gravity(0,0,-980.665);auto* Scene=World->GetPhysicsScene();Scene->SetUpForFrame(&Gravity,Dt,0,Dt,Dt,1,false);Scene->StartFrame();Scene->WaitPhysScenes();Scene->EndFrame();
        TimeUs+=FMath::RoundToInt64(Dt*1.e6);FSensorPhysicsState S;S.TimeUs=TimeUs;S.PhysicsStepSeconds=Dt;S.PositionNedM=XoviumSensors::UnrealToNed(Body->GetComponentLocation());S.CenterOfMassNedM=XoviumSensors::UnrealToNed(Body->GetCenterOfMass());S.BodyFrdToNed=XoviumSensors::UnrealRotationToNed(Body->GetComponentQuat());Manager->SubmitPhysicsState(S);
        auto Floor=S;Floor.PositionNedM=XoviumSensors::UnrealToNed(FloorActor->GetActorLocation());Floor.CenterOfMassNedM=Floor.PositionNedM;Floor.BodyFrdToNed=FQuat::Identity;FloorManager->SubmitPhysicsState(Floor);return S;
    }
    ~FContactWorld(){World->DestroyWorld(false);}
};
FVector JsonVector(const TSharedPtr<FJsonObject>& J,const TCHAR* Name){const auto& A=J->GetArrayField(Name);return FVector(A[0]->AsNumber(),A[1]->AsNumber(),A[2]->AsNumber());}
TSharedPtr<FJsonObject> ContactReference(){FString Text;TSharedPtr<FJsonObject> J;if(FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/gazebo-contact-reference.json"))))FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),J);return J;}
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumContactSolverProbe,"Xovium.Sensors.ContactSolverManifold",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumContactSolverProbe::RunTest(const FString&)
{
    const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(true).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(true).CreateFXSystem(false);
    auto* World=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);
    auto Box=[&](FVector Location,FVector Extent,bool Dynamic){auto* A=World->SpawnActor<AActor>();auto* B=NewObject<UBoxComponent>(A);A->SetRootComponent(B);A->AddInstanceComponent(B);B->InitBoxExtent(Extent);B->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);B->SetCollisionResponseToAllChannels(ECR_Block);B->RegisterComponent();B->SetWorldLocation(Location);if(Dynamic){B->SetSimulatePhysics(true);B->SetMassOverrideInKg(NAME_None,2,true);}return B;};
    auto* Floor=Box(FVector(0,0,-10),FVector(1000,1000,10),false);auto* Body=Box(FVector(0,0,10.2),FVector(10),true);
    {
        FSensorContactCollector Collector(World);Collector.Watch(Body,{Body});FRawSensorContactFrame Frame;bool Fresh=false;
        for(int32 I=0;I<200;++I){Body->WakeAllRigidBodies();const FVector Gravity(0,0,-980.665);auto* P=World->GetPhysicsScene();P->SetUpForFrame(&Gravity,.004,0,.004,.004,1,false);P->StartFrame();P->WaitPhysScenes();P->EndFrame();Fresh=Collector.ReadLatest(Frame);}
        TestTrue(TEXT("Post-solve output reaches the game thread"),Fresh);TestTrue(TEXT("Resting box has contact manifold"),Frame.Points.Num()>0);FVector Force=FVector::ZeroVector;
        for(const auto& Point:Frame.Points){const double Sign=Point.Proxies[0]==Body->GetBodyInstance()->GetPhysicsActor()?1:-1;Force+=Point.ImpulseUnreal*.01/Frame.StepSeconds*Sign;AddInfo(FString::Printf(TEXT("Contact point pos=%s normal=%s impulse=%s separation=%g available=%d sleeping=%d"),*Point.PositionUnreal.ToString(),*Point.NormalUnreal.ToString(),*Point.ImpulseUnreal.ToString(),Point.SeparationCm,Point.bForceAvailable,Point.bSleeping));}
        AddInfo(FString::Printf(TEXT("Contact dt=%g time=%g count=%d force=%s body=%s"),Frame.StepSeconds,Frame.SolverTimeSeconds,Frame.Points.Num(),*Force.ToString(),*Body->GetComponentLocation().ToString()));TestTrue(TEXT("Measured manifold supports 2 kg weight"),Force.Equals(FVector(0,0,19.6133),.02));
    }
    World->DestroyWorld(false);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumContactComparison,"Xovium.Sensors.GazeboContactComparison",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumContactComparison::RunTest(const FString&)
{
    const auto Reference=ContactReference();if(!TestTrue(TEXT("Actual Gazebo contact fixture"),Reference.IsValid()))return false;
    for(const auto& Entry:Reference->GetArrayField(TEXT("cases")))
    {
        const auto J=Entry->AsObject();const auto Mode=J->GetStringField(TEXT("mode"));const double Dt=J->GetNumberField(TEXT("dt")),Mass=J->GetNumberField(TEXT("mass"));FContactWorld W(Dt,Mass,Mode==TEXT("multiple"));
        auto C=XoviumSensors::Defaults(ESimSensorKind::Contact);C.SensorId=TEXT("body-contacts");C.UpdateRateHz=1/Dt;if(Mode==TEXT("missing"))C.Contact.CollisionNames={TEXT("missing")};
        W.Manager->AddSensor(UContactSensorComponent::StaticClass(),C);auto FloorC=C;FloorC.SensorId=TEXT("floor-contacts");FloorC.Contact.CollisionNames=Mode==TEXT("multiple")?TArray<FString>{TEXT("Left"),TEXT("Right")}:TArray<FString>{TEXT("Surface")};W.FloorManager->AddSensor(UContactSensorComponent::StaticClass(),FloorC);
        if(Mode==TEXT("separate")){W.Body->SetEnableGravity(false);W.Body->SetWorldLocation(FVector(0,0,500));}
        for(int32 I=0;I<500;++I)W.Step();const auto M=W.Manager->GetSensor(C.SensorId)->GetSensorStatus().LastContact;const auto Floor=W.FloorManager->GetSensor(FloorC.SensorId)->GetSensorStatus().LastContact;
        if(Mode==TEXT("missing")){TestFalse(TEXT("Missing collision produces explicit unavailable data"),M.bDataAvailable);TestEqual(TEXT("Gazebo missing collision has no messages"),J->GetObjectField(TEXT("body"))->GetIntegerField(TEXT("messages")),0);continue;}
        TestTrue(TEXT("Completed manifold capture available"),M.bDataAvailable);TestTrue(TEXT("Contact timestamps use current physics boundary"),M.TimeUs==W.TimeUs&&FMath::IsNearlyEqual(M.PhysicsStepSeconds,Dt,1.e-9));
        if(Mode==TEXT("separate")){TestFalse(TEXT("Separated body has no fabricated contacts"),M.bInContact);TestEqual(TEXT("Gazebo publishes no empty contact packets"),J->GetObjectField(TEXT("body"))->GetIntegerField(TEXT("messages")),0);continue;}
        FVector ReferenceForce=FVector::ZeroVector,FloorReferenceForce=FVector::ZeroVector;int32 RefPoints=0;
        for(const auto& Pair:J->GetObjectField(TEXT("body"))->GetArrayField(TEXT("contacts")))for(const auto& Point:Pair->AsObject()->GetArrayField(TEXT("points"))){ReferenceForce+=JsonVector(Point->AsObject(),TEXT("body1_force"));++RefPoints;}
        for(const auto& Pair:J->GetObjectField(TEXT("floor"))->GetArrayField(TEXT("contacts")))for(const auto& Point:Pair->AsObject()->GetArrayField(TEXT("points")))FloorReferenceForce+=JsonVector(Point->AsObject(),TEXT("body1_force"));
        FVector Measured=FVector::ZeroVector,FloorMeasured=FVector::ZeroVector;for(const auto& P:M.Points){Measured+=P.ForceNedN;TestTrue(TEXT("Contact lies on actual floor plane"),FMath::Abs(P.PositionNedM.Z)<.001);TestTrue(TEXT("Contact normal points toward selected body"),P.NormalNed.Equals(FVector(0,0,-1),.001));TestTrue(TEXT("Paired contact force is equal and opposite"),P.OtherForceNedN.Equals(-P.ForceNedN,1.e-12));TestTrue(TEXT("Awake contact has fresh measured force"),P.bForceAvailable&&!P.bSleeping);}
        for(const auto& P:Floor.Points)FloorMeasured+=P.ForceNedN;
        TestTrue(FString::Printf(TEXT("Contact force dt=%g mass=%g mode=%s actual=%s"),Dt,Mass,*Mode,*Measured.ToString()),Measured.Equals(XoviumSensors::NedToEnu(ReferenceForce),.015));TestTrue(TEXT("Native floor reaction has opposite sign"),FloorMeasured.Equals(-Measured,.015));
        TestTrue(TEXT("Pinned Gazebo sensor reordering retains raw force direction on floor"),FloorReferenceForce.Equals(ReferenceForce,1.e-8));TestTrue(TEXT("Multiple simultaneous manifold points"),M.Points.Num()>=4&&RefPoints>=4);
        if(Mode==TEXT("multiple"))TestEqual(TEXT("Two collision components are distinguished"),M.OtherComponents.Num(),2);
        if(J->GetNumberField(TEXT("requested_rate_hz"))==10)TestTrue(TEXT("Pinned Contact system ignores generic SDF update_rate"),J->GetObjectField(TEXT("body"))->GetIntegerField(TEXT("messages"))>450);
    }
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumContactLifecycle,"Xovium.Sensors.ContactLifecycleProfilesAndFilters",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumContactLifecycle::RunTest(const FString&)
{
    FContactWorld W;auto C=XoviumSensors::Defaults(ESimSensorKind::Contact);C.SensorId=TEXT("contact-id");C.UpdateRateHz=250;C.Contact.CollisionNames={TEXT("body-contact")};W.Manager->AddSensor(UContactSensorComponent::StaticClass(),C);for(int32 I=0;I<200;++I)W.Step();auto* Sensor=CastChecked<UContactSensorComponent>(W.Manager->GetSensor(C.SensorId));TestTrue(TEXT("Tag binding reports contact"),Sensor->GetSensorStatus().LastContact.bInContact);
    W.Body->PutAllRigidBodiesToSleep();W.Step(FVector::ZeroVector,false);const auto Sleeping=Sensor->GetSensorStatus().LastContact;TestTrue(TEXT("Sleeping contacts retain geometry"),Sleeping.bInContact);for(const auto& P:Sleeping.Points)TestTrue(TEXT("Sleeping forces are explicitly unavailable"),P.bSleeping&&!P.bForceAvailable&&P.ForceNedN.IsZero());
    W.Step();TestTrue(TEXT("Waking recovers measured force"),Sensor->GetSensorStatus().LastContact.TotalForceFrdN.Size()>19);
    C.Contact.OtherComponentNames={TEXT("not-this-floor")};W.Manager->ConfigureSensor(C.SensorId,C);W.Step();TestFalse(TEXT("Other-component filter excludes floor"),Sensor->GetSensorStatus().LastContact.bInContact);C.Contact.OtherComponentNames={TEXT("Surface")};C.Contact.MaxPoints=1;W.Manager->ConfigureSensor(C.SensorId,C);W.Step();TestTrue(TEXT("Point limit is explicit, not silent loss"),Sensor->GetSensorStatus().LastContact.bTruncated&&Sensor->GetSensorStatus().LastContact.Points.Num()==1);
    const auto Before=Sensor->Configuration;auto Bad=C;Bad.Contact.MaxPoints=0;TestFalse(TEXT("Invalid point limit rejected atomically"),W.Manager->ConfigureSensor(C.SensorId,Bad));Bad=C;Bad.Contact.CollisionNames={TEXT("")};TestFalse(TEXT("Empty selector rejected"),W.Manager->ConfigureSensor(C.SensorId,Bad));TestFalse(TEXT("Rejected contact edits queue nothing"),W.Manager->HasPendingChanges());
    C.Contact.MaxPoints=4096;C.PositionFluM=FVector(.1,.2,.3);C.RotationFluRad=FVector(.2,-.3,.4);C.Contact.ForceNoiseStdDevN=.01;W.Manager->ConfigureSensor(C.SensorId,C);W.Step();W.Manager->SetProfileIdentity(TEXT("contact-profile-test"),0);TestTrue(TEXT("Contact profile saved"),W.Manager->SaveSensorConfiguration());TestTrue(TEXT("Contact profile load queued"),W.Manager->LoadSensorConfiguration());W.Step();Sensor=CastChecked<UContactSensorComponent>(W.Manager->GetSensor(C.SensorId));TestTrue(TEXT("Complete contact configuration round trip"),Sensor->Configuration.Contact.OtherComponentNames==C.Contact.OtherComponentNames&&Sensor->Configuration.Contact.ForceNoiseStdDevN==.01&&Sensor->Configuration.RotationFluRad==C.RotationFluRad);IFileManager::Get().Delete(*W.Manager->GetProfilePath());
    W.Manager->EnableSensor(C.SensorId,false);W.Step();const auto Count=Sensor->GetSensorStatus().SampleCount;W.Step();TestEqual(TEXT("Disabled sensor stops publishing"),Sensor->GetSensorStatus().SampleCount,Count);W.Manager->EnableSensor(C.SensorId,true);W.Step();W.Step();TestTrue(TEXT("Re-enabled contact capture recovers"),Sensor->GetSensorStatus().LastContact.bDataAvailable);
    C.Contact.bPublishEmpty=false;C.Contact.OtherComponentNames={TEXT("missing-filter")};W.Manager->ConfigureSensor(C.SensorId,C);const auto NonemptyCount=Sensor->GetSensorStatus().SampleCount;W.Step();TestEqual(TEXT("Gazebo-style empty publication suppression"),Sensor->GetSensorStatus().SampleCount,NonemptyCount);
    C.Contact.OtherComponentNames.Reset();W.Manager->ConfigureSensor(C.SensorId,C);W.Step();auto* Bus=W.World->GetSubsystem<USensorWorldSubsystem>();int32 Calls=0;const auto Handle=Bus->OnNativeContactMeasurement.AddLambda([&](const FContactMeasurement& M){if(M.VehicleId==W.Manager->VehicleId){++Calls;W.Manager->RemoveSensor(M.SensorId);}});W.Step();W.Step();TestEqual(TEXT("Removal inside contact callback publishes once"),Calls,1);TestNull(TEXT("Contact removal clears registration"),W.Manager->GetSensor(C.SensorId));Bus->OnNativeContactMeasurement.Remove(Handle);
    auto* Definition=LoadObject<USensorDefinition>(nullptr,TEXT("/XoviumSensors/DA_GenericContact.DA_GenericContact"));
    if(TestNotNull(TEXT("Shipped contact definition loads"),Definition))
    {
        TestTrue(TEXT("Contact definition uses a compiled Blueprint class"),Definition->SensorClass&&Definition->SensorClass->HasAnyClassFlags(CLASS_CompiledFromBlueprint));const auto Id=W.Manager->AddFromDefinition(Definition);for(int32 I=0;I<6;++I)W.Step();auto* Template=W.Manager->GetSensor(Id);TestTrue(TEXT("Existing contact Blueprint inherits manifold sampling"),Template&&Template->GetSensorStatus().LastContact.bInContact&&Template->GetSensorStatus().LastContact.bDataAvailable);
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumContactMountNoise,"Xovium.Sensors.ContactMountNoiseAndScheduling",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumContactMountNoise::RunTest(const FString&)
{
    FContactWorld W(.001);auto C=XoviumSensors::Defaults(ESimSensorKind::Contact);C.SensorId=TEXT("shared-contact");C.UpdateRateHz=100;C.PositionFluM=FVector(.1,.2,.3);C.RotationFluRad=FVector(.2,-.3,.4);W.Manager->AddSensor(UContactSensorComponent::StaticClass(),C);W.FloorManager->AddSensor(UContactSensorComponent::StaticClass(),C);auto S=W.Step();auto* A=CastChecked<UContactSensorComponent>(W.Manager->GetSensor(C.SensorId));auto* B=CastChecked<UContactSensorComponent>(W.FloorManager->GetSensor(C.SensorId));
    FContactMeasurement Input;Input.bDataAvailable=true;Input.PhysicsStepSeconds=.001;auto& P=Input.Points.AddDefaulted_GetRef();P.CollisionComponent=TEXT("body");P.OtherComponent=TEXT("floor");P.PositionNedM=FVector(.4,.2,0);P.NormalNed=P.NormalFrd=FVector(0,0,-1);P.bForceAvailable=true;P.ForceNedN=FVector(1,2,-3);P.OtherForceNedN=-P.ForceNedN;P.ForceFrdN=P.ForceNedN;
    const auto M=A->CalculateContactMeasurement(Input,S);const auto Q=XoviumSensors::MountAttitude(S,C);const auto Origin=XoviumSensors::MountPosition(S,C);
    TestTrue(TEXT("Mount transforms contact position and normal"),M.Points[0].PositionFrdM.Equals(Q.UnrotateVector(P.PositionNedM-Origin),1.e-12)&&M.Points[0].NormalFrd.Equals(Q.UnrotateVector(P.NormalNed),1.e-12));TestTrue(TEXT("Sensor moment uses actual contact lever arm"),M.TotalTorqueFrdNm.Equals(Q.UnrotateVector(FVector::CrossProduct(P.PositionNedM-Origin,P.ForceNedN)),1.e-12));
    C.Contact.ForceNoiseStdDevN=.2;C.Contact.PositionNoiseStdDevM=.01;W.Manager->ConfigureSensor(C.SensorId,C);W.FloorManager->ConfigureSensor(C.SensorId,C);W.Manager->ResetSensor(C.SensorId);W.FloorManager->ResetSensor(C.SensorId);S=W.Step();
    constexpr int32 N=10000;FVector Sum=FVector::ZeroVector,Square=FVector::ZeroVector;bool Identical=true;FContactMeasurement First;
    const auto Expected=Q.UnrotateVector(P.ForceNedN);
    for(int32 I=0;I<N;++I){const auto V=A->CalculateContactMeasurement(Input,S),Repeat=B->CalculateContactMeasurement(Input,S);if(I==0)First=V;Identical &= V.TotalForceFrdN==Repeat.TotalForceFrdN&&V.Points[0].PositionFrdM==Repeat.Points[0].PositionFrdM;const auto E=V.TotalForceFrdN-Expected;Sum+=E;Square+=E*E;}
    TestTrue(TEXT("Contact noise repeats for identical seed/history across vehicles"),Identical);for(int32 I=0;I<3;++I){const double Mean=Sum[I]/N,Variance=Square[I]/N-Mean*Mean;TestTrue(TEXT("Optional contact noise has configured mean and variance"),FMath::Abs(Mean)<.01&&FMath::Abs(Variance-.04)<.003);}
    // Stop geometric sampling from consuming RNG while exercising configuration continuity.
    W.Body->SetWorldLocation(FVector(0,0,500));W.Body->SetEnableGravity(false);C.SensorName=TEXT("renamed contact");W.Manager->ConfigureSensor(C.SensorId,C);S=W.Step();const auto Continued=A->CalculateContactMeasurement(Input,S),Control=B->CalculateContactMeasurement(Input,S);TestTrue(TEXT("Contact edits preserve random sequence"),Continued.TotalForceFrdN==Control.TotalForceFrdN);
    W.Manager->ResetSensor(C.SensorId);S=W.Step();TestTrue(TEXT("Explicit contact reset replays noise"),A->CalculateContactMeasurement(Input,S).TotalForceFrdN==First.TotalForceFrdN);
    auto Count=A->GetSensorStatus().SampleCount;const auto Paused=S;W.Manager->SubmitPhysicsState(Paused);TestEqual(TEXT("Paused contact timestamp does not sample again"),A->GetSensorStatus().SampleCount,Count);
    C.Contact.ForceNoiseStdDevN=C.Contact.PositionNoiseStdDevM=0;C.UpdateRateHz=30;W.Manager->ConfigureSensor(C.SensorId,C);W.Manager->ResetSensor(C.SensorId);for(int32 I=0;I<1000;++I)W.Step();TestEqual(TEXT("30 Hz contact sampling on 1000 Hz physics"),A->GetSensorStatus().SampleCount,int64(30));
    C.UpdateRateHz=250;W.Manager->ConfigureSensor(C.SensorId,C);W.Manager->ResetSensor(C.SensorId);for(int32 I=0;I<1000;++I)W.Step();TestEqual(TEXT("250 Hz contact rate change"),A->GetSensorStatus().SampleCount,int64(250));return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumContactWeld,"Xovium.Sensors.ContactWeldedShapesAndRebinding",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumContactWeld::RunTest(const FString&)
{
    FContactWorld W;auto* Child=W.Box(W.Body->GetOwner(),TEXT("WeldedFoot"),FVector(25,0,10.2),FVector(10),false);Child->AttachToComponent(W.Body,FAttachmentTransformRules::KeepWorldTransform);Child->WeldTo(W.Body,NAME_None,true);
    auto C=XoviumSensors::Defaults(ESimSensorKind::Contact);C.SensorId=TEXT("welded-contact");C.UpdateRateHz=250;C.Contact.CollisionNames={TEXT("WeldedFoot")};W.Manager->AddSensor(UContactSensorComponent::StaticClass(),C);for(int32 I=0;I<400;++I)W.Step();auto* Sensor=W.Manager->GetSensor(C.SensorId);const auto M=Sensor->GetSensorStatus().LastContact;
    TestTrue(TEXT("Welded shape produces actual contact"),M.bDataAvailable&&M.bInContact);for(const auto& P:M.Points){TestEqual(TEXT("Welded shape maps back to selected component"),P.CollisionComponent,Child->GetPathName());TestTrue(TEXT("Only selected welded footprint is reported"),P.PositionNedM.X>.14);}
    Child->DestroyComponent();W.Step();TestFalse(TEXT("Removed collision becomes unavailable"),Sensor->GetSensorStatus().LastContact.bDataAvailable);C.Contact.CollisionNames={TEXT("Box")};W.Manager->ConfigureSensor(C.SensorId,C);W.Step();W.Step();TestTrue(TEXT("Changed collision binding recovers without restart"),Sensor->GetSensorStatus().LastContact.bDataAvailable);return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumContactBenchmark,"Xovium.Sensors.ContactPhysicsBenchmark",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumContactBenchmark::RunTest(const FString&)
{
    constexpr int32 Vehicles=4,PerVehicle=2,Steps=1000;FContactWorld W(.001);TArray<UBoxComponent*> Bodies{W.Body};TArray<USensorManagerComponent*> Managers{W.Manager};
    for(int32 V=1;V<Vehicles;++V){auto* A=W.World->SpawnActor<AActor>();Bodies.Add(W.Box(A,TEXT("Body"),FVector(V*100,0,10.2),FVector(10),true));auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();M->SetPhysicsRateHz(1000);Managers.Add(M);}
    auto C=XoviumSensors::Defaults(ESimSensorKind::Contact);C.UpdateRateHz=1000;
    for(auto* M:Managers)for(int32 I=0;I<PerVehicle;++I){C.SensorId=FString::Printf(TEXT("shared-contact-%d"),I);M->AddSensor(UContactSensorComponent::StaticClass(),C);}
    int64 Count=0,Points=0;bool Valid=true;TSet<FGuid> Routes;auto* Bus=W.World->GetSubsystem<USensorWorldSubsystem>();
    const auto Handle=Bus->OnNativeContactMeasurement.AddLambda([&](const FContactMeasurement& M){++Count;Points+=M.Points.Num();Routes.Add(M.VehicleId);Valid &= M.Validate();if(M.TimeUs>100000)Valid &= M.bDataAvailable&&M.bInContact&&FMath::Abs(M.TotalForceFrdN.Z+19.6133)<.03;});
    const double Start=FPlatformTime::Seconds();
    for(int32 I=0;I<Steps;++I){for(auto* B:Bodies)B->WakeAllRigidBodies();auto S=W.Step();for(int32 V=1;V<Vehicles;++V){S.PositionNedM=XoviumSensors::UnrealToNed(Bodies[V]->GetComponentLocation());S.CenterOfMassNedM=XoviumSensors::UnrealToNed(Bodies[V]->GetCenterOfMass());S.BodyFrdToNed=XoviumSensors::UnrealRotationToNed(Bodies[V]->GetComponentQuat());Managers[V]->SubmitPhysicsState(S);}}
    const double Elapsed=FPlatformTime::Seconds()-Start;Bus->OnNativeContactMeasurement.Remove(Handle);TestEqual(TEXT("Contact benchmark has independent vehicle identities"),Routes.Num(),Vehicles);TestEqual(TEXT("Eight contact sensors sample every completed boundary"),Count,int64(Vehicles*PerVehicle*Steps));TestTrue(TEXT("Shared capture preserves all measured manifolds"),Valid&&Points>30000);
    auto Result=MakeShared<FJsonObject>();Result->SetNumberField(TEXT("vehicles"),Vehicles);Result->SetNumberField(TEXT("sensors_per_vehicle"),PerVehicle);Result->SetNumberField(TEXT("rate_hz"),1000);Result->SetNumberField(TEXT("physics_steps"),Steps);Result->SetNumberField(TEXT("samples"),Count);Result->SetNumberField(TEXT("contact_points"),Points);Result->SetNumberField(TEXT("elapsed_seconds"),Elapsed);Result->SetNumberField(TEXT("microseconds_per_sample"),Elapsed*1.e6/Count);Result->SetStringField(TEXT("scope"),TEXT("One real Chaos world with four resting 2 kg bodies; shared post-solve manifold capture, eight contact sensors, transforms, scheduling and typed publication. Includes physics advancement; excludes rendering/PX4."));
    FString Json;FJsonSerializer::Serialize(Result,TJsonWriterFactory<>::Create(&Json));const auto Dir=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorBenchmarks"));IFileManager::Get().MakeDirectory(*Dir,true);TestTrue(TEXT("Contact benchmark saved"),FFileHelper::SaveStringToFile(Json,*FPaths::Combine(Dir,TEXT("contact-physics.json"))));AddInfo(FString::Printf(TEXT("Contact benchmark: %lld packets, %lld points, %.6f s, %.3f us/packet including Chaos"),static_cast<long long>(Count),static_cast<long long>(Points),Elapsed,Elapsed*1.e6/Count));return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumContactImpact,"Xovium.Sensors.ContactImpactMomentumAndFriction",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumContactImpact::RunTest(const FString&)
{
    for(const double Dt:{.004,.001})
    {
        FContactWorld W(Dt);W.Body->SetLinearDamping(0);W.Body->SetAngularDamping(0);W.Body->SetWorldLocation(FVector(0,0,100));W.Body->SetPhysicsLinearVelocity(FVector(0,0,-100));
        auto C=XoviumSensors::Defaults(ESimSensorKind::Contact);C.SensorId=TEXT("impact");C.UpdateRateHz=1/Dt;W.Manager->AddSensor(UContactSensorComponent::StaticClass(),C);int32 ContactSteps=0;double MaxImpulse=0,MaxMomentumError=0;
        for(int32 I=0;I<500;++I)
        {
            const auto Before=XoviumSensors::UnrealToNed(W.Body->GetPhysicsLinearVelocity());W.Step();const auto After=XoviumSensors::UnrealToNed(W.Body->GetPhysicsLinearVelocity());const auto M=W.Manager->GetSensor(C.SensorId)->GetSensorStatus().LastContact;
            if(M.bInContact){++ContactSteps;FVector J=FVector::ZeroVector;for(const auto& P:M.Points)if(P.bForceAvailable)J+=P.ImpulseNedNs;MaxImpulse=FMath::Max(MaxImpulse,J.Size());MaxMomentumError=FMath::Max(MaxMomentumError,(J-((After-Before)*2-FVector(0,0,9.80665*2*Dt))).Size());}
            else if(I<10)TestTrue(TEXT("Falling body has no fabricated contact force"),M.TotalForceFrdN.IsZero());
        }
        TestTrue(TEXT("Dynamic impact captured with subsequent resting contacts"),ContactSteps>20&&MaxImpulse>.2);
        TestTrue(FString::Printf(TEXT("Impulse conserves body momentum dt=%g maximum residual=%g N s"),Dt,MaxMomentumError),MaxMomentumError<.02);
        // Let impact-induced rotation settle, then compare force over the same
        // interval as the independent momentum change. Individual resting
        // contact impulses can oscillate in an iterative rigid-body solver.
        for(int32 I=0;I<FMath::RoundToInt(1/Dt);++I)W.Step();
        const int32 ForceSteps=FMath::RoundToInt(.5/Dt),WindowSteps=FMath::RoundToInt(.25/Dt);FVector SumForce=FVector::ZeroVector,StartVelocity=FVector::ZeroVector;
        for(int32 I=0;I<ForceSteps;++I)
        {
            if(I==ForceSteps-WindowSteps)StartVelocity=XoviumSensors::UnrealToNed(W.Body->GetPhysicsLinearVelocity());W.Step(FVector(2,-1,0));
            if(I>=ForceSteps-WindowSteps)for(const auto& P:W.Manager->GetSensor(C.SensorId)->GetSensorStatus().LastContact.Points)SumForce+=P.ForceNedN;
        }
        const FVector Force=SumForce/WindowSteps;const auto EndVelocity=XoviumSensors::UnrealToNed(W.Body->GetPhysicsLinearVelocity());const auto MomentumForce=(EndVelocity-StartVelocity)*2/(WindowSteps*Dt)-FVector(2,-1,19.6133);
        TestTrue(FString::Printf(TEXT("Friction force accounts for loaded momentum dt=%g measured=%s expected=%s"),Dt,*Force.ToString(),*MomentumForce.ToString()),Force.Equals(MomentumForce,.02));
        TestTrue(FString::Printf(TEXT("Mean static friction opposes applied force dt=%g force=%s velocity change=%s"),Dt,*Force.ToString(),*(EndVelocity-StartVelocity).ToString()),Force.Equals(FVector(-2,1,-19.6133),.05));
    }
    return true;
}

#endif
