#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/JsonSerializer.h"
#include "HAL/FileManager.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Components/BoxComponent.h"
#include "PhysicsEngine/PhysicsConstraintComponent.h"
#include "PhysicsEngine/BodyInstance.h"
#include "Physics/Experimental/PhysScene_Chaos.h"
#include "ForceTorqueSensorComponent.h"
#include "SensorManagerComponent.h"
#include "SensorWorldSubsystem.h"

namespace
{
struct FForceWorld
{
    UWorld* World;AActor* Owner;USensorManagerComponent* Manager;
    UBoxComponent* Body=nullptr;UPhysicsConstraintComponent* Joint=nullptr;double Dt;int64 TimeUs=0;bool bOwnWorld;
    explicit FForceWorld(double Step=.004,bool Physics=false,double ComOffset=0,UWorld* SharedWorld=nullptr,FVector Location=FVector(0,0,500)):Dt(Step),bOwnWorld(!SharedWorld)
    {
        const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(Physics).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(Physics).CreateFXSystem(false);
        World=SharedWorld?SharedWorld:UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);Owner=World->SpawnActor<AActor>();
        auto* Root=NewObject<USceneComponent>(Owner);Owner->SetRootComponent(Root);Root->RegisterComponent();
        if(Physics)
        {
            auto* A=World->SpawnActor<AActor>();Body=NewObject<UBoxComponent>(A);A->SetRootComponent(Body);A->AddInstanceComponent(Body);Body->InitBoxExtent(FVector(10));Body->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);Body->RegisterComponent();Body->SetWorldLocation(Location);Body->SetSimulatePhysics(true);Body->SetMassOverrideInKg(NAME_None,2,true);Body->SetCenterOfMass(FVector(ComOffset*100,0,0));Body->GetBodyInstance()->SetInertiaConditioningEnabled(false);
            // The metre-long lever on a 20 cm body needs more solver iterations
            // with nonphysical inertia/mass conditioning disabled for comparison.
            Body->GetBodyInstance()->SetPositionSolverIterationCount(128);
            Body->GetBodyInstance()->SetVelocitySolverIterationCount(32);
            Joint=NewObject<UPhysicsConstraintComponent>(Owner,TEXT("LoadCell"));Owner->AddInstanceComponent(Joint);Joint->SetWorldLocation(Location);Joint->ComponentTags.Add(TEXT("load-cell"));
            Joint->SetLinearXLimit(LCM_Locked,0);Joint->SetLinearYLimit(LCM_Locked,0);Joint->SetLinearZLimit(LCM_Locked,0);Joint->SetAngularSwing1Limit(ACM_Locked,0);Joint->SetAngularSwing2Limit(ACM_Locked,0);Joint->SetAngularTwistLimit(ACM_Locked,0);Joint->SetDisableCollision(true);Joint->SetProjectionEnabled(false);Joint->ConstraintInstance.DisableMassConditioning();Joint->SetConstrainedComponents(Body,NAME_None,nullptr,NAME_None);Joint->RegisterComponent();
        }
        Manager=NewObject<USensorManagerComponent>(Owner);Owner->AddInstanceComponent(Manager);Manager->RegisterComponent();Manager->SetPhysicsRateHz(1/Dt);
    }
    FSensorPhysicsState Step(FVector ForceNed=FVector::ZeroVector,FVector TorqueNed=FVector::ZeroVector)
    {
        if(Body)
        {
            Body->WakeAllRigidBodies();Body->AddForce(XoviumSensors::NedToUnreal(ForceNed));Body->AddTorqueInRadians(XoviumSensors::UnrealAxialToNed(TorqueNed)*10000);
            const FVector Gravity(0,0,-980.665);auto* P=World->GetPhysicsScene();P->SetUpForFrame(&Gravity,Dt,0,Dt,Dt,1,false);P->StartFrame();P->WaitPhysScenes();P->EndFrame();
        }
        TimeUs+=FMath::RoundToInt64(Dt*1.e6);FSensorPhysicsState S;S.TimeUs=TimeUs;Manager->SubmitPhysicsState(S);return S;
    }
    ~FForceWorld(){if(bOwnWorld)World->DestroyWorld(false);}
};
TSharedPtr<FJsonObject> Reference()
{
    FString Text;TSharedPtr<FJsonObject> Result;
    if(FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/gazebo-force-torque-reference.json"))))FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),Result);
    return Result;
}
FVector ReadVector(const TSharedPtr<FJsonObject>& J,const TCHAR* Key){const auto& A=J->GetArrayField(Key);return FVector(A[0]->AsNumber(),A[1]->AsNumber(),A[2]->AsNumber());}
FQuat GazeboRotation(const FVector& R){return XoviumSensors::RpyRotation(FVector(UE_DOUBLE_PI,0,UE_DOUBLE_PI/2))*XoviumSensors::RpyRotation(R)*XoviumSensors::RpyRotation(FVector(UE_DOUBLE_PI,0,0));}
void Noise(FSimSensorConfiguration& C,int Mode)
{
    const TCHAR* Names[]={TEXT("force.x"),TEXT("force.y"),TEXT("force.z"),TEXT("torque.x"),TEXT("torque.y"),TEXT("torque.z")};const double Means[]={.1,-.2,-.3,.01,-.02,-.03};
    if(Mode)for(int32 I=0;I<6;++I){FSensorNoiseConfiguration N;N.Type=ESensorNoiseType::Gaussian;N.Mean=Means[I];N.StdDev=Mode==3?(I<3?.02:.002):0;N.Precision=Mode==2?.25:0;N.DynamicBiasStdDev=Mode==3?(I<3?.5:.05):0;N.DynamicBiasCorrelationTime=.2;C.NoiseModels.Add(Names[I],N);}
}
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumForceComparison,"Xovium.Sensors.GazeboForceTorqueComparison",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumForceComparison::RunTest(const FString&)
{
    auto Fixture=Reference();if(!TestTrue(TEXT("Actual Gazebo wrench fixture"),Fixture.IsValid()))return false;FForceWorld W;int32 Index=0;
    for(const auto& Entry:Fixture->GetArrayField(TEXT("cases")))
    {
        const auto J=Entry->AsObject();auto C=XoviumSensors::Defaults(ESimSensorKind::ForceTorque);C.SensorId=FString::Printf(TEXT("reference-%d"),Index++);C.PositionFluM=ReadVector(J,TEXT("mount"));C.RotationFluRad=ReadVector(J,TEXT("mount_rpy"));C.ForceTorque.Frame=static_cast<EForceTorqueFrame>(J->GetIntegerField(TEXT("frame")));C.ForceTorque.Direction=static_cast<EForceTorqueDirection>(J->GetIntegerField(TEXT("direction")));Noise(C,J->GetIntegerField(TEXT("noise_mode")));
        W.Manager->AddSensor(UForceTorqueSensorComponent::StaticClass(),C);auto S=W.Step();auto* Sensor=CastChecked<UForceTorqueSensorComponent>(W.Manager->GetSensor(C.SensorId));
        FJointWrenchState Input;Input.bAvailable=true;Input.ForceNedN=XoviumSensors::NedToEnu(ReadVector(J,TEXT("force")));Input.TorqueNedNm=XoviumSensors::NedToEnu(ReadVector(J,TEXT("torque")));Input.JointFrdToNed=GazeboRotation(ReadVector(J,TEXT("joint_rpy")));Input.ParentFrdToNed=GazeboRotation(ReadVector(J,TEXT("parent_rpy")));Input.ChildFrdToNed=GazeboRotation(ReadVector(J,TEXT("child_rpy")));
        const auto Out=Sensor->ApplyForceTorqueNoise(Sensor->CalculateForceTorque(S,C,Input),0);const auto Ref=J->GetObjectField(TEXT("measurement"));
        TestTrue(C.SensorId+TEXT(" force/reference/direction/noise"),Out.ForceReferenceFrdN.Equals(XoviumSensors::FluToFrd(ReadVector(Ref,TEXT("force"))),1.e-9));TestTrue(C.SensorId+TEXT(" torque/reference/lever arm/noise"),Out.TorqueReferenceFrdNm.Equals(XoviumSensors::FluToFrd(ReadVector(Ref,TEXT("torque"))),1.e-9));
    }
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumConstraintReaction,"Xovium.Sensors.ConstraintReaction",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumConstraintReaction::RunTest(const FString&)
{
    auto Fixture=Reference();if(!TestTrue(TEXT("Actual Gazebo/DART physics fixture"),Fixture.IsValid()))return false;
    for(const auto& Entry:Fixture->GetArrayField(TEXT("physics")))
    {
        const auto J=Entry->AsObject();const double Dt=J->GetNumberField(TEXT("dt")),Offset=J->GetNumberField(TEXT("com_offset"));FForceWorld W(Dt,true,Offset);
        auto C=XoviumSensors::Defaults(ESimSensorKind::ForceTorque);C.SensorId=TEXT("joint-ft");C.ForceTorque.Frame=EForceTorqueFrame::Parent;C.ForceTorque.Direction=EForceTorqueDirection::ParentToChild;C.ForceTorque.ConstraintName=TEXT("load-cell");W.Manager->AddSensor(UForceTorqueSensorComponent::StaticClass(),C);
        FSensorPhysicsState S;for(int32 I=0;I<100;++I)S=W.Step();auto* Sensor=CastChecked<UForceTorqueSensorComponent>(W.Manager->GetSensor(C.SensorId));const auto Reading=Sensor->GetSensorStatus().LastForceTorque;const auto Ref=J->GetObjectField(TEXT("measurement"));
        AddInfo(FString::Printf(TEXT("Settled dt=%g offset=%g force=%s torque=%s linear=%s angular=%s"),Dt,Offset,*Reading.ForceReferenceFrdN.ToString(),*Reading.TorqueReferenceFrdNm.ToString(),*W.Body->GetPhysicsLinearVelocity().ToString(),*W.Body->GetPhysicsAngularVelocityInRadians().ToString()));
        TestTrue(TEXT("Actual Chaos constraint available"),Reading.bDataAvailable);TestTrue(TEXT("Suspended-body force matches Gazebo/DART"),Reading.ForceReferenceFrdN.Equals(XoviumSensors::FluToFrd(ReadVector(Ref,TEXT("force"))),.002));TestTrue(TEXT("Offset COM reaction torque matches Gazebo/DART"),Reading.TorqueReferenceFrdNm.Equals(XoviumSensors::FluToFrd(ReadVector(Ref,TEXT("torque"))),.002));
        TestTrue(TEXT("No mass times acceleration substitute: stationary body has weight reaction"),Reading.ForceReferenceFrdN.Equals(FVector(0,0,-19.6133),.002));TestTrue(TEXT("COM lever moment has physical sign and units"),Reading.TorqueReferenceFrdNm.Equals(FVector(0,19.6133*Offset,0),.002));TestEqual(TEXT("100 Hz sensor uses solver dt, not its sampling interval"),Sensor->GetSensorStatus().SampleCount,int64(FMath::RoundToInt(100*Dt*100)));
        C.UpdateRateHz=1/Dt;W.Manager->ConfigureSensor(C.SensorId,C);
        if(Offset==1)
        {
            const auto System=Fixture->GetObjectField(TEXT("rotated_offset_system")),ReferenceMeasurement=System->GetObjectField(TEXT("measurement"));C.PositionFluM=ReadVector(System,TEXT("mount"));C.RotationFluRad=ReadVector(System,TEXT("mount_rpy"));C.ForceTorque.Frame=EForceTorqueFrame::Sensor;W.Manager->ConfigureSensor(C.SensorId,C);W.Step();const auto Native=Sensor->GetSensorStatus().LastForceTorque;
            const auto MountQ=XoviumSensors::FluRotationToFrd(XoviumSensors::RpyRotation(C.RotationFluRad));const FVector Force(0,0,-19.6133),Torque(0,19.6133,0),Mount=XoviumSensors::FluToFrd(C.PositionFluM);
            const auto Correct=MountQ.UnrotateVector(Torque-FVector::CrossProduct(Mount,Force));const auto MixedFrames=MountQ.UnrotateVector(Torque)-FVector::CrossProduct(Mount,MountQ.UnrotateVector(Force));const auto ActualGazebo=XoviumSensors::FluToFrd(ReadVector(ReferenceMeasurement,TEXT("torque")));
            S.PhysicsStepSeconds=Dt;const auto JointQ=Sensor->QueryConstraintWrench(S).JointFrdToNed;
            // Compare in world axes: iterative Chaos joints can retain a small
            // angular deflection even at rest; DART holds this anchor exactly.
            TestTrue(TEXT("Rotated-offset world force agrees with actual Gazebo system"),(JointQ*MountQ).RotateVector(Native.ForceReferenceFrdN).Equals(MountQ.RotateVector(XoviumSensors::FluToFrd(ReadVector(ReferenceMeasurement,TEXT("force")))),.002));TestTrue(TEXT("Pinned Gazebo system mixes joint-frame offset and sensor-frame force"),ActualGazebo.Equals(MixedFrames,1.e-9)&&!ActualGazebo.Equals(Correct,.1));TestTrue(TEXT("Native rotated-offset moment uses consistent physical frame"),Native.TorqueReferenceFrdNm.Equals(Correct,.003));
            C.PositionFluM=C.RotationFluRad=FVector::ZeroVector;C.ForceTorque.Frame=EForceTorqueFrame::Parent;W.Manager->ConfigureSensor(C.SensorId,C);
        }
        const FVector AppliedForce(.3,-.4,.2),AppliedTorque(.05,-.06,.07);for(int32 I=0;I<30;++I)S=W.Step(AppliedForce,AppliedTorque);
        const auto Loaded=Sensor->GetSensorStatus().LastForceTorque;const FVector ExpectedForce=-AppliedForce-FVector(0,0,19.6133);const auto ExpectedTorque=-AppliedTorque+FVector::CrossProduct(FVector(Offset,0,0),ExpectedForce);
        TestTrue(TEXT("Applied force produces three-axis reaction"),Loaded.ForceReferenceFrdN.Equals(ExpectedForce,.003));TestTrue(FString::Printf(TEXT("Applied torque dt=%g offset=%g actual=%s expected=%s"),Dt,Offset,*Loaded.TorqueReferenceFrdNm.ToString(),*ExpectedTorque.ToString()),Loaded.TorqueReferenceFrdNm.Equals(ExpectedTorque,.003));
        C.PositionFluM=FVector(.3,-.2,.1);C.RotationFluRad=FVector(.2,-.3,.4);C.ForceTorque.Frame=EForceTorqueFrame::Sensor;W.Manager->ConfigureSensor(C.SensorId,C);S=W.Step(AppliedForce,AppliedTorque);const auto Mounted=Sensor->GetSensorStatus().LastForceTorque;
        const auto Q=XoviumSensors::FluRotationToFrd(XoviumSensors::RpyRotation(C.RotationFluRad));const auto ExpectedMountedTorque=Q.UnrotateVector(ExpectedTorque-FVector::CrossProduct(XoviumSensors::FluToFrd(C.PositionFluM),ExpectedForce));
        TestTrue(FString::Printf(TEXT("Mounted actual force=%s torque=%s expected force=%s torque=%s"),*Mounted.ForceReferenceFrdN.ToString(),*Mounted.TorqueReferenceFrdNm.ToString(),*Q.UnrotateVector(ExpectedForce).ToString(),*ExpectedMountedTorque.ToString()),Mounted.ForceReferenceFrdN.Equals(Q.UnrotateVector(ExpectedForce),.004)&&Mounted.TorqueReferenceFrdNm.Equals(ExpectedMountedTorque,.004));TestTrue(TEXT("Scene component follows joint-relative mount"),XoviumSensors::UnrealToNed(Sensor->GetComponentLocation()).Equals(Mounted.SensorPositionNedM,1.e-8));
    }
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumForceLifecycle,"Xovium.Sensors.ForceTorqueLifecycleAndProfiles",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumForceLifecycle::RunTest(const FString&)
{
    FForceWorld W(.004,true);auto C=XoviumSensors::Defaults(ESimSensorKind::ForceTorque);C.SensorId=TEXT("load-cell-id");C.UpdateRateHz=250;W.Manager->AddSensor(UForceTorqueSensorComponent::StaticClass(),C);W.Step();auto* Sensor=CastChecked<UForceTorqueSensorComponent>(W.Manager->GetSensor(C.SensorId));
    W.Manager->EnableSensor(C.SensorId,false);W.Step();const auto Count=Sensor->GetSensorStatus().SampleCount;W.Step();TestEqual(TEXT("Disable stops force publication"),Sensor->GetSensorStatus().SampleCount,Count);W.Manager->EnableSensor(C.SensorId,true);W.Step();TestEqual(TEXT("Enable samples a fresh boundary"),Sensor->GetSensorStatus().SampleCount,Count+1);
    C.ForceTorque.ConstraintName=TEXT("missing");W.Manager->ConfigureSensor(C.SensorId,C);W.Step();TestFalse(TEXT("Missing joint is explicit unavailable data"),Sensor->GetSensorStatus().LastForceTorque.bDataAvailable);TestFalse(TEXT("Missing joint has diagnostics"),Sensor->GetSensorStatus().Diagnostic.IsEmpty());
    C.ForceTorque.ConstraintName=TEXT("LoadCell");W.Manager->ConfigureSensor(C.SensorId,C);W.Step();TestTrue(TEXT("Binding recovers without restart"),Sensor->GetSensorStatus().LastForceTorque.bDataAvailable);
    W.Body->GetBodyInstance()->SetInertiaConditioningEnabled(true);W.Step();TestTrue(TEXT("Solver conditioning is exposed without changing physics"),Sensor->GetSensorStatus().LastForceTorque.bSolverConditioningEnabled&&!Sensor->GetSensorStatus().Diagnostic.IsEmpty()&&W.Body->GetBodyInstance()->IsInertiaConditioningEnabled());W.Body->GetBodyInstance()->SetInertiaConditioningEnabled(false);
    W.Joint->TermComponentConstraint();W.Step();TestFalse(TEXT("Disconnected joint is unavailable"),Sensor->GetSensorStatus().LastForceTorque.bDataAvailable);W.Joint->InitComponentConstraint();W.Step();TestTrue(TEXT("Reconnected joint recovers"),Sensor->GetSensorStatus().LastForceTorque.bDataAvailable);
    C.ForceTorque.ConstraintName.Reset();W.Manager->ConfigureSensor(C.SensorId,C);W.Step();TestTrue(TEXT("Sole constraint binds automatically"),Sensor->GetSensorStatus().LastForceTorque.bDataAvailable);
    auto* Added=NewObject<UPhysicsConstraintComponent>(W.Owner,TEXT("AddedJoint"));W.Owner->AddInstanceComponent(Added);Added->RegisterComponent();W.Step();TestFalse(TEXT("Runtime addition invalidates ambiguous automatic binding"),Sensor->GetSensorStatus().LastForceTorque.bDataAvailable);
    C.ForceTorque.ConstraintName=TEXT("LoadCell");W.Manager->ConfigureSensor(C.SensorId,C);W.Step();TestTrue(TEXT("Explicit selector resolves ambiguity"),Sensor->GetSensorStatus().LastForceTorque.bDataAvailable);Added->DestroyComponent();C.ForceTorque.ConstraintName.Reset();W.Manager->ConfigureSensor(C.SensorId,C);W.Step();TestTrue(TEXT("Removal restores automatic selection"),Sensor->GetSensorStatus().LastForceTorque.bDataAvailable);
    auto Bad=C;Bad.ForceTorque.Frame=static_cast<EForceTorqueFrame>(42);TestFalse(TEXT("Invalid frame edit rejected atomically"),W.Manager->ConfigureSensor(C.SensorId,Bad));TestFalse(TEXT("No partial change queued"),W.Manager->HasPendingChanges());Bad=C;Bad.ForceTorque.ForceNoiseStdDevN=-1;TestFalse(TEXT("Invalid wrench noise rejected"),W.Manager->ConfigureSensor(C.SensorId,Bad));
    C.ForceTorque.bMountRelativeToJoint=false;C.ForceTorque.TorqueBiasReferenceFrdNm=FVector(1,2,3);C.PositionFluM=FVector(.3,.2,.1);Noise(C,1);W.Manager->ConfigureSensor(C.SensorId,C);W.Step();W.Manager->SetProfileIdentity(TEXT("force-profile-test"),0);TestTrue(TEXT("Force-torque profile saved"),W.Manager->SaveSensorConfiguration());TestTrue(TEXT("Force-torque profile queued"),W.Manager->LoadSensorConfiguration());W.Step();Sensor=CastChecked<UForceTorqueSensorComponent>(W.Manager->GetSensor(C.SensorId));TestTrue(TEXT("Complete force configuration round trips"),Sensor->Configuration.ForceTorque.TorqueBiasReferenceFrdNm==C.ForceTorque.TorqueBiasReferenceFrdNm&&Sensor->Configuration.NoiseModels.Num()==6&&!Sensor->Configuration.ForceTorque.bMountRelativeToJoint);IFileManager::Get().Delete(*W.Manager->GetProfilePath());
    auto* Other=NewObject<USensorManagerComponent>(W.Owner);W.Owner->AddInstanceComponent(Other);Other->RegisterComponent();Other->AddSensor(UForceTorqueSensorComponent::StaticClass(),C);auto S=W.Step();Other->SubmitPhysicsState(S);TestNotEqual(TEXT("Same model ID has separate vehicle routes"),Sensor->GetSensorStatus().LastForceTorque.VehicleId,Other->GetSensor(C.SensorId)->GetSensorStatus().LastForceTorque.VehicleId);
    int32 Calls=0;auto* Bus=W.World->GetSubsystem<USensorWorldSubsystem>();const auto Handle=Bus->OnNativeForceTorqueMeasurement.AddLambda([&](const FForceTorqueMeasurement& M){if(M.VehicleId==W.Manager->VehicleId){++Calls;W.Manager->RemoveSensor(M.SensorId);}});W.Step();W.Step();TestEqual(TEXT("Removal during callback publishes once"),Calls,1);TestNull(TEXT("Removal clears component registration"),W.Manager->GetSensor(C.SensorId));Bus->OnNativeForceTorqueMeasurement.Remove(Handle);
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumForceNoise,"Xovium.Sensors.ForceTorqueNoiseAndContinuity",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumForceNoise::RunTest(const FString&)
{
    const auto Fixture=Reference();if(!TestTrue(TEXT("Force noise reference"),Fixture.IsValid()))return false;
    const auto Stats=Fixture->GetObjectField(TEXT("noise"));const int32 Count=Stats->GetIntegerField(TEXT("samples"));TestEqual(TEXT("Actual wrench noise observations"),Count,12000);FForceWorld W,Other;auto C=XoviumSensors::Defaults(ESimSensorKind::ForceTorque);C.SensorId=TEXT("seeded-force");Noise(C,3);W.Manager->AddSensor(UForceTorqueSensorComponent::StaticClass(),C);Other.Manager->AddSensor(UForceTorqueSensorComponent::StaticClass(),C);W.Step();Other.Step();
    auto* A=CastChecked<UForceTorqueSensorComponent>(W.Manager->GetSensor(C.SensorId));auto* B=CastChecked<UForceTorqueSensorComponent>(Other.Manager->GetSensor(C.SensorId));FForceTorqueMeasurement M,First;M.bDataAvailable=true;
    double Sum[6]={},Squares[6]={},Lag[6]={},Previous[6]={},Initial[6]={};bool Identical=true;
    for(int32 I=0;I<Count;++I)
    {
        const auto Value=A->ApplyForceTorqueNoise(M,I?.01:0),Repeat=B->ApplyForceTorqueNoise(M,I?.01:0);if(I==0)First=Value;Identical &= Value.ForceReferenceFrdN==Repeat.ForceReferenceFrdN&&Value.TorqueReferenceFrdNm==Repeat.TorqueReferenceFrdNm;
        for(int32 Axis=0;Axis<6;++Axis){const double V=Axis<3?Value.ForceReferenceFrdN[Axis]:Value.TorqueReferenceFrdNm[Axis-3];Sum[Axis]+=V;Squares[Axis]+=V*V;if(I)Lag[Axis]+=V*Previous[Axis];else Initial[Axis]=V;Previous[Axis]=V;}
    }
    TestTrue(TEXT("Identical seed/history reproduces six wrench channels"),Identical);const auto& ReferenceStats=Stats->GetArrayField(TEXT("channels"));
    for(int32 I=0;I<6;++I)
    {
        const double Mean=Sum[I]/Count,Variance=Squares[I]/Count-Mean*Mean,Corr=(Lag[I]/(Count-1)-(Sum[I]-Previous[I])*(Sum[I]-Initial[I])/FMath::Square(Count-1.))/Variance,Scale=I<3?1:.1;const auto Ref=ReferenceStats[I]->AsObject();
        TestTrue(TEXT("Wrench correlated-noise mean agrees with Gazebo"),FMath::Abs(Mean-Ref->GetNumberField(TEXT("mean"))*(I%3==0?1:-1))<.07*Scale);TestTrue(TEXT("Wrench correlated-noise variance agrees with Gazebo"),FMath::Abs(Variance-Ref->GetNumberField(TEXT("variance")))<.006*Scale*Scale);TestTrue(TEXT("Wrench temporal correlation agrees with Gazebo"),FMath::Abs(Corr-Ref->GetNumberField(TEXT("lag1")))<.02);
        TestTrue(TEXT("Wrench drift uses elapsed sampling time"),FMath::Abs(Variance-.0254*Scale*Scale)<.006*Scale*Scale&&FMath::Abs(Corr-.93625)<.02);
    }
    C.NoiseModels[TEXT("force.x")].Mean+=1;W.Manager->ConfigureSensor(C.SensorId,C);W.Step();const auto Changed=A->ApplyForceTorqueNoise(M,.01),Control=B->ApplyForceTorqueNoise(M,.01);TestTrue(TEXT("Wrench edits retain RNG and correlated bias"),(Changed.ForceReferenceFrdN-Control.ForceReferenceFrdN).Equals(FVector(1,0,0),1.e-12)&&Changed.TorqueReferenceFrdNm==Control.TorqueReferenceFrdNm);
    C.NoiseModels[TEXT("force.x")].Mean=.1;W.Manager->ConfigureSensor(C.SensorId,C);W.Manager->ResetSensor(C.SensorId);W.Step();const auto Reset=A->ApplyForceTorqueNoise(M,0);TestTrue(TEXT("Wrench reset replays initial sample"),Reset.ForceReferenceFrdN==First.ForceReferenceFrdN&&Reset.TorqueReferenceFrdNm==First.TorqueReferenceFrdNm);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumForceArticulation,"Xovium.Sensors.ForceTorqueArticulatedJoint",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumForceArticulation::RunTest(const FString&)
{
    FForceWorld W(.004,true);W.Joint->SetAngularTwistLimit(ACM_Free,0);auto C=XoviumSensors::Defaults(ESimSensorKind::ForceTorque);C.SensorId=TEXT("revolute-ft");C.UpdateRateHz=250;C.ForceTorque.Frame=EForceTorqueFrame::Parent;C.ForceTorque.Direction=EForceTorqueDirection::ParentToChild;W.Manager->AddSensor(UForceTorqueSensorComponent::StaticClass(),C);
    for(int32 I=0;I<100;++I)W.Step(FVector::ZeroVector,FVector(.05,0,0));auto* Sensor=CastChecked<UForceTorqueSensorComponent>(W.Manager->GetSensor(C.SensorId));const auto Parent=Sensor->GetSensorStatus().LastForceTorque;
    TestTrue(TEXT("Free joint actually rotates under applied torque"),W.Body->GetPhysicsAngularVelocityInRadians().Size()>.5);TestTrue(TEXT("Free axis has no fabricated acceleration-based reaction"),FMath::Abs(Parent.TorqueReferenceFrdNm.X)<.001);TestTrue(TEXT("Parent frame reports support force despite child rotation"),Parent.ForceReferenceFrdN.Equals(FVector(0,0,-19.6133),.002));
    C.ForceTorque.Frame=EForceTorqueFrame::Child;W.Manager->ConfigureSensor(C.SensorId,C);W.Step(FVector::ZeroVector,FVector(.05,0,0));const auto Child=Sensor->GetSensorStatus().LastForceTorque;const auto Q=XoviumSensors::UnrealRotationToNed(W.Body->GetComponentQuat());TestTrue(TEXT("Moving child frame is used at current physics boundary"),Child.ForceReferenceFrdN.Equals(Q.UnrotateVector(FVector(0,0,-19.6133)),.002));
    W.Joint->BreakConstraint();W.Step();TestFalse(TEXT("Broken joint is explicitly unavailable"),Sensor->GetSensorStatus().LastForceTorque.bDataAvailable);return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumForceBenchmark,"Xovium.Sensors.ForceTorquePhysicsBenchmark",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumForceBenchmark::RunTest(const FString&)
{
    constexpr int32 Vehicles=4,PerVehicle=2,Steps=1000;
    FForceWorld First(.001,true);TArray<TUniquePtr<FForceWorld>> Others;TArray<USensorManagerComponent*> Managers{First.Manager};TArray<UBoxComponent*> Bodies{First.Body};
    for(int32 V=1;V<Vehicles;++V){Others.Add(MakeUnique<FForceWorld>(.001,true,0,First.World,FVector(0,V*500,500)));Managers.Add(Others.Last()->Manager);Bodies.Add(Others.Last()->Body);}
    auto C=XoviumSensors::Defaults(ESimSensorKind::ForceTorque);C.UpdateRateHz=1000;C.ForceTorque.Frame=EForceTorqueFrame::Parent;C.ForceTorque.Direction=EForceTorqueDirection::ParentToChild;
    for(auto* M:Managers)for(int32 I=0;I<PerVehicle;++I){C.SensorId=FString::Printf(TEXT("same-model-force-%d"),I);M->AddSensor(UForceTorqueSensorComponent::StaticClass(),C);}
    auto* Bus=First.World->GetSubsystem<USensorWorldSubsystem>();int64 Count=0;bool AllValid=true;TSet<FGuid> Routes;
    const auto Handle=Bus->OnNativeForceTorqueMeasurement.AddLambda([&](const FForceTorqueMeasurement& M){++Count;Routes.Add(M.VehicleId);AllValid &= M.Validate()&&M.bDataAvailable&&M.ForceReferenceFrdN.Equals(FVector(0,0,-19.6133),.002);});
    const double Start=FPlatformTime::Seconds();
    for(int32 I=0;I<Steps;++I){for(auto* B:Bodies)B->WakeAllRigidBodies();const auto S=First.Step();for(int32 V=1;V<Vehicles;++V)Managers[V]->SubmitPhysicsState(S);}
    const double Elapsed=FPlatformTime::Seconds()-Start;Bus->OnNativeForceTorqueMeasurement.Remove(Handle);
    TestEqual(TEXT("Four independent joint routes in one physics world"),Routes.Num(),Vehicles);TestEqual(TEXT("Every completed boundary publishes two wrenches per vehicle"),Count,int64(Vehicles*PerVehicle*Steps));TestTrue(TEXT("All benchmark packets reflect the measured body weight"),AllValid);
    auto Result=MakeShared<FJsonObject>();Result->SetNumberField(TEXT("vehicles"),Vehicles);Result->SetNumberField(TEXT("sensors_per_vehicle"),PerVehicle);Result->SetNumberField(TEXT("rate_hz"),1000);Result->SetNumberField(TEXT("physics_steps"),Steps);Result->SetNumberField(TEXT("samples"),Count);Result->SetNumberField(TEXT("elapsed_seconds"),Elapsed);Result->SetNumberField(TEXT("microseconds_per_sample"),Elapsed*1.e6/Count);Result->SetStringField(TEXT("scope"),TEXT("One real Chaos world, four constrained 2 kg bodies, eight sensors; includes physics advancement, joint resolution, wrench transforms, scheduling and typed publication. No rendering or PX4."));
    FString Json;FJsonSerializer::Serialize(Result,TJsonWriterFactory<>::Create(&Json));const auto Dir=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorBenchmarks"));IFileManager::Get().MakeDirectory(*Dir,true);TestTrue(TEXT("Force-torque benchmark saved"),FFileHelper::SaveStringToFile(Json,*FPaths::Combine(Dir,TEXT("force-torque-physics.json"))));AddInfo(FString::Printf(TEXT("Force-torque benchmark: %lld packets, %.6f s, %.3f us/sample including Chaos"),static_cast<long long>(Count),Elapsed,Elapsed*1.e6/Count));return true;
}

#endif
