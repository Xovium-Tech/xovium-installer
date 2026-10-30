// Frame/direction/noise semantics adapted from gz-sensors ForceTorqueSensor.cc,
// Copyright 2021 Open Source Robotics Foundation, Apache-2.0. See ThirdParty/NOTICE.
#include "ForceTorqueSensorComponent.h"
#include "PhysicsEngine/PhysicsConstraintComponent.h"
#include "PhysicsEngine/BodyInstance.h"
#include "Physics/PhysicsInterfaceCore.h"
#include "Components/PrimitiveComponent.h"
#include "GameFramework/Actor.h"

bool FForceTorqueConfiguration::Validate(FString& Error) const
{
    Error.Reset();
    if (ConstraintName.Len()>256||uint8(Frame)>uint8(EForceTorqueFrame::Child)||uint8(Direction)>uint8(EForceTorqueDirection::ChildToParent)) Error=TEXT("Invalid constraint selector, wrench frame or direction.");
    else if (!FMath::IsFinite(ForceNoiseStdDevN)||!FMath::IsFinite(TorqueNoiseStdDevNm)||ForceNoiseStdDevN<0||TorqueNoiseStdDevNm<0||ForceBiasReferenceFrdN.ContainsNaN()||TorqueBiasReferenceFrdNm.ContainsNaN()) Error=TEXT("Wrench noise must be finite/nonnegative and biases finite.");
    return Error.IsEmpty();
}
bool FJointWrenchState::Validate() const
{
    return !ForceNedN.ContainsNaN()&&!TorqueNedNm.ContainsNaN()&&!JointPositionNedM.ContainsNaN()
        &&JointFrdToNed.IsNormalized()&&!JointFrdToNed.ContainsNaN()&&ParentFrdToNed.IsNormalized()&&!ParentFrdToNed.ContainsNaN()
        &&ChildFrdToNed.IsNormalized()&&!ChildFrdToNed.ContainsNaN();
}
bool FForceTorqueMeasurement::Validate() const
{
    return bValid&&uint8(Frame)<=uint8(EForceTorqueFrame::Child)&&uint8(Direction)<=uint8(EForceTorqueDirection::ChildToParent)
        &&!ForceReferenceFrdN.ContainsNaN()&&!TorqueReferenceFrdNm.ContainsNaN()&&!SensorPositionNedM.ContainsNaN();
}
FJointWrenchState UForceTorqueSensorComponent::QueryConstraintWrench(const FSensorPhysicsState& S)
{
    FJointWrenchState Out;
    if (!FMath::IsFinite(S.PhysicsStepSeconds)||S.PhysicsStepSeconds<=0) { Out.Diagnostic=TEXT("A completed physics-step duration is required to convert constraint impulses.");return Out; }
    // Re-resolve at sampling time so newly added/removed constraints cannot leave
    // an automatic or tag selector silently bound to an ambiguous component.
    Constraint.Reset();
    if (!Constraint.IsValid())
    {
        TInlineComponentArray<UPhysicsConstraintComponent*> Candidates(GetOwner());
        for (auto* Candidate:Candidates) if (Configuration.ForceTorque.ConstraintName.IsEmpty()||Candidate->GetName()==Configuration.ForceTorque.ConstraintName||Candidate->ComponentHasTag(FName(*Configuration.ForceTorque.ConstraintName)))
        {
            if (Constraint.IsValid()) { Constraint.Reset();Out.Diagnostic=TEXT("Constraint selector is ambiguous; enter a unique component name or tag.");return Out; }
            Constraint=Candidate;
        }
    }
    auto* C=Constraint.Get();
    if (!C) { Out.Diagnostic=TEXT("Constraint is unavailable: ")+Configuration.ForceTorque.ConstraintName;return Out; }
    Out.ConstraintPath=C->GetPathName();
    if (!C->IsRegistered()||!C->ConstraintInstance.GetPhysicsConstraintRef().IsValid()||C->IsBroken()) { Out.Diagnostic=TEXT("Constraint is uninitialized, broken or disconnected.");return Out; }
    FVector LinearImpulse,AngularImpulse;C->GetConstraintForce(LinearImpulse,AngularImpulse);
    // UE 5.6.1 exposes impulse here (PBDJointContainerSolver::ScatterOutput),
    // not force. Divide by the completed solver step, never the sensor interval.
    Out.ForceNedN=XoviumSensors::UnrealToNed(LinearImpulse)/S.PhysicsStepSeconds;
    Out.TorqueNedNm=XoviumSensors::UnrealAxialToNed(AngularImpulse)*.0001/S.PhysicsStepSeconds;
    const auto Joint=FPhysicsInterface::GetGlobalPose(C->ConstraintInstance.GetPhysicsConstraintRef(),EConstraintFrame::Frame1);
    if (Configuration.ForceTorque.bMountRelativeToJoint) SetWorldTransform(XoviumSensors::MountToUnreal(Configuration)*Joint);
    Out.JointPositionNedM=XoviumSensors::UnrealToNed(Joint.GetLocation());Out.JointFrdToNed=XoviumSensors::UnrealRotationToNed(Joint.GetRotation());
    Out.ChildFrdToNed=XoviumSensors::UnrealRotationToNed(C->GetBodyTransform(EConstraintFrame::Frame1).GetRotation());
    Out.ParentFrdToNed=XoviumSensors::UnrealRotationToNed(C->GetBodyTransform(EConstraintFrame::Frame2).GetRotation());
    UPrimitiveComponent *Child=nullptr,*Parent=nullptr;FName ChildBone,ParentBone;C->GetConstrainedComponents(Child,ChildBone,Parent,ParentBone);
    Out.ChildBody=Child?Child->GetPathName()+TEXT(":")+ChildBone.ToString():TEXT("world");Out.ParentBody=Parent?Parent->GetPathName()+TEXT(":")+ParentBone.ToString():TEXT("world");
    const auto* ChildInstance=Child?Child->GetBodyInstance(ChildBone):nullptr;const auto* ParentInstance=Parent?Parent->GetBodyInstance(ParentBone):nullptr;
    Out.bSolverConditioningEnabled=C->ConstraintInstance.IsMassConditioningEnabled()||(ChildInstance&&ChildInstance->IsInertiaConditioningEnabled())||(ParentInstance&&ParentInstance->IsInertiaConditioningEnabled());
    Out.bSolverProjectionEnabled=C->ConstraintInstance.ProfileInstance.bEnableProjection;Out.bSolverShockPropagationEnabled=C->ConstraintInstance.ProfileInstance.bEnableShockPropagation;
    if (Out.bSolverConditioningEnabled||Out.bSolverProjectionEnabled||Out.bSolverShockPropagationEnabled) Out.Diagnostic=TEXT("Solver stabilization is enabled (conditioning, projection or shock propagation); wrench reflects the solver's effective dynamics.");
    Out.bAvailable=Out.Validate();if (!Out.bAvailable) Out.Diagnostic=TEXT("Constraint produced an invalid wrench or pose.");return Out;
}
FForceTorqueMeasurement UForceTorqueSensorComponent::CalculateForceTorque(const FSensorPhysicsState& S,const FSimSensorConfiguration& C,const FJointWrenchState& W)
{
    FForceTorqueMeasurement Out;const auto& F=C.ForceTorque;Out.Frame=F.Frame;Out.Direction=F.Direction;
    Out.ConstraintPath=W.ConstraintPath;Out.ParentBody=W.ParentBody;Out.ChildBody=W.ChildBody;Out.Diagnostic=W.Diagnostic;
    Out.bSolverConditioningEnabled=W.bSolverConditioningEnabled;Out.bSolverProjectionEnabled=W.bSolverProjectionEnabled;Out.bSolverShockPropagationEnabled=W.bSolverShockPropagationEnabled;
    FString Error;if (!W.Validate()||!S.IsValid()||!F.Validate(Error)) { Out.bValid=false;Out.Diagnostic=TEXT("Invalid wrench calculation input.");return Out; }
    if (!W.bAvailable) return Out;
    const auto Q=F.bMountRelativeToJoint?W.JointFrdToNed*XoviumSensors::FluRotationToFrd(XoviumSensors::RpyRotation(C.RotationFluRad)):XoviumSensors::MountAttitude(S,C);
    Out.SensorPositionNedM=F.bMountRelativeToJoint?W.JointPositionNedM+W.JointFrdToNed.RotateVector(XoviumSensors::FluToFrd(C.PositionFluM)):XoviumSensors::MountPosition(S,C);
    const auto TorqueAtSensor=W.TorqueNedNm-FVector::CrossProduct(Out.SensorPositionNedM-W.JointPositionNedM,W.ForceNedN);
    const auto Frame=F.Frame==EForceTorqueFrame::Parent?W.ParentFrdToNed:F.Frame==EForceTorqueFrame::Child?W.ChildFrdToNed:Q;
    const double Sign=F.Direction==EForceTorqueDirection::ParentToChild?1:-1;
    Out.ForceReferenceFrdN=Frame.UnrotateVector(W.ForceNedN)*Sign;Out.TorqueReferenceFrdNm=Frame.UnrotateVector(TorqueAtSensor)*Sign;Out.bDataAvailable=true;return Out;
}
FForceTorqueMeasurement UForceTorqueSensorComponent::ApplyForceTorqueNoise(FForceTorqueMeasurement M,double Dt)
{
    if (!M.bDataAvailable||!M.Validate()) return M;
    if (Dt<0) Dt=SamplingDeltaSeconds;
    if (!FMath::IsFinite(Dt)) { M.bValid=false;M.Diagnostic=TEXT("Invalid force-torque noise interval.");return M; }
    const auto& F=Configuration.ForceTorque;const TCHAR* Axes[]={TEXT("x"),TEXT("y"),TEXT("z")};
    // Gazebo casts the elapsed duration to float before advancing noise.
    Dt=static_cast<float>(Dt);
    for (int32 I=0;I<3;++I)
    {
        M.ForceReferenceFrdN[I]=ApplyConfiguredNoise(FName(*(FString(TEXT("force."))+Axes[I])),M.ForceReferenceFrdN[I]+F.ForceBiasReferenceFrdN[I],Dt,F.ForceNoiseStdDevN);
        M.TorqueReferenceFrdNm[I]=ApplyConfiguredNoise(FName(*(FString(TEXT("torque."))+Axes[I])),M.TorqueReferenceFrdNm[I]+F.TorqueBiasReferenceFrdNm[I],Dt,F.TorqueNoiseStdDevNm);
    }
    return M;
}
void UForceTorqueSensorComponent::OnSampleSensor_Implementation(const FSensorPhysicsState& S)
{ PublishForceTorqueMeasurement(ApplyForceTorqueNoise(CalculateForceTorque(S,Configuration,QueryConstraintWrench(S)))); }
