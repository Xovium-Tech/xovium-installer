// Independent native implementation of gz-sensors LogicalCameraSensor origin/frustum semantics.
// Source behavior: OSRF 2019, Apache-2.0; see ThirdParty/NOTICE.
#include "LogicalCameraSensorComponent.h"
#include "SensorWorldSubsystem.h"
#include "Engine/World.h"

namespace
{
bool ContainsOrigin(const FVector& P,double Near,double Far,double TanHalfFov,double Aspect,double Tolerance)
{return P.X>=Near-Tolerance&&P.X<=Far+Tolerance&&FMath::Abs(P.Y)<=P.X*TanHalfFov+Tolerance&&FMath::Abs(P.Z)<=P.X*TanHalfFov/Aspect+Tolerance;}
}
bool ULogicalCameraSensorComponent::ContainsModelOrigin(FVector P,double Near,double Far,double Fov,double Aspect)
{
    FLogicalCameraConfiguration C;C.AspectRatio=Aspect;FString Error;if(P.ContainsNaN()||!C.Validate(Near,Far,Fov,Error))return false;
    // Inclusive mathematical planes with a distance tolerance for coordinate roundoff.
    // A zero near clip remains an actual frustum, unlike upstream degenerate triangles.
    return ContainsOrigin(P,Near,Far,FMath::Tan(Fov*.5),Aspect,1.e-9*FMath::Max(1.,Far));
}
bool ULogicalCameraSensorComponent::BuildLogicalFrame(const FSensorPhysicsState& State,const TArray<FSensorModelPose>& Models,const FString& OwnerId,FLogicalCameraMeasurement& Out) const
{
    const auto& C=Configuration;FString Error;if(!State.IsValid()||!C.LogicalCamera.Validate(C.MinRangeM,C.MaxRangeM,C.HorizontalFovRad,Error))return false;
    FLogicalCameraMeasurement M;M.TimeUs=State.TimeUs;M.PositionNedM=XoviumSensors::MountPosition(State,C);M.SensorFrdToNed=XoviumSensors::MountAttitude(State,C);M.NearM=C.MinRangeM;M.FarM=C.MaxRangeM;M.HorizontalFovRad=C.HorizontalFovRad;M.AspectRatio=C.LogicalCamera.AspectRatio;M.FrameId=C.LogicalCamera.FrameId.IsEmpty()?C.SensorId:C.LogicalCamera.FrameId;
    const double TanHalfFov=FMath::Tan(M.HorizontalFovRad*.5),Tolerance=1.e-9*FMath::Max(1.,M.FarM);
    TSet<FString> Keys;
    for(const auto& Model:Models)
    {
        if(!Model.Validate()||Keys.Contains(Model.ModelId))return false;Keys.Add(Model.ModelId);
        const bool Owner=!OwnerId.IsEmpty()&&Model.ModelId==OwnerId;if(Owner&&!C.LogicalCamera.bIncludeOwner)continue;
        const FVector Position=Owner?State.PositionNedM:Model.PositionNedM;const FQuat Rotation=Owner?State.BodyFrdToNed:Model.OrientationFrdToNed;
        const auto Relative=M.SensorFrdToNed.UnrotateVector(Position-M.PositionNedM);
        if(!ContainsOrigin(Relative,M.NearM,M.FarM,TanHalfFov,M.AspectRatio,Tolerance))continue;
        auto& D=M.Detections.AddDefaulted_GetRef();D.ModelId=Model.ModelId;D.Name=Model.Name;D.PositionFrdM=Relative;D.ModelFrdToSensorFrd=(M.SensorFrdToNed.Inverse()*Rotation).GetNormalized();
    }
    M.Detections.Sort([](const auto& A,const auto& B){return A.Name==B.Name?A.ModelId<B.ModelId:A.Name<B.Name;});
    if(!M.Validate())return false;Out=MoveTemp(M);return true;
}
void ULogicalCameraSensorComponent::OnSampleSensor_Implementation(const FSensorPhysicsState& State)
{
    auto* W=GetWorld();auto* Bus=W?W->GetSubsystem<USensorWorldSubsystem>():nullptr;if(!Bus){SetDiagnostic(TEXT("Logical camera needs a sensor world subsystem."));return;}
    const auto& Models=Bus->GetLogicalModelSnapshot(State.TimeUs);FLogicalCameraMeasurement M;
    if(!BuildLogicalFrame(State,Models,Bus->LogicalModelId(GetOwner()),M)){SetDiagnostic(TEXT("Logical model poses or camera configuration are invalid."));return;}
    if(PublishLogicalCameraMeasurement(MoveTemp(M))&&!Bus->LogicalSnapshotDiagnostic.IsEmpty())SetDiagnostic(Bus->LogicalSnapshotDiagnostic);
}
