#include "SensorWorldSubsystem.h"
#include "SensorManagerComponent.h"
#include "Components/PrimitiveComponent.h"
#include "GameFramework/Actor.h"
#include "EngineUtils.h"

FString USensorWorldSubsystem::LogicalModelId(AActor* Actor)
{
    check(IsInGameThread());if(!IsValid(Actor)||Actor->GetWorld()!=GetWorld())return FString();
    if(const auto* C=LogicalModels.Find(Actor);C&&!C->ModelId.IsEmpty())return C->ModelId;
    if(const auto* Id=AutomaticModelIds.Find(Actor))return *Id;
    for(const auto& M:Managers)if(IsValid(M)&&M->GetOwner()==Actor)return AutomaticModelIds.Add(Actor,TEXT("vehicle:")+M->VehicleId.ToString(EGuidFormats::DigitsWithHyphensLower));
    return AutomaticModelIds.Add(Actor,TEXT("actor:")+FGuid::NewGuid().ToString(EGuidFormats::DigitsWithHyphensLower));
}
bool USensorWorldSubsystem::SetLogicalModel(AActor* Actor,const FSensorModelConfiguration& Input)
{
    check(IsInGameThread());auto Reject=[&](const TCHAR* Error){LogicalModelError=Error;return false;};
    if(!IsValid(Actor)||Actor->GetWorld()!=GetWorld())return Reject(TEXT("A logical model actor must belong to this world."));
    if(Input.ModelId.Len()>256||Input.Name.Len()>256)return Reject(TEXT("Logical model IDs and names are limited to 256 characters."));
    const auto& Projected=bLogicalModelsPending?PendingLogicalModels:LogicalModels;
    auto C=Input;const auto* Prior=Projected.Find(Actor);
    if(C.ModelId.IsEmpty())C.ModelId=Prior?Prior->ModelId:LogicalModelId(Actor);
    if(Prior&&Prior->ModelId!=C.ModelId)return Reject(TEXT("A logical model's identity is immutable while registered."));
    for(const auto& Item:Projected)if(Item.Key.IsValid()&&Item.Key.Get()!=Actor&&Item.Value.ModelId==C.ModelId)return Reject(TEXT("Logical model ID already belongs to another actor."));
    for(const auto& Item:AutomaticModelIds)if(Item.Key.IsValid()&&Item.Key.Get()!=Actor&&Item.Value==C.ModelId)return Reject(TEXT("Logical model ID is reserved by an automatically discovered actor."));
    if(!bLogicalModelsPending)PendingLogicalModels=LogicalModels;PendingLogicalModels.Add(Actor,MoveTemp(C));bLogicalModelsPending=true;LogicalModelError.Reset();return true;
}
bool USensorWorldSubsystem::RemoveLogicalModel(AActor* Actor)
{
    check(IsInGameThread());const auto& Projected=bLogicalModelsPending?PendingLogicalModels:LogicalModels;
    if(!Projected.Contains(Actor)){LogicalModelError=TEXT("Actor has no explicit logical model configuration.");return false;}
    if(!bLogicalModelsPending)PendingLogicalModels=LogicalModels;PendingLogicalModels.Remove(Actor);bLogicalModelsPending=true;LogicalModelError.Reset();return true;
}
void USensorWorldSubsystem::ApplyLogicalModels(int64 BoundaryUs)
{
    if(BoundaryUs<=LogicalModelBoundaryUs)return;LogicalModelBoundaryUs=BoundaryUs;
    if(bLogicalModelsPending){LogicalModels=MoveTemp(PendingLogicalModels);PendingLogicalModels.Reset();bLogicalModelsPending=false;}
    for(const auto& Item:LogicalModels)AutomaticModelIds.Add(Item.Key,Item.Value.ModelId);
    for(auto It=LogicalModels.CreateIterator();It;++It)if(!It.Key().IsValid())It.RemoveCurrent();
    for(auto It=AutomaticModelIds.CreateIterator();It;++It)if(!It.Key().IsValid())It.RemoveCurrent();
}
const TArray<FSensorModelPose>& USensorWorldSubsystem::GetLogicalModelSnapshot(int64 BoundaryUs)
{
    check(IsInGameThread());if(LogicalSnapshotTimeUs==BoundaryUs)return LogicalModelSnapshot;
    ++LogicalSnapshotBuildCount;LogicalSnapshotTimeUs=BoundaryUs;LogicalModelSnapshot.Reset();LogicalSnapshotDiagnostic.Reset();int32 Invalid=0;
    TSet<AActor*> Vehicles;for(const auto& M:Managers)if(IsValid(M)&&M->GetOwner())Vehicles.Add(M->GetOwner());
    for(TActorIterator<AActor> It(GetWorld());It;++It)
    {
        auto* Actor=*It;if(!IsValid(Actor)||Actor->IsActorBeingDestroyed()||Actor->IsEditorOnly())continue;
        const auto* C=LogicalModels.Find(Actor);if(C&&!C->bEnabled)continue;
        bool Model=C||Vehicles.Contains(Actor);
        if(!Model)
        {
            TInlineComponentArray<UPrimitiveComponent*> Parts;Actor->GetComponents(Parts);
            for(const auto* P:Parts)if(P&&!P->IsEditorOnly()){Model=true;break;}
        }
        if(!Model)continue;
        FSensorModelPose Pose;Pose.ModelId=LogicalModelId(Actor);Pose.Name=C&&!C->Name.IsEmpty()?C->Name:Actor->GetName();
        Pose.PositionNedM=XoviumSensors::UnrealToNed(Actor->GetActorLocation());Pose.OrientationFrdToNed=XoviumSensors::UnrealRotationToNed(Actor->GetActorQuat());
        if(!Pose.Validate()){++Invalid;continue;}LogicalModelSnapshot.Add(MoveTemp(Pose));
    }
    LogicalModelSnapshot.Sort([](const auto& A,const auto& B){return A.Name==B.Name?A.ModelId<B.ModelId:A.Name<B.Name;});
    if(Invalid)LogicalSnapshotDiagnostic=FString::Printf(TEXT("Skipped %d invalid logical model poses/names."),Invalid);
    return LogicalModelSnapshot;
}

TArray<FSensorModelPose> USensorWorldSubsystem::CaptureLogicalModels(const FSensorPhysicsState& State)
{
    if(!State.IsValid()||State.TimeUs>LogicalModelBoundaryUs){LogicalModelError=TEXT("Pass the current physics state from On Sample Sensor to Capture Logical Models.");return {};}
    return GetLogicalModelSnapshot(State.TimeUs);
}
