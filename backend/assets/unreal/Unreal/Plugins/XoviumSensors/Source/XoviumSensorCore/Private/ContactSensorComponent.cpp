// Contact output semantics reference gz-sim Contact.cc (2019 OSRF, Apache-2.0).
// Native Chaos manifold acquisition and sensor-frame extensions; see NOTICE.
#include "StandardSensorComponents.h"
#include "SensorWorldSubsystem.h"
#include "ContactPhysicsCollector.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Components/PrimitiveComponent.h"
#include "PhysicsEngine/BodyInstance.h"
#include "Physics/Experimental/PhysScene_Chaos.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"

bool FContactConfiguration::Validate(FString& Error) const
{
    Error.Reset();
    for(const auto* Names:{&CollisionNames,&OtherComponentNames})
    {
        if(Names->Num()>256){Error=TEXT("At most 256 contact selectors are supported.");return false;}
        for(const auto& Name:*Names)if(Name.TrimStartAndEnd().IsEmpty()||Name.Len()>256){Error=TEXT("Contact selectors must be nonempty names/tags of at most 256 characters.");return false;}
    }
    if(MaxPoints<1||MaxPoints>65536)Error=TEXT("Contact point limit must be 1–65536.");
    else if(!FMath::IsFinite(PositionNoiseStdDevM)||PositionNoiseStdDevM<0||!FMath::IsFinite(ForceNoiseStdDevN)||ForceNoiseStdDevN<0||!FMath::IsFinite(DepthNoiseStdDevM)||DepthNoiseStdDevM<0)Error=TEXT("Contact noise must be finite and nonnegative.");
    return Error.IsEmpty();
}
bool FContactPointMeasurement::Validate() const
{
    return !CollisionComponent.IsEmpty()&&!OtherComponent.IsEmpty()&&!PositionNedM.ContainsNaN()&&!PositionFrdM.ContainsNaN()
        &&!NormalNed.ContainsNaN()&&!NormalFrd.ContainsNaN()&&FMath::IsNearlyEqual(NormalNed.SizeSquared(),1.,.001)&&FMath::IsNearlyEqual(NormalFrd.SizeSquared(),1.,.001)
        &&FMath::IsFinite(DepthM)&&DepthM>=0&&FMath::IsFinite(SeparationM)&&!ImpulseNedNs.ContainsNaN()&&!ForceNedN.ContainsNaN()&&!ForceFrdN.ContainsNaN()&&!OtherForceNedN.ContainsNaN();
}
bool FContactMeasurement::Validate() const
{
    if(!bValid||!FMath::IsFinite(PhysicsStepSeconds)||PhysicsStepSeconds<0||!FMath::IsFinite(SolverTimeSeconds)||SolverTimeSeconds<0||Points.Num()>65536||TotalForceFrdN.ContainsNaN()||TotalTorqueFrdNm.ContainsNaN())return false;
    if(bDataAvailable&&PhysicsStepSeconds<=0)return false;
    for(const auto& P:Points)if(!P.Validate())return false;return true;
}
namespace
{
bool Matches(UPrimitiveComponent* C,const FString& Name){return C&&(C->GetName()==Name||C->GetPathName()==Name||C->ComponentHasTag(FName(*Name)));}
UPrimitiveComponent* ContactBody(FPhysScene* Scene,const IPhysicsProxyBase* Proxy,int32 Shape)
{
    auto* Owner=Scene->GetOwningComponent<UPrimitiveComponent>(Proxy);if(!IsValid(Owner))return nullptr;
    // Resolve welded shapes using the engine's body mapping, after verifying
    // the proxy is still registered in the game-thread scene map.
    const auto* Body=Scene->GetBodyInstanceFromProxyAndShape(const_cast<IPhysicsProxyBase*>(Proxy),Shape);
    return Body&&Body->OwnerComponent.IsValid()?Body->OwnerComponent.Get():Owner;
}
}
void UContactSensorComponent::PreparePhysicsState(const FSensorPhysicsState&)
{
    SelectedCollisions.Reset();BindingError.Reset();auto* Bus=GetWorld()->GetSubsystem<USensorWorldSubsystem>();
    if(!Configuration.bEnabled){Bus->RemoveContactWatch(this);return;}
    auto Names=Configuration.Contact.CollisionNames;if(Names.IsEmpty()&&!Configuration.CollisionName.IsEmpty())Names.Add(Configuration.CollisionName);
    TArray<UPrimitiveComponent*> Selected;TInlineComponentArray<UPrimitiveComponent*> Components(GetOwner());
    if(Names.IsEmpty()&&Configuration.Kind==ESimSensorKind::Touch)
    {
        for(auto* C:Components)if(C->IsPhysicsStateCreated()&&(C->GetCollisionEnabled()==ECollisionEnabled::QueryAndPhysics||C->GetCollisionEnabled()==ECollisionEnabled::PhysicsOnly))Selected.Add(C);
        if(Selected.IsEmpty())BindingError=TEXT("Touch requires at least one initialized physics collision body on its vehicle.");
    }
    else if(Names.IsEmpty()){if(auto* Root=Cast<UPrimitiveComponent>(GetOwner()->GetRootComponent()))Selected.Add(Root);else BindingError=TEXT("The vehicle root has no collision body; select component names/tags.");}
    for(const auto& Name:Names)
    {
        bool Found=false;for(auto* C:Components)if(Matches(C,Name)){Selected.AddUnique(C);Found=true;}
        if(!Found){BindingError=TEXT("Contact collision component is unavailable: ")+Name;break;}
    }
    for(auto* C:Selected)
    {
        const auto Enabled=C->GetCollisionEnabled();auto* Body=C->GetBodyInstance();
        if(!C->IsRegistered()||(Enabled!=ECollisionEnabled::QueryAndPhysics&&Enabled!=ECollisionEnabled::PhysicsOnly)||!Body||!Body->GetPhysicsActor())
        {BindingError=TEXT("Contact requires an initialized physics collision body: ")+C->GetName();break;}
        SelectedCollisions.Add(C);
    }
    if(!BindingError.IsEmpty()){SelectedCollisions.Reset();Bus->RemoveContactWatch(this);return;}
    if(!Bus->SetContactWatch(this,Selected))BindingError=TEXT("Chaos contact capture is unavailable in this world.");
}
void UContactSensorComponent::ReleaseResources(){if(GetWorld())if(auto* Bus=GetWorld()->GetSubsystem<USensorWorldSubsystem>())Bus->RemoveContactWatch(this);SelectedCollisions.Reset();}
FContactMeasurement UContactSensorComponent::QueryContacts(const FSensorPhysicsState& S)
{
    FContactMeasurement Out;if(!BindingError.IsEmpty()){Out.Diagnostic=BindingError;return Out;}
    auto* Bus=GetWorld()->GetSubsystem<USensorWorldSubsystem>();const auto* Frame=Bus->GetContactFrame(S.TimeUs);
    if(!Frame){Out.Diagnostic=TEXT("Waiting for a fresh completed Chaos contact capture.");return Out;}
    for(const auto& C:SelectedCollisions)
    {
        const auto* Body=C.IsValid()?C->GetBodyInstance():nullptr;
        if(!Body||!Frame->CapturedProxies.Contains(Body->GetPhysicsActor())){Out.Diagnostic=TEXT("Waiting for contact capture after a collision binding change.");return Out;}
    }
    Out.bDataAvailable=true;Out.bTruncated=Frame->bTruncated;Out.PhysicsStepSeconds=Frame->StepSeconds;Out.SolverTimeSeconds=Frame->SolverTimeSeconds;
    auto* Scene=GetWorld()->GetPhysicsScene();
    for(const auto& Raw:Frame->Points)
    {
        UPrimitiveComponent* Components[]={ContactBody(Scene,Raw.Proxies[0],Raw.ShapeIndices[0]),ContactBody(Scene,Raw.Proxies[1],Raw.ShapeIndices[1])};
        for(int32 Side=0;Side<2;++Side)
        {
            auto* C=Components[Side];auto* Other=Components[1-Side];if(!C||!Other||!SelectedCollisions.Contains(C))continue;
            if(!Configuration.Contact.bIncludeSameActor&&Other->GetOwner()==GetOwner())continue;
            const auto& Filters=Configuration.Contact.OtherComponentNames;
            if(!Filters.IsEmpty()&&!Filters.ContainsByPredicate([&](const FString& Name){return Matches(Other,Name);}))continue;
            if(Out.Points.Num()>=Configuration.Contact.MaxPoints){Out.bTruncated=true;continue;}
            const double Sign=Side==0?1:-1;auto& P=Out.Points.AddDefaulted_GetRef();P.CollisionComponent=C->GetPathName();P.OtherComponent=Other->GetPathName();P.ShapeIndex=Raw.ShapeIndices[Side];P.OtherShapeIndex=Raw.ShapeIndices[1-Side];
            P.PositionNedM=XoviumSensors::UnrealToNed(Raw.PositionUnreal);P.NormalNed=XoviumSensors::UnrealToNed(Raw.NormalUnreal)*100*Sign;P.NormalFrd=P.NormalNed;
            P.SeparationM=Raw.SeparationCm*.01;P.DepthM=FMath::Max(-P.SeparationM,0.);P.bForceAvailable=Raw.bForceAvailable;P.bSleeping=Raw.bSleeping;
            P.ImpulseNedNs=XoviumSensors::UnrealToNed(Raw.ImpulseUnreal)*Sign;P.ForceNedN=P.ImpulseNedNs/Frame->StepSeconds;P.OtherForceNedN=-P.ForceNedN;P.ForceFrdN=P.ForceNedN;
        }
    }
    Out.Points.Sort([](const FContactPointMeasurement& A,const FContactPointMeasurement& B)
    {
        if(A.CollisionComponent!=B.CollisionComponent)return A.CollisionComponent<B.CollisionComponent;
        if(A.OtherComponent!=B.OtherComponent)return A.OtherComponent<B.OtherComponent;
        if(A.ShapeIndex!=B.ShapeIndex)return A.ShapeIndex<B.ShapeIndex;if(A.OtherShapeIndex!=B.OtherShapeIndex)return A.OtherShapeIndex<B.OtherShapeIndex;
        for(int32 I=0;I<3;++I)if(A.PositionNedM[I]!=B.PositionNedM[I])return A.PositionNedM[I]<B.PositionNedM[I];return false;
    });
    Out.bInContact=!Out.Points.IsEmpty();if(Out.bTruncated)Out.Diagnostic=TEXT("Contact point limit reached; output is explicitly truncated.");return Out;
}
FContactMeasurement UContactSensorComponent::CalculateContactMeasurement(FContactMeasurement M,const FSensorPhysicsState& S)
{
    if(!M.Validate()||!S.IsValid()){M.bValid=false;return M;}if(!M.bDataAvailable)return M;
    const auto Q=XoviumSensors::MountAttitude(S,Configuration);const auto Origin=XoviumSensors::MountPosition(S,Configuration);const TCHAR* Axes[]={TEXT("x"),TEXT("y"),TEXT("z")};
    M.TotalForceFrdN=M.TotalTorqueFrdNm=FVector::ZeroVector;M.OtherComponents.Reset();int32 MissingForces=0;
    for(auto& P:M.Points)
    {
        P.PositionFrdM=Q.UnrotateVector(P.PositionNedM-Origin);P.NormalFrd=Q.UnrotateVector(P.NormalNed);P.ForceFrdN=Q.UnrotateVector(P.ForceNedN);
        for(int32 I=0;I<3;++I)
        {
            P.PositionFrdM[I]=ApplyConfiguredNoise(FName(*(FString(TEXT("contact.position."))+Axes[I])),P.PositionFrdM[I],0,Configuration.Contact.PositionNoiseStdDevM);
            if(P.bForceAvailable)P.ForceFrdN[I]=ApplyConfiguredNoise(FName(*(FString(TEXT("contact.force."))+Axes[I])),P.ForceFrdN[I],0,Configuration.Contact.ForceNoiseStdDevN);
        }
        P.PositionNedM=Origin+Q.RotateVector(P.PositionFrdM);P.DepthM=FMath::Max(0.,ApplyConfiguredNoise(TEXT("contact.depth"),P.DepthM,0,Configuration.Contact.DepthNoiseStdDevM));
        if(P.bForceAvailable){P.ForceNedN=Q.RotateVector(P.ForceFrdN);P.OtherForceNedN=-P.ForceNedN;M.TotalForceFrdN+=P.ForceFrdN;M.TotalTorqueFrdNm+=FVector::CrossProduct(P.PositionFrdM,P.ForceFrdN);}else ++MissingForces;
        M.OtherComponents.AddUnique(P.OtherComponent);
    }
    if(MissingForces)M.Diagnostic+=FString::Printf(TEXT(" %d contacts have no fresh solver force (for example sleeping bodies)."),MissingForces);
    M.bInContact=!M.Points.IsEmpty();return M;
}
void UContactSensorComponent::OnSampleSensor_Implementation(const FSensorPhysicsState& S)
{
    auto M=CalculateContactMeasurement(QueryContacts(S),S);
    if(M.bDataAvailable&&!M.bInContact&&!Configuration.Contact.bPublishEmpty){SetDiagnostic(TEXT("No contacts at current boundary; empty publication is disabled."));return;}
    PublishContactMeasurement(M);
}
