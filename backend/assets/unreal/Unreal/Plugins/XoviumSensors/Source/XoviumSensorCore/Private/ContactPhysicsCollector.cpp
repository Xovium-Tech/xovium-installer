#include "ContactPhysicsCollector.h"
#include "Engine/World.h"
#include "Components/PrimitiveComponent.h"
#include "PhysicsEngine/BodyInstance.h"
#include "Physics/Experimental/PhysScene_Chaos.h"
#include "Chaos/SimCallbackObject.h"
#include "Chaos/PBDCollisionConstraints.h"
#include "Chaos/Collision/CollisionConstraintAllocator.h"
#include "PBDRigidsSolver.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"

namespace
{
struct FContactInput : Chaos::FSimCallbackInput
{
    TSet<const IPhysicsProxyBase*> Proxies;
    void Reset() { Proxies.Reset(); }
};
struct FContactOutput : Chaos::FSimCallbackOutput
{
    FRawSensorContactFrame Frame;
    void Reset() { Frame=FRawSensorContactFrame(); }
};
}
class FXoviumContactCallback : public Chaos::TSimCallbackObject<FContactInput,FContactOutput,Chaos::ESimCallbackOptions::Presimulate|Chaos::ESimCallbackOptions::PostSolve>
{
    TSet<const IPhysicsProxyBase*> Watched;
    // UE 5.6 registers post-solve callbacks through the pre-simulate list.
    virtual void OnPreSimulate_Internal() override {}
    virtual void OnPostSolve_Internal() override
    {
        const auto* Input=GetConsumerInput_Internal();
        if (Input) Watched=Input->Proxies; // Inputs arrive only when the external side changes them.
        if (Watched.IsEmpty()) return;
        auto& Out=GetProducerOutputData_Internal().Frame;
        Out.Points.Reset();Out.bTruncated=false;Out.CapturedProxies=Watched;
        Out.StepSeconds=GetDeltaTime_Internal();Out.SolverTimeSeconds=GetSimTime_Internal()+Out.StepSeconds;
        if (Out.StepSeconds<=0) return;
        auto* Solver=static_cast<Chaos::FPBDRigidsSolver*>(GetSolver());
        Solver->GetEvolution()->GetCollisionConstraints().GetConstraintAllocator().VisitConstCollisions([&](const Chaos::FPBDCollisionConstraint& C)
        {
            const auto* P0=C.GetParticle0()->PhysicsProxy();const auto* P1=C.GetParticle1()->PhysicsProxy();
            if (!Watched.Contains(P0)&&!Watched.Contains(P1)) return Chaos::ECollisionVisitorResult::Continue;
            for (int32 I=0;I<C.NumManifoldPoints();++I)
            {
                // Chaos marks sleeping constraints disabled; the visitor already
                // excludes disabled-awake/expired constraints. Keep sleeping geometry.
                if (C.GetManifoldPoint(I).Flags.bDisabled) continue;
                const auto& Point=C.GetManifoldPoint(I).ContactPoint;const auto& Result=C.GetManifoldPointResult(I);
                const FVector Impulse=FVector(Result.NetImpulse)+FVector(Result.NetPushOut)/Out.StepSeconds;
                if (Point.Phi>0&&Impulse.IsNearlyZero()) continue; // No speculative separated contacts.
                if (Out.Points.Num()>=65536) { Out.bTruncated=true;return Chaos::ECollisionVisitorResult::Stop; }
                auto& R=Out.Points.AddDefaulted_GetRef();R.Proxies[0]=P0;R.Proxies[1]=P1;
                for(int32 J=0;J<2;++J)R.ShapeIndices[J]=C.GetShape(J)?C.GetShape(J)->GetShapeIndex():INDEX_NONE;
                const auto& T0=C.GetShapeWorldTransform0();const auto& T1=C.GetShapeWorldTransform1();
                R.PositionUnreal=(T0.TransformPosition(Chaos::FVec3(Point.ShapeContactPoints[0]))+T1.TransformPosition(Chaos::FVec3(Point.ShapeContactPoints[1])))*.5;
                R.NormalUnreal=T1.TransformVector(Chaos::FVec3(Point.ShapeContactNormal)).GetSafeNormal();R.SeparationCm=Point.Phi;R.bSleeping=C.IsSleeping();
                R.bForceAvailable=Result.bIsValid&&!R.bSleeping;R.ImpulseUnreal=R.bForceAvailable?Impulse:FVector::ZeroVector;
            }
            return Chaos::ECollisionVisitorResult::Continue;
        });
    }
};
FSensorContactCollector::FSensorContactCollector(UWorld* InWorld):World(InWorld)
{
    if (InWorld&&InWorld->GetPhysicsScene()) Callback=InWorld->GetPhysicsScene()->GetSolver()->CreateAndRegisterSimCallbackObject_External<FXoviumContactCallback>();
}
FSensorContactCollector::~FSensorContactCollector()
{
    if (Callback&&World.IsValid()&&World->GetPhysicsScene()) World->GetPhysicsScene()->GetSolver()->UnregisterAndFreeSimCallbackObject_External(Callback);
}
void FSensorContactCollector::Watch(UObject* Requester,const TArray<UPrimitiveComponent*>& Components)
{
    check(IsInGameThread());TSet<const IPhysicsProxyBase*> Proxies;
    for(auto* C:Components)if(IsValid(C))if(auto* B=C->GetBodyInstance())if(auto* P=B->GetPhysicsActor())Proxies.Add(P);
    const auto* Existing=Watchers.Find(Requester);if(Existing&&Existing->Includes(Proxies)&&Proxies.Includes(*Existing))return;
    Watchers.Add(Requester,MoveTemp(Proxies));UpdateInput();
}
void FSensorContactCollector::Unwatch(UObject* Requester){if(Watchers.Remove(Requester))UpdateInput();}
void FSensorContactCollector::UpdateInput()
{
    if(!Callback)return;auto* Input=Callback->GetProducerInputData_External();Input->Proxies.Reset();
    for(auto It=Watchers.CreateIterator();It;++It){if(!It.Key().IsValid()){It.RemoveCurrent();continue;}Input->Proxies.Append(It.Value());}
}
bool FSensorContactCollector::ReadLatest(FRawSensorContactFrame& Frame)
{
    check(IsInGameThread());if(!Callback)return false;bool Found=false;
    while(auto Out=Callback->PopOutputData_External()){Frame=MoveTemp(Out->Frame);Found=true;}
    return Found;
}
