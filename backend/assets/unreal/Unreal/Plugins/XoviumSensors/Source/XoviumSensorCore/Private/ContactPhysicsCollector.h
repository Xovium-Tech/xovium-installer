#pragma once
#include "CoreMinimal.h"

class UWorld;
class UPrimitiveComponent;
class IPhysicsProxyBase;
class FXoviumContactCallback;

// Physics-thread values only. Proxy pointers are opaque lookup keys on the game
// thread; never dereference them after crossing the solver boundary.
struct FRawSensorContact
{
    const IPhysicsProxyBase* Proxies[2] = {};
    int32 ShapeIndices[2] = {INDEX_NONE,INDEX_NONE};
    FVector PositionUnreal = FVector::ZeroVector;
    FVector NormalUnreal = FVector::ZeroVector; // On body 0, away from body 1.
    FVector ImpulseUnreal = FVector::ZeroVector;
    double SeparationCm = 0;
    bool bForceAvailable = false;
    bool bSleeping = false;
};
struct FRawSensorContactFrame
{
    TArray<FRawSensorContact> Points;
    TSet<const IPhysicsProxyBase*> CapturedProxies;
    double SolverTimeSeconds = 0;
    double StepSeconds = 0;
    bool bTruncated = false;
};
/** One post-solve callback shared by every contact sensor in a world. */
class FSensorContactCollector
{
public:
    explicit FSensorContactCollector(UWorld* World);
    ~FSensorContactCollector();
    bool IsAvailable() const { return Callback!=nullptr; }
    void Watch(UObject* Requester,const TArray<UPrimitiveComponent*>& Components);
    void Unwatch(UObject* Requester);
    bool ReadLatest(FRawSensorContactFrame& Frame);
private:
    void UpdateInput();
    TWeakObjectPtr<UWorld> World;
    FXoviumContactCallback* Callback = nullptr;
    TMap<TWeakObjectPtr<UObject>,TSet<const IPhysicsProxyBase*>> Watchers;
};
