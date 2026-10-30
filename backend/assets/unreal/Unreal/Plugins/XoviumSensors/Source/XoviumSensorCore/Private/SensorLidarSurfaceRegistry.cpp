#include "SensorWorldSubsystem.h"
#include "Components/PrimitiveComponent.h"
#include "GameFramework/Actor.h"

bool USensorWorldSubsystem::SetLidarSurface(AActor* Actor,const FSensorLidarSurfaceConfiguration& C)
{
    check(IsInGameThread());
    auto Reject=[&](const TCHAR* Error){LidarSurfaceError=Error;return false;};
    if(!IsValid(Actor)||Actor->GetWorld()!=GetWorld())return Reject(TEXT("Lidar surface actor must belong to this world."));
    if(!C.Validate(LidarSurfaceError))return false;
    const auto& Projected=bLidarSurfacesPending?PendingLidarSurfaces:LidarSurfaces;
    if(const auto* Existing=Projected.Find(C.SourceId);Existing&&Existing->Actor.IsValid()&&Existing->Actor.Get()!=Actor)
        return Reject(TEXT("Lidar source ID already belongs to another actor."));
    FSensorLidarSurface Surface;Surface.Actor=Actor;Surface.Configuration=C;
    TInlineComponentArray<UPrimitiveComponent*> Components;Actor->GetComponents(Components);TSet<FName> Matched;
    for(auto* Component:Components)
    {
        bool Selected=C.ComponentSelectors.IsEmpty();
        for(auto Selector:C.ComponentSelectors)if(Component->GetFName()==Selector||Component->ComponentHasTag(Selector)){Selected=true;Matched.Add(Selector);}
        if(Selected)Surface.Components.Add(Component);
    }
    if(Surface.Components.IsEmpty())return Reject(TEXT("Lidar surface selector matched no primitive components."));
    for(auto Selector:C.ComponentSelectors)if(!Matched.Contains(Selector))return Reject(TEXT("Every lidar selector must match a component name or tag."));
    for(const auto& Other:Projected)if(Other.Key!=C.SourceId&&Other.Value.Actor.IsValid())
        for(const auto& Component:Surface.Components)if(Other.Value.Components.Contains(Component))
            return Reject(TEXT("A primitive cannot belong to two lidar surfaces, including disabled surfaces."));
    // Commit only after the complete edit has passed validation.
    if(!bLidarSurfacesPending)PendingLidarSurfaces=LidarSurfaces;
    PendingLidarSurfaces.Add(C.SourceId,MoveTemp(Surface));bLidarSurfacesPending=true;LidarSurfaceError.Reset();return true;
}
bool USensorWorldSubsystem::RemoveLidarSurface(const FString& Id,AActor* ExpectedActor)
{
    check(IsInGameThread());const auto& Projected=bLidarSurfacesPending?PendingLidarSurfaces:LidarSurfaces;
    const auto* Surface=Projected.Find(Id);
    if(!Surface||(ExpectedActor&&Surface->Actor.Get()!=ExpectedActor)){LidarSurfaceError=TEXT("Lidar surface is absent or belongs to another actor.");return false;}
    if(!bLidarSurfacesPending)PendingLidarSurfaces=LidarSurfaces;
    PendingLidarSurfaces.Remove(Id);bLidarSurfacesPending=true;LidarSurfaceError.Reset();return true;
}
void USensorWorldSubsystem::ApplyLidarSurfaces(int64 BoundaryUs)
{
    if(BoundaryUs<=LidarSurfaceBoundaryUs)return;LidarSurfaceBoundaryUs=BoundaryUs;
    bool Changed=bLidarSurfacesPending;
    if(bLidarSurfacesPending){LidarSurfaces=MoveTemp(PendingLidarSurfaces);PendingLidarSurfaces.Reset();bLidarSurfacesPending=false;}
    for(auto It=LidarSurfaces.CreateIterator();It;++It)if(!It.Value().Actor.IsValid()){It.RemoveCurrent();Changed=true;}
    if(!Changed)return;
    LidarSurfaceSnapshot.Reset();for(const auto& Entry:LidarSurfaces)LidarSurfaceSnapshot.Add(Entry.Value);
    LidarSurfaceSnapshot.Sort([](const auto& A,const auto& B){return A.Configuration.SourceId<B.Configuration.SourceId;});
}
TArray<FSensorLidarSurfaceConfiguration> USensorWorldSubsystem::EnumerateLidarSurfaces() const
{
    TArray<FSensorLidarSurfaceConfiguration> Result;
    for(const auto& Surface:LidarSurfaceSnapshot)if(Surface.Actor.IsValid())Result.Add(Surface.Configuration);
    return Result;
}
