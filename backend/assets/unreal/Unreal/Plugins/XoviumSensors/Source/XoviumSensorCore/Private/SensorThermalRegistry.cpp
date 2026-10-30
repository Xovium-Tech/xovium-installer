#include "SensorWorldSubsystem.h"
#include "Components/PrimitiveComponent.h"
#include "GameFramework/Actor.h"

bool USensorWorldSubsystem::SetThermalSurface(AActor* Actor,const FThermalSurfaceConfiguration& C)
{
    check(IsInGameThread());
    auto Reject=[&](const TCHAR* Error){ThermalSurfaceError=Error;return false;};
    if(!IsValid(Actor)||Actor->GetWorld()!=GetWorld())return Reject(TEXT("Thermal surface actor must belong to this world."));
    if(!C.Validate(ThermalSurfaceError))return false;
    const auto& Projected=bThermalSurfacesPending?PendingThermalSurfaces:ThermalSurfaces;
    if(const auto* Existing=Projected.Find(C.SourceId);Existing&&Existing->Actor.IsValid()&&Existing->Actor.Get()!=Actor)
        return Reject(TEXT("Thermal source ID already belongs to another actor."));
    FSensorThermalSurface Surface;Surface.Actor=Actor;Surface.Configuration=C;
    TInlineComponentArray<UPrimitiveComponent*> Components;Actor->GetComponents(Components);TSet<FName> Matched;
    for(auto* Component:Components)
    {
        bool Selected=C.ComponentSelectors.IsEmpty();
        for(auto Selector:C.ComponentSelectors)if(Component->GetFName()==Selector||Component->ComponentHasTag(Selector)){Selected=true;Matched.Add(Selector);}
        if(Selected)Surface.Components.Add(Component);
    }
    if(Surface.Components.IsEmpty())return Reject(TEXT("Thermal surface selector matched no primitive components."));
    for(auto Selector:C.ComponentSelectors)if(!Matched.Contains(Selector))return Reject(TEXT("Every thermal selector must match a component name or tag."));
    for(const auto& Other:Projected)if(Other.Key!=C.SourceId&&Other.Value.Actor.IsValid())
        for(const auto& Component:Surface.Components)if(Other.Value.Components.Contains(Component))
            return Reject(TEXT("A primitive cannot belong to two thermal surfaces, including disabled surfaces."));
    // Commit only after the complete edit has passed validation.
    if(!bThermalSurfacesPending)PendingThermalSurfaces=ThermalSurfaces;
    PendingThermalSurfaces.Add(C.SourceId,MoveTemp(Surface));bThermalSurfacesPending=true;ThermalSurfaceError.Reset();return true;
}
bool USensorWorldSubsystem::RemoveThermalSurface(const FString& Id,AActor* ExpectedActor)
{
    check(IsInGameThread());const auto& Projected=bThermalSurfacesPending?PendingThermalSurfaces:ThermalSurfaces;
    const auto* Surface=Projected.Find(Id);
    if(!Surface||(ExpectedActor&&Surface->Actor.Get()!=ExpectedActor)){ThermalSurfaceError=TEXT("Thermal surface is absent or belongs to another actor.");return false;}
    if(!bThermalSurfacesPending)PendingThermalSurfaces=ThermalSurfaces;
    PendingThermalSurfaces.Remove(Id);bThermalSurfacesPending=true;ThermalSurfaceError.Reset();return true;
}
void USensorWorldSubsystem::ApplyThermalSurfaces(int64 BoundaryUs)
{
    if(BoundaryUs<=ThermalSurfaceBoundaryUs)return;ThermalSurfaceBoundaryUs=BoundaryUs;
    bool Changed=bThermalSurfacesPending;
    if(bThermalSurfacesPending){ThermalSurfaces=MoveTemp(PendingThermalSurfaces);PendingThermalSurfaces.Reset();bThermalSurfacesPending=false;}
    for(auto It=ThermalSurfaces.CreateIterator();It;++It)if(!It.Value().Actor.IsValid()){It.RemoveCurrent();Changed=true;}
    if(!Changed)return;
    ThermalSurfaceSnapshot.Reset();for(const auto& Entry:ThermalSurfaces)ThermalSurfaceSnapshot.Add(Entry.Value);
    ThermalSurfaceSnapshot.Sort([](const auto& A,const auto& B){return A.Configuration.SourceId<B.Configuration.SourceId;});
}
TArray<FThermalSurfaceConfiguration> USensorWorldSubsystem::EnumerateThermalSurfaces() const
{
    TArray<FThermalSurfaceConfiguration> Result;
    for(const auto& Surface:ThermalSurfaceSnapshot)if(Surface.Actor.IsValid())Result.Add(Surface.Configuration);
    return Result;
}
