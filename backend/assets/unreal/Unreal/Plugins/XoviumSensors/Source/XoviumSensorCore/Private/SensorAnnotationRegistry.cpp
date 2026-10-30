#include "SensorWorldSubsystem.h"
#include "Components/PrimitiveComponent.h"
#include "GameFramework/Actor.h"

bool USensorWorldSubsystem::SetVisualLabel(AActor* Actor,const FSensorLabelConfiguration& C)
{
    check(IsInGameThread());
    auto Reject=[&](const TCHAR* Message){AnnotationError=Message;return false;};
    if(!IsValid(Actor)||Actor->GetWorld()!=GetWorld())return Reject(TEXT("Visual label actor must belong to this world."));
    if(C.ObjectKey.IsEmpty()||C.ObjectKey.Len()>256||C.ClassId<0||C.ClassId>255||C.InstanceId<0||C.InstanceId>65535)return Reject(TEXT("Labels need a nonempty key (at most 256 characters), class 0-255 and instance 0-65535 (0 allocates)."));
    const auto& Projected=bVisualLabelsPending?PendingVisualLabels:VisualLabels;
    if(const auto* Existing=Projected.Find(C.ObjectKey);Existing&&Existing->Actor.IsValid()&&Existing->Actor.Get()!=Actor)return Reject(TEXT("Visual object key already belongs to another actor."));
    FSensorLabeledObject Object;Object.Actor=Actor;TInlineComponentArray<UPrimitiveComponent*> Components;Actor->GetComponents(Components);
    TSet<FName> Matched;
    for(auto* Component:Components)
    {
        bool Selected=C.ComponentSelectors.IsEmpty();
        for(auto Selector:C.ComponentSelectors)if(Component->GetFName()==Selector||Component->ComponentHasTag(Selector)){Selected=true;Matched.Add(Selector);}
        if(Selected)Object.Components.Add(Component);
    }
    if(Object.Components.IsEmpty())return Reject(TEXT("Visual label selector matched no primitive components."));
    for(auto Selector:C.ComponentSelectors)if(!Matched.Contains(Selector))return Reject(TEXT("Every visual component selector must match an existing component name or tag."));
    for(const auto& Other:Projected)if(Other.Key!=C.ObjectKey&&Other.Value.Actor.IsValid())for(const auto& Component:Object.Components)if(Other.Value.Components.Contains(Component))return Reject(TEXT("A visual primitive cannot belong to two labeled objects."));
    const auto* Previous=VisualAllocations.Find(C.ObjectKey);
    int32 Instance=C.InstanceId;
    if(!Instance&&Previous&&Previous->ClassId==C.ClassId)Instance=Previous->InstanceId;
    if(!Instance)for(Instance=1;Instance<=65535;++Instance){const auto* Key=ReservedVisualInstances.Find((uint32(C.ClassId)<<16)|Instance);if(!Key||*Key==C.ObjectKey)break;}
    if(Instance>65535)return Reject(TEXT("This semantic class exhausted its 16-bit instance identities."));
    const uint32 Pair=(uint32(C.ClassId)<<16)|Instance;
    if(const auto* Key=ReservedVisualInstances.Find(Pair);Key&&*Key!=C.ObjectKey)return Reject(TEXT("That instance ID is already reserved by another object in this class."));
    if(!Previous&&NextVisualCaptureToken>0xffffff)return Reject(TEXT("The world exhausted its 24-bit capture tokens."));
    Object.Identity.ObjectKey=C.ObjectKey;Object.Identity.ClassId=C.ClassId;Object.Identity.InstanceId=Instance;Object.Identity.CaptureToken=Previous?Previous->CaptureToken:NextVisualCaptureToken;
    // Commit reservations only after all checks. Retain them after removal so a
    // surviving object's identity never changes when another object disappears.
    if(!Previous)++NextVisualCaptureToken;
    VisualAllocations.Add(C.ObjectKey,Object.Identity);ReservedVisualInstances.Add(Pair,C.ObjectKey);
    if(!bVisualLabelsPending)PendingVisualLabels=VisualLabels;
    PendingVisualLabels.Add(C.ObjectKey,MoveTemp(Object));bVisualLabelsPending=true;AnnotationError.Reset();return true;
}
bool USensorWorldSubsystem::RemoveVisualLabel(const FString& Key,AActor* ExpectedActor)
{
    check(IsInGameThread());const auto& Projected=bVisualLabelsPending?PendingVisualLabels:VisualLabels;const auto* Object=Projected.Find(Key);
    if(!Object||(ExpectedActor&&Object->Actor.Get()!=ExpectedActor)){AnnotationError=TEXT("Visual object is absent or belongs to another actor.");return false;}
    if(!bVisualLabelsPending)PendingVisualLabels=VisualLabels;PendingVisualLabels.Remove(Key);bVisualLabelsPending=true;AnnotationError.Reset();return true;
}
void USensorWorldSubsystem::ApplyVisualLabels(int64 BoundaryUs)
{
    if(BoundaryUs<=VisualLabelBoundaryUs)return;VisualLabelBoundaryUs=BoundaryUs;
    bool Changed=bVisualLabelsPending;
    if(bVisualLabelsPending){VisualLabels=MoveTemp(PendingVisualLabels);PendingVisualLabels.Reset();bVisualLabelsPending=false;}
    for(auto It=VisualLabels.CreateIterator();It;++It)if(!It.Value().Actor.IsValid()){It.RemoveCurrent();Changed=true;}
    // A single shared snapshot, including actors/components, is used by every
    // camera sampling this boundary. Capture never assigns or renumbers labels.
    if(!Changed)return;
    VisualLabelSnapshot.Reset();for(const auto& Entry:VisualLabels)VisualLabelSnapshot.Add(Entry.Value);
    VisualLabelSnapshot.Sort([](const auto& A,const auto& B){return A.Identity.CaptureToken<B.Identity.CaptureToken;});
}
TArray<FSensorObjectIdentity> USensorWorldSubsystem::EnumerateVisualLabels() const
{
    TArray<FSensorObjectIdentity> Result;for(const auto& Object:VisualLabelSnapshot)if(Object.Actor.IsValid())Result.Add(Object.Identity);return Result;
}
