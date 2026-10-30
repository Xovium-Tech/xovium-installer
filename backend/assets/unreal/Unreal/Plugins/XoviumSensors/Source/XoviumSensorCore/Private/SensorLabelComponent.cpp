#include "SensorLabelComponent.h"
#include "SensorWorldSubsystem.h"
#include "Engine/World.h"
USensorLabelComponent::USensorLabelComponent(){PrimaryComponentTick.bCanEverTick=false;}
void USensorLabelComponent::OnRegister(){Super::OnRegister();if(GetWorld()&&GetWorld()->IsGameWorld())ApplyLabel();}
void USensorLabelComponent::BeginPlay(){Super::BeginPlay();ApplyLabel();}
void USensorLabelComponent::OnUnregister()
{
    if(GetWorld()&&!ActiveKey.IsEmpty())if(auto* World=GetWorld()->GetSubsystem<USensorWorldSubsystem>())World->RemoveVisualLabel(ActiveKey,GetOwner());
    ActiveKey.Reset();Super::OnUnregister();
}
bool USensorLabelComponent::ApplyLabel(){return ConfigureLabel(Configuration);}
bool USensorLabelComponent::ConfigureLabel(const FSensorLabelConfiguration& NewConfiguration)
{
    if(!GetWorld()||!GetOwner()){Diagnostic=TEXT("A visual label needs a world and an owning actor.");return false;}
    auto* World=GetWorld()->GetSubsystem<USensorWorldSubsystem>();if(!World)return false;
    auto Prepared=NewConfiguration;
    if(Prepared.ObjectKey.IsEmpty()){if(GeneratedKey.IsEmpty())GeneratedKey=FGuid::NewGuid().ToString(EGuidFormats::DigitsWithHyphensLower);Prepared.ObjectKey=GeneratedKey;}
    if(!ActiveKey.IsEmpty()&&ActiveKey!=Prepared.ObjectKey){Diagnostic=TEXT("Object keys are immutable while registered; unregister the label before changing its identity.");return false;}
    if(!World->SetVisualLabel(GetOwner(),Prepared)){Diagnostic=World->AnnotationError;return false;}
    ActiveKey=Prepared.ObjectKey;Configuration=NewConfiguration;Diagnostic.Reset();return true;
}
