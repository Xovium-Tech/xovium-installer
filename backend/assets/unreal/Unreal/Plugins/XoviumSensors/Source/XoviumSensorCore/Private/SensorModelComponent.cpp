#include "SensorModelComponent.h"
#include "SensorWorldSubsystem.h"
#include "Engine/World.h"
USensorModelComponent::USensorModelComponent(){PrimaryComponentTick.bCanEverTick=false;}
void USensorModelComponent::OnRegister(){Super::OnRegister();if(GetWorld()&&GetWorld()->IsGameWorld())ApplyModel();}
void USensorModelComponent::BeginPlay(){Super::BeginPlay();ApplyModel();}
void USensorModelComponent::OnUnregister()
{
    if(bApplied&&GetWorld())if(auto* Bus=GetWorld()->GetSubsystem<USensorWorldSubsystem>())Bus->RemoveLogicalModel(GetOwner());
    bApplied=false;Super::OnUnregister();
}
bool USensorModelComponent::ApplyModel(){return ConfigureModel(Configuration);}
bool USensorModelComponent::ConfigureModel(const FSensorModelConfiguration& C)
{
    auto* Bus=GetWorld()?GetWorld()->GetSubsystem<USensorWorldSubsystem>():nullptr;
    if(!Bus||!GetOwner()){Diagnostic=TEXT("A sensor model requires a world and owning actor.");return false;}
    if(!Bus->SetLogicalModel(GetOwner(),C)){Diagnostic=Bus->LogicalModelError;return false;}
    Configuration=C;bApplied=true;Diagnostic.Reset();return true;
}
