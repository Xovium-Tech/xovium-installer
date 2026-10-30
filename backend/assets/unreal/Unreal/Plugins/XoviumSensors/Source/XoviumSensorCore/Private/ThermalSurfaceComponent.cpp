#include "ThermalSurfaceComponent.h"
#include "SensorWorldSubsystem.h"
#include "Engine/World.h"
UThermalSurfaceComponent::UThermalSurfaceComponent(){PrimaryComponentTick.bCanEverTick=false;}
void UThermalSurfaceComponent::OnRegister(){Super::OnRegister();if(GetWorld()&&GetWorld()->IsGameWorld())ApplySurface();}
void UThermalSurfaceComponent::BeginPlay(){Super::BeginPlay();ApplySurface();}
void UThermalSurfaceComponent::OnUnregister()
{
    if(GetWorld()&&!ActiveId.IsEmpty())if(auto* World=GetWorld()->GetSubsystem<USensorWorldSubsystem>())World->RemoveThermalSurface(ActiveId,GetOwner());
    ActiveId.Reset();Super::OnUnregister();
}
bool UThermalSurfaceComponent::ApplySurface(){return ConfigureSurface(Configuration);}
bool UThermalSurfaceComponent::ConfigureSurface(const FThermalSurfaceConfiguration& NewConfiguration)
{
    if(!GetWorld()||!GetOwner()){Diagnostic=TEXT("A thermal surface needs a world and an owning actor.");return false;}
    auto* World=GetWorld()->GetSubsystem<USensorWorldSubsystem>();if(!World)return false;
    auto Prepared=NewConfiguration;
    if(Prepared.SourceId.IsEmpty()){if(GeneratedId.IsEmpty())GeneratedId=FGuid::NewGuid().ToString(EGuidFormats::DigitsWithHyphensLower);Prepared.SourceId=GeneratedId;}
    if(!ActiveId.IsEmpty()&&ActiveId!=Prepared.SourceId){Diagnostic=TEXT("Thermal source IDs are immutable while registered; unregister before changing identity.");return false;}
    if(!World->SetThermalSurface(GetOwner(),Prepared)){Diagnostic=World->ThermalSurfaceError;return false;}
    ActiveId=Prepared.SourceId;Configuration=NewConfiguration;Diagnostic.Reset();return true;
}
