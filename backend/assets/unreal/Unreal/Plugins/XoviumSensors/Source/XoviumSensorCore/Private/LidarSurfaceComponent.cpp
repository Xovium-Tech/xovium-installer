#include "LidarSurfaceComponent.h"
#include "SensorWorldSubsystem.h"
#include "Engine/World.h"
ULidarSurfaceComponent::ULidarSurfaceComponent(){PrimaryComponentTick.bCanEverTick=false;}
void ULidarSurfaceComponent::OnRegister(){Super::OnRegister();if(GetWorld()&&GetWorld()->IsGameWorld())ApplySurface();}
void ULidarSurfaceComponent::BeginPlay(){Super::BeginPlay();ApplySurface();}
void ULidarSurfaceComponent::OnUnregister()
{
    if(GetWorld()&&!ActiveId.IsEmpty())if(auto* World=GetWorld()->GetSubsystem<USensorWorldSubsystem>())World->RemoveLidarSurface(ActiveId,GetOwner());
    ActiveId.Reset();Super::OnUnregister();
}
bool ULidarSurfaceComponent::ApplySurface(){return ConfigureSurface(Configuration);}
bool ULidarSurfaceComponent::ConfigureSurface(const FSensorLidarSurfaceConfiguration& NewConfiguration)
{
    if(!GetWorld()||!GetOwner()){Diagnostic=TEXT("A lidar surface needs a world and an owning actor.");return false;}
    auto* World=GetWorld()->GetSubsystem<USensorWorldSubsystem>();if(!World)return false;
    auto Prepared=NewConfiguration;
    if(Prepared.SourceId.IsEmpty()){if(GeneratedId.IsEmpty())GeneratedId=FGuid::NewGuid().ToString(EGuidFormats::DigitsWithHyphensLower);Prepared.SourceId=GeneratedId;}
    if(!ActiveId.IsEmpty()&&ActiveId!=Prepared.SourceId){Diagnostic=TEXT("Lidar source IDs are immutable while registered; unregister before changing identity.");return false;}
    if(!World->SetLidarSurface(GetOwner(),Prepared)){Diagnostic=World->LidarSurfaceError;return false;}
    ActiveId=Prepared.SourceId;Configuration=NewConfiguration;Diagnostic.Reset();return true;
}
