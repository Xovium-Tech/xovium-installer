#pragma once
#include "Components/ActorComponent.h"
#include "SensorGpuLidarTypes.h"
#include "LidarSurfaceComponent.generated.h"

/** Shared camera/GPU-LiDAR visibility and laser reflectivity. No Tick.
 * The existing public class and surface registry are retained for compatibility. */
UCLASS(Blueprintable,ClassGroup=(Xovium),meta=(BlueprintSpawnableComponent,DisplayName="Sensor Surface (Camera and LiDAR)"))
class XOVIUMSENSORCORE_API ULidarSurfaceComponent : public UActorComponent
{
    GENERATED_BODY()
public:
    ULidarSurfaceComponent();
    UPROPERTY(EditAnywhere,BlueprintReadOnly,Category="Sensor|Lidar") FSensorLidarSurfaceConfiguration Configuration;
    UPROPERTY(BlueprintReadOnly,Category="Sensor|Lidar") FString Diagnostic;
    UFUNCTION(BlueprintCallable,Category="Sensor|Lidar") bool ConfigureSurface(const FSensorLidarSurfaceConfiguration& NewConfiguration);
    UFUNCTION(BlueprintCallable,Category="Sensor|Lidar") bool ApplySurface();
    UFUNCTION(BlueprintPure,Category="Sensor|Lidar") FString GetSourceId() const {return ActiveId;}
    virtual void OnRegister() override;
    virtual void OnUnregister() override;
    virtual void BeginPlay() override;
private:
    FString GeneratedId,ActiveId;
};
