#pragma once
#include "Components/ActorComponent.h"
#include "SensorThermalTypes.h"
#include "ThermalSurfaceComponent.generated.h"

/** Authored Kelvin properties, independent of ordinary visual materials. No Tick. */
UCLASS(Blueprintable,ClassGroup=(Xovium),meta=(BlueprintSpawnableComponent))
class XOVIUMSENSORCORE_API UThermalSurfaceComponent : public UActorComponent
{
    GENERATED_BODY()
public:
    UThermalSurfaceComponent();
    UPROPERTY(EditAnywhere,BlueprintReadOnly,Category="Sensor|Thermal") FThermalSurfaceConfiguration Configuration;
    UPROPERTY(BlueprintReadOnly,Category="Sensor|Thermal") FString Diagnostic;
    UFUNCTION(BlueprintCallable,Category="Sensor|Thermal") bool ConfigureSurface(const FThermalSurfaceConfiguration& NewConfiguration);
    UFUNCTION(BlueprintCallable,Category="Sensor|Thermal") bool ApplySurface();
    UFUNCTION(BlueprintPure,Category="Sensor|Thermal") FString GetSourceId() const {return ActiveId;}
    virtual void OnRegister() override;
    virtual void OnUnregister() override;
    virtual void BeginPlay() override;
private:
    FString GeneratedId,ActiveId;
};
