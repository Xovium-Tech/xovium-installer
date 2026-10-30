#pragma once
#include "Components/ActorComponent.h"
#include "LogicalCameraTypes.h"
#include "SensorModelComponent.generated.h"

/** Declare a model without geometry, assign a persistent ID/name, or opt an actor out of logical detection. */
UCLASS(Blueprintable,ClassGroup=(Xovium),meta=(BlueprintSpawnableComponent))
class XOVIUMSENSORCORE_API USensorModelComponent : public UActorComponent
{
    GENERATED_BODY()
public:
    USensorModelComponent();
    UPROPERTY(EditAnywhere,BlueprintReadOnly,Category="Sensor|Model") FSensorModelConfiguration Configuration;
    UPROPERTY(BlueprintReadOnly,Category="Sensor|Model") FString Diagnostic;
    UFUNCTION(BlueprintCallable,Category="Sensor|Model") bool ConfigureModel(const FSensorModelConfiguration& NewConfiguration);
    UFUNCTION(BlueprintCallable,Category="Sensor|Model") bool ApplyModel();
    virtual void OnRegister() override;
    virtual void OnUnregister() override;
    virtual void BeginPlay() override;
private:
    bool bApplied=false;
};
