#pragma once
#include "Components/ActorComponent.h"
#include "SensorAnnotationTypes.h"
#include "SensorLabelComponent.generated.h"

/** Assign a semantic class and stable instance to existing visual primitives. No Tick. */
UCLASS(Blueprintable,ClassGroup=(Xovium),meta=(BlueprintSpawnableComponent))
class XOVIUMSENSORCORE_API USensorLabelComponent : public UActorComponent
{
    GENERATED_BODY()
public:
    USensorLabelComponent();
    UPROPERTY(EditAnywhere,BlueprintReadOnly,Category="Sensor|Labels") FSensorLabelConfiguration Configuration;
    UPROPERTY(BlueprintReadOnly,Category="Sensor|Labels") FString Diagnostic;
    UFUNCTION(BlueprintCallable,Category="Sensor|Labels") bool ConfigureLabel(const FSensorLabelConfiguration& NewConfiguration);
    UFUNCTION(BlueprintCallable,Category="Sensor|Labels") bool ApplyLabel();
    UFUNCTION(BlueprintPure,Category="Sensor|Labels") FString GetObjectKey() const {return ActiveKey;}
    virtual void OnRegister() override;
    virtual void OnUnregister() override;
    virtual void BeginPlay() override;
private:
    FString GeneratedKey,ActiveKey;
};
