#pragma once
#include "Engine/DataAsset.h"
#include "SensorTypes.h"
#include "SensorDefinition.generated.h"

class USimSensorComponent;
UCLASS(BlueprintType)
class XOVIUMSENSORCORE_API USensorDefinition : public UPrimaryDataAsset
{
    GENERATED_BODY()
public:
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Sensor") FString DisplayName = TEXT("Generic IMU");
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Sensor") FString Description = TEXT("Rigid-body IMU with configurable bias and white noise; simulation only.");
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Sensor") FName MeasurementType = TEXT("imu");
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Sensor") FString Version = TEXT("1");
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Sensor") TSubclassOf<USimSensorComponent> SensorClass;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Sensor") FSimSensorConfiguration Defaults;
};
