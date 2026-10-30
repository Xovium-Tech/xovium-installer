#pragma once
#include "SimSensorComponent.h"
#include "ImuSensorComponent.generated.h"

UCLASS(Blueprintable, ClassGroup=(Xovium), meta=(BlueprintSpawnableComponent))
class XOVIUMSENSORCORE_API UImuSensorComponent : public USimSensorComponent
{
    GENERATED_BODY()
public:
    virtual void OnSampleSensor_Implementation(const FSensorPhysicsState& State) override;
    UFUNCTION(BlueprintPure, Category="Sensor|IMU")
    static FImuMeasurement CalculateImuMeasurement(const FSensorPhysicsState& State, const FSimSensorConfiguration& Config);
    /** Uses captured startup/reset reference and active settings; preferred Blueprint sampling node. */
    UFUNCTION(BlueprintPure, Category="Sensor|IMU") FImuMeasurement CalculateConfiguredImuMeasurement(const FSensorPhysicsState& State) const;
    UFUNCTION(BlueprintPure, Category="Sensor|IMU") FQuat GetOrientationReferenceToNed() const;
    UFUNCTION(BlueprintPure, Category="Sensor|IMU")
    static FImuMeasurement ApplyBias(FImuMeasurement Measurement, FVector AccelBias, FVector GyroBias);
    UFUNCTION(BlueprintCallable, Category="Sensor|IMU")
    FImuMeasurement ApplyGaussianNoise(FImuMeasurement Measurement);
protected:
    virtual void PreparePhysicsState(const FSensorPhysicsState& State) override;
    virtual void SensorReset() override { bReferenceInitialized = false; }
private:
    FQuat InitialSensorToNed = FQuat::Identity;
    bool bReferenceInitialized = false;
};
