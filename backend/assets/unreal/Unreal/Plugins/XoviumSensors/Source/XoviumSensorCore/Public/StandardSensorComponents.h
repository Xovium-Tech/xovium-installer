#pragma once
#include "SimSensorComponent.h"
#include "StandardSensorComponents.generated.h"

class UPrimitiveComponent;

UCLASS(Blueprintable, ClassGroup=(Xovium), meta=(BlueprintSpawnableComponent))
class XOVIUMSENSORCORE_API UAltimeterSensorComponent : public USimSensorComponent
{
    GENERATED_BODY()
public:
    virtual bool SupportsKind(ESimSensorKind Kind) const override { return Kind == ESimSensorKind::Altimeter; }
    UFUNCTION(BlueprintPure, Category="Sensor|Altimeter") static FAltimeterMeasurement CalculateAltimeter(const FSensorPhysicsState& State, const FSimSensorConfiguration& Config, double ReferenceM);
    virtual void OnSampleSensor_Implementation(const FSensorPhysicsState& State) override;
protected:
    virtual void PreparePhysicsState(const FSensorPhysicsState& State) override;
    virtual void SensorReset() override { bReferenceInitialized = false; }
private:
    double InitialReferenceM = 0;
    bool bReferenceInitialized = false;
};

/** Gazebo air pressure model with explicit geographic/world altitude selection. */
UCLASS(Blueprintable, ClassGroup=(Xovium), meta=(BlueprintSpawnableComponent))
class XOVIUMSENSORCORE_API UBarometerSensorComponent : public USimSensorComponent
{
    GENERATED_BODY()
public:
    virtual bool SupportsKind(ESimSensorKind Kind) const override { return Kind == ESimSensorKind::Barometer; }
    UFUNCTION(BlueprintPure, Category="Sensor|Barometer") static FBarometerMeasurement CalculateBarometer(double AltitudeM);
    UFUNCTION(BlueprintCallable, Category="Sensor|Barometer") FBarometerMeasurement ApplyBarometerNoise(FBarometerMeasurement Measurement);
    UFUNCTION(BlueprintPure, Category="Sensor|Barometer") static FBarometerMeasurement CalculateConfiguredBarometer(const FSensorPhysicsState& State, const FSimSensorConfiguration& Config);
    virtual void OnSampleSensor_Implementation(const FSensorPhysicsState& State) override;
};
UCLASS(Blueprintable, ClassGroup=(Xovium), meta=(BlueprintSpawnableComponent))
class XOVIUMSENSORCORE_API UGpsSensorComponent : public USimSensorComponent
{
    GENERATED_BODY()
public:
    virtual bool SupportsKind(ESimSensorKind Kind) const override { return Kind == ESimSensorKind::Gps; }
    UFUNCTION(BlueprintPure, Category="Sensor|GPS") static FGpsMeasurement CalculateGps(const FSensorPhysicsState& State, const FSimSensorConfiguration& Config);
    virtual void OnSampleSensor_Implementation(const FSensorPhysicsState& State) override;
    virtual bool PrepareConfiguration(const FSimSensorConfiguration& Config, TSharedPtr<FSensorPreparedResources>& Resources, FString& Error) const override;
protected:
    virtual void ApplyPreparedResources(TSharedPtr<FSensorPreparedResources> Resources) override;
    virtual void SensorReset() override;
    virtual void ReleaseResources() override;
private:
    TSharedPtr<struct FRealGpsPreparedResources> Receiver;
    bool bReceiverResetPending = false;
};
UCLASS(Blueprintable, ClassGroup=(Xovium), meta=(BlueprintSpawnableComponent))
class XOVIUMSENSORCORE_API UMagnetometerSensorComponent : public USimSensorComponent
{
    GENERATED_BODY()
public:
    virtual bool SupportsKind(ESimSensorKind Kind) const override { return Kind == ESimSensorKind::Magnetometer; }
    UFUNCTION(BlueprintPure, Category="Sensor|Magnetometer") static FMagnetometerMeasurement CalculateMagnetometer(const FSensorPhysicsState& State, const FSimSensorConfiguration& Config);
    virtual void OnSampleSensor_Implementation(const FSensorPhysicsState& State) override;
};
UCLASS(Blueprintable, ClassGroup=(Xovium), meta=(BlueprintSpawnableComponent))
class XOVIUMSENSORCORE_API UAirspeedSensorComponent : public USimSensorComponent
{
    GENERATED_BODY()
public:
    virtual bool SupportsKind(ESimSensorKind Kind) const override { return Kind == ESimSensorKind::Airspeed; }
    UFUNCTION(BlueprintCallable, Category="Sensor|Airspeed") FAirspeedMeasurement ApplyAirspeedNoise(FAirspeedMeasurement Measurement);
    UFUNCTION(BlueprintPure, Category="Sensor|Airspeed") static FAirspeedMeasurement CalculateAirspeed(const FSensorPhysicsState& State, const FSimSensorConfiguration& Config);
    virtual void OnSampleSensor_Implementation(const FSensorPhysicsState& State) override;
};
UCLASS(Blueprintable, ClassGroup=(Xovium), meta=(BlueprintSpawnableComponent))
class XOVIUMSENSORCORE_API ULidarSensorComponent : public USimSensorComponent
{
    GENERATED_BODY()
public:
    virtual bool SupportsKind(ESimSensorKind Kind) const override { return Kind == ESimSensorKind::Lidar; }
    virtual void OnSampleSensor_Implementation(const FSensorPhysicsState& State) override;
    UFUNCTION(BlueprintCallable, Category="Sensor|Lidar") bool GenerateLidarRays(TArray<FSensorLidarRay>& Rays);
    UFUNCTION(BlueprintCallable, Category="Sensor|Lidar") bool QueryLidarRays(const FSensorPhysicsState& State, TArray<FSensorLidarRayResult>& Results);
    UFUNCTION(BlueprintCallable, Category="Sensor|Lidar") bool BuildLidarMeasurement(const FSensorPhysicsState& State, const TArray<FSensorLidarRayResult>& Results, FLidarMeasurement& Measurement);
    UFUNCTION(BlueprintCallable, Category="Sensor|Lidar") bool ApplyLidarNoise(UPARAM(ref) FLidarMeasurement& Measurement);
    UFUNCTION(BlueprintPure, Category="Sensor|Lidar") static bool ReadLidarPoint(const FLidarMeasurement& Measurement, int32 Horizontal, int32 Vertical, FVector& PointFrdM, double& Intensity);
protected:
    virtual void ConfigurationApplied() override { Directions.Reset(); }
    virtual void ReleaseResources() override { Directions.Reset(); }
    bool PrepareRays();
    void RebuildLidarPoints(FLidarMeasurement& Measurement) const;
private:
    TArray<FVector> Directions;
    int32 CachedHorizontal = 0, CachedVertical = 0;
    double CachedHMin = 0, CachedHMax = 0, CachedVMin = 0, CachedVMax = 0;

};
UCLASS(Blueprintable, ClassGroup=(Xovium), meta=(BlueprintSpawnableComponent))
class XOVIUMSENSORCORE_API UContactSensorComponent : public USimSensorComponent
{
    GENERATED_BODY()
public:
    virtual bool SupportsKind(ESimSensorKind Kind) const override { return Kind == ESimSensorKind::Contact; }
    UFUNCTION(BlueprintCallable, Category="Sensor|Contact") FContactMeasurement QueryContacts(const FSensorPhysicsState& State);
    UFUNCTION(BlueprintCallable, Category="Sensor|Contact") FContactMeasurement CalculateContactMeasurement(FContactMeasurement Measurement,const FSensorPhysicsState& State);
    virtual void PreparePhysicsState(const FSensorPhysicsState& State) override;
    virtual void OnSampleSensor_Implementation(const FSensorPhysicsState& State) override;
protected:
    virtual void ReleaseResources() override;
private:
    TArray<TWeakObjectPtr<UPrimitiveComponent>> SelectedCollisions;
    FString BindingError;
};
