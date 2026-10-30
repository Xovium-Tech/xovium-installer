#pragma once
#include "SimSensorComponent.h"
#include "DvlSensorComponent.generated.h"

UCLASS(Blueprintable, ClassGroup=(Xovium), meta=(BlueprintSpawnableComponent))
class XOVIUMSENSORCORE_API UDvlSensorComponent : public USimSensorComponent
{
    GENERATED_BODY()
public:
    virtual bool SupportsKind(ESimSensorKind Kind) const override { return Kind==ESimSensorKind::Dvl; }
    virtual bool PrepareConfiguration(const FSimSensorConfiguration& Config,TSharedPtr<FSensorPreparedResources>& Resources,FString& Error) const override;
    UFUNCTION(BlueprintPure, Category="Sensor|DVL") static FVector BeamAxisFrd(const FDvlBeamConfiguration& Beam) { return XoviumSensors::DvlBeamAxisFrd(Beam); }
    UFUNCTION(BlueprintCallable, Category="Sensor|DVL") TArray<FDvlBeamTarget> QueryDvlTargets(const FSensorPhysicsState& State);
    UFUNCTION(BlueprintCallable, Category="Sensor|DVL") FDvlMeasurement CalculateDvl(const FSensorPhysicsState& State,const TArray<FDvlBeamTarget>& Targets);
    UFUNCTION(BlueprintPure,Category="Sensor|DVL") FDvlEnvironmentalStatus GetWaterDatasetStatus() const{return WaterBinding.GetStatus();}
    /** Query the selected source in NED m/s. A valid table with unsupported axes uses zero for those axes. */
    UFUNCTION(BlueprintCallable,Category="Sensor|DVL") bool SampleWaterVelocity(const FSensorPhysicsState& State,FVector PositionNedM,FVector& VelocityNedMps,int32& FallbackAxes,FString& Error);
    virtual void OnSampleSensor_Implementation(const FSensorPhysicsState& State) override;
protected:
    virtual void ApplyPreparedResources(TSharedPtr<FSensorPreparedResources> Resources) override;
    virtual void PreparePhysicsState(const FSensorPhysicsState& State) override;
    virtual void SensorReset() override{WaterBinding.Reset();}
    virtual void ReleaseResources() override;
private:
    TArray<XoviumSensors::FDvlRay> Rays;
    TSharedPtr<const FCompiledSensorEnvironmentalDataset> OwnedWaterDataset;
    FDvlEnvironmentalBinding WaterBinding;
};
