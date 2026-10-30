#pragma once
#include "SimSensorComponent.h"
#include "EnvironmentalSensorComponent.generated.h"

UCLASS(Blueprintable,ClassGroup=(Xovium),meta=(BlueprintSpawnableComponent))
class XOVIUMSENSORCORE_API UEnvironmentalSensorComponent : public USimSensorComponent
{
    GENERATED_BODY()
public:
    virtual bool SupportsKind(ESimSensorKind Kind) const override {return Kind==ESimSensorKind::Environmental;}
    virtual bool PrepareConfiguration(const FSimSensorConfiguration& Config,TSharedPtr<FSensorPreparedResources>& Resources,FString& Error) const override;
    virtual void OnSampleSensor_Implementation(const FSensorPhysicsState& State) override;
    /** Reads once per timestamp; repeated calls return the same pre-noise field frame. */
    UFUNCTION(BlueprintCallable,Category="Sensor|Environment") bool BuildEnvironmentalFrame(const FSensorPhysicsState& State,FEnvironmentalMeasurement& Measurement);
    UFUNCTION(BlueprintCallable,Category="Sensor|Environment") FEnvironmentalMeasurement ApplyEnvironmentalNoise(FEnvironmentalMeasurement Measurement);
    UFUNCTION(BlueprintPure,Category="Sensor|Environment") static bool CalculateEnvironmentalVector(FVector RawValue,FVector SensorVelocityNedMps,FQuat SensorFrdToNed,EEnvironmentalVectorBasis Basis,double HeadingRad,EEnvironmentalTransform Transform,FVector& Value);
protected:
    virtual void PreparePhysicsState(const FSensorPhysicsState& State) override;
    virtual void ApplyPreparedResources(TSharedPtr<FSensorPreparedResources> Resources) override;
    virtual void SensorReset() override;
    virtual void ReleaseResources() override;
private:
    TSharedPtr<const FCompiledSensorEnvironmentalDataset> OwnedDataset,BoundDataset;
    FEnvironmentalConfiguration BoundConfiguration;
    TSharedPtr<const FCompiledSensorScalarField> Fields[3];
    FSensorScalarFieldSession Sessions[3];
    bool bRebind=true,bReady=false,bLastLookupSucceeded=false;
    int64 LastLookupUs=-1;
    FString Units,BindingError,LookupError;
    FEnvironmentalMeasurement CachedFrame;
};
