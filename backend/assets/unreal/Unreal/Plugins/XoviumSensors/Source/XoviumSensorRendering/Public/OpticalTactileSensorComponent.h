#pragma once
#include "CameraSensorComponent.h"
#include "OpticalTactileSensorComponent.generated.h"
struct FSensorGpuFrame;

/** Gazebo-compatible geometric optical tactile image; no force/deformation model. */
UCLASS(Blueprintable,ClassGroup=(Xovium),meta=(BlueprintSpawnableComponent))
class XOVIUMSENSORRENDERING_API UOpticalTactileSensorComponent : public UCameraSensorComponent
{
    GENERATED_BODY()
public:
    virtual bool SupportsKind(ESimSensorKind Kind) const override {return Kind==ESimSensorKind::OpticalTactile;}
    virtual void OnSampleSensor_Implementation(const FSensorPhysicsState& State) override;
    /** Pinhole reconstruction from forward metric depth, with pixel-centre convention. */
    UFUNCTION(BlueprintCallable,Category="Sensor|Optical Tactile") bool ReconstructDepthPoints(const TArray<double>& DepthM,TArray<FVector>& PointsFrdM) const;
    UFUNCTION(BlueprintCallable,Category="Sensor|Optical Tactile") void ApplyTactileDepthNoise(UPARAM(ref) TArray<double>& DepthM);
    /** Explicit organized cloud input also supports existing external camera integrations. */
    UFUNCTION(BlueprintCallable,Category="Sensor|Optical Tactile") bool CalculateOpticalTactile(const TArray<FVector>& PointsFrdM,int64 CaptureTimeUs,FOpticalTactileMeasurement& Measurement) const;
protected:
    virtual void PreparePhysicsState(const FSensorPhysicsState& State) override;
    virtual void ConfigurationApplied() override;
    virtual void SensorReset() override;
    virtual void ReleaseResources() override;
private:
    TSharedPtr<FSensorGpuFrame,ESPMode::ThreadSafe> Pending;
    int64 SkippedCaptures=0;
};
