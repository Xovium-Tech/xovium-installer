#pragma once
#include "CameraSensorComponent.h"
#include "OpticalFlowSensorComponent.generated.h"
struct FOpticalFlowSensorState;

/** Image-derived FAST/Lucas-Kanade optical flow. Native capture and external
 * Blueprint Mono8 inputs share one bounded tracker and typed publication API. */
UCLASS(Blueprintable,ClassGroup=(Xovium),meta=(BlueprintSpawnableComponent))
class XOVIUMSENSORRENDERING_API UOpticalFlowSensorComponent : public UCameraSensorComponent
{
    GENERATED_BODY()
public:
    virtual bool SupportsKind(ESimSensorKind Kind) const override{return Kind==ESimSensorKind::OpticalFlow;}
    virtual void OnSampleSensor_Implementation(const FSensorPhysicsState& State) override;
    /** Call at the capture boundary, before asynchronous image delivery. */
    UFUNCTION(BlueprintPure,Category="Sensor|Optical Flow") FOpticalFlowCaptureInfo GetOpticalFlowCaptureInfo(const FSensorPhysicsState& State) const;
    /** Returns true only when a full output interval is ready. The first image
     * initializes history. Publish the returned measurement inside OnSampleSensor. */
    UFUNCTION(BlueprintCallable,Category="Sensor|Optical Flow") bool ProcessMonoFrame(const TArray<uint8>& Mono8,const FOpticalFlowCaptureInfo& CaptureInfo,FOpticalFlowMeasurement& Measurement);
protected:
    virtual void PreparePhysicsState(const FSensorPhysicsState& State) override;
    virtual void DeliverPendingCapture(const FSensorPhysicsState& State) override;
    virtual bool HasPendingCapture() const override;
    virtual void SensorReset() override;
    virtual void ConfigurationApplied() override;
    virtual void ReleaseResources() override;
private:
    void ResetTracking();
    bool EnsureTracker();
    TSharedPtr<FOpticalFlowSensorState> Flow;
    TSharedPtr<FSensorGpuFrame,ESPMode::ThreadSafe> PendingFlow;
    FOpticalFlowCaptureInfo PendingInfo;
    FVector CumulativeGyro=FVector::ZeroVector;
    int64 GyroTimeUs=-1,SkippedCaptures=0;
};
