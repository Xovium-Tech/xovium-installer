#pragma once
#include "CameraSensorComponent.h"
#include "SegmentationSensorComponent.generated.h"
struct FSensorSegmentationCapture;

/** Exact semantic/panoptic RGB8 masks, captured independently of normal scene color. */
UCLASS(Blueprintable,ClassGroup=(Xovium),meta=(BlueprintSpawnableComponent))
class XOVIUMSENSORRENDERING_API USegmentationSensorComponent : public UCameraSensorComponent
{
    GENERATED_BODY()
public:
    virtual bool SupportsKind(ESimSensorKind Kind) const override {return Kind==ESimSensorKind::SegmentationCamera;}
    virtual void OnSampleSensor_Implementation(const FSensorPhysicsState& State) override;
    /** Tokens are row-major world registry capture tokens; zero means background. */
    UFUNCTION(BlueprintCallable,Category="Sensor|Segmentation") bool BuildSegmentationFrame(const TArray<int32>& Tokens,const TArray<FSensorObjectIdentity>& Objects,int64 CaptureTimeUs,FSegmentationMeasurement& Measurement) const;
    UFUNCTION(BlueprintPure,Category="Sensor|Segmentation") static bool ReadSegmentationLabel(const FSegmentationMeasurement& Measurement,int32 X,int32 Y,int32& ClassId,int32& InstanceId){return Measurement.ReadLabel(X,Y,ClassId,InstanceId);}
protected:
    virtual void DeliverPendingCapture(const FSensorPhysicsState& State) override;
    virtual bool HasPendingCapture() const override {return Pending.IsValid();}
    virtual void PreparePhysicsState(const FSensorPhysicsState& State) override;
    virtual void SensorReset() override;
    virtual void ConfigurationApplied() override;
    virtual void ReleaseResources() override;
private:
    TSharedPtr<FSensorSegmentationCapture> Pending;
    int64 SkippedCaptures=0;
};
