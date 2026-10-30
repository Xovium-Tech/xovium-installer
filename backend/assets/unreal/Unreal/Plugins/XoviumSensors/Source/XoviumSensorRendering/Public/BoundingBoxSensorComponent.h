#pragma once
#include "CameraSensorComponent.h"
#include "BoundingBoxSensorComponent.generated.h"
struct FSensorBoundingBoxCapture;
struct FSensorBoxMeshCache;

/** Visibility-tested boxes and an optional synchronized RGB annotation image. */
UCLASS(Blueprintable,ClassGroup=(Xovium),meta=(BlueprintSpawnableComponent))
class XOVIUMSENSORRENDERING_API UBoundingBoxSensorComponent : public UCameraSensorComponent
{
    GENERATED_BODY()
public:
    virtual bool SupportsKind(ESimSensorKind Kind) const override{return Kind==ESimSensorKind::BoundingBoxCamera;}
    virtual void OnSampleSensor_Implementation(const FSensorPhysicsState& State) override;
    /** Custom geometry providers use the same validated calculations as native captures. */
    UFUNCTION(BlueprintCallable,Category="Sensor|Bounding Boxes") bool BuildBoundingBoxFrame(const TArray<int32>& Tokens,const TArray<FSensorBoxGeometry>& Geometry,int64 CaptureTimeUs,FBoundingBoxMeasurement& Measurement,FString& Error) const;
    UFUNCTION(BlueprintCallable,Category="Sensor|Bounding Boxes") bool AnnotateBoundingBoxImage(UPARAM(ref) FBoundingBoxMeasurement& Measurement) const;
    /** Call after editing vertex buffers in place; ordinary mesh replacement is detected automatically. */
    UFUNCTION(BlueprintCallable,Category="Sensor|Bounding Boxes") void InvalidateGeometryCache();
protected:
    virtual void DeliverPendingCapture(const FSensorPhysicsState& State) override;
    virtual bool HasPendingCapture() const override {return Pending.IsValid();}
    virtual void PreparePhysicsState(const FSensorPhysicsState& State) override;
    virtual void SensorReset() override;
    virtual void ConfigurationApplied() override;
    virtual void ReleaseResources() override;
private:
    TSharedPtr<FSensorBoundingBoxCapture> Pending;
    TSharedPtr<FSensorBoxMeshCache> GeometryCache;
    int64 SkippedCaptures=0;
};
