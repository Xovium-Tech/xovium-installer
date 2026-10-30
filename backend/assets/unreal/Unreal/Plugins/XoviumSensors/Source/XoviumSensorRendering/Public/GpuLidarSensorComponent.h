#pragma once
#include "StandardSensorComponents.h"
#include "GpuLidarSensorComponent.generated.h"
class USceneCaptureComponent2D;
class UTextureRenderTarget2D;
class UMaterialInterface;
class UMaterialInstanceDynamic;
struct FSensorGpuLidarCapture;

/** Native rendered range/reflectivity scans, sharing the typed LiDAR bus. No Tick. */
UCLASS(Blueprintable,ClassGroup=(Xovium),meta=(BlueprintSpawnableComponent))
class XOVIUMSENSORRENDERING_API UGpuLidarSensorComponent : public ULidarSensorComponent
{
    GENERATED_BODY()
public:
    virtual bool SupportsKind(ESimSensorKind Kind) const override {return Kind==ESimSensorKind::GpuLidar;}
    virtual void OnSampleSensor_Implementation(const FSensorPhysicsState& State) override;
    /** Raw radial metre ranges and already decoded reflectivity in scan order.
     * Noise consumes a draw for every ray, including invalid returns, as Gazebo GPU LiDAR does.
     */
    UFUNCTION(BlueprintCallable,Category="Sensor|GPU Lidar") bool BuildGpuLidarMeasurement(const FSensorPhysicsState& CaptureState,const TArray<float>& RawRanges,const TArray<float>& Intensities,FLidarMeasurement& Measurement,bool bApplyNoise=true);
protected:
    virtual void PreparePhysicsState(const FSensorPhysicsState& State) override;
    virtual void DeliverPendingCapture(const FSensorPhysicsState& State) override;
    virtual bool HasPendingCapture() const override {return Pending.IsValid();}
    virtual void ConfigurationApplied() override;
    virtual void SensorReset() override;
    virtual void ReleaseResources() override;
private:
    bool PrepareCapture(const FSensorPhysicsState& State);
    UPROPERTY() TArray<TObjectPtr<USceneCaptureComponent2D>> Captures;
    UPROPERTY() TArray<TObjectPtr<UTextureRenderTarget2D>> Targets;
    UPROPERTY() TObjectPtr<UMaterialInterface> SurfaceMaterial;
    UPROPERTY() TMap<int32,TObjectPtr<UMaterialInstanceDynamic>> SurfaceInstances;
    FSensorGpuLidarLookup Lookup;
    TSharedPtr<FSensorGpuLidarCapture> Pending;
    int64 SkippedCaptures=0;
    bool bRequestedShaders=false;
};
