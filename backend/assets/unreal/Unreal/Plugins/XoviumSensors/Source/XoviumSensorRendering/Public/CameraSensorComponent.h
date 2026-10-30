#pragma once
#include "SimSensorComponent.h"
#include "CameraSensorComponent.generated.h"
class USceneCaptureComponent2D;
class UPrimitiveComponent;
class UMaterialInterface;
class UMaterialInstanceDynamic;
class UTexture2D;
struct FSensorGpuFrame;
namespace XoviumSensors { struct FCameraDistortionMap; }

/** Scheduled GPU capture and bounded asynchronous immutable CPU image output. */
UCLASS(Blueprintable, ClassGroup=(Xovium), meta=(BlueprintSpawnableComponent))
class XOVIUMSENSORRENDERING_API UCameraSensorComponent : public USimSensorComponent
{
    GENERATED_BODY()
public:
    virtual bool PrepareConfiguration(const FSimSensorConfiguration& Config,TSharedPtr<FSensorPreparedResources>& Resources,FString& Error) const override;
    virtual bool SupportsKind(ESimSensorKind Kind) const override { return Kind == ESimSensorKind::Camera || Kind == ESimSensorKind::DepthCamera || Kind == ESimSensorKind::RgbdCamera; }
    virtual void OnSampleSensor_Implementation(const FSensorPhysicsState& State) override;
    UFUNCTION(BlueprintCallable, Category="Sensor|Camera") bool ReadPixel(int32 X, int32 Y, FLinearColor& Color, double& DepthMetres);
    UFUNCTION(BlueprintCallable,Category="Sensor|Camera") bool BuildColorImage(const TArray<FColor>& Colors,int64 CaptureTimeUs,FImageMeasurement& Measurement);
    UFUNCTION(BlueprintCallable,Category="Sensor|Camera") bool BuildDepthImage(const TArray<float>& DepthM,int64 CaptureTimeUs,FImageMeasurement& Measurement);
    UFUNCTION(BlueprintCallable,Category="Sensor|Camera") bool BuildRgbdFrame(const TArray<FColor>& Colors,const TArray<float>& DepthM,int64 CaptureTimeUs,FRgbdMeasurement& Measurement);
    UFUNCTION(BlueprintCallable,Category="Sensor|Camera") bool BuildDepthImageAndCloud(const TArray<float>& DepthM,int64 CaptureTimeUs,FImageMeasurement& Image,FOrganizedPointCloudMeasurement& PointCloud);
    UFUNCTION(BlueprintPure,Category="Sensor|Camera") static bool ReadOrganizedPoint(const FOrganizedPointCloudMeasurement& PointCloud,int32 X,int32 Y,FVector& PositionFrdM,FColor& Color){return PointCloud.ReadPoint(X,Y,PositionFrdM,Color);}
    UFUNCTION(BlueprintPure,Category="Sensor|Camera") virtual FCameraCalibration GetCameraCalibration() const;
    UFUNCTION(BlueprintPure,Category="Sensor|Camera") virtual FVector PixelRayFrd(double PixelX,double PixelY) const;
    virtual void OnComponentDestroyed(bool bDestroyingHierarchy) override;
protected:
    /** Capture-local filtering from the existing boundary-stable surface registry. */
    void ApplyCameraVisibility(USceneCaptureComponent2D* SceneCapture) const;
    virtual void ApplyPreparedResources(TSharedPtr<FSensorPreparedResources> Resources) override;
    virtual bool PrepareTriggeredCapture(const FSensorPhysicsState& State) override;
    virtual void DeliverPendingCapture(const FSensorPhysicsState& State) override;
    virtual bool HasPendingCapture() const override {return PendingImage.IsValid();}
    bool EncodeColorImage(const TArray<FColor>& Colors,int64 Time,FImageMeasurement& Measurement,bool bApplyNoise);
    virtual void PreparePhysicsState(const FSensorPhysicsState& State) override;
    virtual void SensorReset() override;
    virtual void ConfigurationApplied() override;
    virtual void ReleaseResources() override;
    bool CaptureLabelSnapshot(const FSensorPhysicsState& State,const TMap<UPrimitiveComponent*,int32>& Tokens,TArray<TSharedPtr<FSensorGpuFrame,ESPMode::ThreadSafe>>& Frames);
    bool CaptureSnapshot(const FSensorPhysicsState& State, bool bDepth);
    virtual double CaptureNearRangeM(bool bDepth) const {return (bDepth?.9:1.)*Configuration.MinRangeM;}
    bool CaptureSnapshotTo(const FSensorPhysicsState& State,bool bDepth,TObjectPtr<USceneCaptureComponent2D>& SceneCapture,TObjectPtr<UTextureRenderTarget2D>& RenderTarget,bool bCaptureNow=true);
    UPROPERTY() TObjectPtr<USceneCaptureComponent2D> Capture;
    UPROPERTY() TObjectPtr<UTextureRenderTarget2D> Target;
    UPROPERTY() TObjectPtr<USceneCaptureComponent2D> ColorCapture;
    UPROPERTY() TObjectPtr<UTextureRenderTarget2D> ColorTarget;
private:
    bool PrepareDistortion(USceneCaptureComponent2D* SceneCapture);
    TSharedPtr<const XoviumSensors::FCameraDistortionMap> DistortionMap;
    UPROPERTY() TObjectPtr<UTexture2D> DistortionTexture;
    UPROPERTY() TObjectPtr<UMaterialInterface> DistortionMaterial;
    UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> DistortionInstance;
    bool PrepareLabelCapture(const FSensorPhysicsState& State);
    UPROPERTY() TObjectPtr<UMaterialInterface> LabelMaterial;
    UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> LabelInstance;
    bool ProcessDepthFrame(const TArray<float>& DepthM,const TArray<FColor>* Colors,int64 CaptureTimeUs,FImageMeasurement& Depth,FOrganizedPointCloudMeasurement* PointCloud,FImageMeasurement* Color);
    void InitializeImage(int64 CaptureTimeUs,ECameraPixelFormat Format,FImageMeasurement& Measurement) const;
    TSharedPtr<FSensorGpuFrame,ESPMode::ThreadSafe> PendingImage;
    TSharedPtr<FSensorGpuFrame,ESPMode::ThreadSafe> PendingColor;
    FSensorPhysicsState PendingState;
    int64 SkippedCaptures=0;
};
