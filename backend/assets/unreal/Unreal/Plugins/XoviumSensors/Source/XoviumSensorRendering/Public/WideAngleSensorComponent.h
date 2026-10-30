#pragma once
#include "CameraSensorComponent.h"
#include "WideAngleSensorComponent.generated.h"
struct FSensorWideCapture;
struct FSensorWideLookup;

/** Six simultaneous native views, calibrated lens stitching and immutable images. */
UCLASS(Blueprintable,ClassGroup=(Xovium),meta=(BlueprintSpawnableComponent))
class XOVIUMSENSORRENDERING_API UWideAngleSensorComponent : public UCameraSensorComponent
{
    GENERATED_BODY()
public:
    virtual bool SupportsKind(ESimSensorKind Kind) const override {return Kind==ESimSensorKind::WideAngleCamera;}
    virtual void OnSampleSensor_Implementation(const FSensorPhysicsState& State) override;
    virtual FCameraCalibration GetCameraCalibration() const override;
    virtual FVector PixelRayFrd(double X,double Y) const override;
    UFUNCTION(BlueprintPure,Category="Sensor|Wide Angle") bool GetLensRay(double PixelX,double PixelY,FVector& DirectionFrd,double& EdgeWeight) const;
    UFUNCTION(BlueprintPure,Category="Sensor|Wide Angle") bool ProjectDirection(FVector DirectionFrd,FVector2D& Pixel,double& Radius) const;
    /** Faces: forward, right, back, left, up, down, each EnvironmentSize squared sRGB pixels. */
    UFUNCTION(BlueprintCallable,Category="Sensor|Wide Angle") bool BuildWideAngleFrame(const TArray<FWideAngleFaceImage>& Faces,const FSensorPhysicsState& State,FImageMeasurement& Measurement);
protected:
    virtual void DeliverPendingCapture(const FSensorPhysicsState& State) override;
    virtual bool HasPendingCapture() const override {return PendingWide.IsValid();}
    virtual void PreparePhysicsState(const FSensorPhysicsState& State) override;
    virtual void ConfigurationApplied() override;
    virtual void SensorReset() override;
    virtual void ReleaseResources() override;
private:
    bool BuildFrame(const TArrayView<const FColor> Faces[6],const FSensorPhysicsState& State,FImageMeasurement& M);
    bool PrepareFaces(const FSensorPhysicsState& State);
    UPROPERTY() TArray<TObjectPtr<USceneCaptureComponent2D>> FaceCaptures;
    UPROPERTY() TArray<TObjectPtr<UTextureRenderTarget2D>> FaceTargets;
    TSharedPtr<FSensorWideCapture> PendingWide;
    TSharedPtr<FSensorWideLookup> Lookup;
    int64 SkippedWide=0;
};
