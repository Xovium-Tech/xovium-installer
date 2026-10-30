#pragma once
#include "SensorCameraTypes.h"
#include "OpticalFlowTypes.generated.h"
class FJsonObject;

/** PX4/Gazebo Classic image estimator, not a native Gazebo Jetty sensor. */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FOpticalFlowConfiguration
{
    GENERATED_BODY()
    /** UpdateRateHz controls image capture. This rate controls integrated output. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Optical Flow") double OutputRateHz=20;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Optical Flow") int32 Features=20;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Optical Flow") double ConfidenceMultiplier=1.645;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Optical Flow") bool bGyroEnabled=true;
    /** Blueprint supplies Mono8 frames; native scene capture is disabled. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Optical Flow") bool bExternalImages=false;
    bool Validate(FString& Error) const;
    bool LoadJson(const TSharedPtr<FJsonObject>& Json,FString& Error);
};

/** Capture-time metadata. Cumulative gyro is integrated in sensor FRD axes. */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FOpticalFlowCaptureInfo
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Optical Flow") int64 TimeUs=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Optical Flow") FVector PositionNedM=FVector::ZeroVector;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Optical Flow") FQuat SensorFrdToNed=FQuat::Identity;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Optical Flow") FQuat SensorFrdToBody=FQuat::Identity;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Optical Flow") bool bGyroAvailable=false;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Optical Flow") FVector CumulativeGyroSensorFrdRad=FVector::ZeroVector;
    bool Validate() const;
};

/** Image X is right and Y is down. Flow is uncompensated image motion in radians;
 * the integrated gyro has sensor FRD axes and the same capture interval. */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FOpticalFlowMeasurement
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly,Category="Optical Flow") FGuid VehicleId;
    UPROPERTY(BlueprintReadOnly,Category="Optical Flow") FString SensorId;
    UPROPERTY(BlueprintReadOnly,Category="Optical Flow") int64 TimeUs=0;
    UPROPERTY(BlueprintReadOnly,Category="Optical Flow") int64 DeliveryTimeUs=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Optical Flow") int64 IntegrationStartTimeUs=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Optical Flow") FVector2D AngularFlowImageRad=FVector2D::ZeroVector;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Optical Flow") FVector IntegratedGyroSensorFrdRad=FVector::ZeroVector;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Optical Flow") bool bGyroAvailable=false;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Optical Flow") int32 Quality=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Optical Flow") int32 TrackedFeatures=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Optical Flow") int32 AcceptedFeatures=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Optical Flow") int64 Frames=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Optical Flow") int64 ValidFrames=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Optical Flow") int64 SkippedCaptures=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Optical Flow") int32 Width=64;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Optical Flow") int32 Height=64;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Optical Flow") FCameraCalibration Calibration;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Optical Flow") FOpticalFlowCaptureInfo Capture;
    UPROPERTY(BlueprintReadOnly,Category="Optical Flow") FString Diagnostic;
    bool Validate() const;
};
