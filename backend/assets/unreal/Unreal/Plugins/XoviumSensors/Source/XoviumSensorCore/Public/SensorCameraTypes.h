#pragma once
#include "CoreMinimal.h"
#include "SensorWideAngleTypes.h"
#include "SensorCameraTypes.generated.h"

UENUM(BlueprintType)
enum class ECameraPixelFormat : uint8 { Rgb8, Mono8, Mono16, BayerRggb8, BayerBggr8, BayerGbrg8, BayerGrbg8, Depth32f };

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FCameraIntrinsics
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Camera") double Fx=1;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Camera") double Fy=1;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Camera") double Cx=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Camera") double Cy=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Camera") double Skew=0;
    bool Validate() const;
};

/** Brown / plumb-bob coefficients. Image application follows gz-rendering's
 * Ogre (not Ogre2) square-map pass, including its automatic barrel crop. */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FCameraDistortion
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Camera|Distortion") bool bApplyToImage=false;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Camera|Distortion") double K1=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Camera|Distortion") double K2=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Camera|Distortion") double K3=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Camera|Distortion") double P1=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Camera|Distortion") double P2=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Camera|Distortion") FVector2D Center=FVector2D(.5,.5);
    bool Validate(FString& Error) const;
    bool HasEffect() const;
    bool Same(const FCameraDistortion& Other) const;
};

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FCameraConfiguration
{
    GENERATED_BODY()
    /** Capture only on explicit requests; requests bypass UpdateRateHz. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Camera|Trigger") bool bTriggered=false;
    /** Color cameras support Gazebo RGB, monochrome and Bayer encodings. Depth always uses metric R32F. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Camera") ECameraPixelFormat ColorFormat=ECameraPixelFormat::Rgb8;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Camera") bool bCustomIntrinsics=false;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Camera") FCameraIntrinsics Intrinsics;
    /** Like Gazebo, a projection override takes precedence for rendering. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Camera") bool bCustomProjection=false;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Camera") FCameraIntrinsics Projection;
    /** Stereo calibration metadata; these do not move the rendered camera in Gazebo. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Camera") double ProjectionTx=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Camera") double ProjectionTy=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Camera") FString OpticalFrameId;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Camera") FCameraDistortion Distortion;
    /** Ogre2 camera shader semantics: shared RGB perturbation, or depth noise in metres. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Camera") double NoiseMean=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Camera") double NoiseStdDev=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Camera") bool bHideOwner=true;
    /** A primitive is captured when its authored surface flags intersect this mask.
     * Native filtering honors all 32 bits for every rendered camera family. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Camera",meta=(ClampMin="0",ClampMax="4294967295")) int64 VisibilityMask=4294967295LL;
    /** Organized cloud output. RGBD defaults to on; ordinary depth can enable it without another GPU capture. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Camera") bool bPublishPointCloud=false;
    /** RGBD depth limits are applied after noise; RGB keeps the main camera clip range. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Camera") bool bOverrideDepthNear=false;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Camera") double DepthNearM=.1;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Camera") bool bOverrideDepthFar=false;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Camera") double DepthFarM=10;
    /** RGBD background for geometry outside the main depth range, normalized sRGB. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Camera") FVector RangeBackgroundSrgb=FVector::ZeroVector;
    bool Validate(FString& Error) const;
    FCameraIntrinsics EffectiveIntrinsics(int32 Width,int32 Height,double HorizontalFovRad) const;
};

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FCameraTriggerStatus
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly,Category="Camera|Trigger") int64 Requests=0;
    UPROPERTY(BlueprintReadOnly,Category="Camera|Trigger") int64 PendingRequests=0;
    UPROPERTY(BlueprintReadOnly,Category="Camera|Trigger") int64 Coalesced=0;
    UPROPERTY(BlueprintReadOnly,Category="Camera|Trigger") int64 Dispatched=0;
    UPROPERTY(BlueprintReadOnly,Category="Camera|Trigger") int64 Cancelled=0;
    UPROPERTY(BlueprintReadOnly,Category="Camera|Trigger") int64 Failed=0;
    UPROPERTY(BlueprintReadOnly,Category="Camera|Trigger") int64 LastCaptureTimeUs=-1;
    UPROPERTY(BlueprintReadOnly,Category="Camera|Trigger") bool bCaptureInFlight=false;
};

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FCameraCalibration
{
    GENERATED_BODY()
    /** Wide-angle lenses use Lens, not the pinhole matrices below, for rays. */
    UPROPERTY(BlueprintReadOnly,Category="Camera") bool bWideAngle=false;
    UPROPERTY(BlueprintReadOnly,Category="Camera") FWideAngleCalibration Lens;
    bool Validate() const;
    /** Actual pinhole for ordinary cameras. Wide-angle matrices are metadata only. */
    UPROPERTY(BlueprintReadOnly,Category="Camera") FCameraIntrinsics Effective;
    UPROPERTY(BlueprintReadOnly,Category="Camera") FCameraIntrinsics Intrinsics;
    UPROPERTY(BlueprintReadOnly,Category="Camera") FCameraIntrinsics Projection;
    UPROPERTY(BlueprintReadOnly,Category="Camera") double ProjectionTx=0;
    UPROPERTY(BlueprintReadOnly,Category="Camera") double ProjectionTy=0;
    UPROPERTY(BlueprintReadOnly,Category="Camera") FString OpticalFrameId;
    /** Coefficients remain available when image application is disabled. */
    UPROPERTY(BlueprintReadOnly,Category="Camera") FCameraDistortion Distortion;
    /** Mask in effect at the capture boundary, including native camera-family extensions. */
    UPROPERTY(BlueprintReadOnly,Category="Camera") int64 VisibilityMask=4294967295LL;
};

/** Organized little-endian XYZ float32 + BGR0 bytes, 16 bytes per point.
 * Coordinates are sensor-local FRD metres. Nonfinite xyz mark invalid points.
 */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FOrganizedPointCloudMeasurement
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly,Category="Point Cloud") FGuid VehicleId;
    UPROPERTY(BlueprintReadOnly,Category="Point Cloud") FString SensorId;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Point Cloud") int64 TimeUs=0;
    UPROPERTY(BlueprintReadOnly,Category="Point Cloud") int64 DeliveryTimeUs=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Point Cloud") int32 Width=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Point Cloud") int32 Height=0;
    UPROPERTY(BlueprintReadOnly,Category="Point Cloud") int32 PointStrideBytes=16;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Point Cloud") int32 RowStrideBytes=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Point Cloud") TArray<uint8> Data;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Point Cloud") bool bIsDense=false;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Point Cloud") FCameraCalibration Calibration;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Point Cloud") FVector CapturePositionNedM=FVector::ZeroVector;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Point Cloud") FQuat CaptureFrdToNed=FQuat::Identity;
    bool Validate() const;
    bool ReadPoint(int32 X,int32 Y,FVector& PositionFrdM,FColor& Color) const;
};
namespace XoviumSensors
{
    XOVIUMSENSORCORE_API int32 CameraBytesPerPixel(ECameraPixelFormat Format);
    /** Pixel-centre to unit-forward-depth ray: FRD (forward,right,down). */
    XOVIUMSENSORCORE_API FVector CameraRayFrd(const FCameraIntrinsics& Calibration,double PixelX,double PixelY);
}
