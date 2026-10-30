#pragma once
#include "CoreMinimal.h"
#include "SensorWideAngleTypes.generated.h"

UENUM(BlueprintType)
enum class EWideAngleLens : uint8 { Gnomonic, Stereographic, Equidistant, EquisolidAngle, Orthographic, Custom };
UENUM(BlueprintType)
enum class EWideAngleFunction : uint8 { Sin, Tan, Identity };

/** Gazebo CameraLens radial mapping r = C1 * f * fun(theta/C2 + C3). */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FWideAngleConfiguration
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Wide Angle") EWideAngleLens Model=EWideAngleLens::Stereographic;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Wide Angle") bool bScaleToHorizontalFov=true;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Wide Angle") double CutoffAngleRad=UE_DOUBLE_PI/2;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Wide Angle") int32 EnvironmentSize=512;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Wide Angle") double C1=1;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Wide Angle") double C2=1;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Wide Angle") double C3=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Wide Angle") double FocalScale=1;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Wide Angle") EWideAngleFunction Function=EWideAngleFunction::Identity;
    bool Validate(double HorizontalFovRad,FString& Error) const;
    void Effective(double HorizontalFovRad,double& A,double& B,double& Offset,double& F,EWideAngleFunction& Fun) const;
    bool SameProjection(const FWideAngleConfiguration& Other) const;
};

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FWideAngleCalibration
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly,Category="Wide Angle") FWideAngleConfiguration Lens;
    UPROPERTY(BlueprintReadOnly,Category="Wide Angle") double HorizontalFovRad=2.6;
    UPROPERTY(BlueprintReadOnly,Category="Wide Angle") int32 Width=0;
    UPROPERTY(BlueprintReadOnly,Category="Wide Angle") int32 Height=0;
    bool Validate() const;
    /** Unit FRD ray and linear-light edge weight. False outside the image/lens domain. */
    bool PixelRay(double X,double Y,FVector& Ray,double& Weight) const;
    /** Project a sensor-local direction. Does not test scene occlusion. */
    bool Project(const FVector& Direction,FVector2D& Pixel,double& Radius) const;
};

/** Six images in forward, right, back, left, up, down order; square sRGB faces. */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FWideAngleFaceImage
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Wide Angle") TArray<FColor> Colors;
};
namespace XoviumSensors
{
    XOVIUMSENSORCORE_API void WideAngleFaceAxes(int32 Face,FVector& Forward,FVector& Right,FVector& Down);
    XOVIUMSENSORCORE_API int32 WideAngleCubeFace(const FVector& Ray,FVector2D& UV);
}
