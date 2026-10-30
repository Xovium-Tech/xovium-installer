#pragma once
#include "SensorAnnotationTypes.h"
#include "SensorBoundingBoxTypes.generated.h"

UENUM(BlueprintType)
enum class ESensorBoundingBoxMode:uint8 {Visible2D,Full2D,Oriented3D};
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FBoundingBoxConfiguration
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") ESensorBoundingBoxMode Mode=ESensorBoundingBoxMode::Visible2D;
    /** Empty includes all labeled classes except 255, Gazebo's bounding-box background. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") TArray<int32> Classes;
    /** Native filter extension; Gazebo's default is one visible pixel. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") int32 MinimumVisiblePixels=1;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") bool bPublishImage=true;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") bool bDrawBoxes=true;
    bool Validate(FString& Error) const;
};
/** Immutable geometry at capture time; one entry per rendered primitive. */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FSensorBoxGeometry
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") FSensorObjectIdentity Object;
    /** Per-capture primitive token; multiple primitives may share one Object. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") int32 PrimitiveToken=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") bool bGeometryAvailable=false;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") FString Diagnostic;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") TArray<FVector> VerticesFrdM;
    /** Triangle list for clipping full projected boxes against the camera near plane. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") TArray<int32> TriangleIndices;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") FVector BoundsCenterFrdM=FVector::ZeroVector;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") FVector BoundsSizeM=FVector::ZeroVector;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") FQuat BoundsBoxToSensorFrd=FQuat::Identity;
};
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FSensorBoundingBox
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") FSensorObjectIdentity Object;
    /** Pixel extrema; visible boxes use integer pixel indices, full boxes use fractional projections. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") FVector2D MinPixel=FVector2D::ZeroVector;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") FVector2D MaxPixel=FVector2D::ZeroVector;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") FVector CenterFrdM=FVector::ZeroVector;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") FVector SizeM=FVector::ZeroVector;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") FQuat BoxToSensorFrd=FQuat::Identity;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") int32 VisiblePixels=0;
};
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FBoundingBoxMeasurement
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly,Category="Bounding Boxes") FGuid VehicleId;
    UPROPERTY(BlueprintReadOnly,Category="Bounding Boxes") FString SensorId;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") int64 TimeUs=0;
    UPROPERTY(BlueprintReadOnly,Category="Bounding Boxes") int64 DeliveryTimeUs=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") int64 SkippedCaptures=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") int32 Width=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") int32 Height=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") ESensorBoundingBoxMode Mode=ESensorBoundingBoxMode::Visible2D;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") TArray<FSensorBoundingBox> Boxes;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") TArray<uint8> Rgb8;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") bool bHasOverlay=false;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") FCameraCalibration Calibration;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") FVector CapturePositionNedM=FVector::ZeroVector;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") FQuat CaptureFrdToNed=FQuat::Identity;
    bool Validate() const;
};
namespace XoviumSensors
{
    /** Ogre camera view axes (right,up,back) <-> right-handed FRD. */
    XOVIUMSENSORCORE_API FVector OgreViewToFrd(const FVector& V);
    XOVIUMSENSORCORE_API FVector FrdToOgreView(const FVector& V);
    XOVIUMSENSORCORE_API FQuat OgreBoxRotationToFrd(const FQuat& Q);
    XOVIUMSENSORCORE_API bool CalculateBoundingBoxes(const FBoundingBoxConfiguration& Config,const FCameraCalibration& Calibration,int32 Width,int32 Height,double NearM,const TArray<int32>& Tokens,const TArray<FSensorBoxGeometry>& Geometry,FBoundingBoxMeasurement& Out,FString& Error);
    XOVIUMSENSORCORE_API bool DrawBoundingBoxes(FBoundingBoxMeasurement& Frame,double NearM);
}
