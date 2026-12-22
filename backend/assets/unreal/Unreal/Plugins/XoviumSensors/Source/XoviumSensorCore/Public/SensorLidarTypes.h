#pragma once
#include "CoreMinimal.h"
#include "Engine/EngineTypes.h"
#include "SensorLidarTypes.generated.h"

class FJsonObject;

/** Beam width is the full angle of the 1/e^2 irradiance contour. */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FRayLidarConfiguration
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Ray LiDAR") double DivergenceMrad = 3.0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Ray LiDAR") int32 SubRays = 9;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Ray LiDAR") int32 MaxReturns = 2;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Ray LiDAR") double ResolutionM = 1.0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Ray LiDAR") double Threshold = 0.0001;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Ray LiDAR") double ExtinctionPerM = 0.0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Ray LiDAR") int64 VisibilityMask = 4294967295LL;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Ray LiDAR") bool bStrongest = false;
    bool Validate(FString& Error) const;
    bool LoadJson(const TSharedPtr<FJsonObject>& Json, FString& Error);
};

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FLidarEcho
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Ray LiDAR") int32 BeamIndex = 0;
    UPROPERTY(BlueprintReadOnly, Category="Ray LiDAR") int32 ReturnNumber = 0;
    UPROPERTY(BlueprintReadOnly, Category="Ray LiDAR") double RangeM = 0;
    UPROPERTY(BlueprintReadOnly, Category="Ray LiDAR") double Intensity = 0;
    UPROPERTY(BlueprintReadOnly, Category="Ray LiDAR") FVector PointFrdM = FVector::ZeroVector;
};

/** Native collision options. Scan angles/counts/ranges remain in FSimSensorConfiguration. */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FLidarConfiguration
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Lidar") FString FrameId;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Lidar") bool bPublishPointCloud = true;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Lidar") bool bIgnoreOwner = true;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Lidar") bool bTraceComplex = true;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Lidar") TEnumAsByte<ECollisionChannel> CollisionChannel = ECC_Visibility;
    bool Validate(FString& Error) const;
    /** Strict partial JSON shared by profiles and runtime UI; transactional. */
    bool LoadJson(const TSharedPtr<FJsonObject>& Json, FString& Error);
};

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FSensorLidarRay
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Lidar") FVector StartFrdM = FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly, Category="Lidar") FVector EndFrdM = FVector::ZeroVector;
};

/** Fraction of the minimum-to-maximum range segment; false or nonfinite means miss. */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FSensorLidarRayResult
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Lidar") bool bHit = false;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Lidar") double Fraction = 0;
    /** gz-physics raycasts have no intensity; custom providers may supply it. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Lidar") double Intensity = 0;
};
