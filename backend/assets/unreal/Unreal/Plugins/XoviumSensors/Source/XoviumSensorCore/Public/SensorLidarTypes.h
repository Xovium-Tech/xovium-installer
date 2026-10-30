#pragma once
#include "CoreMinimal.h"
#include "Engine/EngineTypes.h"
#include "SensorLidarTypes.generated.h"

class FJsonObject;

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
