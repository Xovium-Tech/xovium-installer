#pragma once
#include "CoreMinimal.h"
#include "LogicalCameraTypes.generated.h"

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FLogicalCameraConfiguration
{
    GENERATED_BODY()
    /** Width / height of the detection frustum, independent of any image size. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Logical Camera") double AspectRatio=1;
    /** Gazebo includes the parent model if its origin is inside the frustum. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Logical Camera") bool bIncludeOwner=true;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Logical Camera") FString FrameId;
    bool Validate(double NearM,double FarM,double HorizontalFovRad,FString& Error) const;
};

/** Explicit model metadata; ordinary actors owning non-editor primitives are discovered automatically. */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FSensorModelConfiguration
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Sensor|Model") FString ModelId;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Sensor|Model") FString Name;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Sensor|Model") bool bEnabled=true;
};

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FSensorModelPose
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Sensor|Model") FString ModelId;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Sensor|Model") FString Name;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Sensor|Model") FVector PositionNedM=FVector::ZeroVector;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Sensor|Model") FQuat OrientationFrdToNed=FQuat::Identity;
    bool Validate() const;
};

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FLogicalCameraDetection
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Logical Camera") FString ModelId;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Logical Camera") FString Name;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Logical Camera") FVector PositionFrdM=FVector::ZeroVector;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Logical Camera") FQuat ModelFrdToSensorFrd=FQuat::Identity;
};

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FLogicalCameraMeasurement
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly,Category="Logical Camera") FGuid VehicleId;
    UPROPERTY(BlueprintReadOnly,Category="Logical Camera") FString SensorId;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Logical Camera") int64 TimeUs=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Logical Camera") FString FrameId;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Logical Camera") FVector PositionNedM=FVector::ZeroVector;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Logical Camera") FQuat SensorFrdToNed=FQuat::Identity;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Logical Camera") double NearM=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Logical Camera") double FarM=1;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Logical Camera") double HorizontalFovRad=1;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Logical Camera") double AspectRatio=1;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Logical Camera") TArray<FLogicalCameraDetection> Detections;
    bool Validate() const;
};
