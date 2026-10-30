#pragma once
#include "CoreMinimal.h"
#include "SensorCameraTypes.h"
#include "SensorAnnotationTypes.generated.h"
class AActor;
class UPrimitiveComponent;

/** World-object identity is independent of sensor and vehicle routing identities. */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FSensorObjectIdentity
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Sensor|Labels") FString ObjectKey;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Sensor|Labels") int32 ClassId=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Sensor|Labels") int32 InstanceId=0;
    /** Internal 24-bit capture token, zero reserved for unlabeled pixels. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Sensor|Labels") int32 CaptureToken=0;
};

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FSensorLabelConfiguration
{
    GENERATED_BODY()
    /** Stable and unique within a world. A SensorLabelComponent generates a UUID when empty. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Sensor|Labels") FString ObjectKey;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Sensor|Labels",meta=(ClampMin="0",ClampMax="255")) int32 ClassId=1;
    /** Zero requests a stable allocation; explicit IDs are unique within a class. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Sensor|Labels",meta=(ClampMin="0",ClampMax="65535")) int32 InstanceId=0;
    /** Empty selects all primitives owned by the actor. Otherwise match component names or tags. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Sensor|Labels") TArray<FName> ComponentSelectors;
};

/** Native snapshot shared by rendering sensors at a completed simulation boundary. */
struct FSensorLabeledObject
{
    FSensorObjectIdentity Identity;
    TWeakObjectPtr<AActor> Actor;
    TArray<TWeakObjectPtr<UPrimitiveComponent>> Components;
};

UENUM(BlueprintType)
enum class ESensorSegmentationMode : uint8 { Semantic, Panoptic };

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FSegmentationConfiguration
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Segmentation") ESensorSegmentationMode Mode=ESensorSegmentationMode::Semantic;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Segmentation") int32 BackgroundLabel=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Segmentation") FVector BackgroundColorSrgb=FVector::ZeroVector;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Segmentation") bool bPublishColoredMap=true;
    bool Validate(FString& Error) const;
};

/** Gazebo RGB8 labels: semantic [class,class,class], panoptic [instance low,instance high,class]. */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FSegmentationMeasurement
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly,Category="Segmentation") FGuid VehicleId;
    UPROPERTY(BlueprintReadOnly,Category="Segmentation") FString SensorId;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Segmentation") int64 TimeUs=0;
    UPROPERTY(BlueprintReadOnly,Category="Segmentation") int64 DeliveryTimeUs=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Segmentation") int64 SkippedCaptures=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Segmentation") int32 Width=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Segmentation") int32 Height=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Segmentation") ESensorSegmentationMode Mode=ESensorSegmentationMode::Semantic;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Segmentation") int32 BackgroundLabel=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Segmentation") TArray<uint8> LabelsRgb8;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Segmentation") TArray<uint8> ColoredRgb8;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Segmentation") TArray<FSensorObjectIdentity> VisibleObjects;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Segmentation") FCameraCalibration Calibration;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Segmentation") FVector CapturePositionNedM=FVector::ZeroVector;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Segmentation") FQuat CaptureFrdToNed=FQuat::Identity;
    bool Validate() const;
    bool ReadLabel(int32 X,int32 Y,int32& ClassId,int32& InstanceId) const;
};
