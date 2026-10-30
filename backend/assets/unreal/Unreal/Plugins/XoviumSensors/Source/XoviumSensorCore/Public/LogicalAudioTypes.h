#pragma once
#include "CoreMinimal.h"
#include "LogicalAudioTypes.generated.h"
class FJsonObject;
class ULogicalAudioSensorComponent;

/** Logical levels are normalized [0,1], not decibels or microphone samples. */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FLogicalAudioConfiguration
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Logical Audio") bool bDetect=true;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Logical Audio") double VolumeThreshold=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Logical Audio") bool bEmit=false;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Logical Audio") bool bPlayOnStart=true;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Logical Audio") double EmissionVolume=1;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Logical Audio") double InnerRadiusM=1;
    /** Absolute distance from the source at which the linear level reaches zero. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Logical Audio") double FalloffDistanceM=10;
    /** Zero is indefinite; source uses unsigned whole seconds. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Logical Audio") int64 PlayDurationSeconds=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Logical Audio") FString FrameId;
    bool Validate(FString& Error) const;
    bool LoadJson(const TSharedPtr<FJsonObject>& Json,FString& Error);
};

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FLogicalAudioSourceState
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly,Category="Logical Audio") FGuid VehicleId;
    UPROPERTY(BlueprintReadOnly,Category="Logical Audio") FString SourceId;
    UPROPERTY(BlueprintReadOnly,Category="Logical Audio") FString Name;
    UPROPERTY(BlueprintReadOnly,Category="Logical Audio") FVector PositionNedM=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly,Category="Logical Audio") FLogicalAudioConfiguration Configuration;
    UPROPERTY(BlueprintReadOnly,Category="Logical Audio") bool bEnabled=true;
    UPROPERTY(BlueprintReadOnly,Category="Logical Audio") bool bPlaying=false;
    UPROPERTY(BlueprintReadOnly,Category="Logical Audio") int64 StartTimeUs=0;
    bool Validate() const;
};

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FLogicalAudioDetection
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly,Category="Logical Audio") FGuid SourceVehicleId;
    UPROPERTY(BlueprintReadOnly,Category="Logical Audio") FString SourceId;
    UPROPERTY(BlueprintReadOnly,Category="Logical Audio") FString Name;
    UPROPERTY(BlueprintReadOnly,Category="Logical Audio") double Level=0;
    UPROPERTY(BlueprintReadOnly,Category="Logical Audio") double DistanceM=0;
    UPROPERTY(BlueprintReadOnly,Category="Logical Audio") FVector PositionFrdM=FVector::ZeroVector;
};

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FLogicalAudioMeasurement
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly,Category="Logical Audio") FGuid VehicleId;
    UPROPERTY(BlueprintReadOnly,Category="Logical Audio") FString SensorId;
    UPROPERTY(BlueprintReadOnly,Category="Logical Audio") int64 TimeUs=0;
    UPROPERTY(BlueprintReadOnly,Category="Logical Audio") FString FrameId;
    UPROPERTY(BlueprintReadOnly,Category="Logical Audio") FVector PositionNedM=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly,Category="Logical Audio") FQuat SensorFrdToNed=FQuat::Identity;
    UPROPERTY(BlueprintReadOnly,Category="Logical Audio") double VolumeThreshold=0;
    UPROPERTY(BlueprintReadOnly,Category="Logical Audio") bool bDetectEnabled=true;
    UPROPERTY(BlueprintReadOnly,Category="Logical Audio") bool bEmitEnabled=false;
    UPROPERTY(BlueprintReadOnly,Category="Logical Audio") bool bSourcePlaying=false;
    UPROPERTY(BlueprintReadOnly,Category="Logical Audio") int64 SourceStartTimeUs=0;
    UPROPERTY(BlueprintReadOnly,Category="Logical Audio") TArray<FLogicalAudioDetection> Detections;
    bool Validate() const;
};

struct FLogicalAudioSourceRecord
{
    TWeakObjectPtr<ULogicalAudioSensorComponent> Component;
    FLogicalAudioSourceState State;
    bool bNew=true,bPlayRequested=false,bStopRequested=false,bResetRequested=false;
};

namespace XoviumSensors
{
XOVIUMSENSORCORE_API FString LogicalAudioRoute(const FGuid& Vehicle,const FString& Id);
}
