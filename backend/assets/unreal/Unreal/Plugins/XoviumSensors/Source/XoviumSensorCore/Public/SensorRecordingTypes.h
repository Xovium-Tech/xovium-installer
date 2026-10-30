#pragma once
#include "CoreMinimal.h"
#include "SensorRecordingTypes.generated.h"

UENUM(BlueprintType)
enum class ESensorRecordingState:uint8 { Idle, Recording, Complete, Failed };
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FSensorRecordingOptions
{
    GENERATED_BODY()
    /** Empty uses Saved/SensorRecordings. Each session creates a unique file, never overwrites. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Recording") FString Directory;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Recording") FString SessionName=TEXT("sensors");
    /** Empty records every vehicle. IDs are runtime vehicle-instance UUIDs. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Recording") TArray<FGuid> VehicleIds;
    /** Empty records every sensor on the selected vehicles; matching is case-sensitive. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Recording") TArray<FString> SensorIds;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Recording") bool bRecordPhysics=false;
    /** In-flight owned snapshots, including the one being encoded. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Recording") int32 MaxQueuedMiB=256;
    /** Separate cap for the worker's single encoding buffer. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Recording") int32 MaxRecordMiB=256;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Recording") int64 MaxFileMiB=4096;
    bool Validate(FString& Error) const;
};
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FSensorRecordingStatus
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly,Category="Recording") ESensorRecordingState State=ESensorRecordingState::Idle;
    UPROPERTY(BlueprintReadOnly,Category="Recording") FString Path;
    UPROPERTY(BlueprintReadOnly,Category="Recording") FString Error;
    UPROPERTY(BlueprintReadOnly,Category="Recording") int64 AcceptedRecords=0;
    UPROPERTY(BlueprintReadOnly,Category="Recording") int64 WrittenRecords=0;
    UPROPERTY(BlueprintReadOnly,Category="Recording") int64 RejectedRecords=0;
    UPROPERTY(BlueprintReadOnly,Category="Recording") int64 LostRecords=0;
    UPROPERTY(BlueprintReadOnly,Category="Recording") int64 PendingBytes=0;
    UPROPERTY(BlueprintReadOnly,Category="Recording") int64 PeakPendingBytes=0;
    UPROPERTY(BlueprintReadOnly,Category="Recording") int64 FileBytes=0;
};
