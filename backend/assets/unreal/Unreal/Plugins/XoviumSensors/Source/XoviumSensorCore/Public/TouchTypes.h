#pragma once
#include "CoreMinimal.h"
#include "TouchTypes.generated.h"
class FJsonObject;

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FTouchConfiguration
{
    GENERATED_BODY()
    /** Case-sensitive substring of either contact collision's full component path. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Touch") FString TargetSubstring=TEXT("touch_target");
    /** Completion requires elapsed time strictly greater than this duration. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Touch") double DurationSeconds=1;
    /** Reset restores this value. Arming at runtime does not change the saved default. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Touch") bool bInitiallyArmed=false;
    bool Validate(FString& Error) const;
    bool LoadJson(const TSharedPtr<FJsonObject>& Json,FString& Error);
};

/** Heartbeats use the configured rate; bTriggered events also publish at their exact physics boundary. */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FTouchMeasurement
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly,Category="Touch") FGuid VehicleId;
    UPROPERTY(BlueprintReadOnly,Category="Touch") FString SensorId;
    UPROPERTY(BlueprintReadOnly,Category="Touch") int64 TimeUs=0;
    UPROPERTY(BlueprintReadOnly,Category="Touch") bool bTriggered=false;
    UPROPERTY(BlueprintReadOnly,Category="Touch") bool bArmed=false;
    UPROPERTY(BlueprintReadOnly,Category="Touch") bool bInContact=false;
    UPROPERTY(BlueprintReadOnly,Category="Touch") bool bDataAvailable=false;
    UPROPERTY(BlueprintReadOnly,Category="Touch") bool bTruncated=false;
    UPROPERTY(BlueprintReadOnly,Category="Touch") FString TargetSubstring;
    UPROPERTY(BlueprintReadOnly,Category="Touch") double RequiredDurationSeconds=0;
    UPROPERTY(BlueprintReadOnly,Category="Touch") double ContactDurationSeconds=0;
    UPROPERTY(BlueprintReadOnly,Category="Touch") int64 TouchStartUs=0;
    UPROPERTY(BlueprintReadOnly,Category="Touch") int64 EventCount=0;
    UPROPERTY(BlueprintReadOnly,Category="Touch") int64 LastEventTimeUs=-1;
    UPROPERTY(BlueprintReadOnly,Category="Touch") TArray<FString> MatchingCollisions;
    UPROPERTY(BlueprintReadOnly,Category="Touch") FString Diagnostic;
    bool Validate() const;
};

/** Contact-duration state machine adapted from gz-sim 10.5.0 TouchPlugin.
 * Keeps the source's zero-time sentinel and strict double-duration comparison.
 * Owning component supplies fresh completed physics states, never wall time.
 */
struct XOVIUMSENSORCORE_API FTouchTracker
{
    void Reset(bool bInitiallyArmed);
    void Arm(bool bEnabled);
    void InterruptContact();
    bool Advance(int64 TimeUs,double DurationSeconds,bool bTouching,bool bPaused=false);
    bool bArmed=false;
    int64 TouchStartUs=0,LastStepUs=-1,EventCount=0,LastEventTimeUs=-1;
    double ContactDurationSeconds=0;
};
