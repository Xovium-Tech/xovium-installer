#pragma once
#include "CoreMinimal.h"
#include "SensorSdfMetadata.generated.h"

/** Imported transport/authoring metadata. Native subscriptions still route by
 * vehicle instance and stable SensorId; no Gazebo transport is constructed. */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FSensorSdfMetadata
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="SDF") bool bImported=false;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="SDF") FString SourceType;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="SDF") FString Topic;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="SDF") FString FrameId;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="SDF") FString ParentFrame;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="SDF") FString PoseRelativeTo;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="SDF") double DeclaredRateHz=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="SDF") bool bAlwaysOn=false;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="SDF") bool bVisualize=false;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="SDF") bool bEnableMetrics=false;
    /** Explicitly diagnosed source metadata without a separate native publisher. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="SDF") TMap<FString,FString> Properties;
    bool Validate(FString& Error) const;
};
