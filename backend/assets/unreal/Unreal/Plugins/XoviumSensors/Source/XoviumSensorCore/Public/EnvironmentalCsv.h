#pragma once
#include "SensorEnvironmentalDataset.h"
#include "EnvironmentalCsv.generated.h"
class FJsonObject;

UENUM(BlueprintType)
enum class EEnvironmentalFileFormat : uint8 { Json, Csv };

/** Gazebo EnvironmentPreload column mappings. CSV carries no variable units. */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FEnvironmentalCsvOptions
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment|CSV") FString TimeColumn=TEXT("t");
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment|CSV") FString XColumn=TEXT("x");
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment|CSV") FString YColumn=TEXT("y");
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment|CSV") FString ZColumn=TEXT("z");
    /** Gazebo GLOBAL is geographic ENU. This describes positions, not vector columns. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment|CSV") EEnvironmentalCoordinates Coordinates=EEnvironmentalCoordinates::WorldEnu;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment|CSV") double GazeboHeadingRad=0;
    /** Still requires a time column; keeps source time-zero static interpolation semantics. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment|CSV") bool bStaticTime=false;
    bool Validate(FString& Error) const;
    bool LoadJson(const TSharedPtr<FJsonObject>& Json,FString& Error);
};
namespace XoviumSensors
{
/** Pinned Gazebo Unix CSV lexical behavior, with complete numeric and transactional validation. */
XOVIUMSENSORCORE_API bool ParseEnvironmentalDatasetCsv(const FString& Text,const FEnvironmentalCsvOptions& Options,FSensorEnvironmentalDataset& Out,FString& Error,TSharedPtr<const FCompiledSensorEnvironmentalDataset>* Compiled=nullptr);
}
