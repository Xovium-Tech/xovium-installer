#pragma once
#include "CoreMinimal.h"
#include "RealGpsConfiguration.generated.h"

UENUM(BlueprintType)
enum class ERealGpsQuality : uint8 { Excellent, Normal, Poor, Spoofing, Denied };
UENUM(BlueprintType)
enum class EGpsGeoreference : uint8 { BridgeLocal, Wgs84 };

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FRealGpsZone
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="GPS") double LatitudeDeg = 0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="GPS") double LongitudeDeg = 0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="GPS") double RadiusM = 100;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="GPS") double MinAltitudeM = -10000;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="GPS") double MaxAltitudeM = 100000;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="GPS") ERealGpsQuality Quality = ERealGpsQuality::Poor;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="GPS") double ElevationMaskDeg = -1;
};

/** Xovium-Tech Real GPS receiver settings. Empty almanac uses its synthetic constellation. */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FRealGpsConfiguration
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="GPS") bool bEnabled = false;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="GPS") ERealGpsQuality Quality = ERealGpsQuality::Normal;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="GPS") double EpochUnixSeconds = 1767225600;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="GPS") int32 GpsUtcLeapSeconds = 18;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="GPS") FString AlmanacPath;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="GPS") double ElevationMaskDeg = 10;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="GPS") double NoiseCorrelationSeconds = 30;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="GPS") double SpoofStartSeconds = 30;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="GPS") double SpoofRampSeconds = 60;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="GPS") FVector SpoofOffsetEnuM = FVector(200,0,0);
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="GPS") double MaxAlmanacAgeDays = 14;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="GPS") TArray<FRealGpsZone> Zones;
    bool Validate(FString& Error) const;
};
