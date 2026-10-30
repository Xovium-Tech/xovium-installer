#pragma once
#include "CoreMinimal.h"
#include "SensorNoise.generated.h"

UENUM(BlueprintType)
enum class ESensorNoiseType : uint8 { None, Gaussian, GaussianQuantized };

/** SDFormat 1.12 scalar noise. Units are those of the selected measurement channel.
 * BiasMean/BiasStdDev describe the signed startup draw, not a fixed additive bias.
 * Reconfiguring preserves the current bias; Reset applies a new startup draw.
 */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FSensorNoiseConfiguration
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Noise") ESensorNoiseType Type = ESensorNoiseType::None;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Noise") double Mean = 0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Noise") double StdDev = 0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Noise") double BiasMean = 0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Noise") double BiasStdDev = 0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Noise") double DynamicBiasStdDev = 0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Noise") double DynamicBiasCorrelationTime = 0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Noise") double Precision = 0;
    bool Validate(FString& Error) const;
};

/** Independent deterministic stream per sensor/channel. No Tick or UObject allocation. */
class XOVIUMSENSORCORE_API FSensorNoiseModel
{
public:
    void Reset(const FSensorNoiseConfiguration& Config, int32 Seed);
    bool Configure(const FSensorNoiseConfiguration& Config, FString& Error);
    double Apply(double Input, double DeltaTimeSeconds = 0);
    double GetBias() const { return Bias; }
private:
    double Gaussian();
    FSensorNoiseConfiguration Configuration;
    FRandomStream Random;
    double Bias = 0;
};
