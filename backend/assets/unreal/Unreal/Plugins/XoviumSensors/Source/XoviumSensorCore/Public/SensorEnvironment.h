#pragma once
#include "CoreMinimal.h"
#include "SensorEnvironment.generated.h"

/** Gazebo's troposphere laws, with explicit sea-level weather extensions. SI units. */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FSensorAtmosphere
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Atmosphere") double SeaLevelPressurePa = 101325;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Atmosphere") double SeaLevelTemperatureK = 288.15;
    bool Validate(FString& Error) const;
};

/** Optional world-wide sensor inputs. Unchecked overrides retain each physics provider's values. */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FSensorEnvironmentOverride
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Environment") bool bOverrideAtmosphere = false;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Environment") FSensorAtmosphere Atmosphere;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Environment") bool bOverrideWind = false;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Environment") FVector WindNedMps = FVector::ZeroVector;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Environment") bool bOverrideMagneticField = false;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Environment") FVector MagneticFieldNedTesla = FVector(.0000215,.0000011,.0000427);
    bool Validate(FString& Error) const;
};

/** Shared world-NED vector field: uniform or a regular space/time grid. Vectors use SI units chosen by the caller. */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FSensorVectorField
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Environment") bool bUniform = true;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Environment") FVector UniformValue = FVector::ZeroVector;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Environment") FVector OriginNedM = FVector::ZeroVector;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Environment") FVector SpacingM = FVector(1,1,1);
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Environment") FIntVector Dimensions = FIntVector(2,2,2);
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Environment") TArray<double> TimesSeconds;
    /** Time-major, then z/y/x; x varies fastest. Trilinear space and linear time interpolation. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Environment") TArray<FVector> Values;
    bool Validate(FString& Error) const;
    /** Outside grid/time support returns zero, matching unavailable Gazebo field interpolation. */
    FVector Sample(const FVector& PositionNedM, double TimeSeconds) const;
};
