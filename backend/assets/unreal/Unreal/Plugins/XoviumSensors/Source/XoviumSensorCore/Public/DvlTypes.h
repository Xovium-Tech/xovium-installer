#pragma once
#include "DvlEnvironmentalTypes.h"
#include "DvlTypes.generated.h"

UENUM(BlueprintType)
enum class EDvlDeviceType : uint8 { Piston, PhasedArray };
UENUM(BlueprintType)
enum class EDvlTrackingSwitch : uint8 { Never, Always, Best };
UENUM(BlueprintType)
enum class EDvlTrackingMode : uint8 { Bottom, WaterMass };

/** Gazebo acoustic-frame extrinsic rotations: Rx(rotation)*Ry(tilt), about its down axis. */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FDvlBeamConfiguration
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DVL") int32 Id = 0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DVL") double ApertureRad = UE_DOUBLE_PI/90;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DVL") double RotationRad = 0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DVL") double TiltRad = UE_DOUBLE_PI/6;
};
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FDvlConfiguration
{
    GENERATED_BODY()
    FDvlConfiguration();
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DVL") EDvlDeviceType DeviceType = EDvlDeviceType::Piston;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DVL") TArray<FDvlBeamConfiguration> Beams;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DVL") EDvlTrackingSwitch BottomMode = EDvlTrackingSwitch::Always;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DVL") EDvlTrackingSwitch WaterMode = EDvlTrackingSwitch::Never;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DVL") double MinimumRangeM = .1;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DVL") double MaximumRangeM = 100;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DVL") double Resolution = .01;
    /** Reference frame relative to sensor FLU; output vectors are reference FRD. Translation is unused by Gazebo. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DVL") FVector ReferenceRpyFluRad = FVector::ZeroVector;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DVL") FName WaterVelocityField = TEXT("water_velocity");
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DVL") EDvlWaterSource WaterSource = EDvlWaterSource::VectorField;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DVL") FDvlEnvironmentalConfiguration WaterDataset;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DVL") double WaterNearBoundaryM = 20;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DVL") double WaterFarBoundaryM = 60;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DVL") int32 WaterBins = 5;
    /** Jetty discards the result of Apply in water mode. True fixes this explicitly as an extension. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DVL") bool bApplyWaterNoise = false;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DVL") bool bVisualizeBeams = false;
    bool Validate(double RateHz, FString& Error) const;
    bool LoadJson(const TSharedPtr<FJsonObject>& Json,FString& Error);
};
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FDvlBeamTarget
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DVL") int32 BeamId = 0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DVL") bool bHit = false;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DVL") double RangeM = 0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DVL") FVector PositionNedM = FVector::ZeroVector;
    /** Velocity at the reflection point, including target angular velocity. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DVL") FVector VelocityNedMps = FVector::ZeroVector;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DVL") FString TargetComponent;
};
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FDvlBeamMeasurement
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="DVL") int32 BeamId = 0;
    UPROPERTY(BlueprintReadOnly, Category="DVL") bool bLocked = false;
    UPROPERTY(BlueprintReadOnly, Category="DVL") double RangeM = 0;
    UPROPERTY(BlueprintReadOnly, Category="DVL") double RangeVarianceM2 = 0;
    UPROPERTY(BlueprintReadOnly, Category="DVL") FVector AxisReferenceFrd = FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly, Category="DVL") FVector VelocityReferenceFrdMps = FVector::ZeroVector;
    /** Row-major 3x3 covariance, (m/s)^2. */
    UPROPERTY(BlueprintReadOnly, Category="DVL") TArray<double> VelocityCovariance;
    UPROPERTY(BlueprintReadOnly, Category="DVL") FString TargetComponent;
};
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FDvlTrackingMeasurement
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="DVL") EDvlTrackingMode Mode = EDvlTrackingMode::Bottom;
    UPROPERTY(BlueprintReadOnly, Category="DVL") bool bDataAvailable = true;
    UPROPERTY(BlueprintReadOnly, Category="DVL") bool bHasVelocity = false;
    UPROPERTY(BlueprintReadOnly, Category="DVL") bool bHasTarget = false;
    UPROPERTY(BlueprintReadOnly, Category="DVL") int32 LockedBeams = 0;
    UPROPERTY(BlueprintReadOnly, Category="DVL") FVector VelocityReferenceFrdMps = FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly, Category="DVL") TArray<double> VelocityCovariance;
    UPROPERTY(BlueprintReadOnly, Category="DVL") double TargetRangeM = 0;
    UPROPERTY(BlueprintReadOnly, Category="DVL") double TargetRangeVarianceM2 = 0;
    UPROPERTY(BlueprintReadOnly, Category="DVL") TArray<FDvlBeamMeasurement> Beams;
    UPROPERTY(BlueprintReadOnly, Category="DVL") EDvlWaterSource WaterSource = EDvlWaterSource::VectorField;
    UPROPERTY(BlueprintReadOnly, Category="DVL") FDvlEnvironmentalStatus WaterDataset;
    /** Count of configured axis/bin lookups that used Gazebo's zero-current fallback. */
    UPROPERTY(BlueprintReadOnly, Category="DVL") int32 WaterFallbackAxisSamples = 0;
    UPROPERTY(BlueprintReadOnly, Category="DVL") FString Diagnostic;
};
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FDvlMeasurement
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="DVL") FGuid VehicleId;
    UPROPERTY(BlueprintReadOnly, Category="DVL") FString SensorId;
    UPROPERTY(BlueprintReadOnly, Category="DVL") int64 TimeUs = 0;
    UPROPERTY(BlueprintReadOnly, Category="DVL") bool bValid = true;
    UPROPERTY(BlueprintReadOnly, Category="DVL") EDvlDeviceType DeviceType = EDvlDeviceType::Piston;
    /** One result for each selected mode; Always/Always can contain two, still one scheduler publication. */
    UPROPERTY(BlueprintReadOnly, Category="DVL") TArray<FDvlTrackingMeasurement> Estimates;
    bool Validate() const;
};

namespace XoviumSensors
{
    struct FDvlRay { int32 BeamIndex; FVector DirectionFrd; };
    XOVIUMSENSORCORE_API FVector DvlBeamAxisFrd(const FDvlBeamConfiguration& Beam);
    XOVIUMSENSORCORE_API bool BuildDvlScan(const FDvlConfiguration& Config, TArray<FDvlRay>& Rays, FString& Error);
}
