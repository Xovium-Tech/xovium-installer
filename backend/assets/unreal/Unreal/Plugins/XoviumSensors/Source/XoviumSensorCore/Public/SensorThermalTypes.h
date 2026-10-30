#pragma once
#include "CoreMinimal.h"
#include "SensorCameraTypes.h"
#include "SensorThermalTypes.generated.h"
class AActor;
class UPrimitiveComponent;

/** Temperature output is code * effective resolution, in kelvin. */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FThermalCameraConfiguration
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Thermal") bool bUseWorldAmbient=true;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Thermal") double AmbientTemperatureK=288.15;
    /** Gazebo's artistic unlit-color variation for surfaces with no authored temperature. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Thermal") double AmbientRangeK=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Thermal") double MinTemperatureK=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Thermal") double MaxTemperatureK=10000;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Thermal") double LinearResolutionK=.01;
    /** Match the source sensor's L8 fallback to 3 K when resolution is below 1 K. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Thermal") bool bGazeboL8ResolutionFallback=true;
    /** Match Ogre's RGBA8 intermediate heat buffer, even for L16 output. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Thermal") bool bGazeboHeatQuantization=true;
    /** Native functional noise extension; the pinned Ogre thermal renderer ignores camera noise. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Thermal") double NoiseStdDevK=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Thermal") double BiasK=0;
    bool Validate(ECameraPixelFormat Format,FString& Error) const;
    double EffectiveResolution(ECameraPixelFormat Format) const;
};

/** Authored physical surface temperature or UV0 red-channel heat signature. */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FThermalSurfaceConfiguration
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Thermal") FString SourceId;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Thermal") bool bEnabled=true;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Thermal") double TemperatureK=300;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Thermal") bool bUseHeatSignature=false;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Thermal") FSoftObjectPath HeatSignature;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Thermal") double SignatureMinTemperatureK=250;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Thermal") double SignatureMaxTemperatureK=350;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Thermal") TArray<FName> ComponentSelectors;
    bool Validate(FString& Error) const;
};

/** Immutable configuration snapshot; primitives remain weak references. */
struct XOVIUMSENSORCORE_API FSensorThermalSurface
{
    FThermalSurfaceConfiguration Configuration;
    TWeakObjectPtr<AActor> Actor;
    TArray<TWeakObjectPtr<UPrimitiveComponent>> Components;
};

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FThermalMeasurement
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly,Category="Thermal") FGuid VehicleId;
    UPROPERTY(BlueprintReadOnly,Category="Thermal") FString SensorId;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Thermal") int64 TimeUs=0;
    UPROPERTY(BlueprintReadOnly,Category="Thermal") int64 DeliveryTimeUs=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Thermal") int64 SkippedCaptures=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Thermal") int32 Width=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Thermal") int32 Height=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Thermal") ECameraPixelFormat PixelFormat=ECameraPixelFormat::Mono16;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Thermal") int32 RowStrideBytes=0;
    /** Row-major mono8 or little-endian mono16 temperature codes. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Thermal") TArray<uint8> Pixels;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Thermal") double LinearResolutionK=.01;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Thermal") double AmbientTemperatureK=288.15;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Thermal") bool bGazeboHeatQuantization=true;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Thermal") FCameraCalibration Calibration;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Thermal") FVector CapturePositionNedM=FVector::ZeroVector;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Thermal") FQuat CaptureFrdToNed=FQuat::Identity;
    bool Validate() const;
    bool ReadTemperature(int32 X,int32 Y,double& TemperatureK) const;
};
namespace XoviumSensors
{
    /** Encode an authored temperature or unlit ambient pixel using the source shader's float arithmetic.
     * NoiseK is a caller-supplied native noise draw. Invalid inputs leave Code unchanged.
     */
    XOVIUMSENSORCORE_API bool EncodeThermalPixel(const FThermalCameraConfiguration& Config,ECameraPixelFormat Format,double AmbientK,bool bHeatSource,double SurfaceK,const FVector& UnlitColorLinear,double NoiseK,int32& Code);
    XOVIUMSENSORCORE_API double HeatSignatureTemperature(const FThermalSurfaceConfiguration& Surface,double Red,ECameraPixelFormat Format,double ResolutionK);
}
