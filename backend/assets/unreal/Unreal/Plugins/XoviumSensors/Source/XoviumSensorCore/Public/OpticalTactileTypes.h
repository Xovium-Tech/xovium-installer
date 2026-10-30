#pragma once
#include "CoreMinimal.h"
#include "OpticalTactileTypes.generated.h"

/** Gazebo optical tactile's axis-aligned sensing volume in camera FRD metres.
 * The camera is behind the surface; the volume starts at CameraOffsetM.
 * This produces geometric unit normals, not newtons or elastic deformation.
 */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FOpticalTactileConfiguration
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Optical Tactile") FVector SensorSizeM = FVector(.005,.02,.02);
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Optical Tactile") double CameraOffsetM = .02;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Optical Tactile") double ExtendedSensingM = .001;
    /** Gazebo visualization_resolution also sparsifies the published image. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Optical Tactile") int32 PixelStride = 1;
    /** UE extension: independent white depth noise before estimating normals. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Optical Tactile") double DepthNoiseStdDevM = 0;
    bool Validate(FString& Error) const;
};

/** Immutable CPU image, row-major. Normals are dimensionless camera-local FRD.
 * Invalid, border and unsampled pixels have zero vectors and ValidPixels=0.
 * TimeUs is the capture boundary, DeliveryTimeUs is the completed readback boundary.
 */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FOpticalTactileMeasurement
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FGuid VehicleId;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FString SensorId;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Sensor") int64 TimeUs = 0;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") int64 DeliveryTimeUs = 0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Sensor") int32 Width = 0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Sensor") int32 Height = 0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Sensor") TArray<FVector> NormalsFrd;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Sensor") TArray<FVector> PointsFrdM;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Sensor") TArray<uint8> ValidPixels;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") int32 ValidPixelCount = 0;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") int64 SkippedCaptures = 0;
    bool Validate() const;
};
