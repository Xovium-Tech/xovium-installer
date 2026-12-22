#pragma once

#include "CoreMinimal.h"
#include "SensorNoise.h"
#include "SensorEnvironment.h"
#include "DvlTypes.h"
#include "ForceTorqueTypes.h"
#include "RealGpsConfiguration.h"
#include "ContactTypes.h"
#include "TouchTypes.h"
#include "OpticalTactileTypes.h"
#include "SensorCameraTypes.h"
#include "SensorAnnotationTypes.h"
#include "SensorBoundingBoxTypes.h"
#include "SensorThermalTypes.h"
#include "LogicalCameraTypes.h"
#include "LogicalAudioTypes.h"
#include "EnvironmentalSensorTypes.h"
#include "SensorLidarTypes.h"
#include "SensorGpuLidarTypes.h"
#include "SensorSdfMetadata.h"
#include "OpticalFlowTypes.h"
#include "SensorTypes.generated.h"

class UTextureRenderTarget2D;
UENUM(BlueprintType)
enum class ESimSensorKind : uint8 { Imu, Gps, Barometer, Magnetometer, Airspeed, Camera, DepthCamera, Lidar, Contact, Altimeter, Dvl, ForceTorque, OpticalTactile, RgbdCamera, SegmentationCamera, BoundingBoxCamera, ThermalCamera, WideAngleCamera, LogicalCamera, GpuLidar, LogicalAudio, Environmental, Touch, OpticalFlow, RayLidar };

/** Orientation references supported by gz-sensors 10; Initial follows gz-sim startup. */
UENUM(BlueprintType)
enum class EImuOrientationReference : uint8 { Ned, Enu, Nwu, Initial, Custom };

/** Mounts use the portable model's FLU axes, metres and right-handed RPY radians. */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FSimSensorConfiguration
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Sensor") ESimSensorKind Kind = ESimSensorKind::Imu;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Sensor") FString SensorId;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Sensor") FString SensorName = TEXT("IMU");
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Sensor") bool bEnabled = true;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Sensor", meta=(ClampMin="0.01", ClampMax="1000")) double UpdateRateHz = 250;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Mount") FVector PositionFluM = FVector::ZeroVector;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Mount") FVector RotationFluRad = FVector::ZeroVector;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="IMU", meta=(ClampMin="0")) double AccelNoiseStdDev = 0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="IMU", meta=(ClampMin="0")) double GyroNoiseStdDev = 0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="IMU") FVector AccelBiasFrd = FVector::ZeroVector;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="IMU") FVector GyroBiasFrd = FVector::ZeroVector;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="IMU") int32 Seed = 1;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="IMU") bool bImuOrientationEnabled = true;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="IMU") EImuOrientationReference ImuOrientationReference = EImuOrientationReference::Ned;
    /** Custom frame to world NED, fixed-axis right-handed RPY in radians. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="IMU") FVector ImuCustomReferenceRpyNedRad = FVector::ZeroVector;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Sensor") FString DefinitionPath;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="SDF") FSensorSdfMetadata Sdf;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Noise") double NoiseStdDev = 0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Noise") double Bias = 0;
    /** Geographic preserves Xovium profiles; false uses Gazebo world-up altitude. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Atmosphere") bool bAtmosphereUseGeographicAltitude = true;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Barometer") double BarometerReferenceAltitudeM = 0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="GPS") EGpsGeoreference GpsGeoreference = EGpsGeoreference::BridgeLocal;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="GPS") FRealGpsConfiguration RealGps;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="GPS") double PositionNoiseM = .5;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="GPS") double VelocityNoiseMps = .1;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Magnetometer") FVector MagneticBiasTesla = FVector::ZeroVector;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Camera") FCameraConfiguration Camera;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Optical Flow") FOpticalFlowConfiguration OpticalFlow;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Segmentation") FSegmentationConfiguration Segmentation;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Bounding Boxes") FBoundingBoxConfiguration BoundingBox;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Thermal") FThermalCameraConfiguration Thermal;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Wide Angle") FWideAngleConfiguration WideAngle;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Logical Camera") FLogicalCameraConfiguration LogicalCamera;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Logical Audio") FLogicalAudioConfiguration LogicalAudio;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment") FEnvironmentalConfiguration Environmental;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Camera") int32 ImageWidth = 640;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Camera") int32 ImageHeight = 480;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Camera") double HorizontalFovRad = 1.0471975512;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Range") double MinRangeM = .1;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Range") double MaxRangeM = 100;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Lidar") FLidarConfiguration Lidar;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="GPU Lidar") FGpuLidarConfiguration GpuLidar;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Ray LiDAR") FRayLidarConfiguration RayLidar;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Lidar") int32 HorizontalSamples = 720;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Lidar") int32 VerticalSamples = 1;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Lidar") double HorizontalMinRad = -UE_DOUBLE_PI;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Lidar") double HorizontalMaxRad = UE_DOUBLE_PI;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Lidar") double VerticalMinRad = 0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Lidar") double VerticalMaxRad = 0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Contact") FString CollisionName;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Contact") FContactConfiguration Contact;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Touch") FTouchConfiguration Touch;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Optical Tactile") FOpticalTactileConfiguration OpticalTactile;
    /** Named per-channel SDF noise overrides. Existing scalar noise remains the fallback. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Noise") TMap<FName, FSensorNoiseConfiguration> NoiseModels;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Altimeter") bool bAltimeterUseInitialReference = true;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Altimeter") double AltimeterReferenceM = 0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Altimeter") double AltimeterPositionNoiseM = 0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Altimeter") double AltimeterVelocityNoiseMps = 0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="DVL") FDvlConfiguration Dvl;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Force Torque") FForceTorqueConfiguration ForceTorque;
    bool Validate(FString& Error) const;
};

/** One completed dynamics step. Positions/velocities are NED SI, attitude maps FRD to NED. */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FSensorPhysicsState
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadWrite, Category="Physics") int64 TimeUs = 0;
    /** Completed solver-step duration; zero asks the manager to use its declared fixed rate. */
    UPROPERTY(BlueprintReadWrite, Category="Physics") double PhysicsStepSeconds = 0;
    UPROPERTY(BlueprintReadWrite, Category="Physics") FVector PositionNedM = FVector::ZeroVector;
    UPROPERTY(BlueprintReadWrite, Category="Physics") FVector CenterOfMassNedM = FVector::ZeroVector;
    UPROPERTY(BlueprintReadWrite, Category="Physics") FQuat BodyFrdToNed = FQuat::Identity;
    UPROPERTY(BlueprintReadWrite, Category="Physics") FVector VelocityNedMps = FVector::ZeroVector;
    UPROPERTY(BlueprintReadWrite, Category="Physics") FVector AccelerationNedMps2 = FVector::ZeroVector;
    UPROPERTY(BlueprintReadWrite, Category="Physics") FVector AngularVelocityNedRadps = FVector::ZeroVector;
    UPROPERTY(BlueprintReadWrite, Category="Physics") FVector AngularAccelerationNedRadps2 = FVector::ZeroVector;
    UPROPERTY(BlueprintReadWrite, Category="Physics") FVector GravityNedMps2 = FVector(0, 0, 9.80665);
    UPROPERTY(BlueprintReadWrite, Category="Environment") double OriginLatitudeDeg = 47.397742;
    UPROPERTY(BlueprintReadWrite, Category="Environment") double OriginLongitudeDeg = 8.545594;
    UPROPERTY(BlueprintReadWrite, Category="Environment") double OriginAltitudeM = 489.4;
    UPROPERTY(BlueprintReadWrite, Category="Environment") FSensorAtmosphere Atmosphere;
    UPROPERTY(BlueprintReadWrite, Category="Environment") FVector WindNedMps = FVector::ZeroVector;
    UPROPERTY(BlueprintReadWrite, Category="Environment") FVector MagneticFieldNedTesla = FVector(.0000215, .0000011, .0000427);
    bool IsValid() const;
};

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FImuMeasurement
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="IMU") FGuid VehicleId;
    UPROPERTY(BlueprintReadOnly, Category="IMU") FString SensorId;
    UPROPERTY(BlueprintReadOnly, Category="IMU") int64 TimeUs = 0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="IMU") FVector SpecificForceFrdMps2 = FVector::ZeroVector;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="IMU") FVector AngularVelocityFrdRadps = FVector::ZeroVector;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="IMU") bool bHasOrientation = false;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="IMU") FQuat OrientationFrdToReference = FQuat::Identity;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="IMU") EImuOrientationReference OrientationReference = EImuOrientationReference::Ned;
    /** Diagonal covariance entries; off-diagonals are zero, matching Gazebo. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="IMU") FVector AccelerationVariance = FVector::ZeroVector;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="IMU") FVector AngularVelocityVariance = FVector::ZeroVector;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="IMU") FVector OrientationVariance = FVector::ZeroVector;
};

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FGpsMeasurement
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FGuid VehicleId;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FString SensorId;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") int64 TimeUs = 0;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") double LatitudeDeg = 0;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") double LongitudeDeg = 0;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") double AltitudeM = 0;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FVector VelocityNedMps = FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly, Category="GPS") bool bReceiverModel = false;
    UPROPERTY(BlueprintReadOnly, Category="GPS") bool bValidFix = true;
    UPROPERTY(BlueprintReadOnly, Category="GPS") bool bSpoofing = false;
    UPROPERTY(BlueprintReadOnly, Category="GPS") int32 FixType = 3;
    UPROPERTY(BlueprintReadOnly, Category="GPS") int32 SatellitesVisible = 0;
    UPROPERTY(BlueprintReadOnly, Category="GPS") int32 SatellitesUsed = 0;
    UPROPERTY(BlueprintReadOnly, Category="GPS") double HorizontalAccuracyM = 0;
    UPROPERTY(BlueprintReadOnly, Category="GPS") double VerticalAccuracyM = 0;
    UPROPERTY(BlueprintReadOnly, Category="GPS") double SpeedAccuracyMps = 0;
    UPROPERTY(BlueprintReadOnly, Category="GPS") double Hdop = 0;
    UPROPERTY(BlueprintReadOnly, Category="GPS") double Vdop = 0;
    UPROPERTY(BlueprintReadOnly, Category="GPS") ERealGpsQuality Quality = ERealGpsQuality::Normal;
    UPROPERTY(BlueprintReadOnly, Category="GPS") FString AlmanacSource;
    UPROPERTY(BlueprintReadOnly, Category="GPS") double AlmanacAgeSeconds = 0;
};

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FBarometerMeasurement
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FGuid VehicleId;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FString SensorId;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") int64 TimeUs = 0;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") bool bValid = true;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") double PressurePa = 101325;
    /** White-noise variance in Pa squared, excluding constant/startup bias. */
    UPROPERTY(BlueprintReadOnly, Category="Sensor") double PressureVariancePa2 = 0;
    /** gz-sensors 10.1.1 publishes sqrt(stddev) in its variance field; not SI variance. */
    UPROPERTY(BlueprintReadOnly, Category="Compatibility") double GazeboReportedVariance = 0;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") double TemperatureK = 288.15;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") double PressureAltitudeM = 0;
};

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FAltimeterMeasurement
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FGuid VehicleId;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FString SensorId;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") int64 TimeUs = 0;
    UPROPERTY(BlueprintReadWrite, Category="Sensor") double VerticalPositionM = 0;
    UPROPERTY(BlueprintReadWrite, Category="Sensor") double VerticalVelocityMps = 0;
    UPROPERTY(BlueprintReadWrite, Category="Sensor") double VerticalReferenceM = 0;
};

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FMagnetometerMeasurement
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FGuid VehicleId;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FString SensorId;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") int64 TimeUs = 0;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FVector FieldFrdTesla = FVector::ZeroVector;
};

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FAirspeedMeasurement
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FGuid VehicleId;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FString SensorId;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") int64 TimeUs = 0;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") bool bValid = true;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") double TemperatureK = 288.15;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") double AirDensityKgM3 = 1.225;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FVector RelativeAirVelocityFrdMps = FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") double DifferentialPressurePa = 0;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") double IndicatedAirspeedMps = 0;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") double TrueAirspeedMps = 0;
};

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FLidarMeasurement
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FGuid VehicleId;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FString SensorId;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") int64 TimeUs = 0;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") TArray<double> RangesM;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") TArray<FVector> PointsFrdM;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") TArray<bool> Hits;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") int32 HorizontalSamples = 0;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") int32 VerticalSamples = 0;
    /** False retains the legacy Blueprint publication contract (finite ranges/points). */
    UPROPERTY(BlueprintReadOnly, Category="Lidar") bool bHasScanMetadata = false;
    UPROPERTY(BlueprintReadOnly,Category="Lidar") bool bGpuRendered=false;
    UPROPERTY(BlueprintReadOnly,Category="Lidar") bool bHardwareRayTraced=false;
    /** All detected returns grouped by row-major beam index, then by range. */
    UPROPERTY(BlueprintReadOnly,Category="Lidar") TArray<FLidarEcho> Echoes;
    UPROPERTY(BlueprintReadOnly,Category="Lidar") int64 DeliveryTimeUs=0;
    UPROPERTY(BlueprintReadOnly,Category="Lidar") int64 SkippedCaptures=0;
    UPROPERTY(BlueprintReadOnly,Category="Lidar") int32 RenderFaceSize=0;
    /** Capture-time approximation/unavailability notes, also shown by F4. */
    UPROPERTY(BlueprintReadOnly,Category="Lidar") FString Diagnostic;
    UPROPERTY(BlueprintReadOnly, Category="Lidar") FString FrameId;
    UPROPERTY(BlueprintReadOnly, Category="Lidar") FVector PositionNedM = FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly, Category="Lidar") FQuat SensorFrdToNed = FQuat::Identity;
    UPROPERTY(BlueprintReadOnly, Category="Lidar") double MinRangeM = 0;
    UPROPERTY(BlueprintReadOnly, Category="Lidar") double MaxRangeM = 0;
    UPROPERTY(BlueprintReadOnly, Category="Lidar") double HorizontalMinRad = 0;
    UPROPERTY(BlueprintReadOnly, Category="Lidar") double HorizontalMaxRad = 0;
    UPROPERTY(BlueprintReadOnly, Category="Lidar") double HorizontalStepRad = 0;
    UPROPERTY(BlueprintReadOnly, Category="Lidar") double VerticalMinRad = 0;
    UPROPERTY(BlueprintReadOnly, Category="Lidar") double VerticalMaxRad = 0;
    UPROPERTY(BlueprintReadOnly, Category="Lidar") double VerticalStepRad = 0;
    UPROPERTY(BlueprintReadOnly, Category="Lidar") TArray<double> Intensities;
    /** Organized little-endian FRD XYZ/intensity float32, ring uint16: 18 bytes/point.
     * Invalid ranges are +/-infinity. Packed XYZ follows IEEE arithmetic (including NaN).
     * Safe Blueprint PointsFrdM uses zero for these invalid returns; inspect Hits first. */
    UPROPERTY(BlueprintReadOnly, Category="Lidar") TArray<uint8> PointCloudData;
    UPROPERTY(BlueprintReadOnly, Category="Lidar") int32 PointStep = 18;
    UPROPERTY(BlueprintReadOnly, Category="Lidar") int32 RowStep = 0;
    UPROPERTY(BlueprintReadOnly, Category="Lidar") bool bIsDense = false;
    bool Validate() const;
    bool MatchesConfiguration(const FSimSensorConfiguration& Config) const;

};

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FImageMeasurement
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FGuid VehicleId;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FString SensorId;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") int64 TimeUs = 0;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") TObjectPtr<UTextureRenderTarget2D> Texture = nullptr;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") int32 Width = 0;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") int32 Height = 0;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") bool bDepth = false;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") double DepthScaleToMetres = .01;
    /** Immutable, tightly packed row-major output. Mono16/depth bytes are little-endian. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Sensor") TArray<uint8> Pixels;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Sensor") ECameraPixelFormat PixelFormat=ECameraPixelFormat::Rgb8;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Sensor") int32 RowStrideBytes=0;
    UPROPERTY(BlueprintReadOnly,Category="Sensor") int64 DeliveryTimeUs=0;
    UPROPERTY(BlueprintReadOnly,Category="Sensor") int64 SkippedCaptures=0;
    UPROPERTY(BlueprintReadOnly,Category="Sensor") FCameraCalibration Calibration;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Sensor") FVector CapturePositionNedM=FVector::ZeroVector;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Sensor") FQuat CaptureFrdToNed=FQuat::Identity;

};

/** One indivisible RGBD capture: matching extent, calibration, pose and timestamps. */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FRgbdMeasurement
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly,Category="RGBD") FGuid VehicleId;
    UPROPERTY(BlueprintReadOnly,Category="RGBD") FString SensorId;
    UPROPERTY(BlueprintReadOnly,Category="RGBD") int64 TimeUs=0;
    UPROPERTY(BlueprintReadOnly,Category="RGBD") int64 DeliveryTimeUs=0;
    UPROPERTY(BlueprintReadOnly,Category="RGBD") int64 SkippedCaptures=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="RGBD") FImageMeasurement Color;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="RGBD") FImageMeasurement Depth;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="RGBD") bool bHasPointCloud=false;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="RGBD") FOrganizedPointCloudMeasurement PointCloud;
};

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FSimSensorStatus
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Sensor") bool bRunning = false;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") int64 SampleCount = 0;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FImuMeasurement LastMeasurement;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") int64 LastTimeUs = 0;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FString Diagnostic;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FGpsMeasurement LastGps;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FBarometerMeasurement LastBarometer;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FAltimeterMeasurement LastAltimeter;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FDvlMeasurement LastDvl;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FForceTorqueMeasurement LastForceTorque;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FMagnetometerMeasurement LastMagnetometer;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FAirspeedMeasurement LastAirspeed;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FLidarMeasurement LastLidar;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FContactMeasurement LastContact;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FImageMeasurement LastImage;
    UPROPERTY(BlueprintReadOnly,Category="Optical Flow") FOpticalFlowMeasurement LastOpticalFlow;
    UPROPERTY(BlueprintReadOnly,Category="Sensor") FOrganizedPointCloudMeasurement LastPointCloud;
    UPROPERTY(BlueprintReadOnly,Category="Sensor") FRgbdMeasurement LastRgbd;
    UPROPERTY(BlueprintReadOnly,Category="Sensor") FSegmentationMeasurement LastSegmentation;
    UPROPERTY(BlueprintReadOnly,Category="Sensor") FBoundingBoxMeasurement LastBoundingBox;
    UPROPERTY(BlueprintReadOnly,Category="Sensor") FThermalMeasurement LastThermal;
    UPROPERTY(BlueprintReadOnly,Category="Sensor") FLogicalCameraMeasurement LastLogicalCamera;
    UPROPERTY(BlueprintReadOnly,Category="Sensor") FLogicalAudioMeasurement LastLogicalAudio;
    UPROPERTY(BlueprintReadOnly,Category="Environment") FEnvironmentalMeasurement LastEnvironmental;
    UPROPERTY(BlueprintReadOnly,Category="Touch") FTouchMeasurement LastTouch;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FOpticalTactileMeasurement LastOpticalTactile;

};

namespace XoviumSensors
{
    XOVIUMSENSORCORE_API TArray<FName> NoiseChannels(ESimSensorKind Kind);
    XOVIUMSENSORCORE_API FString KindName(ESimSensorKind Kind);
    XOVIUMSENSORCORE_API bool ParseKind(const FString& Name, ESimSensorKind& Kind);
    XOVIUMSENSORCORE_API FSimSensorConfiguration Defaults(ESimSensorKind Kind);
    XOVIUMSENSORCORE_API FVector MountPosition(const FSensorPhysicsState& State, const FSimSensorConfiguration& Config);
    XOVIUMSENSORCORE_API FVector MountVelocity(const FSensorPhysicsState& State, const FSimSensorConfiguration& Config);
    XOVIUMSENSORCORE_API FQuat MountAttitude(const FSensorPhysicsState& State, const FSimSensorConfiguration& Config);
    /** World NED <-> ENU; same permutation is its inverse. */
    XOVIUMSENSORCORE_API FVector NedToEnu(const FVector& V);
    /** Gazebo world LOCAL (headed ENU) <-> geographic NED; heading rotates LOCAL into ENU about up. */
    XOVIUMSENSORCORE_API FVector GazeboLocalToNed(const FVector& V,double HeadingRad=0);
    XOVIUMSENSORCORE_API FVector NedToGazeboLocal(const FVector& V,double HeadingRad=0);
    XOVIUMSENSORCORE_API FQuat GazeboRotationToNed(const FQuat& SensorFluToLocal,double HeadingRad=0);
    XOVIUMSENSORCORE_API bool PositionNedToEcef(const FSensorPhysicsState& State,const FVector& PositionNedM,FVector& Out,FString& Error);
    /** WGS84 ECEF tangent-plane position and velocity at the receiver, or bridge-compatible projection. */
    XOVIUMSENSORCORE_API bool GeographicState(const FSensorPhysicsState& State, const FVector& PositionNedM,
        const FVector& VelocityNedMps, EGpsGeoreference Frame, FGpsMeasurement& Out, FString& Error);
    XOVIUMSENSORCORE_API FVector UnrealToNed(const FVector& V);
    XOVIUMSENSORCORE_API FVector UnrealAxialToNed(const FVector& V);
    XOVIUMSENSORCORE_API FQuat UnrealRotationToNed(const FQuat& Q);
    XOVIUMSENSORCORE_API FQuat FluRotationToFrd(const FQuat& Q);
    XOVIUMSENSORCORE_API FVector NedToUnreal(const FVector& V);
    XOVIUMSENSORCORE_API FQuat ImuReferenceToNed(const FSimSensorConfiguration& Config, const FQuat& InitialSensorToNed);
    XOVIUMSENSORCORE_API FQuat RpyRotation(const FVector& RpyRad);
    XOVIUMSENSORCORE_API FQuat FluRotation(const FVector& RpyRad);
    /** Inverse RPY conversion preserving coupled yaw/roll at pitch +/- pi/2. */
    XOVIUMSENSORCORE_API FVector QuaternionRpy(const FQuat& Q);
    XOVIUMSENSORCORE_API FVector FluToFrd(const FVector& V);
    XOVIUMSENSORCORE_API FTransform MountToUnreal(const FSimSensorConfiguration& Config);
}
