#pragma once
#include "Components/SceneComponent.h"
#include "SensorTypes.h"
#include "SimSensorComponent.generated.h"

class USensorManagerComponent;
/** Prepared native resources stay alive with queued commands; no UObjects belong here. */
struct FSensorPreparedResources { virtual ~FSensorPreparedResources() = default; };
UCLASS(Abstract, Blueprintable, ClassGroup=(Xovium), meta=(BlueprintSpawnableComponent))
class XOVIUMSENSORCORE_API USimSensorComponent : public USceneComponent
{
    GENERATED_BODY()
public:
    USimSensorComponent();
    virtual bool PrepareConfiguration(const FSimSensorConfiguration& Config, TSharedPtr<FSensorPreparedResources>& Resources, FString& Error) const { return true; }
    virtual bool SupportsKind(ESimSensorKind Kind) const { return Kind == ESimSensorKind::Imu; }
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FSimSensorConfiguration Configuration;
    UFUNCTION(BlueprintPure, Category="Sensor") FSimSensorStatus GetSensorStatus() const { return Status; }
    /** Game-thread read-only view, valid until the next configuration/sample. Avoids copying large image arrays. */
    const FSimSensorStatus& GetNativeSensorStatus() const { return Status; }
    UFUNCTION(BlueprintPure, Category="Sensor") FGuid GetSensorVehicleId() const;
    UFUNCTION(BlueprintCallable, Category="Sensor") bool ConfigureSensor(const FSimSensorConfiguration& Config);
    UFUNCTION(BlueprintCallable, Category="Sensor") bool SetSensorEnabled(bool bEnabled);
    UFUNCTION(BlueprintCallable, Category="Sensor") bool SetSensorUpdateRate(double RateHz);
    UFUNCTION(BlueprintCallable, Category="Sensor") void StartSensor();
    UFUNCTION(BlueprintCallable, Category="Sensor") void StopSensor();
    UFUNCTION(BlueprintCallable, Category="Sensor") void ResetSensor();
    /** Both Boolean values are events, matching Gazebo. -1 captures at the next fresh boundary. */
    UFUNCTION(BlueprintCallable,Category="Sensor|Camera|Trigger") bool TriggerCapture(bool bTriggerValue=true,int64 AtTimeUs=-1);
    UFUNCTION(BlueprintPure,Category="Sensor|Camera|Trigger") FCameraTriggerStatus GetTriggerStatus() const;
    static bool SupportsTriggeredCapture(ESimSensorKind Kind);
    UFUNCTION(BlueprintCallable, Category="Sensor") bool PublishImuMeasurement(FImuMeasurement Measurement);
    UFUNCTION(BlueprintCallable, Category="Sensor") bool PublishDvlMeasurement(FDvlMeasurement Measurement);
    UFUNCTION(BlueprintCallable, Category="Sensor") bool PublishForceTorqueMeasurement(FForceTorqueMeasurement Measurement);
    UFUNCTION(BlueprintCallable, Category="Sensor") bool PublishAltimeterMeasurement(FAltimeterMeasurement Measurement);
    UFUNCTION(BlueprintCallable, Category="Sensor") bool PublishGpsMeasurement(FGpsMeasurement Measurement);
    UFUNCTION(BlueprintCallable, Category="Sensor") bool PublishBarometerMeasurement(FBarometerMeasurement Measurement);
    UFUNCTION(BlueprintCallable, Category="Sensor") bool PublishMagnetometerMeasurement(FMagnetometerMeasurement Measurement);
    UFUNCTION(BlueprintCallable, Category="Sensor") bool PublishAirspeedMeasurement(FAirspeedMeasurement Measurement);
    UFUNCTION(BlueprintCallable, Category="Sensor") bool PublishLidarMeasurement(FLidarMeasurement Measurement);
    UFUNCTION(BlueprintCallable, Category="Sensor") bool PublishContactMeasurement(FContactMeasurement Measurement);
    UFUNCTION(BlueprintCallable, Category="Sensor") bool PublishImageMeasurement(FImageMeasurement Measurement);
    UFUNCTION(BlueprintCallable, Category="Sensor") bool PublishOpticalTactileMeasurement(FOpticalTactileMeasurement Measurement);
    UFUNCTION(BlueprintCallable,Category="Sensor") bool PublishRgbdMeasurement(FRgbdMeasurement Measurement);
    UFUNCTION(BlueprintCallable,Category="Sensor") bool PublishSegmentationMeasurement(FSegmentationMeasurement Measurement);
    UFUNCTION(BlueprintCallable,Category="Sensor") bool PublishBoundingBoxMeasurement(FBoundingBoxMeasurement Measurement);
    UFUNCTION(BlueprintCallable,Category="Sensor") bool PublishLogicalCameraMeasurement(FLogicalCameraMeasurement Measurement);
    UFUNCTION(BlueprintCallable,Category="Sensor") bool PublishLogicalAudioMeasurement(FLogicalAudioMeasurement Measurement);
    UFUNCTION(BlueprintCallable,Category="Sensor") bool PublishEnvironmentalMeasurement(FEnvironmentalMeasurement Measurement);
    UFUNCTION(BlueprintCallable,Category="Sensor|Optical Flow") bool PublishOpticalFlowMeasurement(FOpticalFlowMeasurement Measurement);
    UFUNCTION(BlueprintCallable,Category="Sensor|Touch") bool PublishTouchMeasurement(FTouchMeasurement Measurement);
    UFUNCTION(BlueprintCallable,Category="Sensor") bool PublishThermalMeasurement(FThermalMeasurement Measurement);
    UFUNCTION(BlueprintCallable,Category="Sensor") bool PublishDepthFrame(FImageMeasurement Depth,FOrganizedPointCloudMeasurement PointCloud);
    /** Applies a named SDF noise override; missing channels use legacy white noise.
     * Only pass dt for sensor models whose Gazebo implementation advances bias.
     */
    UFUNCTION(BlueprintCallable, Category="Sensor|Noise") double ApplyConfiguredNoise(FName Channel, double Input, double DeltaTimeSeconds = 0, double LegacyStdDev = 0);
    UFUNCTION(BlueprintImplementableEvent, Category="Sensor") void OnSensorInitialized();
    UFUNCTION(BlueprintImplementableEvent, Category="Sensor") void OnSensorStarted();
    UFUNCTION(BlueprintImplementableEvent, Category="Sensor") void OnSensorStopped();
    UFUNCTION(BlueprintImplementableEvent, Category="Sensor") void OnSensorConfigurationChanged();
    UFUNCTION(BlueprintNativeEvent, Category="Sensor") void OnSampleSensor(const FSensorPhysicsState& State);
    virtual void OnSampleSensor_Implementation(const FSensorPhysicsState& State);
    virtual void OnComponentDestroyed(bool bDestroyingHierarchy) override;
protected:
    FRandomStream Random;
    USensorManagerComponent* GetSensorManager() const{return Manager;}
    /** Events may request a sample at a fresh boundary without shifting periodic status sampling. */
    virtual bool HasPendingBoundarySample() const{return false;}
    double GaussianNoise(double StandardDeviation);
    void SetDiagnostic(const FString& Message) { Status.Diagnostic = Message; }
    double SamplingDeltaSeconds = 0;
    virtual void PreparePhysicsState(const FSensorPhysicsState& State) {}
    virtual void DeliverPendingCapture(const FSensorPhysicsState& State) {}
    virtual bool PrepareTriggeredCapture(const FSensorPhysicsState& State) { return true; }
    virtual bool HasPendingCapture() const { return false; }
    virtual void SensorReset() {}
    virtual void ConfigurationApplied() {}
    virtual void ApplyPreparedResources(TSharedPtr<FSensorPreparedResources> Resources) {}
    virtual void ReleaseResources() {}
    bool CanContinueSampling() const;
    bool IsManagedSensor() const;
    bool BeginPublication(ESimSensorKind Expected);
    void Stamp(FGuid& Vehicle, FString& Sensor, int64& Time);
private:
    friend class USensorManagerComponent;
    void InitializeSensor(USensorManagerComponent* OwnerManager, const FSimSensorConfiguration& Config, TSharedPtr<FSensorPreparedResources> Resources);
    void ApplyConfiguration(const FSimSensorConfiguration& Config, TSharedPtr<FSensorPreparedResources> Resources);
    void ResetInternal();
    void Shutdown();
    void Sample(const FSensorPhysicsState& State);
    void PrepareStep(const FSensorPhysicsState& State);
    FCameraTriggerStatus TriggerStatus;
    bool bTriggerPending=false;
    UPROPERTY() TObjectPtr<USensorManagerComponent> Manager;
    UPROPERTY() FSimSensorStatus Status;
    TMap<FName, FSensorNoiseModel> NoiseStates;
    int32 ActiveNoiseSeed = 0;
    int64 PreviousSamplingTimeUs = -1;
    double NextDueUs = 0;
    int64 SamplingTimeUs = 0;
    bool bSampling = false;
    bool bPublished = false;
};
