#pragma once
#include "Components/ActorComponent.h"
#include "SensorTypes.h"
#include "SensorSdfLibrary.h"
#include "SensorManagerComponent.generated.h"

class USimSensorComponent;
struct FSensorPreparedResources;
class USensorDefinition;
class USensorWorldSubsystem;

USTRUCT()
struct FPendingSensorCommand
{
    GENERATED_BODY()
    // 0 add, 1 configure, 2 remove, 3 reset, 4 replace all, 5 trigger batch, 6 touch arm
    int32 Operation = 0;
    UPROPERTY() FSimSensorConfiguration Config;
    TSharedPtr<FSensorPreparedResources> Resources;
    UPROPERTY() TSubclassOf<USimSensorComponent> SensorClass;
    UPROPERTY() TArray<FString> TriggerIds;
    int64 TriggerTimeUs=-1;
    bool bTouchArmed=false;
};

UCLASS(ClassGroup=(Xovium), meta=(BlueprintSpawnableComponent))
class XOVIUMSENSORCORE_API USensorManagerComponent : public UActorComponent
{
    GENERATED_BODY()
public:
    USensorManagerComponent();
    /** Provider declares its completed-step rate before adding sensors; not a sensor clock override. */
    UFUNCTION(BlueprintCallable, Category="Sensor|Physics") bool SetPhysicsRateHz(double RateHz);
    UFUNCTION(BlueprintPure, Category="Sensor|Physics") double GetPhysicsRateHz() const { return PhysicsRateHz; }
    int64 GetLastPhysicsTimeUs() const { return LastTimeUs; }
    UPROPERTY(Transient, DuplicateTransient, BlueprintReadOnly, Category="Sensor") FGuid VehicleId;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FString LastError;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") TArray<FString> ImportDiagnostics;
    UPROPERTY(BlueprintReadOnly, Category="Sensor") FString ModelKey = TEXT("vehicle");
    UFUNCTION(BlueprintCallable, Category="Sensor") FString AddSensor(TSubclassOf<USimSensorComponent> SensorClass, FSimSensorConfiguration Config);
    UFUNCTION(BlueprintCallable, Category="Sensor") FString AddFromDefinition(USensorDefinition* Definition);
    UFUNCTION(BlueprintCallable, Category="Sensor") FString AddGenericImu();
    UFUNCTION(BlueprintCallable, Category="Sensor") FString AddGenericSensor(ESimSensorKind Kind);
    UFUNCTION(BlueprintPure, Category="Sensor") static FSimSensorConfiguration DefaultConfiguration(ESimSensorKind Kind) { return XoviumSensors::Defaults(Kind); }
    static TSubclassOf<USimSensorComponent> ClassForKind(ESimSensorKind Kind);
    UFUNCTION(BlueprintCallable, Category="Sensor") bool RemoveSensor(const FString& Id);
    UFUNCTION(BlueprintCallable, Category="Sensor") bool EnableSensor(const FString& Id, bool bEnabled);
    UFUNCTION(BlueprintCallable, Category="Sensor") bool ConfigureSensor(const FString& Id, const FSimSensorConfiguration& Config);
    UFUNCTION(BlueprintCallable, Category="Sensor") bool MoveSensor(const FString& Id, FVector PositionFluM, FVector RotationFluRad);
    UFUNCTION(BlueprintCallable, Category="Sensor") bool ResetSensor(const FString& Id);
    UFUNCTION(BlueprintCallable,Category="Sensor|Touch") bool ArmTouchSensor(const FString& Id,bool bArmed);
    /** A synchronized group waits for all selected cameras, then captures the same fresh state. */
    UFUNCTION(BlueprintCallable,Category="Sensor|Camera|Trigger") bool TriggerSensors(const TArray<FString>& Ids,int64 AtTimeUs=-1);
    UFUNCTION(BlueprintCallable,Category="Sensor|Camera|Trigger") bool TriggerSensor(const FString& Id,int64 AtTimeUs=-1);
    UFUNCTION(BlueprintCallable, Category="Sensor") void ResetAllSensors();
    UFUNCTION(BlueprintPure, Category="Sensor") USimSensorComponent* GetSensor(const FString& Id) const;
    UFUNCTION(BlueprintPure, Category="Sensor") TArray<USimSensorComponent*> GetAllSensors() const;
    UFUNCTION(BlueprintCallable, Category="Sensor") bool LoadModel(const FString& ModelPath);
    UFUNCTION(BlueprintCallable, Category="Sensor") bool SaveSensorConfiguration();
    UFUNCTION(BlueprintCallable, Category="Sensor") bool LoadSensorConfiguration();
    /** Validate and prepare all standalone definitions before queuing one step-boundary transaction. */
    UFUNCTION(BlueprintCallable,Category="Sensor|SDF") bool ImportSdfSensors(const TArray<FString>& Definitions,const FSensorSdfImportOptions& Options,bool bReplaceExisting,TArray<FString>& SensorIds,TArray<FSensorSdfDiagnostic>& Diagnostics);
    /** Append all sensors produced by one standalone sensor/system-plugin file. */
    UFUNCTION(BlueprintCallable,Category="Sensor|SDF") bool ImportSdfDefinitionsFile(const FString& Path,const FSensorSdfImportOptions& Options,TArray<FString>& SensorIds,TArray<FSensorSdfDiagnostic>& Diagnostics);
    /** Compatibility entry point; SensorId is the first created ID for plugin batches. */
    UFUNCTION(BlueprintCallable,Category="Sensor|SDF") bool ImportSdfFile(const FString& Path,const FSensorSdfImportOptions& Options,FString& SensorId,TArray<FSensorSdfDiagnostic>& Diagnostics);
    UFUNCTION(BlueprintPure, Category="Sensor") FString GetProfilePath() const;
    void SetProfileIdentity(const FString& Key, int32 Instance);
    bool HasPendingChanges() const { return !Pending.IsEmpty() || !Applying.IsEmpty(); }
    void SubmitPhysicsState(const FSensorPhysicsState& State);
    bool CanPublish(const USimSensorComponent* Sensor) const;
    void Publish(const FImuMeasurement& Measurement);
    void Publish(const FAltimeterMeasurement& Measurement);
    void Publish(const FDvlMeasurement& Measurement);
    void Publish(const FForceTorqueMeasurement& Measurement);
    void Publish(const FGpsMeasurement& Measurement);
    void Publish(const FBarometerMeasurement& Measurement);
    void Publish(const FMagnetometerMeasurement& Measurement);
    void Publish(const FAirspeedMeasurement& Measurement);
    void Publish(const FLidarMeasurement& Measurement);
    void Publish(const FContactMeasurement& Measurement);
    void Publish(const FImageMeasurement& Measurement);
    void Publish(const FOpticalTactileMeasurement& Measurement);
    void Publish(const FRgbdMeasurement& Measurement);
    void Publish(const FSegmentationMeasurement& Measurement);
    void Publish(const FBoundingBoxMeasurement& Measurement);
    void Publish(const FThermalMeasurement& Measurement);
    void Publish(const FLogicalCameraMeasurement& Measurement);
    void Publish(const FLogicalAudioMeasurement& Measurement);
    void Publish(const FEnvironmentalMeasurement& Measurement);
    void Publish(const FTouchMeasurement& Measurement);
    void Publish(const FOpticalFlowMeasurement& Measurement);
    void Publish(const FOrganizedPointCloudMeasurement& Measurement);
    void ForgetSensor(USimSensorComponent* Sensor);
    virtual void OnRegister() override;
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;
    virtual void OnComponentDestroyed(bool bDestroyingHierarchy) override;
private:
    friend class USensorWorldSubsystem;
    void Advance(const FSensorPhysicsState& State);
    void ApplyPending();
    void CancelTriggersFor(const FString& Id);
    void DispatchTriggers(const FSensorPhysicsState& State);
    void RemoveInternal(const FString& Id);
    void Shutdown();
    bool Reject(const FString& Error);
    bool ValidateConfiguration(const FSimSensorConfiguration& Config, FString& Error) const;
    double PhysicsRateHz = 250;
    UPROPERTY() TArray<TObjectPtr<USimSensorComponent>> Sensors;
    UPROPERTY() TArray<FPendingSensorCommand> Pending;
    UPROPERTY() TArray<FPendingSensorCommand> Applying;
    UPROPERTY() TArray<FPendingSensorCommand> ScheduledTriggers;
    UPROPERTY() TObjectPtr<USensorWorldSubsystem> Bus;
    TSet<FString> ReservedIds;
    TSet<FString> PendingRemoval;
    int64 LastTimeUs = -1;
    int32 ProfileInstance = 0;
    bool bAdvancing = false;
    bool bShuttingDown = false;
};
