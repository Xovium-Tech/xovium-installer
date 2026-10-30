#pragma once
#include "SensorEnvironmentalDataset.h"
#include "Subsystems/WorldSubsystem.h"
#include "SensorTypes.h"
#include "SensorRecordingTypes.h"
#include "SensorAnnotationTypes.h"
#include "SensorThermalTypes.h"
#include "SensorWorldSubsystem.generated.h"

DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FOnOpticalFlowMeasurement,const FOpticalFlowMeasurement&,Measurement);
DECLARE_MULTICAST_DELEGATE_OneParam(FOnNativeOpticalFlowMeasurement,const FOpticalFlowMeasurement&);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FOnTouchMeasurement,const FTouchMeasurement&,Measurement);
DECLARE_MULTICAST_DELEGATE_OneParam(FOnNativeTouchMeasurement,const FTouchMeasurement&);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FOnEnvironmentalMeasurement,const FEnvironmentalMeasurement&,Measurement);
DECLARE_MULTICAST_DELEGATE_OneParam(FOnNativeEnvironmentalMeasurement,const FEnvironmentalMeasurement&);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FOnLogicalAudioMeasurement,const FLogicalAudioMeasurement&,Measurement);
DECLARE_MULTICAST_DELEGATE_OneParam(FOnNativeLogicalAudioMeasurement,const FLogicalAudioMeasurement&);

DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FOnLogicalCameraMeasurement,const FLogicalCameraMeasurement&,Measurement);
DECLARE_MULTICAST_DELEGATE_OneParam(FOnNativeLogicalCameraMeasurement,const FLogicalCameraMeasurement&);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FOnRgbdMeasurement,const FRgbdMeasurement&,Measurement);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FOnSegmentationMeasurement,const FSegmentationMeasurement&,Measurement);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FOnBoundingBoxMeasurement,const FBoundingBoxMeasurement&,Measurement);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FOnThermalMeasurement,const FThermalMeasurement&,Measurement);
DECLARE_MULTICAST_DELEGATE_OneParam(FOnNativeRgbdMeasurement,const FRgbdMeasurement&);
DECLARE_MULTICAST_DELEGATE_OneParam(FOnNativeSegmentationMeasurement,const FSegmentationMeasurement&);
DECLARE_MULTICAST_DELEGATE_OneParam(FOnNativeBoundingBoxMeasurement,const FBoundingBoxMeasurement&);
DECLARE_MULTICAST_DELEGATE_OneParam(FOnNativeThermalMeasurement,const FThermalMeasurement&);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FOnOrganizedPointCloudMeasurement,const FOrganizedPointCloudMeasurement&,Measurement);
DECLARE_MULTICAST_DELEGATE_OneParam(FOnNativeOrganizedPointCloudMeasurement,const FOrganizedPointCloudMeasurement&);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FOnOpticalTactileMeasurement,const FOpticalTactileMeasurement&,Measurement);
DECLARE_MULTICAST_DELEGATE_OneParam(FOnNativeOpticalTactileMeasurement,const FOpticalTactileMeasurement&);
class USensorManagerComponent;
class FSensorRecorder;
class UPrimitiveComponent;
class FSensorContactCollector;
struct FRawSensorContactFrame;
DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FOnForceTorqueMeasurement, const FForceTorqueMeasurement&, Measurement);
DECLARE_MULTICAST_DELEGATE_OneParam(FOnNativeForceTorqueMeasurement, const FForceTorqueMeasurement&);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FOnDvlMeasurement, const FDvlMeasurement&, Measurement);
DECLARE_MULTICAST_DELEGATE_OneParam(FOnNativeDvlMeasurement, const FDvlMeasurement&);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FOnAltimeterMeasurement, const FAltimeterMeasurement&, Measurement);
DECLARE_MULTICAST_DELEGATE_OneParam(FOnNativeAltimeterMeasurement, const FAltimeterMeasurement&);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FOnImuMeasurement, const FImuMeasurement&, Measurement);
DECLARE_MULTICAST_DELEGATE_OneParam(FOnNativeImuMeasurement, const FImuMeasurement&);

DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FOnGpsMeasurement, const FGpsMeasurement&, Measurement);
DECLARE_MULTICAST_DELEGATE_OneParam(FOnNativeGpsMeasurement, const FGpsMeasurement&);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FOnBarometerMeasurement, const FBarometerMeasurement&, Measurement);
DECLARE_MULTICAST_DELEGATE_OneParam(FOnNativeBarometerMeasurement, const FBarometerMeasurement&);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FOnMagnetometerMeasurement, const FMagnetometerMeasurement&, Measurement);
DECLARE_MULTICAST_DELEGATE_OneParam(FOnNativeMagnetometerMeasurement, const FMagnetometerMeasurement&);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FOnAirspeedMeasurement, const FAirspeedMeasurement&, Measurement);
DECLARE_MULTICAST_DELEGATE_OneParam(FOnNativeAirspeedMeasurement, const FAirspeedMeasurement&);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FOnLidarMeasurement, const FLidarMeasurement&, Measurement);
DECLARE_MULTICAST_DELEGATE_OneParam(FOnNativeLidarMeasurement, const FLidarMeasurement&);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FOnContactMeasurement, const FContactMeasurement&, Measurement);
DECLARE_MULTICAST_DELEGATE_OneParam(FOnNativeContactMeasurement, const FContactMeasurement&);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FOnImageMeasurement, const FImageMeasurement&, Measurement);
DECLARE_MULTICAST_DELEGATE_OneParam(FOnNativeImageMeasurement, const FImageMeasurement&);

/** No Tick: vehicle dynamics submit each completed physics state on the game thread. */
UCLASS()
class XOVIUMSENSORCORE_API USensorWorldSubsystem : public UWorldSubsystem
{
    GENERATED_BODY()
public:
    /** Start a new, uniquely named recording; no widget or render dependency. */
    UFUNCTION(BlueprintCallable,Category="Sensor|Recording") bool StartRecording(const FSensorRecordingOptions& Options);
    /** Stop accepting data and drain the bounded writer queue before returning. */
    UFUNCTION(BlueprintCallable,Category="Sensor|Recording") bool StopRecording();
    UFUNCTION(BlueprintPure,Category="Sensor|Recording") FSensorRecordingStatus GetRecordingStatus() const;
    UPROPERTY(BlueprintReadOnly,Category="Sensor|Recording") FString RecordingError;
    void RecordSensorEvent(USensorManagerComponent* Manager,const FString& Event,const FSimSensorConfiguration& Configuration,const FString& ClassPath);
    UPROPERTY(BlueprintAssignable,Category="Sensor") FOnLogicalAudioMeasurement OnLogicalAudioMeasurement;
    FOnNativeLogicalAudioMeasurement OnNativeLogicalAudioMeasurement;
    UPROPERTY(BlueprintAssignable,Category="Sensor") FOnEnvironmentalMeasurement OnEnvironmentalMeasurement;
    FOnNativeEnvironmentalMeasurement OnNativeEnvironmentalMeasurement;
    void Publish(USensorManagerComponent* Manager,const FEnvironmentalMeasurement& Measurement);
    UPROPERTY(BlueprintAssignable,Category="Sensor|Optical Flow") FOnOpticalFlowMeasurement OnOpticalFlowMeasurement;
    FOnNativeOpticalFlowMeasurement OnNativeOpticalFlowMeasurement;
    void Publish(USensorManagerComponent* Manager,const FOpticalFlowMeasurement& Measurement);
    UPROPERTY(BlueprintAssignable,Category="Sensor|Touch") FOnTouchMeasurement OnTouchMeasurement;
    FOnNativeTouchMeasurement OnNativeTouchMeasurement;
    void Publish(USensorManagerComponent* Manager,const FTouchMeasurement& Measurement);
    void Publish(USensorManagerComponent* Manager,const FLogicalAudioMeasurement& Measurement);
    bool SetLogicalAudioSource(ULogicalAudioSensorComponent* Source);
    void RemoveLogicalAudioSource(ULogicalAudioSensorComponent* Source);
    bool QueueLogicalAudioPlayback(ULogicalAudioSensorComponent* Source,bool bPlaying,bool bReset=false);
    void AdvanceLogicalAudioSources(int64 BoundaryUs);
    bool IsLogicalAudioSourceActive(const FGuid& Vehicle,const FString& Id) const;
    const TArray<FLogicalAudioSourceState>& GetLogicalAudioSourceSnapshot() const {return LogicalAudioSnapshot;}
    UFUNCTION(BlueprintPure,Category="Sensor|Logical Audio") TArray<FLogicalAudioSourceState> EnumerateLogicalAudioSources() const {return LogicalAudioSnapshot;}
    UFUNCTION(BlueprintPure,Category="Sensor|Logical Audio") int64 GetLogicalAudioSnapshotBuildCount() const {return LogicalAudioSnapshotBuildCount;}
    UPROPERTY(BlueprintReadOnly,Category="Sensor|Logical Audio") FString LogicalAudioError;
    /** Explicit model metadata is applied at the next shared physics boundary. */
    UFUNCTION(BlueprintCallable,Category="Sensor|Model") bool SetLogicalModel(AActor* Actor,const FSensorModelConfiguration& Configuration);
    UFUNCTION(BlueprintCallable,Category="Sensor|Model") bool RemoveLogicalModel(AActor* Actor);
    UFUNCTION(BlueprintPure,Category="Sensor|Model") TArray<FSensorModelPose> EnumerateLogicalModels() const {return LogicalModelSnapshot;}
    UFUNCTION(BlueprintCallable,Category="Sensor|Model") FString LogicalModelId(AActor* Actor);
    UPROPERTY(BlueprintReadOnly,Category="Sensor|Model") FString LogicalModelError;
    UPROPERTY(BlueprintReadOnly,Category="Sensor|Model") FString LogicalSnapshotDiagnostic;
    UFUNCTION(BlueprintCallable,Category="Sensor|Model") TArray<FSensorModelPose> CaptureLogicalModels(const FSensorPhysicsState& State);
    UFUNCTION(BlueprintPure,Category="Sensor|Model") int64 GetLogicalSnapshotBuildCount() const {return LogicalSnapshotBuildCount;}
    const TArray<FSensorModelPose>& GetLogicalModelSnapshot(int64 BoundaryUs);
    UPROPERTY(BlueprintAssignable,Category="Sensor") FOnLogicalCameraMeasurement OnLogicalCameraMeasurement;
    FOnNativeLogicalCameraMeasurement OnNativeLogicalCameraMeasurement;
    void Publish(USensorManagerComponent* Manager,const FLogicalCameraMeasurement& Measurement);
    /** Surface edits apply at the next newer shared physics boundary. */
    UFUNCTION(BlueprintCallable,Category="Sensor|Thermal") bool SetThermalSurface(AActor* Actor,const FThermalSurfaceConfiguration& Configuration);
    UFUNCTION(BlueprintCallable,Category="Sensor|Thermal") bool RemoveThermalSurface(const FString& SourceId,AActor* ExpectedActor=nullptr);
    UFUNCTION(BlueprintPure,Category="Sensor|Thermal") TArray<FThermalSurfaceConfiguration> EnumerateThermalSurfaces() const;
    UPROPERTY(BlueprintReadOnly,Category="Sensor|Thermal") FString ThermalSurfaceError;
    const TArray<FSensorThermalSurface>& GetThermalSurfaceSnapshot() const {return ThermalSurfaceSnapshot;}
    /** Surface edits apply at the next newer shared physics boundary. */
    UFUNCTION(BlueprintCallable,Category="Sensor|Lidar") bool SetLidarSurface(AActor* Actor,const FSensorLidarSurfaceConfiguration& Configuration);
    UFUNCTION(BlueprintCallable,Category="Sensor|Lidar") bool RemoveLidarSurface(const FString& SourceId,AActor* ExpectedActor=nullptr);
    UFUNCTION(BlueprintPure,Category="Sensor|Lidar") TArray<FSensorLidarSurfaceConfiguration> EnumerateLidarSurfaces() const;
    UPROPERTY(BlueprintReadOnly,Category="Sensor|Lidar") FString LidarSurfaceError;
    const TArray<FSensorLidarSurface>& GetLidarSurfaceSnapshot() const {return LidarSurfaceSnapshot;}
    /** Label transactions apply once at the next strictly newer shared boundary. */
    UFUNCTION(BlueprintCallable,Category="Sensor|Labels") bool SetVisualLabel(AActor* Actor,const FSensorLabelConfiguration& Configuration);
    UFUNCTION(BlueprintCallable,Category="Sensor|Labels") bool RemoveVisualLabel(const FString& ObjectKey,AActor* ExpectedActor=nullptr);
    UFUNCTION(BlueprintPure,Category="Sensor|Labels") TArray<FSensorObjectIdentity> EnumerateVisualLabels() const;
    UPROPERTY(BlueprintReadOnly,Category="Sensor|Labels") FString AnnotationError;
    const TArray<FSensorLabeledObject>& GetVisualLabelSnapshot() const {return VisualLabelSnapshot;}
    /** Queued once for all managers at the next strictly newer simulation boundary. */
    UFUNCTION(BlueprintCallable, Category="Sensor|Environment") bool SetEnvironment(const FSensorEnvironmentOverride& Configuration);
    UFUNCTION(BlueprintPure, Category="Sensor|Environment") FSensorEnvironmentOverride GetEnvironment() const { return Environment; }
    UFUNCTION(BlueprintPure, Category="Sensor|Environment") bool HasPendingEnvironment() const { return bEnvironmentPending||!PendingVectorFields.IsEmpty()||!PendingEnvironmentalDatasets.IsEmpty(); }
    UPROPERTY(BlueprintReadOnly, Category="Sensor|Environment") FString EnvironmentError;
    UFUNCTION(BlueprintCallable, Category="Sensor|Environment") bool SetVectorField(FName Name, const FSensorVectorField& Field);
    UFUNCTION(BlueprintCallable, Category="Sensor|Environment") bool RemoveVectorField(FName Name);
    UFUNCTION(BlueprintPure, Category="Sensor|Environment") bool HasVectorField(FName Name) const { return VectorFields.Contains(Name); }
    UFUNCTION(BlueprintPure, Category="Sensor|Environment") bool SampleVectorField(FName Name, FVector PositionNedM, double TimeSeconds, FVector& Value) const;
    /** Compile now; commit the complete dataset at the next fresh world physics boundary. */
    UFUNCTION(BlueprintCallable,Category="Sensor|Environment") bool SetEnvironmentalDataset(FName DatasetId,const FSensorEnvironmentalDataset& Dataset);
    /** Prepare a JSON/CSV file once, then atomically replace shared data at the next fresh boundary. */
    UFUNCTION(BlueprintCallable,Category="Sensor|Environment") bool LoadEnvironmentalDatasetFile(FName DatasetId,const FString& File,EEnvironmentalFileFormat Format,const FEnvironmentalCsvOptions& CsvOptions);
    UFUNCTION(BlueprintCallable,Category="Sensor|Environment") bool RemoveEnvironmentalDataset(FName DatasetId);
    UFUNCTION(BlueprintPure,Category="Sensor|Environment") TArray<FEnvironmentalDatasetInfo> EnumerateEnvironmentalDatasets() const;
    TSharedPtr<const FCompiledSensorEnvironmentalDataset> GetEnvironmentalDataset(FName DatasetId) const;
    UPROPERTY(BlueprintAssignable, Category="Sensor") FOnDvlMeasurement OnDvlMeasurement;
    FOnNativeDvlMeasurement OnNativeDvlMeasurement;
    UPROPERTY(BlueprintAssignable, Category="Sensor") FOnForceTorqueMeasurement OnForceTorqueMeasurement;
    FOnNativeForceTorqueMeasurement OnNativeForceTorqueMeasurement;
    void Publish(USensorManagerComponent* Manager, const FForceTorqueMeasurement& Measurement);
    void Publish(USensorManagerComponent* Manager, const FDvlMeasurement& Measurement);
    UPROPERTY(BlueprintAssignable, Category="Sensor") FOnAltimeterMeasurement OnAltimeterMeasurement;
    FOnNativeAltimeterMeasurement OnNativeAltimeterMeasurement;
    void Publish(USensorManagerComponent* Manager, const FAltimeterMeasurement& Measurement);
    UPROPERTY(BlueprintAssignable, Category="Sensor") FOnImuMeasurement OnImuMeasurement;
    FOnNativeImuMeasurement OnNativeImuMeasurement;
    UPROPERTY(BlueprintAssignable, Category="Sensor") FOnGpsMeasurement OnGpsMeasurement;
    FOnNativeGpsMeasurement OnNativeGpsMeasurement;
    void Publish(USensorManagerComponent* Manager, const FGpsMeasurement& Measurement);
    UPROPERTY(BlueprintAssignable, Category="Sensor") FOnBarometerMeasurement OnBarometerMeasurement;
    FOnNativeBarometerMeasurement OnNativeBarometerMeasurement;
    void Publish(USensorManagerComponent* Manager, const FBarometerMeasurement& Measurement);
    UPROPERTY(BlueprintAssignable, Category="Sensor") FOnMagnetometerMeasurement OnMagnetometerMeasurement;
    FOnNativeMagnetometerMeasurement OnNativeMagnetometerMeasurement;
    void Publish(USensorManagerComponent* Manager, const FMagnetometerMeasurement& Measurement);
    UPROPERTY(BlueprintAssignable, Category="Sensor") FOnAirspeedMeasurement OnAirspeedMeasurement;
    FOnNativeAirspeedMeasurement OnNativeAirspeedMeasurement;
    void Publish(USensorManagerComponent* Manager, const FAirspeedMeasurement& Measurement);
    UPROPERTY(BlueprintAssignable, Category="Sensor") FOnLidarMeasurement OnLidarMeasurement;
    FOnNativeLidarMeasurement OnNativeLidarMeasurement;
    void Publish(USensorManagerComponent* Manager, const FLidarMeasurement& Measurement);
    UPROPERTY(BlueprintAssignable, Category="Sensor") FOnContactMeasurement OnContactMeasurement;
    FOnNativeContactMeasurement OnNativeContactMeasurement;
    void Publish(USensorManagerComponent* Manager, const FContactMeasurement& Measurement);
    UPROPERTY(BlueprintAssignable, Category="Sensor") FOnImageMeasurement OnImageMeasurement;
    FOnNativeImageMeasurement OnNativeImageMeasurement;
    void Publish(USensorManagerComponent* Manager, const FImageMeasurement& Measurement);
    UPROPERTY(BlueprintAssignable, Category="Sensor") FOnOpticalTactileMeasurement OnOpticalTactileMeasurement;
    FOnNativeOpticalTactileMeasurement OnNativeOpticalTactileMeasurement;
    void Publish(USensorManagerComponent* Manager,const FOpticalTactileMeasurement& Measurement);
    UPROPERTY(BlueprintAssignable,Category="Sensor") FOnRgbdMeasurement OnRgbdMeasurement;
    UPROPERTY(BlueprintAssignable,Category="Sensor") FOnSegmentationMeasurement OnSegmentationMeasurement;
    UPROPERTY(BlueprintAssignable,Category="Sensor") FOnBoundingBoxMeasurement OnBoundingBoxMeasurement;
    UPROPERTY(BlueprintAssignable,Category="Sensor") FOnThermalMeasurement OnThermalMeasurement;
    FOnNativeRgbdMeasurement OnNativeRgbdMeasurement;
    FOnNativeSegmentationMeasurement OnNativeSegmentationMeasurement;
    FOnNativeBoundingBoxMeasurement OnNativeBoundingBoxMeasurement;
    FOnNativeThermalMeasurement OnNativeThermalMeasurement;
    void Publish(USensorManagerComponent* Manager,const FRgbdMeasurement& Measurement);
    void Publish(USensorManagerComponent* Manager,const FSegmentationMeasurement& Measurement);
    void Publish(USensorManagerComponent* Manager,const FBoundingBoxMeasurement& Measurement);
    void Publish(USensorManagerComponent* Manager,const FThermalMeasurement& Measurement);
    UPROPERTY(BlueprintAssignable,Category="Sensor") FOnOrganizedPointCloudMeasurement OnOrganizedPointCloudMeasurement;
    FOnNativeOrganizedPointCloudMeasurement OnNativeOrganizedPointCloudMeasurement;
    void Publish(USensorManagerComponent* Manager,const FOrganizedPointCloudMeasurement& Measurement);
    void RegisterManager(USensorManagerComponent* Manager);
    void UnregisterManager(USensorManagerComponent* Manager);
    void SubmitState(USensorManagerComponent* Manager, const FSensorPhysicsState& State);
    void Publish(USensorManagerComponent* Manager, const FImuMeasurement& Measurement);
    bool SetContactWatch(UObject* Requester,const TArray<UPrimitiveComponent*>& Components);
    void RemoveContactWatch(UObject* Requester);
    const FRawSensorContactFrame* GetContactFrame(int64 BoundaryUs) const;
    virtual void Deinitialize() override;
private:
    TSharedPtr<FSensorRecorder> Recorder;
    template<typename T> void RecordMeasurement(USensorManagerComponent* Manager,const T& Measurement);
    TMap<FString,FLogicalAudioSourceRecord> LogicalAudioSources,PendingLogicalAudioSources;
    TArray<FLogicalAudioSourceState> LogicalAudioSnapshot;
    bool bLogicalAudioPending=false;
    int64 LogicalAudioBoundaryUs=-1,LogicalAudioSnapshotBuildCount=0;
    void ApplyLogicalModels(int64 BoundaryUs);
    TMap<TWeakObjectPtr<AActor>,FSensorModelConfiguration> LogicalModels,PendingLogicalModels;
    TMap<TWeakObjectPtr<AActor>,FString> AutomaticModelIds;
    TArray<FSensorModelPose> LogicalModelSnapshot;
    bool bLogicalModelsPending=false;
    int64 LogicalModelBoundaryUs=-1,LogicalSnapshotTimeUs=-1,LogicalSnapshotBuildCount=0;
    void ApplyThermalSurfaces(int64 BoundaryUs);
    TMap<FString,FSensorThermalSurface> ThermalSurfaces,PendingThermalSurfaces;
    TArray<FSensorThermalSurface> ThermalSurfaceSnapshot;
    bool bThermalSurfacesPending=false;
    int64 ThermalSurfaceBoundaryUs=-1;
    void ApplyLidarSurfaces(int64 BoundaryUs);
    TMap<FString,FSensorLidarSurface> LidarSurfaces,PendingLidarSurfaces;
    TArray<FSensorLidarSurface> LidarSurfaceSnapshot;
    bool bLidarSurfacesPending=false;
    int64 LidarSurfaceBoundaryUs=-1;
    void ApplyVisualLabels(int64 BoundaryUs);
    TMap<FString,FSensorLabeledObject> VisualLabels,PendingVisualLabels;
    TMap<FString,FSensorObjectIdentity> VisualAllocations;
    TMap<uint32,FString> ReservedVisualInstances;
    TArray<FSensorLabeledObject> VisualLabelSnapshot;
    bool bVisualLabelsPending=false;
    int64 VisualLabelBoundaryUs=-1;
    int32 NextVisualCaptureToken=1;
    TSharedPtr<FSensorContactCollector> ContactCollector;
    TSharedPtr<FRawSensorContactFrame> ContactFrame;
    int64 ContactBoundaryUs = -1;
    bool bContactFrameFresh = false;
    TMap<FName,TSharedPtr<const FSensorVectorField>> VectorFields,PendingVectorFields;
    bool ValidateEnvironmentalDatasetSlot(FName Name);
    TMap<FName,TSharedPtr<const FCompiledSensorEnvironmentalDataset>> EnvironmentalDatasets,PendingEnvironmentalDatasets;
    FSensorEnvironmentOverride Environment, PendingEnvironment;
    bool bEnvironmentPending = false;
    int64 EnvironmentBoundaryUs = -1;
    UPROPERTY() TArray<TObjectPtr<USensorManagerComponent>> Managers;
};
