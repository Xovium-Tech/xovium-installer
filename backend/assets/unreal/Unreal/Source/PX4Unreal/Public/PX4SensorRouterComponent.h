#pragma once
#include "Components/ActorComponent.h"
#include "SensorTypes.h"
#include "ue_px4/managed_sensors.hpp"
#include "PX4SensorRouterComponent.generated.h"
class USensorManagerComponent;
class USensorWorldSubsystem;
struct FPX4RoutingState;

UENUM(BlueprintType)
enum class EPX4UnavailableSensor:uint8 { BridgeFallback, Suppress };
UENUM(BlueprintType)
enum class EPX4SensorRouteState:uint8 { Bridge, Managed, Waiting, Fallback, Suppressed };
USTRUCT(BlueprintType)
struct PX4UNREAL_API FPX4SensorRoutingConfiguration
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="PX4") bool bEnabled=false;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="PX4") FString ImuId;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="PX4") FString GpsId;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="PX4") FString MagnetometerId;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="PX4") FString BarometerId;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="PX4") FString AirspeedId;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="PX4") FString DistanceId;
    /** Requires a downward camera; body-axis output expects PX4 SENS_FLOW_ROT=0. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="PX4") FString OpticalFlowId;
    /** -1 selects the central scan cell (lower index when an axis has even size). */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="PX4") int32 DistanceRayIndex=-1;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="PX4") int32 DistanceDeviceId=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="PX4") EPX4UnavailableSensor Unavailable=EPX4UnavailableSensor::BridgeFallback;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="PX4") int32 MaxAgePeriods=3;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="PX4") double MaxDelaySeconds=.1;
    bool Validate(FString& Error) const;
};
USTRUCT(BlueprintType)
struct PX4UNREAL_API FPX4SensorRouteStatus
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly,Category="PX4") FString Channel;
    UPROPERTY(BlueprintReadOnly,Category="PX4") FString SensorId;
    UPROPERTY(BlueprintReadOnly,Category="PX4") EPX4SensorRouteState State=EPX4SensorRouteState::Bridge;
    UPROPERTY(BlueprintReadOnly,Category="PX4") int64 SampleTimeUs=0;
    UPROPERTY(BlueprintReadOnly,Category="PX4") double AgeSeconds=0;
    UPROPERTY(BlueprintReadOnly,Category="PX4") int64 SentSamples=0;
    UPROPERTY(BlueprintReadOnly,Category="PX4") FString Diagnostic;
};
/** Per-vehicle consumer of the existing typed bus. No sensor sampling or Tick. */
UCLASS(ClassGroup=(Xovium),meta=(BlueprintSpawnableComponent))
class PX4UNREAL_API UPX4SensorRouterComponent:public UActorComponent
{
    GENERATED_BODY()
public:
    UPX4SensorRouterComponent();
    virtual ~UPX4SensorRouterComponent() override;
    UFUNCTION(BlueprintCallable,Category="PX4|Sensors") bool InitializeRouting(USensorManagerComponent* InManager);
    UFUNCTION(BlueprintCallable,Category="PX4|Sensors") bool ConfigureRouting(const FPX4SensorRoutingConfiguration& Value);
    UFUNCTION(BlueprintCallable,Category="PX4|Sensors") bool ConfigureRoutingJson(const FString& Json);
    UFUNCTION(BlueprintPure,Category="PX4|Sensors") FString GetRoutingJson() const;
    UFUNCTION(BlueprintPure,Category="PX4|Sensors") TArray<FPX4SensorRouteStatus> GetRoutingStatus() const {return RouteStatus;}
    UFUNCTION(BlueprintPure,Category="PX4|Sensors") FString DescribeRouting() const;
    UFUNCTION(BlueprintCallable,Category="PX4|Sensors") bool SaveRoutingProfile();
    UFUNCTION(BlueprintCallable,Category="PX4|Sensors") bool LoadRoutingProfile();
    UFUNCTION(BlueprintPure,Category="PX4|Sensors") FString GetRoutingProfilePath() const;
    UPROPERTY(BlueprintReadOnly,Category="PX4|Sensors") FPX4SensorRoutingConfiguration Configuration;
    UPROPERTY(BlueprintReadOnly,Category="PX4|Sensors") FString LastError;
    UPROPERTY(BlueprintReadOnly,Category="PX4|Sensors") int64 LastSentBoundaryUs=0;
    /** Startup file is parsed now; binding validation waits until model creation. */
    bool QueueStartupProfile(const FString& Path);
    /** Once per existing flight boundary, after manager sampling. */
    bool BuildFrame(int64 BoundaryUs,ue_px4::ManagedSensorFrame& Out);
    void MarkFrameSent(int64 BoundaryUs);
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;
    virtual void OnComponentDestroyed(bool bDestroyingHierarchy) override;
private:
    bool ValidateBindings(const FPX4SensorRoutingConfiguration& Value,FString& Error) const;
    bool ParseJson(const FString& Json,FPX4SensorRoutingConfiguration& Out,FString& Error) const;
    void Unbind();
    void CaptureImu(const FImuMeasurement& M);
    void CaptureGps(const FGpsMeasurement& M);
    void CaptureMagnetometer(const FMagnetometerMeasurement& M);
    void CaptureBarometer(const FBarometerMeasurement& M);
    void CaptureAirspeed(const FAirspeedMeasurement& M);
    void CaptureDistance(const FLidarMeasurement& M);
    void CaptureOpticalFlow(const FOpticalFlowMeasurement& M);
    UPROPERTY() TObjectPtr<USensorManagerComponent> Manager;
    UPROPERTY() TObjectPtr<USensorWorldSubsystem> Bus;
    UPROPERTY() TArray<FPX4SensorRouteStatus> RouteStatus;
    TSharedPtr<FPX4RoutingState> Runtime;
};
