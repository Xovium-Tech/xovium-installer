#pragma once
#include "SimSensorComponent.h"
#include "LogicalAudioSensorComponent.generated.h"

/** Spherical linear source/detector, equivalent to Gazebo's logical audio system.
 * No audio device, waveform, propagation delay, Doppler or occlusion is simulated.
 */
UCLASS(Blueprintable,ClassGroup=(Xovium),meta=(BlueprintSpawnableComponent))
class XOVIUMSENSORCORE_API ULogicalAudioSensorComponent : public USimSensorComponent
{
    GENERATED_BODY()
public:
    virtual bool SupportsKind(ESimSensorKind Kind) const override {return Kind==ESimSensorKind::LogicalAudio;}
    virtual void OnSampleSensor_Implementation(const FSensorPhysicsState& State) override;
    UFUNCTION(BlueprintPure,Category="Sensor|Logical Audio") static double CalculateLogicalAudioLevel(bool bPlaying,double EmissionVolume,double InnerRadiusM,double FalloffDistanceM,FVector SourceNedM,FVector DetectorNedM);
    UFUNCTION(BlueprintPure,Category="Sensor|Logical Audio") static bool DetectLogicalAudio(double Level,double Threshold);
    UFUNCTION(BlueprintCallable,Category="Sensor|Logical Audio") bool BuildLogicalAudioFrame(const FSensorPhysicsState& State,const TArray<FLogicalAudioSourceState>& Sources,FLogicalAudioMeasurement& Measurement) const;
    UFUNCTION(BlueprintCallable,Category="Sensor|Logical Audio") bool PlayLogicalAudioSource();
    UFUNCTION(BlueprintCallable,Category="Sensor|Logical Audio") bool StopLogicalAudioSource();
    UFUNCTION(BlueprintPure,Category="Sensor|Logical Audio") FGuid GetLogicalAudioVehicleId() const {return GetSensorVehicleId();}
    bool IsLogicalAudioSourceRegistered() const {return IsManagedSensor();}
protected:
    virtual void ConfigurationApplied() override;
    virtual void PreparePhysicsState(const FSensorPhysicsState& State) override;
    virtual void SensorReset() override;
    virtual void ReleaseResources() override;
};
