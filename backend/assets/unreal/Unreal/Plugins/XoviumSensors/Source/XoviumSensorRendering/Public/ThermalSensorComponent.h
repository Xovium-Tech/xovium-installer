#pragma once
#include "CameraSensorComponent.h"
#include "ThermalSensorComponent.generated.h"
class UTexture2D;
struct FSensorThermalCapture;

/** Native Kelvin images from authored temperatures and UV0 heat signatures. */
UCLASS(Blueprintable,ClassGroup=(Xovium),meta=(BlueprintSpawnableComponent))
class XOVIUMSENSORRENDERING_API UThermalSensorComponent : public UCameraSensorComponent
{
    GENERATED_BODY()
public:
    virtual bool SupportsKind(ESimSensorKind Kind) const override {return Kind==ESimSensorKind::ThermalCamera;}
    virtual void OnSampleSensor_Implementation(const FSensorPhysicsState& State) override;
    /** SourceIndices: 0 is ambient; 1..N selects a captured surface. SignatureRed
     * contains linear UV red samples; AmbientColors contains linear unlit RGB8.
     * Either array may be empty when its corresponding input is unused.
     */
    UFUNCTION(BlueprintCallable,Category="Sensor|Thermal") bool BuildThermalFrame(const TArray<int32>& SourceIndices,const TArray<FThermalSurfaceConfiguration>& Surfaces,const TArray<float>& SignatureRed,const TArray<FColor>& AmbientColors,const FSensorPhysicsState& CaptureState,FThermalMeasurement& Measurement);
    UFUNCTION(BlueprintPure,Category="Sensor|Thermal") static bool ReadTemperature(const FThermalMeasurement& Measurement,int32 X,int32 Y,double& Kelvin){return Measurement.ReadTemperature(X,Y,Kelvin);}
protected:
    virtual void DeliverPendingCapture(const FSensorPhysicsState& State) override;
    virtual bool HasPendingCapture() const override {return Pending.IsValid();}
    // Ogre thermal enables depth clamping and retains heat before the configured
    // near distance. UE uses a small positive projection plane: surfaces at or
    // behind 0.1 mm remain clipped (no temperature is invented across the eye).
    virtual double CaptureNearRangeM(bool) const override {return FMath::Min(.0001,Configuration.MinRangeM);}
    virtual void PreparePhysicsState(const FSensorPhysicsState& State) override;
    virtual void SensorReset() override;
    virtual void ConfigurationApplied() override;
    virtual void ReleaseResources() override;
private:
    bool PrepareSignatureMaterial();
    UPROPERTY() TObjectPtr<USceneCaptureComponent2D> SignatureCapture;
    UPROPERTY() TObjectPtr<UTextureRenderTarget2D> SignatureTarget;
    UPROPERTY() TObjectPtr<USceneCaptureComponent2D> AmbientCapture;
    UPROPERTY() TObjectPtr<UTextureRenderTarget2D> AmbientTarget;
    UPROPERTY() TObjectPtr<UMaterialInterface> SignatureMaterial;
    UPROPERTY() TMap<FString,TObjectPtr<UMaterialInstanceDynamic>> SignatureInstances;
    bool bRequestedSignatureShader=false;
    TSharedPtr<FSensorThermalCapture> Pending;
    int64 SkippedCaptures=0;
};
