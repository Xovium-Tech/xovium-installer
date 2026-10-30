#pragma once
#include "StandardSensorComponents.h"
#include "TouchSensorComponent.generated.h"

/** One-shot contact-duration detection using the shared Chaos collector. No individual Tick. */
UCLASS(Blueprintable,ClassGroup=(Xovium),meta=(BlueprintSpawnableComponent))
class XOVIUMSENSORCORE_API UTouchSensorComponent : public UContactSensorComponent
{
    GENERATED_BODY()
public:
    virtual bool SupportsKind(ESimSensorKind Kind) const override{return Kind==ESimSensorKind::Touch;}
    /** Queues arm/disarm at the next boundary. Arm(true) restarts the contact timer. */
    UFUNCTION(BlueprintCallable,Category="Sensor|Touch") bool SetTouchArmed(bool bArmed);
    /** Latest per-physics-step state, independent of the diagnostics publication rate. */
    UFUNCTION(BlueprintPure,Category="Sensor|Touch") FTouchMeasurement GetTouchState() const{return Frame;}
    virtual void PreparePhysicsState(const FSensorPhysicsState& State) override;
    virtual void OnSampleSensor_Implementation(const FSensorPhysicsState& State) override;
protected:
    virtual bool HasPendingBoundarySample() const override{return Frame.bTriggered;}
    virtual void SensorReset() override;
    virtual void ConfigurationApplied() override;
    virtual void ReleaseResources() override;
private:
    friend class USensorManagerComponent;
    void ApplyTouchArmed(bool bArmed);
    FTouchTracker Tracker;
    FTouchMeasurement Frame;
    FSimSensorConfiguration BoundConfiguration;
    bool bHasConfiguration=false;
};
