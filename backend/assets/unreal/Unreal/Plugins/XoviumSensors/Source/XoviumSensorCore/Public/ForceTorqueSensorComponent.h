#pragma once
#include "SimSensorComponent.h"
#include "ForceTorqueSensorComponent.generated.h"

class UPhysicsConstraintComponent;
UCLASS(Blueprintable, ClassGroup=(Xovium), meta=(BlueprintSpawnableComponent))
class XOVIUMSENSORCORE_API UForceTorqueSensorComponent : public USimSensorComponent
{
    GENERATED_BODY()
public:
    virtual bool SupportsKind(ESimSensorKind Kind) const override { return Kind==ESimSensorKind::ForceTorque; }
    UFUNCTION(BlueprintCallable, Category="Sensor|Force Torque") FJointWrenchState QueryConstraintWrench(const FSensorPhysicsState& State);
    UFUNCTION(BlueprintPure, Category="Sensor|Force Torque") static FForceTorqueMeasurement CalculateForceTorque(const FSensorPhysicsState& State,const FSimSensorConfiguration& Config,const FJointWrenchState& Wrench);
    /** Negative dt uses the active scheduler sampling interval; first sample/reset is zero. */
    UFUNCTION(BlueprintCallable, Category="Sensor|Force Torque") FForceTorqueMeasurement ApplyForceTorqueNoise(FForceTorqueMeasurement Measurement,double DeltaTimeSeconds=-1);
    virtual void OnSampleSensor_Implementation(const FSensorPhysicsState& State) override;
protected:
    virtual void ConfigurationApplied() override { Constraint.Reset(); }
    virtual void ReleaseResources() override { Constraint.Reset(); }
private:
    TWeakObjectPtr<UPhysicsConstraintComponent> Constraint;
};
