#pragma once
#include "SimSensorComponent.h"
#include "LogicalCameraSensorComponent.generated.h"

/** CPU model-origin frustum detection. No rendering, collision rays or individual Tick. */
UCLASS(Blueprintable,ClassGroup=(Xovium),meta=(BlueprintSpawnableComponent))
class XOVIUMSENSORCORE_API ULogicalCameraSensorComponent : public USimSensorComponent
{
    GENERATED_BODY()
public:
    virtual bool SupportsKind(ESimSensorKind Kind) const override {return Kind==ESimSensorKind::LogicalCamera;}
    virtual void OnSampleSensor_Implementation(const FSensorPhysicsState& State) override;
    UFUNCTION(BlueprintCallable,Category="Sensor|Logical Camera") bool BuildLogicalFrame(const FSensorPhysicsState& State,const TArray<FSensorModelPose>& Models,const FString& OwnerModelId,FLogicalCameraMeasurement& Measurement) const;
    UFUNCTION(BlueprintPure,Category="Sensor|Logical Camera") static bool ContainsModelOrigin(FVector PositionFrdM,double NearM,double FarM,double HorizontalFovRad,double AspectRatio);
};
