#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Pawn.h"
#include "ue_px4/flight_model.hpp"
#include "ue_px4/mavlink_link.hpp"
#include "SensorTypes.h"
#include "vehicle_animation.hpp"
#include "xovium_catapult.hpp"
#include "PX4Plane.generated.h"

class UBoxComponent;
class UCameraComponent;
class UPhysicalMaterial;
class UPX4PostPhysicsComponent;
class USpringArmComponent;
class UStaticMesh;
class UStaticMeshComponent;
class USensorManagerComponent;
class USensorManagerWidget;
class UPX4SensorRouterComponent;

UCLASS()
class PX4UNREAL_API APX4Plane : public APawn
{
    GENERATED_BODY()

public:
    APX4Plane();
    virtual void Tick(float DeltaSeconds) override;
    virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;
    virtual void SetupPlayerInputComponent(UInputComponent* PlayerInputComponent) override;
    virtual void CalcCamera(float DeltaTime, FMinimalViewInfo& OutResult) override;
    void PostPhysicsTick(float DeltaSeconds);
    UFUNCTION(BlueprintCallable, Category="Xovium|Cameras")
    bool LoadCameraScene(const FString& ScenePath);
    UFUNCTION(BlueprintCallable, Category="Xovium|Cameras")
    bool SelectCamera(FName Name);
    UFUNCTION(BlueprintPure, Category="Xovium|Sensors")
    USensorManagerComponent* GetSensorManager() const { return SensorManager; }
    UFUNCTION(BlueprintPure,Category="Xovium|Sensors") UPX4SensorRouterComponent* GetSensorRouter() const {return SensorRouter;}

protected:
    virtual void BeginPlay() override;

private:
    friend class FPX4VehicleAnimationTest;
    xovium::Catapult Catapult;
    UStaticMeshComponent* AddVisual(const TCHAR* Name, UStaticMesh* Mesh,
        const FVector& Position, const FVector& Scale);
    ue_px4::State ReadState(const FVector& AccelerationWorldCm) const;
    bool Bootstrap();
    void ConfigureRover();
    void ApplyRoverForces();
    bool LoadAnimatedModel(const FString& Model, const FString& ScenePath, bool& bLoaded);
    void AnimateModel();
    void Fail(const FString& Reason);
    void ChaseView();
    void FrontView();
    void BottomView();
    UFUNCTION() void ToggleSensorPanel();
    UFUNCTION() void HandleFlightRouting(FName Action,const FString& Json);
    FSensorPhysicsState ReadSensorPhysics() const;

    UPROPERTY() TObjectPtr<UBoxComponent> Body;
    UPROPERTY() TObjectPtr<USpringArmComponent> CameraArm;
    UPROPERTY() TObjectPtr<UCameraComponent> Camera;
    UPROPERTY() TMap<FName, TObjectPtr<UCameraComponent>> OnboardCameras;
    TMap<FName, float> CameraNearClip;
    FName SelectedCamera = TEXT("chase");
    UPROPERTY() TObjectPtr<UPX4PostPhysicsComponent> SensorTick;
    UPROPERTY() TObjectPtr<USensorManagerComponent> SensorManager;
    UPROPERTY() TObjectPtr<USensorManagerWidget> SensorPanel;
    UPROPERTY() TObjectPtr<UPX4SensorRouterComponent> SensorRouter;
    FSensorPhysicsState PreviousSensorPhysics;
    ue_px4::GeoOrigin SensorOrigin;
    UPROPERTY() TObjectPtr<UPhysicalMaterial> GroundContactMaterial;
    UPROPERTY() TArray<TObjectPtr<UStaticMeshComponent>> Visuals;
    UPROPERTY() TArray<TObjectPtr<UStaticMeshComponent>> AnimatedVisuals;
    struct FVisualJoint {
        FString LinkName;
        FVector Pivot, Axis;
        xovium::VisualJoint State;
    };
    struct FVisualRest { FTransform Transform; int32 Joint = INDEX_NONE; };
    TArray<FVisualJoint> VisualJoints;
    TArray<FVisualRest> VisualRest;

    ue_px4::MavlinkLink Link;
    ue_px4::Controls Controls;
    ue_px4::Controls AppliedControls;
    FVector PreviousVelocity = FVector::ZeroVector;
    uint64 TimeUs = 1000000;
    static constexpr uint64 FlightStepUs = 4000;
    static constexpr double FlightStepSeconds = .004;
    uint64 StepUs = 4000;
    uint64 StepsPerFlightFrame = 1;
    uint64 CompletedSteps = 0;
    uint64 LastRoverControlsUs = 0;
    uint64 LastFlightControlsUs = 0;
    double StepSeconds = 0.004;
    double Speed = 1.0;
    double ControlTimeout = 30.0;
    double StartupTimeout = 120.0;
    double WallStart = 0.0;
    bool bRover = false;
    bool bReady = false;
    bool bHaveControls = false;
    bool bWaitForFlightControls = true;
    bool bStepPending = false;
    bool bFailed = false;
};
