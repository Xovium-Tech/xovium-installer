#pragma once
#include "CoreMinimal.h"
#include "ForceTorqueTypes.generated.h"

UENUM(BlueprintType)
enum class EForceTorqueFrame : uint8 { Sensor, Parent, Child };
UENUM(BlueprintType)
enum class EForceTorqueDirection : uint8 { ParentToChild, ChildToParent };
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FForceTorqueConfiguration
{
    GENERATED_BODY()
    /** Constraint component name/tag on the vehicle; empty selects its sole constraint. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Force Torque") FString ConstraintName;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Force Torque") EForceTorqueFrame Frame = EForceTorqueFrame::Child;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Force Torque") EForceTorqueDirection Direction = EForceTorqueDirection::ChildToParent;
    /** SDF sensor poses are relative to the joint. False uses the vehicle mount convention. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Force Torque") bool bMountRelativeToJoint = true;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Force Torque") double ForceNoiseStdDevN = 0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Force Torque") double TorqueNoiseStdDevNm = 0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Force Torque") FVector ForceBiasReferenceFrdN = FVector::ZeroVector;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Force Torque") FVector TorqueBiasReferenceFrdNm = FVector::ZeroVector;
    bool Validate(FString& Error) const;
};
/** Parent-to-child joint wrench, about the child-side joint anchor, in NED SI. */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FJointWrenchState
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Force Torque") bool bAvailable = false;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Force Torque") FVector ForceNedN = FVector::ZeroVector;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Force Torque") FVector TorqueNedNm = FVector::ZeroVector;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Force Torque") FVector JointPositionNedM = FVector::ZeroVector;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Force Torque") FQuat JointFrdToNed = FQuat::Identity;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Force Torque") FQuat ParentFrdToNed = FQuat::Identity;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Force Torque") FQuat ChildFrdToNed = FQuat::Identity;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Force Torque") FString ConstraintPath;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Force Torque") FString ParentBody;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Force Torque") FString ChildBody;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Force Torque") bool bSolverConditioningEnabled = false;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Force Torque") bool bSolverProjectionEnabled = false;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Force Torque") bool bSolverShockPropagationEnabled = false;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Force Torque") FString Diagnostic;
    bool Validate() const;
};
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FForceTorqueMeasurement
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Force Torque") FGuid VehicleId;
    UPROPERTY(BlueprintReadOnly, Category="Force Torque") FString SensorId;
    UPROPERTY(BlueprintReadOnly, Category="Force Torque") int64 TimeUs = 0;
    UPROPERTY(BlueprintReadOnly, Category="Force Torque") bool bValid = true;
    UPROPERTY(BlueprintReadOnly, Category="Force Torque") bool bDataAvailable = false;
    UPROPERTY(BlueprintReadOnly, Category="Force Torque") EForceTorqueFrame Frame = EForceTorqueFrame::Child;
    UPROPERTY(BlueprintReadOnly, Category="Force Torque") EForceTorqueDirection Direction = EForceTorqueDirection::ChildToParent;
    UPROPERTY(BlueprintReadOnly, Category="Force Torque") FVector ForceReferenceFrdN = FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly, Category="Force Torque") FVector TorqueReferenceFrdNm = FVector::ZeroVector;
    /** All output frames rotate the wrench about this same sensor origin. */
    UPROPERTY(BlueprintReadOnly, Category="Force Torque") FVector SensorPositionNedM = FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly, Category="Force Torque") FString ConstraintPath;
    UPROPERTY(BlueprintReadOnly, Category="Force Torque") FString ParentBody;
    UPROPERTY(BlueprintReadOnly, Category="Force Torque") FString ChildBody;
    UPROPERTY(BlueprintReadOnly, Category="Force Torque") bool bSolverConditioningEnabled = false;
    UPROPERTY(BlueprintReadOnly, Category="Force Torque") bool bSolverProjectionEnabled = false;
    UPROPERTY(BlueprintReadOnly, Category="Force Torque") bool bSolverShockPropagationEnabled = false;
    UPROPERTY(BlueprintReadOnly, Category="Force Torque") FString Diagnostic;
    bool Validate() const;
};
