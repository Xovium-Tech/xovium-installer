#pragma once
#include "CoreMinimal.h"
#include "ContactTypes.generated.h"

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FContactConfiguration
{
    GENERATED_BODY()
    /** Component names/tags on the vehicle. Empty uses legacy CollisionName or root. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Contact") TArray<FString> CollisionNames;
    /** Optional allow-list of other component names/tags. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Contact") TArray<FString> OtherComponentNames;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Contact") bool bIncludeSameActor = true;
    /** UE heartbeat extension; false reproduces Gazebo's contact-only publication. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Contact") bool bPublishEmpty = true;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Contact") int32 MaxPoints = 4096;
    /** Optional UE measurement-noise extensions; Gazebo contacts are noiseless. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Contact") double PositionNoiseStdDevM = 0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Contact") double ForceNoiseStdDevN = 0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Contact") double DepthNoiseStdDevM = 0;
    bool Validate(FString& Error) const;
};
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FContactPointMeasurement
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Contact") FString CollisionComponent;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Contact") FString OtherComponent;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Contact") int32 ShapeIndex = INDEX_NONE;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Contact") int32 OtherShapeIndex = INDEX_NONE;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Contact") FVector PositionNedM = FVector::ZeroVector;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Contact") FVector PositionFrdM = FVector::ZeroVector;
    /** Normal points from the other body toward the selected collision body. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Contact") FVector NormalNed = FVector::UpVector;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Contact") FVector NormalFrd = FVector::UpVector;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Contact") double DepthM = 0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Contact") double SeparationM = 0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Contact") bool bForceAvailable = false;
    /** Sleeping contacts retain geometry; old impulses are not relabeled as fresh forces. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Contact") bool bSleeping = false;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Contact") FVector ImpulseNedNs = FVector::ZeroVector;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Contact") FVector ForceNedN = FVector::ZeroVector;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Contact") FVector OtherForceNedN = FVector::ZeroVector;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Contact") FVector ForceFrdN = FVector::ZeroVector;
    bool Validate() const;
};
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FContactMeasurement
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly,Category="Sensor") FGuid VehicleId;
    UPROPERTY(BlueprintReadOnly,Category="Sensor") FString SensorId;
    UPROPERTY(BlueprintReadOnly,Category="Sensor") int64 TimeUs = 0;
    UPROPERTY(BlueprintReadOnly,Category="Sensor") bool bInContact = false;
    UPROPERTY(BlueprintReadOnly,Category="Sensor") TArray<FString> OtherComponents;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Contact") bool bValid = true;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Contact") bool bDataAvailable = false;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Contact") bool bTruncated = false;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Contact") double PhysicsStepSeconds = 0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Contact") double SolverTimeSeconds = 0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Contact") TArray<FContactPointMeasurement> Points;
    UPROPERTY(BlueprintReadOnly,Category="Contact") FVector TotalForceFrdN = FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly,Category="Contact") FVector TotalTorqueFrdNm = FVector::ZeroVector;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Contact") FString Diagnostic;
    bool Validate() const;
};
