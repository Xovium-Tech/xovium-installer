#pragma once
#include "EnvironmentalCsv.h"
#include "EnvironmentalSensorTypes.generated.h"
class FJsonObject;

UENUM(BlueprintType)
enum class EEnvironmentalOutput : uint8 { Scalar, Vector3 };
UENUM(BlueprintType)
enum class EEnvironmentalTransform : uint8 { Global, Local, SubtractVelocityGlobal, SubtractVelocityLocal };
UENUM(BlueprintType)
enum class EEnvironmentalVectorBasis : uint8 { WorldNed, WorldEnu, GazeboLocal };

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FEnvironmentalConfiguration
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment") FName DatasetId=TEXT("environment");
    /** Optional JSON/CSV dataset; relative paths resolve under the Unreal project. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment") FString DatasetFile;
    /** Optional EnvironmentalDatasetAsset object path. Mutually exclusive with DatasetFile. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment") FString DatasetAsset;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment") EEnvironmentalFileFormat FileFormat=EEnvironmentalFileFormat::Json;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment") FEnvironmentalCsvOptions Csv;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment") EEnvironmentalOutput Output=EEnvironmentalOutput::Scalar;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment") FString ScalarVariable=TEXT("temperature");
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment") FString VariableX;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment") FString VariableY;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment") FString VariableZ;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment") EEnvironmentalVectorBasis VectorBasis=EEnvironmentalVectorBasis::WorldNed;
    /** Heading of vector values, independent of the dataset's position-coordinate reference. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment") double VectorHeadingRad=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment") EEnvironmentalTransform Transform=EEnvironmentalTransform::Global;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment") FString FrameId;
    bool Validate(FString& Error) const;
    bool LoadJson(const TSharedPtr<FJsonObject>& Json,FString& Error);
    bool SameBindings(const FEnvironmentalConfiguration& Other) const;
    TArray<FString> VariableNames() const;
    bool ValidateVariables(const FCompiledSensorEnvironmentalDataset& Dataset,FString& Units,FString& Error) const;
};

/** ScalarValue uses the field's units. VectorValue is world NED or sensor FRD according to Transform. */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FEnvironmentalMeasurement
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly,Category="Environment") FGuid VehicleId;
    UPROPERTY(BlueprintReadOnly,Category="Environment") FString SensorId;
    UPROPERTY(BlueprintReadOnly,Category="Environment") int64 TimeUs=0;
    UPROPERTY(BlueprintReadOnly,Category="Environment") FName DatasetId;
    UPROPERTY(BlueprintReadOnly,Category="Environment") FGuid DatasetRevision;
    UPROPERTY(BlueprintReadOnly,Category="Environment") FString FrameId;
    UPROPERTY(BlueprintReadOnly,Category="Environment") EEnvironmentalOutput Output=EEnvironmentalOutput::Scalar;
    UPROPERTY(BlueprintReadOnly,Category="Environment") EEnvironmentalTransform Transform=EEnvironmentalTransform::Global;
    UPROPERTY(BlueprintReadOnly,Category="Environment") EEnvironmentalVectorBasis VectorBasis=EEnvironmentalVectorBasis::WorldNed;
    UPROPERTY(BlueprintReadOnly,Category="Environment") TArray<FString> VariableNames;
    UPROPERTY(BlueprintReadOnly,Category="Environment") FString Units;
    UPROPERTY(BlueprintReadOnly,Category="Environment") double ScalarValue=0;
    UPROPERTY(BlueprintReadOnly,Category="Environment") FVector VectorValue=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly,Category="Environment") FVector RawFieldValue=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly,Category="Environment") FVector PositionNedM=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly,Category="Environment") FQuat SensorFrdToNed=FQuat::Identity;
    UPROPERTY(BlueprintReadOnly,Category="Environment") FEnvironmentalFieldReference Reference;
    UPROPERTY(BlueprintReadOnly,Category="Environment") FVector FieldCoordinates=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly,Category="Environment") bool bNoiseApplied=false;
    bool Validate() const;
};
