#pragma once
#include "EnvironmentalCsv.h"
#include "DvlEnvironmentalTypes.generated.h"

UENUM(BlueprintType)
enum class EDvlWaterSource : uint8 { VectorField, EnvironmentalDataset };

/** Shared scalar table source. Values are GLOBAL/ENU velocities in m/s, independently of grid coordinates. */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FDvlEnvironmentalConfiguration
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="DVL|Environment") FName DatasetId=TEXT("water_velocity");
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="DVL|Environment") FString DatasetFile;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="DVL|Environment") FString DatasetAsset;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="DVL|Environment") EEnvironmentalFileFormat FileFormat=EEnvironmentalFileFormat::Json;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="DVL|Environment") FEnvironmentalCsvOptions Csv;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="DVL|Environment") FString VariableX=TEXT("u");
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="DVL|Environment") FString VariableY=TEXT("v");
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="DVL|Environment") FString VariableZ=TEXT("w");
    /** Native extension. False matches Gazebo DVL: time always advances and spherical queries use radians. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="DVL|Environment") bool bRespectDatasetMetadata=false;
    bool Validate(FString& Error) const;
    bool ValidateVariables(const FCompiledSensorEnvironmentalDataset& Dataset,FString& Error) const;
    bool SameBindings(const FDvlEnvironmentalConfiguration& Other) const;
    TArray<FString> VariableNames() const{return {VariableX,VariableY,VariableZ};}
};

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FDvlEnvironmentalStatus
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly,Category="DVL|Environment") FName DatasetId;
    UPROPERTY(BlueprintReadOnly,Category="DVL|Environment") FGuid DatasetRevision;
    UPROPERTY(BlueprintReadOnly,Category="DVL|Environment") bool bBound=false;
    UPROPERTY(BlueprintReadOnly,Category="DVL|Environment") bool bUsingPreviousDataset=false;
    UPROPERTY(BlueprintReadOnly,Category="DVL|Environment") bool bIgnoringStaticTime=false;
    UPROPERTY(BlueprintReadOnly,Category="DVL|Environment") bool bIgnoringAngleUnits=false;
    UPROPERTY(BlueprintReadOnly,Category="DVL|Environment") int64 LastLookupUs=-1;
    /** One means a configured axis has a usable temporal cursor. Spatial support is evaluated per bin. */
    UPROPERTY(BlueprintReadOnly,Category="DVL|Environment") FIntVector TimeSupportedAxes=FIntVector::ZeroValue;
    UPROPERTY(BlueprintReadOnly,Category="DVL|Environment") FString Diagnostic;
    bool Validate() const;
};

/** Owns immutable data and independent revision-bound cursors; never borrows a cursor from another axis. */
class XOVIUMSENSORCORE_API FDvlEnvironmentalBinding
{
public:
    void Reset();
    void Bind(const FDvlEnvironmentalConfiguration& Config,TSharedPtr<const FCompiledSensorEnvironmentalDataset> Dataset);
    bool BeginSample(const FSensorPhysicsState& State,FString& Error);
    /** At one boundary, repeated bin/Blueprint queries reuse the same time cursors. */
    bool Sample(const FSensorPhysicsState& State,const FVector& PositionNedM,FVector& VelocityNedMps,int32& FallbackAxes,FString& Error);
    const FDvlEnvironmentalStatus& GetStatus() const{return Status;}
private:
    bool bInitialized=false;
    FDvlEnvironmentalConfiguration Configuration;
    FDvlEnvironmentalStatus Status;
    TSharedPtr<const FCompiledSensorEnvironmentalDataset> AttemptedDataset,BoundDataset;
    TSharedPtr<const FCompiledSensorScalarField> Fields[3];
    FSensorScalarFieldSession Sessions[3];
};
