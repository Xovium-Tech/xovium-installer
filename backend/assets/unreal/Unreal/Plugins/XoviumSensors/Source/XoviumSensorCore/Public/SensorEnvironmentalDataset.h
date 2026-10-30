#pragma once
#include "SensorScalarField.h"
#include "SensorEnvironmentalDataset.generated.h"

struct FSensorPhysicsState;

/** Coordinates of the grid's sample positions. Vector-valued variables have a separately declared basis. */
UENUM(BlueprintType)
enum class EEnvironmentalCoordinates : uint8 { WorldNed, WorldEnu, GazeboLocal, Ecef, GeodeticDegrees, GeodeticRadians };

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FEnvironmentalFieldReference
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment") EEnvironmentalCoordinates Coordinates=EEnvironmentalCoordinates::WorldNed;
    /** Gazebo LOCAL -> geographic ENU rotation about up; radians. Used only for GazeboLocal coordinates. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment") double GazeboHeadingRad=0;
    bool Validate(FString& Error) const;
    bool LookupCoordinates(const FSensorPhysicsState& State,const FVector& PositionNedM,FVector& Out,FString& Error) const;
};

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FEnvironmentalVariable
{
    GENERATED_BODY()
    /** Case-sensitive, matching Gazebo's DataFrame. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment") FString Name;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment") FString Units;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment") FSensorScalarField Field;
};

/** One atomic dataset replacement. Arrays preserve case-sensitive names through Blueprint reflection. */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FSensorEnvironmentalDataset
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment") FEnvironmentalFieldReference Reference;
    /** Retain each field's initial session, including the source's time-zero interpolation semantics. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment") bool bStaticTime=false;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment") TArray<FEnvironmentalVariable> Variables;
};

USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FEnvironmentalDatasetInfo
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly,Category="Environment") FName DatasetId;
    UPROPERTY(BlueprintReadOnly,Category="Environment") FGuid Revision;
    UPROPERTY(BlueprintReadOnly,Category="Environment") FEnvironmentalFieldReference Reference;
    UPROPERTY(BlueprintReadOnly,Category="Environment") bool bStaticTime=false;
    UPROPERTY(BlueprintReadOnly,Category="Environment") TArray<FString> VariableNames;
    UPROPERTY(BlueprintReadOnly,Category="Environment") int32 StoredPointCount=0;
    UPROPERTY(BlueprintReadOnly,Category="Environment") int32 DuplicatePointCount=0;
};

struct FCompiledEnvironmentalVariable
{
    FString Name,Units;
    TSharedPtr<const FCompiledSensorScalarField> Field;
};

/** Compiled once per accepted replacement, shared by all consumers until the next boundary. */
class XOVIUMSENSORCORE_API FCompiledSensorEnvironmentalDataset
{
public:
    static constexpr int32 MaxVariables=64;
    static bool Compile(const FSensorEnvironmentalDataset& Input,TSharedPtr<const FCompiledSensorEnvironmentalDataset>& Out,FString& Error);
    const FCompiledEnvironmentalVariable* FindVariable(const FString& Name) const;
    const FEnvironmentalDatasetInfo& GetInfo() const {return Info;}
private:
    FEnvironmentalDatasetInfo Info;
    TArray<FCompiledEnvironmentalVariable> Variables;
};
