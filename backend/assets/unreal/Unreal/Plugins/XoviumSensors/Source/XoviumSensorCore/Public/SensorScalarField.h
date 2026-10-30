#pragma once
#include "CoreMinimal.h"
#include "SensorScalarField.generated.h"

/** One sample in a case-sensitive environmental variable. Coordinates use the dataset's reference frame. */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FSensorScalarFieldPoint
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment") double TimeSeconds=0;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment") FVector Coordinates=FVector::ZeroVector;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment") double Value=0;
};

/** Rectilinear, possibly sparse/nonuniform space-time samples. Missing corners inside a cell have value zero.
 * Each time slice may have different axes and extents. Duplicate time/position samples use the last value.
 */
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FSensorScalarField
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment") TArray<FSensorScalarFieldPoint> Points;
};

/** Opaque per-consumer cursor. A cursor cannot be used with a different compiled field or revision. */
struct FSensorScalarFieldSession
{
private:
    FGuid FieldId;
    int32 SliceIndex=INDEX_NONE;
    double TimeSeconds=0;
    friend class FCompiledSensorScalarField;
};

/** Immutable shared field compiled once when an environment dataset is installed.
 * Sampling allocates no memory. Temporal cursor behavior follows gz-math 9.3.0, including exhaustion
 * after reaching the final slice. Static callers retain CreateSession() without calling StepTo().
 */
class XOVIUMSENSORCORE_API FCompiledSensorScalarField
{
public:
    static constexpr int32 MaxPoints=2000000;
    static constexpr int32 MaxTimeSlices=4096;
    /** Transactional: failure leaves Out unchanged. Finite coordinates/times are bounded to +/-1e12. */
    static bool Compile(const FSensorScalarField& Input,TSharedPtr<const FCompiledSensorScalarField>& Out,FString& Error);
    FSensorScalarFieldSession CreateSession() const;
    bool IsValid(const FSensorScalarFieldSession& Session) const;
    /** Failure invalidates this cursor, matching an exhausted optional Gazebo session. */
    bool StepTo(FSensorScalarFieldSession& Session,double TimeSeconds) const;
    /** Unavailable support is false; it is distinct from a valid zero. Failure leaves Value unchanged. */
    bool LookUp(const FSensorScalarFieldSession& Session,const FVector& Coordinates,double& Value) const;
    int32 GetTimeSliceCount() const {return Slices.Num();}
    int32 GetStoredPointCount() const {return StoredPointCount;}
    int32 GetDuplicatePointCount() const {return DuplicatePointCount;}
private:
    struct FSlice
    {
        double TimeSeconds=0;
        TArray<double> Axes[3];
        // Sparse indices avoid allocating the Cartesian product of irregular input axes.
        TMap<FIntVector,double> Values;
        TOptional<double> Sample(const FVector& Coordinates) const;
    };
    FGuid FieldId;
    TArray<FSlice> Slices;
    int32 StoredPointCount=0;
    int32 DuplicatePointCount=0;
};
