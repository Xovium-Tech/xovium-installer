#pragma once
#include "Kismet/BlueprintFunctionLibrary.h"
#include "SensorTypes.h"
#include "SensorSdfLibrary.generated.h"

UENUM(BlueprintType)
enum class ESensorSdfSeverity : uint8 { Warning, Error };
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FSensorSdfDiagnostic
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly,Category="SDF") ESensorSdfSeverity Severity=ESensorSdfSeverity::Error;
    UPROPERTY(BlueprintReadOnly,Category="SDF") FString Path;
    UPROPERTY(BlueprintReadOnly,Category="SDF") FString Message;
    UPROPERTY(BlueprintReadOnly,Category="SDF") int32 Line=0;
};
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FSensorSdfFrame
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="SDF") FVector PositionFluM=FVector::ZeroVector;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="SDF") FVector RotationFluRad=FVector::ZeroVector;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="SDF") bool bRigidlyAttached=true;
};
USTRUCT(BlueprintType)
struct XOVIUMSENSORCORE_API FSensorSdfImportOptions
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="SDF") double PhysicsRateHz=250;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="SDF") FString IdPrefix;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="SDF") int32 Seed=1;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="SDF") bool bEnabled=true;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="SDF") FString ParentFrame=TEXT("base_link");
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="SDF") FSensorSdfFrame ParentMount;
    /** Explicit frame-to-parent transforms, FLU SI. No world/model physics import. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="SDF") TMap<FString,FSensorSdfFrame> RelativeFrames;
    /** Force/torque sensor poses are relative to their joint rather than a link. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="SDF") bool bParentIsJoint=false;
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="SDF") FString ConstraintName;
    /** Bind imported environmental probes to an already registered world dataset. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="SDF") FName EnvironmentalDatasetId=TEXT("environment");
    /** Contact-bearing native component names/tags when TouchPlugin omits <collision>. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="SDF") TArray<FString> ContactCollisions;
    /** Standalone depth <sensor> for OpticalTactilePlugin, relative to ParentFrame. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="SDF") FString OpticalTactileDepthSensor;
    /** Parent-model box collision dimensions; required by OpticalTactilePlugin import. */
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="SDF") FVector OpticalTactileSizeM=FVector::ZeroVector;
    bool Validate(FString& Error) const;
};
UCLASS()
class XOVIUMSENSORCORE_API USensorSdfLibrary : public UBlueprintFunctionLibrary
{
    GENERATED_BODY()
public:
    /** Translate a standalone <sensor> or supported system <plugin>; atomic output. */
    UFUNCTION(BlueprintCallable,Category="Sensor|SDF") static bool ParseDefinitions(const FString& Xml,const FSensorSdfImportOptions& Options,TArray<FSimSensorConfiguration>& Configurations,TArray<FSensorSdfDiagnostic>& Diagnostics);
    /** Translate a definition producing exactly one sensor. Failure leaves Configuration unchanged. */
    UFUNCTION(BlueprintCallable,Category="Sensor|SDF") static bool ParseSensor(const FString& Xml,const FSensorSdfImportOptions& Options,FSimSensorConfiguration& Configuration,TArray<FSensorSdfDiagnostic>& Diagnostics);
    UFUNCTION(BlueprintCallable,Category="Sensor|SDF") static bool ParseSensorFile(const FString& Path,const FSensorSdfImportOptions& Options,FSimSensorConfiguration& Configuration,TArray<FSensorSdfDiagnostic>& Diagnostics);
};
