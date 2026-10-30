#pragma once
#include "Engine/DataAsset.h"
#include "EnvironmentalCsv.h"
#include "Kismet/BlueprintFunctionLibrary.h"
#include "EnvironmentalDatasetAsset.generated.h"

UCLASS(BlueprintType)
class XOVIUMSENSORCORE_API UEnvironmentalDatasetAsset : public UPrimaryDataAsset
{
    GENERATED_BODY()
public:
    UPROPERTY(EditAnywhere,BlueprintReadWrite,Category="Environment") FSensorEnvironmentalDataset Dataset;
};

UCLASS()
class XOVIUMSENSORCORE_API UEnvironmentalDatasetLibrary : public UBlueprintFunctionLibrary
{
    GENERATED_BODY()
public:
    UFUNCTION(BlueprintCallable,Category="Sensor|Environment") static bool ParseEnvironmentalCsv(const FString& Text,const FEnvironmentalCsvOptions& Options,FSensorEnvironmentalDataset& Dataset,FString& Error);
};

namespace XoviumSensors
{
/** Strict version-1 native dataset JSON. Failed parsing/compilation leaves output unchanged. */
XOVIUMSENSORCORE_API bool ParseEnvironmentalDatasetJson(const FString& Text,FSensorEnvironmentalDataset& Out,FString& Error,TSharedPtr<const FCompiledSensorEnvironmentalDataset>* Compiled=nullptr);
/** Read-only preparation; identical source content shares immutable compiled data through a weak cache. */
XOVIUMSENSORCORE_API bool LoadEnvironmentalDataset(const FString& File,const FString& Asset,TSharedPtr<const FCompiledSensorEnvironmentalDataset>& Out,FString& Error,const FEnvironmentalCsvOptions* Csv=nullptr);
}
