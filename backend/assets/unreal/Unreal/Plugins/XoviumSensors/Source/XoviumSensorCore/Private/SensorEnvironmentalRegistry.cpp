#include "SensorWorldSubsystem.h"
#include "EnvironmentalDatasetAsset.h"

bool USensorWorldSubsystem::ValidateEnvironmentalDatasetSlot(FName Name)
{
    check(IsInGameThread());
    if(Name.IsNone()||Name.ToString().Len()>256){EnvironmentError=TEXT("Environmental dataset ID requires 1..256 characters.");return false;}
    TSet<FName> Names;for(const auto& Entry:EnvironmentalDatasets)Names.Add(Entry.Key);
    for(const auto& Entry:PendingEnvironmentalDatasets){if(Entry.Value)Names.Add(Entry.Key);else Names.Remove(Entry.Key);}
    Names.Add(Name);if(Names.Num()>16){EnvironmentError=TEXT("A world supports at most 16 environmental datasets.");return false;}
    return true;
}
bool USensorWorldSubsystem::SetEnvironmentalDataset(FName Name,const FSensorEnvironmentalDataset& Input)
{
    if(!ValidateEnvironmentalDatasetSlot(Name))return false;
    TSharedPtr<const FCompiledSensorEnvironmentalDataset> Compiled;
    if(!FCompiledSensorEnvironmentalDataset::Compile(Input,Compiled,EnvironmentError))return false;
    PendingEnvironmentalDatasets.Add(Name,MoveTemp(Compiled));return true;
}
bool USensorWorldSubsystem::RemoveEnvironmentalDataset(FName Name)
{
    check(IsInGameThread());
    if(Name.IsNone()){EnvironmentError=TEXT("Environmental dataset ID is required.");return false;}
    PendingEnvironmentalDatasets.Add(Name,nullptr);EnvironmentError.Reset();return true;
}
TSharedPtr<const FCompiledSensorEnvironmentalDataset> USensorWorldSubsystem::GetEnvironmentalDataset(FName Name) const
{
    check(IsInGameThread());const auto* Field=EnvironmentalDatasets.Find(Name);return Field?*Field:nullptr;
}
TArray<FEnvironmentalDatasetInfo> USensorWorldSubsystem::EnumerateEnvironmentalDatasets() const
{
    check(IsInGameThread());TArray<FEnvironmentalDatasetInfo> Result;
    for(const auto& Entry:EnvironmentalDatasets){auto& Info=Result.Add_GetRef(Entry.Value->GetInfo());Info.DatasetId=Entry.Key;}
    Result.Sort([](const auto& A,const auto& B){return A.DatasetId.LexicalLess(B.DatasetId);});return Result;
}

bool USensorWorldSubsystem::LoadEnvironmentalDatasetFile(FName Name,const FString& File,EEnvironmentalFileFormat Format,const FEnvironmentalCsvOptions& Options)
{
    if(!ValidateEnvironmentalDatasetSlot(Name))return false;
    if(uint8(Format)>uint8(EEnvironmentalFileFormat::Csv)){EnvironmentError=TEXT("Unknown environmental file format.");return false;}
    TSharedPtr<const FCompiledSensorEnvironmentalDataset> Compiled;
    if(!XoviumSensors::LoadEnvironmentalDataset(File,FString(),Compiled,EnvironmentError,Format==EEnvironmentalFileFormat::Csv?&Options:nullptr))return false;
    PendingEnvironmentalDatasets.Add(Name,MoveTemp(Compiled));return true;
}
