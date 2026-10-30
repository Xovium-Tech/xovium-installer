#include "EnvironmentalDatasetAsset.h"
#include "SensorJson.h"
#include "Dom/JsonObject.h"
#include "JsonObjectConverter.h"
#include "Serialization/JsonSerializer.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Misc/SecureHash.h"
#include "HAL/FileManager.h"

namespace
{
bool Keys(const TSharedPtr<FJsonObject>& Object,const TArray<FString>& Allowed,FString& Error)
{
    if(!Object){Error=TEXT("Environmental dataset entry must be an object.");return false;}
    for(const auto& Field:Object->Values)if(!Allowed.Contains(Field.Key)){Error=TEXT("Unknown environmental dataset option: ")+Field.Key;return false;}
    return true;
}
bool String(const TSharedPtr<FJsonObject>& J,const TCHAR* Key,FString& Out)
{const auto* V=J->Values.Find(Key);return V&&(*V)->Type==EJson::String&&(*V)->TryGetString(Out);}
bool Number(const TSharedPtr<FJsonValue>& V,double& Out)
{return V&&V->Type==EJson::Number&&V->TryGetNumber(Out)&&FMath::IsFinite(Out);}
TMap<FString,TWeakPtr<const FCompiledSensorEnvironmentalDataset>> PreparedDatasets;
}
bool XoviumSensors::ParseEnvironmentalDatasetJson(const FString& Text,FSensorEnvironmentalDataset& Out,FString& Error,TSharedPtr<const FCompiledSensorEnvironmentalDataset>* Compiled)
{
    Error.Reset();TSharedPtr<FJsonObject> J;
    if(Text.Len()>64*1024*1024||!ParseUniqueJsonObject(Text,J)){Error=TEXT("Environmental dataset must be valid JSON without duplicate keys, at most 64 MiB.");return false;}
    if(!Keys(J,{TEXT("version"),TEXT("reference"),TEXT("staticTime"),TEXT("variables")},Error))return false;
    double Version=0;const auto* VersionValue=J->Values.Find(TEXT("version"));
    if(!VersionValue||!Number(*VersionValue,Version)||Version!=1){Error=TEXT("Environmental dataset version must be 1.");return false;}
    FSensorEnvironmentalDataset Next;
    if(const auto* Static=J->Values.Find(TEXT("staticTime")))if((*Static)->Type!=EJson::Boolean||!(*Static)->TryGetBool(Next.bStaticTime)){Error=TEXT("staticTime must be Boolean.");return false;}
    if(const auto* Ref=J->Values.Find(TEXT("reference")))
    {
        const TSharedPtr<FJsonObject>* Reference;
        if(!(*Ref)->TryGetObject(Reference)||!Keys(*Reference,{TEXT("coordinates"),TEXT("gazeboHeadingRad")},Error)){if(Error.IsEmpty())Error=TEXT("reference must be an object.");return false;}
        if((*Reference)->HasField(TEXT("coordinates")))
        {
            FString Frame;const TArray<FString> Names{TEXT("WorldNed"),TEXT("WorldEnu"),TEXT("GazeboLocal"),TEXT("Ecef"),TEXT("GeodeticDegrees"),TEXT("GeodeticRadians")};
            if(!String(*Reference,TEXT("coordinates"),Frame)){Error=TEXT("coordinates must name an environmental reference frame.");return false;}
            const int32 Index=Names.IndexOfByPredicate([&](const FString& N){return N.Equals(Frame,ESearchCase::CaseSensitive);});
            if(Index==INDEX_NONE){Error=TEXT("Unknown environmental coordinate frame: ")+Frame;return false;}Next.Reference.Coordinates=EEnvironmentalCoordinates(Index);
        }
        if(const auto* Heading=(*Reference)->Values.Find(TEXT("gazeboHeadingRad")))if(!Number(*Heading,Next.Reference.GazeboHeadingRad)){Error=TEXT("gazeboHeadingRad must be finite radians.");return false;}
    }
    const TArray<TSharedPtr<FJsonValue>>* Variables;
    if(!J->TryGetArrayField(TEXT("variables"),Variables)||Variables->IsEmpty()||Variables->Num()>64){Error=TEXT("Dataset variables requires an array of 1..64 entries.");return false;}
    int64 Total=0;
    for(const auto& Entry:*Variables)
    {
        const TSharedPtr<FJsonObject>* V;
        if(!Entry->TryGetObject(V)||!Keys(*V,{TEXT("name"),TEXT("units"),TEXT("points")},Error)){if(Error.IsEmpty())Error=TEXT("Variable must be an object.");return false;}
        auto& Variable=Next.Variables.AddDefaulted_GetRef();
        if(!String(*V,TEXT("name"),Variable.Name)||((*V)->HasField(TEXT("units"))&&!String(*V,TEXT("units"),Variable.Units))){Error=TEXT("Variable name and units must be strings.");return false;}
        const TArray<TSharedPtr<FJsonValue>>* Points;
        if(!(*V)->TryGetArrayField(TEXT("points"),Points)||Points->IsEmpty()||(Total+=Points->Num())>FCompiledSensorScalarField::MaxPoints){Error=TEXT("Dataset requires nonempty point arrays with at most 2000000 total samples.");return false;}
        Variable.Field.Points.Reserve(Points->Num());
        for(const auto& Row:*Points)
        {
            const TArray<TSharedPtr<FJsonValue>>* A;double Values[5];
            if(!Row->TryGetArray(A)||A->Num()!=5){Error=TEXT("Each environmental sample is [time_seconds, x, y, z, value].");return false;}
            for(int32 I=0;I<5;++I)if(!Number((*A)[I],Values[I])){Error=TEXT("Environmental sample entries must be finite numbers.");return false;}
            auto& P=Variable.Field.Points.AddDefaulted_GetRef();P.TimeSeconds=Values[0];P.Coordinates=FVector(Values[1],Values[2],Values[3]);P.Value=Values[4];
        }
    }
    // Full validation remains centralized with compilation, including names and aggregate limits.
    TSharedPtr<const FCompiledSensorEnvironmentalDataset> Validated;
    if(!FCompiledSensorEnvironmentalDataset::Compile(Next,Validated,Error))return false;
    Out=MoveTemp(Next);if(Compiled)*Compiled=MoveTemp(Validated);return true;
}
bool XoviumSensors::LoadEnvironmentalDataset(const FString& File,const FString& Asset,TSharedPtr<const FCompiledSensorEnvironmentalDataset>& Out,FString& Error,const FEnvironmentalCsvOptions* Csv)
{
    check(IsInGameThread());Error.Reset();
    if(File.IsEmpty()==Asset.IsEmpty()){Error=TEXT("Specify exactly one environmental dataset file or asset.");return false;}
    if(Csv&&(!Csv->Validate(Error)||File.IsEmpty())){if(Error.IsEmpty())Error=TEXT("CSV options require a file source.");return false;}
    FString Text;FSensorEnvironmentalDataset Input;
    if(!File.IsEmpty())
    {
        const auto Path=FPaths::ConvertRelativePathToFull(FPaths::ProjectDir(),File);const int64 Size=IFileManager::Get().FileSize(*Path);
        if(Size<0||Size>64*1024*1024||!FFileHelper::LoadFileToString(Text,*Path)){Error=TEXT("Cannot read environmental dataset file (limit 64 MiB): ")+Path;return false;}
    }
    else
    {
        auto* Data=LoadObject<UEnvironmentalDatasetAsset>(nullptr,*Asset);
        if(!Data){Error=TEXT("Environmental dataset asset is unavailable: ")+Asset;return false;}
        Input=Data->Dataset;
        if(!FJsonObjectConverter::UStructToJsonObjectString(Input,Text)){Error=TEXT("Cannot serialize environmental dataset asset.");return false;}
    }
    FSHA1 Hasher;Hasher.Update(reinterpret_cast<const uint8*>(*Text),Text.Len()*sizeof(TCHAR));
    if(Csv){FString OptionsJson;FJsonObjectConverter::UStructToJsonObjectString(*Csv,OptionsJson);Hasher.Update(reinterpret_cast<const uint8*>(*OptionsJson),OptionsJson.Len()*sizeof(TCHAR));}
    Hasher.Final();FSHAHash Hash;Hasher.GetHash(Hash.Hash);const auto Key=(File.IsEmpty()?TEXT("asset:"):Csv?TEXT("csv:"):TEXT("file:"))+Hash.ToString();
    for(auto It=PreparedDatasets.CreateIterator();It;++It)if(!It.Value().IsValid())It.RemoveCurrent();
    if(const auto* Existing=PreparedDatasets.Find(Key))if(auto Compiled=Existing->Pin()){Out=MoveTemp(Compiled);return true;}
    if(PreparedDatasets.Num()>=16){Error=TEXT("At most 16 distinct prepared environmental file/asset datasets may be active at once.");return false;}
    TSharedPtr<const FCompiledSensorEnvironmentalDataset> Result;
    if(Csv){if(!ParseEnvironmentalDatasetCsv(Text,*Csv,Input,Error,&Result))return false;}
    else if(!File.IsEmpty()){if(!ParseEnvironmentalDatasetJson(Text,Input,Error,&Result))return false;}
    else if(!FCompiledSensorEnvironmentalDataset::Compile(Input,Result,Error))return false;
    PreparedDatasets.Add(Key,Result);Out=MoveTemp(Result);return true;
}

bool UEnvironmentalDatasetLibrary::ParseEnvironmentalCsv(const FString& Text,const FEnvironmentalCsvOptions& Options,FSensorEnvironmentalDataset& Dataset,FString& Error)
{return XoviumSensors::ParseEnvironmentalDatasetCsv(Text,Options,Dataset,Error);}
