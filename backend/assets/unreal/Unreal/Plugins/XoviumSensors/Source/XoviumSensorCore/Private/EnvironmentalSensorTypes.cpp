#include "EnvironmentalSensorTypes.h"
#include "Dom/JsonObject.h"

bool FEnvironmentalConfiguration::Validate(FString& Error) const
{
    Error.Reset();
    if(DatasetId.IsNone()||DatasetId.ToString().Len()>256||DatasetFile.Len()>4096||DatasetAsset.Len()>4096||(!DatasetFile.IsEmpty()&&!DatasetAsset.IsEmpty()))
        Error=TEXT("Choose a dataset ID and at most one dataset file or asset reference (paths up to 4096 characters).");
    else if(uint8(FileFormat)>uint8(EEnvironmentalFileFormat::Csv)||(FileFormat==EEnvironmentalFileFormat::Csv&&DatasetFile.IsEmpty()))
        Error=TEXT("Environmental file format must be Json or Csv; Csv requires a dataset file.");
    else if(uint8(Output)>uint8(EEnvironmentalOutput::Vector3)||uint8(Transform)>uint8(EEnvironmentalTransform::SubtractVelocityLocal)||uint8(VectorBasis)>uint8(EEnvironmentalVectorBasis::GazeboLocal)||!FMath::IsFinite(VectorHeadingRad))
        Error=TEXT("Unknown environmental output, transform, vector basis or nonfinite heading.");
    else if(ScalarVariable.Len()>256||VariableX.Len()>256||VariableY.Len()>256||VariableZ.Len()>256||FrameId.Len()>256|| (Output==EEnvironmentalOutput::Scalar&&ScalarVariable.IsEmpty()))
        Error=TEXT("Environmental variable/frame names allow 256 characters; scalar output requires a variable name.");
    else if(Output==EEnvironmentalOutput::Scalar&&Transform!=EEnvironmentalTransform::Global)
        Error=TEXT("Environmental frame/velocity transforms apply only to vector output.");
    if(Error.IsEmpty()&&!Csv.Validate(Error))return false;
    return Error.IsEmpty();
}
TArray<FString> FEnvironmentalConfiguration::VariableNames() const
{return Output==EEnvironmentalOutput::Scalar?TArray<FString>{ScalarVariable}:TArray<FString>{VariableX,VariableY,VariableZ};}
bool FEnvironmentalConfiguration::SameBindings(const FEnvironmentalConfiguration& O) const
{
    if(DatasetId!=O.DatasetId||Output!=O.Output||Transform!=O.Transform)return false;
    const auto A=VariableNames(),B=O.VariableNames();
    for(int32 I=0;I<A.Num();++I)if(!A[I].Equals(B[I],ESearchCase::CaseSensitive))return false;
    return true;
}
bool FEnvironmentalConfiguration::ValidateVariables(const FCompiledSensorEnvironmentalDataset& Dataset,FString& Units,FString& Error) const
{
    FString Common;bool HasUnits=false;
    for(const auto& Name:VariableNames())if(!Name.IsEmpty())
    {
        const auto* V=Dataset.FindVariable(Name);
        if(!V){Error=TEXT("Environmental variable is unavailable (names are case-sensitive): ")+Name;return false;}
        if(HasUnits&&!Common.Equals(V->Units,ESearchCase::CaseSensitive)){Error=TEXT("Environmental vector components require matching units, including unspecified units.");return false;}
        HasUnits=true;Common=V->Units;
    }
    if((Transform==EEnvironmentalTransform::SubtractVelocityGlobal||Transform==EEnvironmentalTransform::SubtractVelocityLocal)&&!Common.IsEmpty()&&!Common.Equals(TEXT("m/s"),ESearchCase::CaseSensitive))
    {Error=TEXT("Subtracting sensor velocity requires vector fields in m/s (or unspecified source units).");return false;}
    Units=Common;Error.Reset();return true;
}
bool FEnvironmentalConfiguration::LoadJson(const TSharedPtr<FJsonObject>& Json,FString& Error)
{
    Error.Reset();if(!Json){Error=TEXT("Environmental configuration requires an object.");return false;}
    auto Next=*this;TSet<FName> Seen;
    for(const auto& Field:Json->Values)
    {
        const FName K(*Field.Key);bool Valid=false;
        if(Seen.Contains(K)||!Field.Value){Error=TEXT("Duplicate environmental option: ")+Field.Key;return false;}Seen.Add(K);
        auto String=[&](FString& V){return Field.Value->Type==EJson::String&&Field.Value->TryGetString(V);};
        auto Enum=[&](auto& V,const TArray<FString>& Names)
        {
            FString Name;if(!String(Name))return false;
            const int32 Index=Names.IndexOfByPredicate([&](const FString& N){return N.Equals(Name,ESearchCase::CaseSensitive);});
            if(Index==INDEX_NONE)return false;V=static_cast<std::decay_t<decltype(V)>>(Index);return true;
        };
        if(K==TEXT("DatasetId")){FString Name;Valid=String(Name);if(Valid)Next.DatasetId=FName(*Name);}
        else if(K==TEXT("DatasetFile"))Valid=String(Next.DatasetFile);else if(K==TEXT("DatasetAsset"))Valid=String(Next.DatasetAsset);
        else if(K==TEXT("ScalarVariable"))Valid=String(Next.ScalarVariable);else if(K==TEXT("VariableX"))Valid=String(Next.VariableX);
        else if(K==TEXT("VariableY"))Valid=String(Next.VariableY);else if(K==TEXT("VariableZ"))Valid=String(Next.VariableZ);
        else if(K==TEXT("FrameId"))Valid=String(Next.FrameId);
        else if(K==TEXT("FileFormat"))Valid=Enum(Next.FileFormat,{TEXT("Json"),TEXT("Csv")});
        else if(K==TEXT("Csv")){const TSharedPtr<FJsonObject>* Options;Valid=Field.Value->TryGetObject(Options)&&Next.Csv.LoadJson(*Options,Error);}
        else if(K==TEXT("Output"))Valid=Enum(Next.Output,{TEXT("Scalar"),TEXT("Vector3")});
        else if(K==TEXT("Transform"))Valid=Enum(Next.Transform,{TEXT("Global"),TEXT("Local"),TEXT("SubtractVelocityGlobal"),TEXT("SubtractVelocityLocal")});
        else if(K==TEXT("VectorBasis"))Valid=Enum(Next.VectorBasis,{TEXT("WorldNed"),TEXT("WorldEnu"),TEXT("GazeboLocal")});
        else if(K==TEXT("VectorHeadingRad"))Valid=Field.Value->Type==EJson::Number&&Field.Value->TryGetNumber(Next.VectorHeadingRad);
        if(!Valid){Error=TEXT("Unknown or invalid environmental option: ")+Field.Key;return false;}
    }
    if(!Next.Validate(Error))return false;*this=MoveTemp(Next);return true;
}
bool FEnvironmentalMeasurement::Validate() const
{
    FString Error;
    if(TimeUs<0||DatasetId.IsNone()||!DatasetRevision.IsValid()||FrameId.Len()>256||Units.Len()>64||!FMath::IsFinite(ScalarValue)||VectorValue.ContainsNaN()||RawFieldValue.ContainsNaN()||PositionNedM.ContainsNaN()||SensorFrdToNed.ContainsNaN()||!SensorFrdToNed.IsNormalized()||FieldCoordinates.ContainsNaN()||!Reference.Validate(Error)
        ||uint8(Output)>uint8(EEnvironmentalOutput::Vector3)||uint8(Transform)>uint8(EEnvironmentalTransform::SubtractVelocityLocal)||uint8(VectorBasis)>uint8(EEnvironmentalVectorBasis::GazeboLocal))return false;
    if(VariableNames.Num()!=(Output==EEnvironmentalOutput::Scalar?1:3))return false;
    for(const auto& Name:VariableNames)if(Name.Len()>256)return false;
    return Output!=EEnvironmentalOutput::Scalar||(!VariableNames[0].IsEmpty()&&Transform==EEnvironmentalTransform::Global);
}
