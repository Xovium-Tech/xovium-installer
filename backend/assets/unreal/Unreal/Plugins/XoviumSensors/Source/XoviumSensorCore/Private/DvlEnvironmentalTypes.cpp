// Environmental binding semantics reference gz-sensors 10.1.1 DopplerVelocityLog.cc,
// Copyright 2022 Open Source Robotics Foundation, Apache-2.0. See ThirdParty/NOTICE.
// Native changes: owned immutable datasets, independent safe cursors, explicit metadata extension.
#include "DvlEnvironmentalTypes.h"
#include "SensorTypes.h"

bool FDvlEnvironmentalStatus::Validate() const
{
    if(LastLookupUs< -1||(bUsingPreviousDataset&&!bBound)||(bBound&&(DatasetId.IsNone()||!DatasetRevision.IsValid())))return false;
    for(int32 I=0;I<3;++I)if(TimeSupportedAxes[I]<0||TimeSupportedAxes[I]>1)return false;
    return bBound||LastLookupUs==-1;
}

bool FDvlEnvironmentalConfiguration::Validate(FString& Error) const
{
    Error.Reset();
    if(DatasetId.IsNone()||DatasetId.ToString().Len()>256||DatasetFile.Len()>4096||DatasetAsset.Len()>4096||(!DatasetFile.IsEmpty()&&!DatasetAsset.IsEmpty()))
        Error=TEXT("DVL requires a dataset ID and at most one file or asset (paths up to 4096 characters).");
    else if(uint8(FileFormat)>uint8(EEnvironmentalFileFormat::Csv)||(FileFormat==EEnvironmentalFileFormat::Csv&&DatasetFile.IsEmpty()))
        Error=TEXT("DVL dataset format must be Json or Csv; Csv requires a file.");
    else if(VariableX.Len()>256||VariableY.Len()>256||VariableZ.Len()>256||(VariableX.IsEmpty()&&VariableY.IsEmpty()&&VariableZ.IsEmpty()))
        Error=TEXT("DVL requires at least one case-sensitive velocity variable; names allow 256 characters.");
    if(Error.IsEmpty()&&!Csv.Validate(Error))return false;
    return Error.IsEmpty();
}
bool FDvlEnvironmentalConfiguration::ValidateVariables(const FCompiledSensorEnvironmentalDataset& Dataset,FString& Error) const
{
    for(const auto& Name:VariableNames())if(!Name.IsEmpty())
    {
        const auto* V=Dataset.FindVariable(Name);
        if(!V){Error=TEXT("DVL water variable is unavailable (case-sensitive): ")+Name;return false;}
        if(!V->Units.IsEmpty()&&!V->Units.Equals(TEXT("m/s"),ESearchCase::CaseSensitive))
        {Error=TEXT("DVL water velocity units must be m/s or unspecified: ")+Name;return false;}
    }
    Error.Reset();return true;
}
bool FDvlEnvironmentalConfiguration::SameBindings(const FDvlEnvironmentalConfiguration& O) const
{
    return DatasetId==O.DatasetId&&DatasetFile.Equals(O.DatasetFile,ESearchCase::CaseSensitive)&&DatasetAsset.Equals(O.DatasetAsset,ESearchCase::CaseSensitive)&&FileFormat==O.FileFormat
        &&VariableX.Equals(O.VariableX,ESearchCase::CaseSensitive)&&VariableY.Equals(O.VariableY,ESearchCase::CaseSensitive)
        &&VariableZ.Equals(O.VariableZ,ESearchCase::CaseSensitive)&&bRespectDatasetMetadata==O.bRespectDatasetMetadata;
}
void FDvlEnvironmentalBinding::Reset()
{
    bInitialized=false;AttemptedDataset.Reset();BoundDataset.Reset();Status=FDvlEnvironmentalStatus();
    for(auto& Field:Fields)Field.Reset();
}
void FDvlEnvironmentalBinding::Bind(const FDvlEnvironmentalConfiguration& C,TSharedPtr<const FCompiledSensorEnvironmentalDataset> Dataset)
{
    const bool Same=bInitialized&&Configuration.SameBindings(C);
    if(Same&&Dataset==AttemptedDataset)return;
    if(!Same)Reset();
    Configuration=C;bInitialized=true;AttemptedDataset=Dataset;Status.DatasetId=C.DatasetId;Status.Diagnostic.Reset();
    FString Error;
    if(!Dataset||!C.Validate(Error)||!C.ValidateVariables(*Dataset,Error))
    {
        // Missing world data is explicit removal/unavailability. A malformed replacement
        // retains the last valid owned dataset only when the requested binding is unchanged.
        Status.bUsingPreviousDataset=Dataset.IsValid()&&BoundDataset.IsValid();
        if(!Status.bUsingPreviousDataset)
        {
            BoundDataset.Reset();for(auto& Field:Fields)Field.Reset();
            Status.bBound=false;Status.DatasetRevision.Invalidate();Status.LastLookupUs=-1;
            Status.TimeSupportedAxes=FIntVector::ZeroValue;Status.bIgnoringStaticTime=false;Status.bIgnoringAngleUnits=false;
        }
        Status.Diagnostic=Dataset?Error:TEXT("DVL environmental dataset is unavailable: ")+C.DatasetId.ToString();
        if(Status.bUsingPreviousDataset)Status.Diagnostic+=TEXT(". Retaining the previous valid dataset.");
        return;
    }
    BoundDataset=MoveTemp(Dataset);Status.bBound=true;Status.bUsingPreviousDataset=false;Status.DatasetRevision=BoundDataset->GetInfo().Revision;
    Status.LastLookupUs=-1;Status.TimeSupportedAxes=FIntVector::ZeroValue;
    Status.bIgnoringStaticTime=!C.bRespectDatasetMetadata&&BoundDataset->GetInfo().bStaticTime;
    Status.bIgnoringAngleUnits=!C.bRespectDatasetMetadata&&BoundDataset->GetInfo().Reference.Coordinates==EEnvironmentalCoordinates::GeodeticDegrees;
    const auto Names=C.VariableNames();
    for(int32 I=0;I<3;++I)
    {
        Fields[I]=Names[I].IsEmpty()?nullptr:BoundDataset->FindVariable(Names[I])->Field;
        if(Fields[I])Sessions[I]=Fields[I]->CreateSession();
    }
}
bool FDvlEnvironmentalBinding::BeginSample(const FSensorPhysicsState& S,FString& Error)
{
    Error.Reset();
    if(!S.IsValid()){Error=TEXT("DVL water lookup requires a valid physics state.");return false;}
    if(!Status.bBound||!BoundDataset){Error=Status.Diagnostic;return false;}
    if(S.TimeUs<Status.LastLookupUs){Error=TEXT("DVL water lookup cannot rewind simulation time without reset.");return false;}
    const auto& Info=BoundDataset->GetInfo();
    if(S.TimeUs!=Status.LastLookupUs)
    {
        Status.LastLookupUs=S.TimeUs;
        for(int32 I=0;I<3;++I)if(Fields[I])
        {
            if(!Configuration.bRespectDatasetMetadata||!Info.bStaticTime)Fields[I]->StepTo(Sessions[I],S.TimeUs*1.e-6);
            Status.TimeSupportedAxes[I]=Fields[I]->IsValid(Sessions[I])?1:0;
        }
    }
    return true;
}
bool FDvlEnvironmentalBinding::Sample(const FSensorPhysicsState& S,const FVector& P,FVector& Out,int32& FallbackAxes,FString& Error)
{
    FallbackAxes=0;
    if(P.ContainsNaN()){Error=TEXT("DVL water lookup requires a finite position.");return false;}
    if(!BeginSample(S,Error))return false;
    auto Reference=BoundDataset->GetInfo().Reference;
    if(Status.bIgnoringAngleUnits)Reference.Coordinates=EEnvironmentalCoordinates::GeodeticRadians;
    FVector Coordinates;
    if(!Reference.LookupCoordinates(S,P,Coordinates,Error))return false;
    FVector Raw=FVector::ZeroVector;
    for(int32 I=0;I<3;++I)if(Fields[I]&&!Fields[I]->LookUp(Sessions[I],Coordinates,Raw[I]))++FallbackAxes;
    Out=XoviumSensors::NedToEnu(Raw); // ENU -> NED is the same involution.
    return true;
}
