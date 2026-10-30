/* Environmental field binding, vector transforms and cursor behavior reference
 * gz-sim 10.5.0 EnvironmentalSensorSystem.cc / TransformTypes.hh.
 * Copyright (C) 2022 Open Source Robotics Foundation. Apache License 2.0.
 * See ThirdParty/Gazebo-Apache-2.0.txt and ThirdParty/NOTICE.
 * Native changes: shared immutable UE data, NED/FRD frames, configured scheduling,
 * strict diagnostics, prepared file/asset references and optional seeded noise.
 */
#include "EnvironmentalSensorComponent.h"
#include "EnvironmentalDatasetAsset.h"
#include "SensorWorldSubsystem.h"
#include "Engine/World.h"

namespace
{
struct FEnvironmentalPreparedResources : FSensorPreparedResources
{TSharedPtr<const FCompiledSensorEnvironmentalDataset> Dataset;};
}
bool UEnvironmentalSensorComponent::PrepareConfiguration(const FSimSensorConfiguration& C,TSharedPtr<FSensorPreparedResources>& Out,FString& Error) const
{
    auto Resources=MakeShared<FEnvironmentalPreparedResources>();
    if(!C.Environmental.Validate(Error))return false;
    if(!C.Environmental.DatasetFile.IsEmpty()||!C.Environmental.DatasetAsset.IsEmpty())
    {
        if(!XoviumSensors::LoadEnvironmentalDataset(C.Environmental.DatasetFile,C.Environmental.DatasetAsset,Resources->Dataset,Error,C.Environmental.FileFormat==EEnvironmentalFileFormat::Csv?&C.Environmental.Csv:nullptr))return false;
        FString ValueUnits;if(!C.Environmental.ValidateVariables(*Resources->Dataset,ValueUnits,Error))return false;
    }
    else if(GetWorld())if(auto* Bus=GetWorld()->GetSubsystem<USensorWorldSubsystem>())if(auto Dataset=Bus->GetEnvironmentalDataset(C.Environmental.DatasetId))
    {FString ValueUnits;if(!C.Environmental.ValidateVariables(*Dataset,ValueUnits,Error))return false;}
    Out=Resources;return true;
}
void UEnvironmentalSensorComponent::ApplyPreparedResources(TSharedPtr<FSensorPreparedResources> Resources)
{OwnedDataset=Resources?StaticCastSharedPtr<FEnvironmentalPreparedResources>(Resources)->Dataset:nullptr;}
void UEnvironmentalSensorComponent::SensorReset()
{bRebind=true;bReady=false;LastLookupUs=-1;CachedFrame=FEnvironmentalMeasurement();LookupError.Reset();BindingError.Reset();}
void UEnvironmentalSensorComponent::ReleaseResources()
{OwnedDataset.Reset();BoundDataset.Reset();for(auto& Field:Fields)Field.Reset();SensorReset();Super::ReleaseResources();}
void UEnvironmentalSensorComponent::PreparePhysicsState(const FSensorPhysicsState& State)
{
    const auto& C=Configuration.Environmental;auto Dataset=OwnedDataset;
    if(!Dataset&&GetWorld())if(auto* Bus=GetWorld()->GetSubsystem<USensorWorldSubsystem>())Dataset=Bus->GetEnvironmentalDataset(C.DatasetId);
    if(!bRebind&&Dataset==BoundDataset&&C.SameBindings(BoundConfiguration))return;
    BoundDataset=Dataset;BoundConfiguration=C;bRebind=false;bReady=false;LastLookupUs=-1;BindingError.Reset();Units.Reset();
    for(auto& Field:Fields)Field.Reset();
    if(!Dataset){BindingError=TEXT("Environmental dataset is unavailable: ")+C.DatasetId.ToString()+TEXT(". Choose a dataset file/asset or register world data.");return;}
    if(!C.ValidateVariables(*Dataset,Units,BindingError))return;
    const auto Names=C.VariableNames();
    for(int32 I=0;I<Names.Num();++I)if(!Names[I].IsEmpty())
    {
        Fields[I]=Dataset->FindVariable(Names[I])->Field;Sessions[I]=Fields[I]->CreateSession();
        if(!Dataset->GetInfo().bStaticTime)Fields[I]->StepTo(Sessions[I],State.TimeUs*1.e-6);
    }
    bReady=true;
}
bool UEnvironmentalSensorComponent::CalculateEnvironmentalVector(FVector Raw,FVector Velocity,FQuat Attitude,EEnvironmentalVectorBasis Basis,double Heading,EEnvironmentalTransform Transform,FVector& Out)
{
    if(Raw.ContainsNaN()||Velocity.ContainsNaN()||Attitude.ContainsNaN()||!Attitude.IsNormalized()||!FMath::IsFinite(Heading)||uint8(Basis)>uint8(EEnvironmentalVectorBasis::GazeboLocal)||uint8(Transform)>uint8(EEnvironmentalTransform::SubtractVelocityLocal))return false;
    FVector Value=Basis==EEnvironmentalVectorBasis::WorldNed?Raw:Basis==EEnvironmentalVectorBasis::WorldEnu?XoviumSensors::NedToEnu(Raw):XoviumSensors::GazeboLocalToNed(Raw,Heading);
    if(Transform==EEnvironmentalTransform::SubtractVelocityGlobal||Transform==EEnvironmentalTransform::SubtractVelocityLocal)Value-=Velocity;
    if(Transform==EEnvironmentalTransform::Local||Transform==EEnvironmentalTransform::SubtractVelocityLocal)Value=Attitude.UnrotateVector(Value);
    if(Value.ContainsNaN())return false;Out=Value;return true;
}
bool UEnvironmentalSensorComponent::BuildEnvironmentalFrame(const FSensorPhysicsState& State,FEnvironmentalMeasurement& Out)
{
    FString Error;if(!State.IsValid()||Configuration.Kind!=ESimSensorKind::Environmental||!Configuration.Validate(Error)){SetDiagnostic(TEXT("Invalid environmental sensor state or configuration."));return false;}
    PreparePhysicsState(State);
    if(!bReady){SetDiagnostic(BindingError);return false;}
    if(State.TimeUs==LastLookupUs){if(bLastLookupSucceeded)Out=CachedFrame;else SetDiagnostic(LookupError);return bLastLookupSucceeded;}
    if(State.TimeUs<LastLookupUs){SetDiagnostic(TEXT("Environmental lookup cannot rewind simulation time without reset."));return false;}
    LastLookupUs=State.TimeUs;bLastLookupSucceeded=false;LookupError.Reset();
    const auto& C=Configuration.Environmental;const auto& Info=BoundDataset->GetInfo();FEnvironmentalMeasurement M;
    M.TimeUs=State.TimeUs;M.DatasetId=C.DatasetId;M.DatasetRevision=Info.Revision;M.Output=C.Output;M.Transform=C.Transform;M.VectorBasis=C.VectorBasis;
    M.VariableNames=C.VariableNames();M.FrameId=C.FrameId.IsEmpty()?Configuration.SensorId:C.FrameId;M.Units=Units;M.Reference=Info.Reference;
    M.PositionNedM=XoviumSensors::MountPosition(State,Configuration);M.SensorFrdToNed=XoviumSensors::MountAttitude(State,Configuration);
    if(!Info.Reference.LookupCoordinates(State,M.PositionNedM,M.FieldCoordinates,LookupError)){SetDiagnostic(LookupError);return false;}
    bool Available=true;
    for(int32 I=0;I<M.VariableNames.Num();++I)if(Fields[I])
    {
        if((!Info.bStaticTime&&!Fields[I]->StepTo(Sessions[I],State.TimeUs*1.e-6))||!Fields[I]->IsValid(Sessions[I]))
        {LookupError=TEXT("Environmental time cursor exhausted or before data: ")+M.VariableNames[I]+TEXT(". Supply data covering simulation time or select static time.");SetDiagnostic(LookupError);return false;}
        Available=Fields[I]->LookUp(Sessions[I],M.FieldCoordinates,M.RawFieldValue[I])&&Available;
    }
    if(!Available){LookupError=TEXT("Environmental mount is outside the field's spatial support.");SetDiagnostic(LookupError);return false;}
    if(C.Output==EEnvironmentalOutput::Scalar)M.ScalarValue=M.RawFieldValue.X;
    else if(!CalculateEnvironmentalVector(M.RawFieldValue,XoviumSensors::MountVelocity(State,Configuration),M.SensorFrdToNed,C.VectorBasis,C.VectorHeadingRad,C.Transform,M.VectorValue))
    {LookupError=TEXT("Environmental vector conversion failed.");SetDiagnostic(LookupError);return false;}
    if(!M.Validate()){LookupError=TEXT("Invalid environmental measurement metadata.");SetDiagnostic(LookupError);return false;}
    CachedFrame=M;bLastLookupSucceeded=true;Out=MoveTemp(M);return true;
}
FEnvironmentalMeasurement UEnvironmentalSensorComponent::ApplyEnvironmentalNoise(FEnvironmentalMeasurement M)
{
    if(M.Output==EEnvironmentalOutput::Scalar)M.ScalarValue=ApplyConfiguredNoise(TEXT("scalar"),M.ScalarValue+Configuration.Bias,SamplingDeltaSeconds,Configuration.NoiseStdDev);
    else
    {
        const FName Channels[]={TEXT("vector.x"),TEXT("vector.y"),TEXT("vector.z")};
        for(int32 I=0;I<3;++I)M.VectorValue[I]=ApplyConfiguredNoise(Channels[I],M.VectorValue[I]+Configuration.Bias,SamplingDeltaSeconds,Configuration.NoiseStdDev);
    }
    M.bNoiseApplied=Configuration.NoiseStdDev!=0||Configuration.Bias!=0||!Configuration.NoiseModels.IsEmpty();return M;
}
void UEnvironmentalSensorComponent::OnSampleSensor_Implementation(const FSensorPhysicsState& State)
{FEnvironmentalMeasurement M;if(BuildEnvironmentalFrame(State,M))PublishEnvironmentalMeasurement(ApplyEnvironmentalNoise(MoveTemp(M)));}
