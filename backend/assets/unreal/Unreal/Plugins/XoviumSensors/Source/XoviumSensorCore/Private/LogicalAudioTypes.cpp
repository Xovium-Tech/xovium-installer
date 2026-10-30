#include "LogicalAudioTypes.h"
#include "Dom/JsonObject.h"

FString XoviumSensors::LogicalAudioRoute(const FGuid& Vehicle,const FString& Id)
{return Vehicle.ToString(EGuidFormats::Digits)+TEXT("/")+Id;}
bool FLogicalAudioConfiguration::Validate(FString& Error) const
{
    Error.Reset();
    if(!FMath::IsFinite(VolumeThreshold)||VolumeThreshold<0||VolumeThreshold>1||!FMath::IsFinite(EmissionVolume)||EmissionVolume<0||EmissionVolume>1)Error=TEXT("Logical audio levels and thresholds must be finite values from 0 to 1.");
    else if(!FMath::IsFinite(InnerRadiusM)||!FMath::IsFinite(FalloffDistanceM)||InnerRadiusM<0||FalloffDistanceM<=InnerRadiusM||FalloffDistanceM>1.e6)Error=TEXT("Logical audio requires 0 <= inner radius < falloff distance <= 1,000,000 metres.");
    else if(PlayDurationSeconds<0||PlayDurationSeconds>MAX_uint32)Error=TEXT("Logical audio duration must be unsigned whole seconds; zero means indefinite.");
    else if(FrameId.Len()>256)Error=TEXT("Logical audio frame ID must be at most 256 characters.");
    return Error.IsEmpty();
}
bool FLogicalAudioConfiguration::LoadJson(const TSharedPtr<FJsonObject>& Json,FString& Error)
{
    Error.Reset();if(!Json){Error=TEXT("Logical audio configuration requires an object.");return false;}
    auto Next=*this;TSet<FName> Seen;
    for(const auto& Field:Json->Values)
    {
        const FName K(*Field.Key);bool Valid=false;
        if(Seen.Contains(K)||!Field.Value){Error=TEXT("Duplicate logical audio option: ")+Field.Key;return false;}Seen.Add(K);
        auto Bool=[&](bool& V){return Field.Value->Type==EJson::Boolean&&Field.Value->TryGetBool(V);};
        auto Number=[&](double& V){return Field.Value->Type==EJson::Number&&Field.Value->TryGetNumber(V);};
        if(K==TEXT("bDetect"))Valid=Bool(Next.bDetect);else if(K==TEXT("bEmit"))Valid=Bool(Next.bEmit);else if(K==TEXT("bPlayOnStart"))Valid=Bool(Next.bPlayOnStart);
        else if(K==TEXT("VolumeThreshold"))Valid=Number(Next.VolumeThreshold);else if(K==TEXT("EmissionVolume"))Valid=Number(Next.EmissionVolume);
        else if(K==TEXT("InnerRadiusM"))Valid=Number(Next.InnerRadiusM);else if(K==TEXT("FalloffDistanceM"))Valid=Number(Next.FalloffDistanceM);
        else if(K==TEXT("PlayDurationSeconds")){double V=0;Valid=Number(V)&&FMath::IsFinite(V)&&V>=0&&V<=MAX_uint32&&FMath::FloorToDouble(V)==V;if(Valid)Next.PlayDurationSeconds=int64(V);}
        else if(K==TEXT("FrameId"))Valid=Field.Value->Type==EJson::String&&Field.Value->TryGetString(Next.FrameId);
        if(!Valid){Error=TEXT("Unknown or invalid logical audio option: ")+Field.Key;return false;}
    }
    if(!Next.Validate(Error))return false;*this=Next;return true;
}
bool FLogicalAudioSourceState::Validate() const
{FString Error;return VehicleId.IsValid()&&!SourceId.IsEmpty()&&SourceId.Len()<=256&&!PositionNedM.ContainsNaN()&&StartTimeUs>=0&&Configuration.Validate(Error);}
bool FLogicalAudioMeasurement::Validate() const
{
    if(TimeUs<0||SourceStartTimeUs<0||SourceStartTimeUs>TimeUs||FrameId.Len()>256||PositionNedM.ContainsNaN()||SensorFrdToNed.ContainsNaN()||!SensorFrdToNed.IsNormalized()||!FMath::IsFinite(VolumeThreshold)||VolumeThreshold<0||VolumeThreshold>1||(!bDetectEnabled&&!Detections.IsEmpty())||(!bEmitEnabled&&bSourcePlaying))return false;
    TSet<FString> Seen;
    for(const auto& D:Detections)
    {
        const auto Key=XoviumSensors::LogicalAudioRoute(D.SourceVehicleId,D.SourceId);
        if(!D.SourceVehicleId.IsValid()||D.SourceId.IsEmpty()||Seen.Contains(Key)||!FMath::IsFinite(D.Level)||D.Level<.00001||D.Level<VolumeThreshold||D.Level>1||!FMath::IsFinite(D.DistanceM)||D.DistanceM<0||D.PositionFrdM.ContainsNaN()||!FMath::IsNearlyEqual(D.PositionFrdM.Size(),D.DistanceM,1.e-7*FMath::Max(1.,D.DistanceM)))return false;Seen.Add(Key);
    }
    return true;
}
