#include "OpticalFlowTypes.h"
#include "Dom/JsonObject.h"
bool FOpticalFlowConfiguration::Validate(FString& Error) const
{
    Error.Reset();
    if(!FMath::IsFinite(OutputRateHz)||OutputRateHz<.01||OutputRateHz>250)Error=TEXT("Optical flow output rate requires 0.01..250 Hz.");
    else if(Features<1||Features>100||!FMath::IsFinite(ConfidenceMultiplier)||ConfidenceMultiplier<=0||ConfidenceMultiplier>10)Error=TEXT("Optical flow requires 1..100 features and confidence multiplier in (0,10].");
    return Error.IsEmpty();
}
bool FOpticalFlowConfiguration::LoadJson(const TSharedPtr<FJsonObject>& Json,FString& Error)
{
    Error.Reset();if(!Json){Error=TEXT("Optical flow configuration requires an object.");return false;}
    auto Next=*this;TSet<FName> Seen;
    for(const auto& Field:Json->Values)
    {
        const FName Key(*Field.Key);bool Valid=false;
        if(Seen.Contains(Key)||!Field.Value){Error=TEXT("Duplicate optical flow option: ")+Field.Key;return false;}Seen.Add(Key);
        if(Key==TEXT("outputRateHz"))Valid=Field.Value->Type==EJson::Number&&Field.Value->TryGetNumber(Next.OutputRateHz);
        else if(Key==TEXT("confidenceMultiplier"))Valid=Field.Value->Type==EJson::Number&&Field.Value->TryGetNumber(Next.ConfidenceMultiplier);
        else if(Key==TEXT("features")){double N=0;Valid=Field.Value->Type==EJson::Number&&Field.Value->TryGetNumber(N)&&FMath::IsFinite(N)&&N>=1&&N<=100&&FMath::FloorToDouble(N)==N;if(Valid)Next.Features=int32(N);}
        else if(Key==TEXT("bGyroEnabled"))Valid=Field.Value->Type==EJson::Boolean&&Field.Value->TryGetBool(Next.bGyroEnabled);
        else if(Key==TEXT("bExternalImages"))Valid=Field.Value->Type==EJson::Boolean&&Field.Value->TryGetBool(Next.bExternalImages);
        if(!Valid){Error=TEXT("Unknown or invalid optical flow option: ")+Field.Key;return false;}
    }
    if(!Next.Validate(Error))return false;*this=MoveTemp(Next);return true;
}
bool FOpticalFlowCaptureInfo::Validate() const
{
    return TimeUs>=0&&!PositionNedM.ContainsNaN()&&!SensorFrdToNed.ContainsNaN()&&SensorFrdToNed.IsNormalized()
        &&!SensorFrdToBody.ContainsNaN()&&SensorFrdToBody.IsNormalized()&&!CumulativeGyroSensorFrdRad.ContainsNaN();
}
bool FOpticalFlowMeasurement::Validate() const
{
    return TimeUs>IntegrationStartTimeUs&&IntegrationStartTimeUs>=0&&Capture.TimeUs==TimeUs&&Capture.Validate()
        &&(DeliveryTimeUs==0||DeliveryTimeUs>=TimeUs)&&!AngularFlowImageRad.ContainsNaN()&&!IntegratedGyroSensorFrdRad.ContainsNaN()
        &&Quality>=0&&Quality<=255&&TrackedFeatures>=0&&TrackedFeatures<=100&&AcceptedFeatures>=0&&AcceptedFeatures<=TrackedFeatures
        &&Frames>0&&ValidFrames>=0&&ValidFrames<=Frames&&SkippedCaptures>=0
        &&Width>=32&&Width<=512&&Height>=32&&Height<=512&&Width%4==0&&Height%4==0&&Calibration.Validate()
        &&(Quality>0)==(ValidFrames>0)&&(!bGyroAvailable||Capture.bGyroAvailable);
}
