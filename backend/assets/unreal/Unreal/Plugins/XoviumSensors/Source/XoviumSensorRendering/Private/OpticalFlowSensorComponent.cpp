#include "OpticalFlowSensorComponent.h"
#include "OpticalFlow/OpticalFlowTracker.h"
#include "SensorGpuReadback.h"
#include "Engine/TextureRenderTarget2D.h"
#include "TextureResource.h"

struct FOpticalFlowSensorState
{
    xovium::optical_flow::Tracker Tracker;
    FVector IntervalGyro=FVector::ZeroVector;
    bool bIntervalHasGyro=false;
};
void UOpticalFlowSensorComponent::ResetTracking()
{Flow.Reset();PendingFlow.Reset();CumulativeGyro=FVector::ZeroVector;GyroTimeUs=-1;SkippedCaptures=0;}
void UOpticalFlowSensorComponent::SensorReset(){Super::SensorReset();ResetTracking();}
void UOpticalFlowSensorComponent::ConfigurationApplied(){Super::ConfigurationApplied();ResetTracking();}
void UOpticalFlowSensorComponent::ReleaseResources(){ResetTracking();Super::ReleaseResources();}
bool UOpticalFlowSensorComponent::HasPendingCapture() const{return PendingFlow.IsValid();}
bool UOpticalFlowSensorComponent::EnsureTracker()
{
    if(Flow)return true;
    FString Error;if(!Configuration.Validate(Error)){SetDiagnostic(Error);return false;}
    auto Next=MakeShared<FOpticalFlowSensorState>();const auto& C=Configuration;const auto K=GetCameraCalibration().Effective;
    xovium::optical_flow::Settings Settings;Settings.width=C.ImageWidth;Settings.height=C.ImageHeight;
    Settings.features=C.OpticalFlow.Features;Settings.confidence=C.OpticalFlow.ConfidenceMultiplier;
    Settings.output_rate_hz=C.OpticalFlow.OutputRateHz;Settings.focal_x=K.Fx;Settings.focal_y=K.Fy;
    std::string NativeError;if(!Next->Tracker.Configure(Settings,NativeError)){SetDiagnostic(UTF8_TO_TCHAR(NativeError.c_str()));return false;}
    Flow=MoveTemp(Next);return true;
}
void UOpticalFlowSensorComponent::PreparePhysicsState(const FSensorPhysicsState& State)
{
    PollSensorReadback(PendingFlow);
    if(!Configuration.bEnabled||State.TimeUs<=GyroTimeUs)return;
    if(GyroTimeUs>=0&&Configuration.OpticalFlow.bGyroEnabled)
        CumulativeGyro+=XoviumSensors::MountAttitude(State,Configuration).UnrotateVector(State.AngularVelocityNedRadps)*((State.TimeUs-GyroTimeUs)*1.e-6);
    GyroTimeUs=State.TimeUs;
}
FOpticalFlowCaptureInfo UOpticalFlowSensorComponent::GetOpticalFlowCaptureInfo(const FSensorPhysicsState& State) const
{
    FOpticalFlowCaptureInfo Info;Info.TimeUs=State.TimeUs;Info.PositionNedM=XoviumSensors::MountPosition(State,Configuration);
    Info.SensorFrdToNed=XoviumSensors::MountAttitude(State,Configuration);Info.SensorFrdToBody=State.BodyFrdToNed.Inverse()*Info.SensorFrdToNed;
    Info.bGyroAvailable=Configuration.OpticalFlow.bGyroEnabled&&GyroTimeUs==State.TimeUs;Info.CumulativeGyroSensorFrdRad=CumulativeGyro;return Info;
}
bool UOpticalFlowSensorComponent::ProcessMonoFrame(const TArray<uint8>& Pixels,const FOpticalFlowCaptureInfo& Info,FOpticalFlowMeasurement& M)
{
    M=FOpticalFlowMeasurement();
    if(!Info.Validate()){SetDiagnostic(TEXT("Invalid optical flow capture metadata."));return false;}
    if(!EnsureTracker())return false;
    xovium::optical_flow::Estimate Estimate;std::string Error;
    const auto Result=Flow->Tracker.Process(Pixels.GetData(),Pixels.Num(),Info.TimeUs,Estimate,Error);
    if(Result==xovium::optical_flow::Result::Rejected){SetDiagnostic(UTF8_TO_TCHAR(Error.c_str()));return false;}
    if(Result==xovium::optical_flow::Result::Warmup)
    {Flow->IntervalGyro=Info.CumulativeGyroSensorFrdRad;Flow->bIntervalHasGyro=Info.bGyroAvailable;SetDiagnostic(TEXT("Optical flow image history initialized; waiting for the next capture."));return false;}
    Flow->bIntervalHasGyro=Flow->bIntervalHasGyro&&Info.bGyroAvailable;
    if(Result==xovium::optical_flow::Result::Accumulating){SetDiagnostic(TEXT("Optical flow accumulating image motion for the output interval."));return false;}
    M.TimeUs=Estimate.time_us;M.IntegrationStartTimeUs=Estimate.start_time_us;
    M.AngularFlowImageRad=FVector2D(Estimate.angular_x_rad,Estimate.angular_y_rad);M.Quality=Estimate.quality;
    M.TrackedFeatures=Estimate.tracked_features;M.AcceptedFeatures=Estimate.accepted_features;M.Frames=Estimate.frames;M.ValidFrames=Estimate.valid_frames;
    M.bGyroAvailable=Configuration.OpticalFlow.bGyroEnabled&&Flow->bIntervalHasGyro;
    if(M.bGyroAvailable)M.IntegratedGyroSensorFrdRad=Info.CumulativeGyroSensorFrdRad-Flow->IntervalGyro;
    Flow->IntervalGyro=Info.CumulativeGyroSensorFrdRad;Flow->bIntervalHasGyro=Info.bGyroAvailable;
    M.Width=Configuration.ImageWidth;M.Height=Configuration.ImageHeight;M.Calibration=GetCameraCalibration();M.Capture=Info;M.SkippedCaptures=SkippedCaptures;
    if(M.Quality==0)M.Diagnostic=TEXT("No usable image features; optical flow quality is zero.");
    return true;
}
void UOpticalFlowSensorComponent::DeliverPendingCapture(const FSensorPhysicsState& State)
{
    if(!PendingFlow)return;
    if(!PendingFlow->Ready.load(std::memory_order_acquire))
    {++SkippedCaptures;SetDiagnostic(TEXT("Optical flow GPU readback pending; capture skipped (bounded one-frame queue)."));return;}
    auto Frame=MoveTemp(PendingFlow);
    if(!Frame->bSuccess){SetDiagnostic(TEXT("Optical flow image readback failed."));return;}
    FImageMeasurement Mono;
    if(!EncodeColorImage(Frame->Colors,Frame->TimeUs,Mono,true)){SetDiagnostic(TEXT("Optical flow Mono8 conversion failed."));return;}
    FOpticalFlowMeasurement M;if(ProcessMonoFrame(Mono.Pixels,PendingInfo,M))PublishOpticalFlowMeasurement(MoveTemp(M));
}
void UOpticalFlowSensorComponent::OnSampleSensor_Implementation(const FSensorPhysicsState& State)
{
    if(Configuration.OpticalFlow.bExternalImages){SetDiagnostic(TEXT("Optical flow expects Mono8 frames from the Blueprint sampling hook."));return;}
    DeliverPendingCapture(State);if(PendingFlow||!CanContinueSampling()||!EnsureTracker())return;
    if(!CaptureSnapshot(State,false))return;
    auto* Resource=Target->GameThread_GetRenderTargetResource();if(!Resource){SetDiagnostic(TEXT("Optical flow render target unavailable."));return;}
    PendingInfo=GetOpticalFlowCaptureInfo(State);
    PendingFlow=StartSensorReadback(Resource,Configuration.ImageWidth,Configuration.ImageHeight,State.TimeUs,false);
}
