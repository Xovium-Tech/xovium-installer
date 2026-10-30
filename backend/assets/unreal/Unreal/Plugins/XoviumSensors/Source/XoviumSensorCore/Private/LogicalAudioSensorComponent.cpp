/* Logical attenuation/detection semantics adapted from gz-sim 10.5.0 LogicalAudio.cc.
 * Copyright (C) 2020 Open Source Robotics Foundation. Apache License 2.0.
 * See ThirdParty/Gazebo-Apache-2.0.txt and ThirdParty/NOTICE.
 * Xovium changes: native UE types, finite validation, shared scheduling and typed frames.
 */
#include "LogicalAudioSensorComponent.h"
#include "SensorWorldSubsystem.h"
#include "Engine/World.h"

namespace {USensorWorldSubsystem* Bus(const ULogicalAudioSensorComponent* S){return S->GetWorld()?S->GetWorld()->GetSubsystem<USensorWorldSubsystem>():nullptr;}}
double ULogicalAudioSensorComponent::CalculateLogicalAudioLevel(bool Playing,double Volume,double Inner,double Far,FVector Source,FVector Detector)
{
    if(!Playing)return 0;
    FLogicalAudioConfiguration C;C.EmissionVolume=Volume;C.InnerRadiusM=Inner;C.FalloffDistanceM=Far;FString Error;
    if(!C.Validate(Error)||Source.ContainsNaN()||Detector.ContainsNaN())return -1;
    if(Volume<.00001)return 0;
    const double Distance=FVector::Distance(Source,Detector);
    if(Distance<=Inner)return Volume;if(Distance>=Far)return 0;
    return -Volume/(Far-Inner)*(Distance-Inner)+Volume;
}
bool ULogicalAudioSensorComponent::DetectLogicalAudio(double Level,double Threshold)
{return FMath::IsFinite(Level)&&FMath::IsFinite(Threshold)&&Level>=.00001&&Level>=Threshold;}
bool ULogicalAudioSensorComponent::BuildLogicalAudioFrame(const FSensorPhysicsState& State,const TArray<FLogicalAudioSourceState>& Sources,FLogicalAudioMeasurement& Out) const
{
    const auto& C=Configuration;const auto& Audio=C.LogicalAudio;FString Error;
    if(!State.IsValid()||C.Kind!=ESimSensorKind::LogicalAudio||!C.Validate(Error))return false;
    FLogicalAudioMeasurement M;M.TimeUs=State.TimeUs;M.PositionNedM=XoviumSensors::MountPosition(State,C);M.SensorFrdToNed=XoviumSensors::MountAttitude(State,C);M.FrameId=Audio.FrameId.IsEmpty()?C.SensorId:Audio.FrameId;M.VolumeThreshold=Audio.VolumeThreshold;M.bDetectEnabled=Audio.bDetect;M.bEmitEnabled=Audio.bEmit;
    TSet<FString> Seen;
    for(const auto& S:Sources)
    {
        const auto Key=XoviumSensors::LogicalAudioRoute(S.VehicleId,S.SourceId);
        if(!S.Validate()||S.StartTimeUs>State.TimeUs||Seen.Contains(Key))return false;Seen.Add(Key);
        if(S.VehicleId==GetLogicalAudioVehicleId()&&S.SourceId==C.SensorId){M.bSourcePlaying=Audio.bEmit&&S.bEnabled&&S.bPlaying;M.SourceStartTimeUs=S.StartTimeUs;}
        if(!Audio.bDetect)continue;
        const double Level=CalculateLogicalAudioLevel(S.bEnabled&&S.bPlaying,S.Configuration.EmissionVolume,S.Configuration.InnerRadiusM,S.Configuration.FalloffDistanceM,S.PositionNedM,M.PositionNedM);
        if(!DetectLogicalAudio(Level,Audio.VolumeThreshold))continue;
        auto& D=M.Detections.AddDefaulted_GetRef();D.SourceVehicleId=S.VehicleId;D.SourceId=S.SourceId;D.Name=S.Name;D.Level=Level;D.PositionFrdM=M.SensorFrdToNed.UnrotateVector(S.PositionNedM-M.PositionNedM);D.DistanceM=D.PositionFrdM.Size();
    }
    M.Detections.Sort([](const auto& A,const auto& B){return XoviumSensors::LogicalAudioRoute(A.SourceVehicleId,A.SourceId)<XoviumSensors::LogicalAudioRoute(B.SourceVehicleId,B.SourceId);});
    if(!M.Validate())return false;Out=MoveTemp(M);return true;
}
void ULogicalAudioSensorComponent::ConfigurationApplied()
{if(auto* B=Bus(this)){if(Configuration.LogicalAudio.bEmit){if(!B->SetLogicalAudioSource(this))SetDiagnostic(B->LogicalAudioError);}else B->RemoveLogicalAudioSource(this);}}
void ULogicalAudioSensorComponent::PreparePhysicsState(const FSensorPhysicsState& State)
{if(auto* B=Bus(this))B->AdvanceLogicalAudioSources(State.TimeUs);}
void ULogicalAudioSensorComponent::SensorReset()
{if(Configuration.LogicalAudio.bEmit)if(auto* B=Bus(this))B->QueueLogicalAudioPlayback(this,true,true);}
void ULogicalAudioSensorComponent::ReleaseResources()
{if(auto* B=Bus(this))B->RemoveLogicalAudioSource(this);Super::ReleaseResources();}
bool ULogicalAudioSensorComponent::PlayLogicalAudioSource()
{auto* B=Bus(this);return B&&B->QueueLogicalAudioPlayback(this,true);}
bool ULogicalAudioSensorComponent::StopLogicalAudioSource()
{auto* B=Bus(this);return B&&B->QueueLogicalAudioPlayback(this,false);}
void ULogicalAudioSensorComponent::OnSampleSensor_Implementation(const FSensorPhysicsState& State)
{
    auto* B=Bus(this);if(!B){SetDiagnostic(TEXT("Logical audio needs the sensor world subsystem."));return;}
    FLogicalAudioMeasurement M;if(BuildLogicalAudioFrame(State,B->GetLogicalAudioSourceSnapshot(),M))
    {
        // Removal during another sensor's callback cancels this source immediately,
        // while positions/play clocks stay immutable for the current boundary.
        M.Detections.RemoveAll([B](const auto& D){return !B->IsLogicalAudioSourceActive(D.SourceVehicleId,D.SourceId);});
        M.bSourcePlaying &= B->IsLogicalAudioSourceActive(GetLogicalAudioVehicleId(),Configuration.SensorId);
        PublishLogicalAudioMeasurement(MoveTemp(M));
    }
    else SetDiagnostic(TEXT("Invalid logical audio source snapshot or detector configuration."));
}
