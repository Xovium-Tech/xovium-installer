// Play/stop and duration ordering follows gz-sim LogicalAudioSensorPlugin.cc (OSRF 2020,
// Apache-2.0). Native queues share the existing physics boundary, with no Actor Tick.
#include "SensorWorldSubsystem.h"
#include "LogicalAudioSensorComponent.h"

namespace {FString Key(const ULogicalAudioSensorComponent* S){return XoviumSensors::LogicalAudioRoute(S->GetLogicalAudioVehicleId(),S->Configuration.SensorId);}}
bool USensorWorldSubsystem::SetLogicalAudioSource(ULogicalAudioSensorComponent* Source)
{
    check(IsInGameThread());
    if(!IsValid(Source)||!Source->IsLogicalAudioSourceRegistered()||Source->GetWorld()!=GetWorld()||!Source->GetLogicalAudioVehicleId().IsValid()||!Source->Configuration.LogicalAudio.bEmit){LogicalAudioError=TEXT("Logical audio emitter must be managed in this world.");return false;}
    if(!Source->Configuration.Validate(LogicalAudioError))return false;
    const auto& Projected=bLogicalAudioPending?PendingLogicalAudioSources:LogicalAudioSources;
    const auto Route=Key(Source);auto Record=Projected.FindRef(Route);
    if(Record.Component.IsValid()&&Record.Component.Get()!=Source){LogicalAudioError=TEXT("Logical audio route already belongs to another component.");return false;}
    Record.Component=Source;Record.State.VehicleId=Source->GetLogicalAudioVehicleId();Record.State.SourceId=Source->Configuration.SensorId;Record.State.Name=Source->Configuration.SensorName;Record.State.Configuration=Source->Configuration.LogicalAudio;Record.State.bEnabled=Source->Configuration.bEnabled;
    if(!bLogicalAudioPending)PendingLogicalAudioSources=LogicalAudioSources;
    PendingLogicalAudioSources.Add(Route,MoveTemp(Record));bLogicalAudioPending=true;LogicalAudioError.Reset();return true;
}
void USensorWorldSubsystem::RemoveLogicalAudioSource(ULogicalAudioSensorComponent* Source)
{
    check(IsInGameThread());if(!Source)return;
    const auto& Projected=bLogicalAudioPending?PendingLogicalAudioSources:LogicalAudioSources;const auto Route=Key(Source);const auto* Record=Projected.Find(Route);
    if(!Record||Record->Component.Get()!=Source)return;
    if(!bLogicalAudioPending)PendingLogicalAudioSources=LogicalAudioSources;
    PendingLogicalAudioSources.Remove(Route);bLogicalAudioPending=true;
}
bool USensorWorldSubsystem::QueueLogicalAudioPlayback(ULogicalAudioSensorComponent* Source,bool Playing,bool Reset)
{
    check(IsInGameThread());if(!IsValid(Source)||Source->GetWorld()!=GetWorld()||!Source->IsLogicalAudioSourceRegistered())return false;
    const auto& Projected=bLogicalAudioPending?PendingLogicalAudioSources:LogicalAudioSources;const auto Route=Key(Source);const auto* Record=Projected.Find(Route);
    if(!Record||Record->Component.Get()!=Source){if(Reset)return true;LogicalAudioError=TEXT("Enable logical audio emission before playing or stopping its source.");return false;}
    if(!bLogicalAudioPending)PendingLogicalAudioSources=LogicalAudioSources;
    auto& Next=PendingLogicalAudioSources[Route];if(Reset)Next.bResetRequested=true;else if(Playing)Next.bPlayRequested=true;else Next.bStopRequested=true;
    bLogicalAudioPending=true;LogicalAudioError.Reset();return true;
}
void USensorWorldSubsystem::AdvanceLogicalAudioSources(int64 BoundaryUs)
{
    check(IsInGameThread());
    if(BoundaryUs<=LogicalAudioBoundaryUs)return;LogicalAudioBoundaryUs=BoundaryUs;
    if(bLogicalAudioPending){LogicalAudioSources=MoveTemp(PendingLogicalAudioSources);PendingLogicalAudioSources.Reset();bLogicalAudioPending=false;}
    LogicalAudioSnapshot.Reset();++LogicalAudioSnapshotBuildCount;
    for(auto It=LogicalAudioSources.CreateIterator();It;++It)
    {
        auto& R=It.Value();auto* Source=R.Component.Get();if(!IsValid(Source)||!Source->IsLogicalAudioSourceRegistered()){It.RemoveCurrent();continue;}
        auto& S=R.State;
        if(R.bNew||R.bResetRequested){S.StartTimeUs=BoundaryUs;S.bPlaying=S.Configuration.bPlayOnStart;R.bNew=R.bResetRequested=false;}
        if(R.bPlayRequested){if(!S.bPlaying)S.StartTimeUs=BoundaryUs;S.bPlaying=true;R.bPlayRequested=false;}
        if(R.bStopRequested){S.bPlaying=false;R.bStopRequested=false;}
        if(S.Configuration.PlayDurationSeconds>0&&BoundaryUs-S.StartTimeUs>S.Configuration.PlayDurationSeconds*1000000LL)S.bPlaying=false;
        S.PositionNedM=XoviumSensors::UnrealToNed(Source->GetComponentLocation());
        LogicalAudioSnapshot.Add(S);
    }
    LogicalAudioSnapshot.Sort([](const auto& A,const auto& B){return XoviumSensors::LogicalAudioRoute(A.VehicleId,A.SourceId)<XoviumSensors::LogicalAudioRoute(B.VehicleId,B.SourceId);});
}
bool USensorWorldSubsystem::IsLogicalAudioSourceActive(const FGuid& Vehicle,const FString& Id) const
{
    const auto* R=LogicalAudioSources.Find(XoviumSensors::LogicalAudioRoute(Vehicle,Id));
    const auto* Source=R?R->Component.Get():nullptr;
    return IsValid(Source)&&Source->IsLogicalAudioSourceRegistered()&&Source->Configuration.bEnabled&&Source->Configuration.LogicalAudio.bEmit;
}
