#include "SensorWorldSubsystem.h"
#include "SensorManagerComponent.h"
#include "ContactPhysicsCollector.h"
#include "SensorRecorder.h"
#include "SimSensorComponent.h"

bool USensorWorldSubsystem::StartRecording(const FSensorRecordingOptions& Options)
{
    check(IsInGameThread());
    if(Recorder&&Recorder->Status().State==ESensorRecordingState::Recording){RecordingError=TEXT("A recording is already active. Stop it before starting another.");return false;}
    if(!Options.Validate(RecordingError))return false;
    if(Recorder)Recorder->Close();auto Next=MakeShared<FSensorRecorder>();
    if(!Next->Start(Options,RecordingError))return false;Recorder=MoveTemp(Next);RecordingError.Reset();
    for(const auto& M:Managers)if(IsValid(M))for(auto* S:M->GetAllSensors())RecordSensorEvent(M,TEXT("initial"),S->Configuration,S->GetClass()->GetPathName());
    return true;
}
bool USensorWorldSubsystem::StopRecording()
{
    check(IsInGameThread());if(!Recorder)return true;
    const bool Result=Recorder->Close();RecordingError=Recorder->Status().Error;return Result;
}
FSensorRecordingStatus USensorWorldSubsystem::GetRecordingStatus() const
{return Recorder?Recorder->Status():FSensorRecordingStatus();}
void USensorWorldSubsystem::RecordSensorEvent(USensorManagerComponent* M,const FString& Event,const FSimSensorConfiguration& C,const FString& ClassPath)
{
    if(Recorder&&M)Recorder->Record(Event,M->VehicleId,C.SensorId,M->GetLastPhysicsTimeUs(),FSimSensorConfiguration::StaticStruct(),&C,ClassPath);
}
template<typename T> void USensorWorldSubsystem::RecordMeasurement(USensorManagerComponent* M,const T& Value)
{
    if(!Recorder||!M||Value.VehicleId!=M->VehicleId)return;
    auto* S=M->GetSensor(Value.SensorId);if(!M->CanPublish(S)||!S->Configuration.bEnabled)return;
    Recorder->Record(TEXT("measurement"),M->VehicleId,Value.SensorId,Value.TimeUs,T::StaticStruct(),&Value);
}

void USensorWorldSubsystem::RegisterManager(USensorManagerComponent* Manager)
{
    check(IsInGameThread());
    Managers.AddUnique(Manager);
}
void USensorWorldSubsystem::UnregisterManager(USensorManagerComponent* Manager)
{
    if(Managers.Contains(Manager))for(auto* S:Manager->GetAllSensors())RecordSensorEvent(Manager,TEXT("removed"),S->Configuration,S->GetClass()->GetPathName());
    Managers.Remove(Manager);
}
bool USensorWorldSubsystem::SetEnvironment(const FSensorEnvironmentOverride& Configuration)
{
    check(IsInGameThread());
    if (!Configuration.Validate(EnvironmentError)) return false;
    PendingEnvironment=Configuration; bEnvironmentPending=true; return true;
}
void USensorWorldSubsystem::SubmitState(USensorManagerComponent* Manager, const FSensorPhysicsState& State)
{
    check(IsInGameThread());
    if (!Managers.Contains(Manager)) return;
    if (!State.IsValid()) { Manager->Advance(State); return; }
    ApplyLogicalModels(State.TimeUs);
    ApplyVisualLabels(State.TimeUs);
    ApplyThermalSurfaces(State.TimeUs);
    ApplyLidarSurfaces(State.TimeUs);
    if (State.TimeUs>ContactBoundaryUs)
    {
        ContactBoundaryUs=State.TimeUs;bContactFrameFresh=false;
        if (ContactCollector) { if(!ContactFrame)ContactFrame=MakeShared<FRawSensorContactFrame>();bContactFrameFresh=ContactCollector->ReadLatest(*ContactFrame); }
    }
    if (State.TimeUs>EnvironmentBoundaryUs)
    {
        if (bEnvironmentPending) { Environment=PendingEnvironment; bEnvironmentPending=false; }
        for (auto& Entry:PendingVectorFields) { if (Entry.Value) VectorFields.Add(Entry.Key,MoveTemp(Entry.Value));else VectorFields.Remove(Entry.Key); }
        PendingVectorFields.Reset();EnvironmentBoundaryUs=State.TimeUs;
        for(auto& Entry:PendingEnvironmentalDatasets){if(Entry.Value)EnvironmentalDatasets.Add(Entry.Key,MoveTemp(Entry.Value));else EnvironmentalDatasets.Remove(Entry.Key);}
        PendingEnvironmentalDatasets.Reset();
    }
    auto Shared=State;
    if (Environment.bOverrideAtmosphere) Shared.Atmosphere=Environment.Atmosphere;
    if (Environment.bOverrideWind) Shared.WindNedMps=Environment.WindNedMps;
    if (Environment.bOverrideMagneticField) Shared.MagneticFieldNedTesla=Environment.MagneticFieldNedTesla;
    if(Recorder&&Recorder->RecordsPhysics()&&Shared.TimeUs>Manager->GetLastPhysicsTimeUs())
        Recorder->Record(TEXT("physics"),Manager->VehicleId,FString(),Shared.TimeUs,FSensorPhysicsState::StaticStruct(),&Shared);
    Manager->Advance(Shared);
}
void USensorWorldSubsystem::Publish(USensorManagerComponent* Manager, const FImuMeasurement& Measurement)
{
    check(IsInGameThread());
    if (!Managers.Contains(Manager)) return;
    RecordMeasurement(Manager,Measurement);
    OnImuMeasurement.Broadcast(Measurement);
    OnNativeImuMeasurement.Broadcast(Measurement);
}
void USensorWorldSubsystem::Deinitialize()
{
    StopRecording();Recorder.Reset();
    LogicalAudioSources.Reset();PendingLogicalAudioSources.Reset();LogicalAudioSnapshot.Reset();bLogicalAudioPending=false;LogicalAudioBoundaryUs=-1;LogicalAudioSnapshotBuildCount=0;LogicalAudioError.Reset();OnLogicalAudioMeasurement.Clear();OnNativeLogicalAudioMeasurement.Clear();
    LogicalModels.Reset();PendingLogicalModels.Reset();AutomaticModelIds.Reset();LogicalModelSnapshot.Reset();bLogicalModelsPending=false;LogicalModelBoundaryUs=LogicalSnapshotTimeUs=-1;LogicalSnapshotBuildCount=0;LogicalModelError.Reset();LogicalSnapshotDiagnostic.Reset();OnLogicalCameraMeasurement.Clear();OnNativeLogicalCameraMeasurement.Clear();
    LidarSurfaces.Reset();PendingLidarSurfaces.Reset();LidarSurfaceSnapshot.Reset();bLidarSurfacesPending=false;LidarSurfaceBoundaryUs=-1;LidarSurfaceError.Reset();
    ThermalSurfaces.Reset();PendingThermalSurfaces.Reset();ThermalSurfaceSnapshot.Reset();bThermalSurfacesPending=false;ThermalSurfaceBoundaryUs=-1;ThermalSurfaceError.Reset();
    VisualLabels.Reset();PendingVisualLabels.Reset();VisualAllocations.Reset();ReservedVisualInstances.Reset();VisualLabelSnapshot.Reset();bVisualLabelsPending=false;VisualLabelBoundaryUs=-1;NextVisualCaptureToken=1;AnnotationError.Reset();
    ContactCollector.Reset();ContactFrame.Reset();ContactBoundaryUs=-1;bContactFrameFresh=false;
    OnImuMeasurement.Clear();
    OnNativeImuMeasurement.Clear();
    OnGpsMeasurement.Clear(); OnNativeGpsMeasurement.Clear();
    OnBarometerMeasurement.Clear(); OnNativeBarometerMeasurement.Clear();
    OnMagnetometerMeasurement.Clear(); OnNativeMagnetometerMeasurement.Clear();
    OnAirspeedMeasurement.Clear(); OnNativeAirspeedMeasurement.Clear();
    OnLidarMeasurement.Clear(); OnNativeLidarMeasurement.Clear();
    OnContactMeasurement.Clear(); OnNativeContactMeasurement.Clear();
    OnOpticalTactileMeasurement.Clear();OnNativeOpticalTactileMeasurement.Clear();
    OnRgbdMeasurement.Clear();OnNativeRgbdMeasurement.Clear();
    OnSegmentationMeasurement.Clear();OnNativeSegmentationMeasurement.Clear();
    OnBoundingBoxMeasurement.Clear();OnNativeBoundingBoxMeasurement.Clear();
    OnThermalMeasurement.Clear();OnNativeThermalMeasurement.Clear();
    OnOrganizedPointCloudMeasurement.Clear();OnNativeOrganizedPointCloudMeasurement.Clear();
    OnImageMeasurement.Clear(); OnNativeImageMeasurement.Clear();
    OnAltimeterMeasurement.Clear(); OnNativeAltimeterMeasurement.Clear();
    Environment=FSensorEnvironmentOverride(); PendingEnvironment=Environment;
    bEnvironmentPending=false; EnvironmentBoundaryUs=-1; EnvironmentError.Reset();
    OnForceTorqueMeasurement.Clear();OnNativeForceTorqueMeasurement.Clear();
    OnDvlMeasurement.Clear();OnNativeDvlMeasurement.Clear();VectorFields.Reset();PendingVectorFields.Reset();
    OnOpticalFlowMeasurement.Clear();OnNativeOpticalFlowMeasurement.Clear();
    OnTouchMeasurement.Clear();OnNativeTouchMeasurement.Clear();
    EnvironmentalDatasets.Reset();PendingEnvironmentalDatasets.Reset();OnEnvironmentalMeasurement.Clear();OnNativeEnvironmentalMeasurement.Clear();
    Managers.Reset();
    Super::Deinitialize();
}

void USensorWorldSubsystem::Publish(USensorManagerComponent* Manager, const FGpsMeasurement& M)
{
    check(IsInGameThread());
    if (!Managers.Contains(Manager)) return;
    RecordMeasurement(Manager,M);
    OnGpsMeasurement.Broadcast(M); OnNativeGpsMeasurement.Broadcast(M);
}
void USensorWorldSubsystem::Publish(USensorManagerComponent* Manager, const FBarometerMeasurement& M)
{
    check(IsInGameThread());
    if (!Managers.Contains(Manager)) return;
    RecordMeasurement(Manager,M);
    OnBarometerMeasurement.Broadcast(M); OnNativeBarometerMeasurement.Broadcast(M);
}
void USensorWorldSubsystem::Publish(USensorManagerComponent* Manager, const FMagnetometerMeasurement& M)
{
    check(IsInGameThread());
    if (!Managers.Contains(Manager)) return;
    RecordMeasurement(Manager,M);
    OnMagnetometerMeasurement.Broadcast(M); OnNativeMagnetometerMeasurement.Broadcast(M);
}
void USensorWorldSubsystem::Publish(USensorManagerComponent* Manager, const FAirspeedMeasurement& M)
{
    check(IsInGameThread());
    if (!Managers.Contains(Manager)) return;
    RecordMeasurement(Manager,M);
    OnAirspeedMeasurement.Broadcast(M); OnNativeAirspeedMeasurement.Broadcast(M);
}
void USensorWorldSubsystem::Publish(USensorManagerComponent* Manager, const FLidarMeasurement& M)
{
    check(IsInGameThread());
    if (!Managers.Contains(Manager)) return;
    RecordMeasurement(Manager,M);
    OnLidarMeasurement.Broadcast(M);
    if(Managers.Contains(Manager)&&Manager->CanPublish(Manager->GetSensor(M.SensorId)))OnNativeLidarMeasurement.Broadcast(M);
}
void USensorWorldSubsystem::Publish(USensorManagerComponent* Manager, const FContactMeasurement& M)
{
    check(IsInGameThread());
    if (!Managers.Contains(Manager)) return;
    RecordMeasurement(Manager,M);
    OnContactMeasurement.Broadcast(M); OnNativeContactMeasurement.Broadcast(M);
}
void USensorWorldSubsystem::Publish(USensorManagerComponent* Manager, const FImageMeasurement& M)
{
    check(IsInGameThread());
    if (!Managers.Contains(Manager)) return;
    RecordMeasurement(Manager,M);
    OnImageMeasurement.Broadcast(M); OnNativeImageMeasurement.Broadcast(M);
}

void USensorWorldSubsystem::Publish(USensorManagerComponent* Manager, const FAltimeterMeasurement& M)
{
    check(IsInGameThread());
    if (!Managers.Contains(Manager)) return;
    RecordMeasurement(Manager,M);
    OnAltimeterMeasurement.Broadcast(M); OnNativeAltimeterMeasurement.Broadcast(M);
}

bool USensorWorldSubsystem::SetVectorField(FName Name,const FSensorVectorField& Field)
{
    check(IsInGameThread());
    if (Name.IsNone()||Name.ToString().Len()>256) { EnvironmentError=TEXT("Vector field name must contain 1–256 characters.");return false; }
    if (!Field.Validate(EnvironmentError)) return false;
    PendingVectorFields.Add(Name,MakeShared<FSensorVectorField>(Field));return true;
}
bool USensorWorldSubsystem::RemoveVectorField(FName Name)
{
    check(IsInGameThread());
    if (Name.IsNone()) { EnvironmentError=TEXT("Vector field name is required.");return false; }
    PendingVectorFields.Add(Name,nullptr);EnvironmentError.Reset();return true;
}
bool USensorWorldSubsystem::SampleVectorField(FName Name,FVector Position,double Time,FVector& Value) const
{
    Value=FVector::ZeroVector;const auto* Field=VectorFields.Find(Name);
    if (!Field||Position.ContainsNaN()||!FMath::IsFinite(Time)) return false;
    Value=(*Field)->Sample(Position,Time);return true;
}
void USensorWorldSubsystem::Publish(USensorManagerComponent* Manager,const FDvlMeasurement& M)
{
    check(IsInGameThread());if (!Managers.Contains(Manager)) return;
    RecordMeasurement(Manager,M);
    OnDvlMeasurement.Broadcast(M);OnNativeDvlMeasurement.Broadcast(M);
}

void USensorWorldSubsystem::Publish(USensorManagerComponent* Manager,const FForceTorqueMeasurement& M)
{
    check(IsInGameThread());if (!Managers.Contains(Manager)) return;
    RecordMeasurement(Manager,M);
    OnForceTorqueMeasurement.Broadcast(M);OnNativeForceTorqueMeasurement.Broadcast(M);
}

bool USensorWorldSubsystem::SetContactWatch(UObject* Requester,const TArray<UPrimitiveComponent*>& Components)
{
    check(IsInGameThread());if(!ContactCollector)ContactCollector=MakeShared<FSensorContactCollector>(GetWorld());
    ContactCollector->Watch(Requester,Components);return ContactCollector->IsAvailable();
}
void USensorWorldSubsystem::RemoveContactWatch(UObject* Requester){if(ContactCollector)ContactCollector->Unwatch(Requester);}
const FRawSensorContactFrame* USensorWorldSubsystem::GetContactFrame(int64 BoundaryUs) const
{ return bContactFrameFresh&&ContactBoundaryUs==BoundaryUs?ContactFrame.Get():nullptr; }

void USensorWorldSubsystem::Publish(USensorManagerComponent* Manager,const FOpticalTactileMeasurement& M)
{
    check(IsInGameThread());if(!Managers.Contains(Manager))return;
    RecordMeasurement(Manager,M);
    OnOpticalTactileMeasurement.Broadcast(M);OnNativeOpticalTactileMeasurement.Broadcast(M);
}

void USensorWorldSubsystem::Publish(USensorManagerComponent* Manager,const FRgbdMeasurement& M)
{
    check(IsInGameThread());
    if(!Managers.Contains(Manager)||!Manager->CanPublish(Manager->GetSensor(M.SensorId)))return;
    RecordMeasurement(Manager,M);
    OnRgbdMeasurement.Broadcast(M);
    if(Managers.Contains(Manager)&&Manager->CanPublish(Manager->GetSensor(M.SensorId)))OnNativeRgbdMeasurement.Broadcast(M);
}
void USensorWorldSubsystem::Publish(USensorManagerComponent* Manager,const FSegmentationMeasurement& M)
{
    check(IsInGameThread());
    if(!Managers.Contains(Manager)||!Manager->CanPublish(Manager->GetSensor(M.SensorId)))return;
    RecordMeasurement(Manager,M);
    OnSegmentationMeasurement.Broadcast(M);
    if(Managers.Contains(Manager)&&Manager->CanPublish(Manager->GetSensor(M.SensorId)))OnNativeSegmentationMeasurement.Broadcast(M);
}
void USensorWorldSubsystem::Publish(USensorManagerComponent* Manager,const FBoundingBoxMeasurement& M)
{
    check(IsInGameThread());
    if(!Managers.Contains(Manager)||!Manager->CanPublish(Manager->GetSensor(M.SensorId)))return;
    RecordMeasurement(Manager,M);
    OnBoundingBoxMeasurement.Broadcast(M);
    if(Managers.Contains(Manager)&&Manager->CanPublish(Manager->GetSensor(M.SensorId)))OnNativeBoundingBoxMeasurement.Broadcast(M);
}
void USensorWorldSubsystem::Publish(USensorManagerComponent* Manager,const FOrganizedPointCloudMeasurement& M)
{
    check(IsInGameThread());
    if(!Managers.Contains(Manager)||!Manager->CanPublish(Manager->GetSensor(M.SensorId)))return;
    RecordMeasurement(Manager,M);
    OnOrganizedPointCloudMeasurement.Broadcast(M);
    if(Managers.Contains(Manager)&&Manager->CanPublish(Manager->GetSensor(M.SensorId)))OnNativeOrganizedPointCloudMeasurement.Broadcast(M);
}
void USensorWorldSubsystem::Publish(USensorManagerComponent* Manager,const FThermalMeasurement& M)
{
    check(IsInGameThread());
    if(!Managers.Contains(Manager)||!Manager->CanPublish(Manager->GetSensor(M.SensorId)))return;
    RecordMeasurement(Manager,M);
    OnThermalMeasurement.Broadcast(M);
    if(Managers.Contains(Manager)&&Manager->CanPublish(Manager->GetSensor(M.SensorId)))OnNativeThermalMeasurement.Broadcast(M);
}

void USensorWorldSubsystem::Publish(USensorManagerComponent* Manager,const FLogicalCameraMeasurement& M)
{check(IsInGameThread());if(!Managers.Contains(Manager))return;RecordMeasurement(Manager,M);OnLogicalCameraMeasurement.Broadcast(M);OnNativeLogicalCameraMeasurement.Broadcast(M);}

void USensorWorldSubsystem::Publish(USensorManagerComponent* Manager,const FLogicalAudioMeasurement& M)
{
    check(IsInGameThread());if(!Managers.Contains(Manager))return;
    RecordMeasurement(Manager,M);
    OnLogicalAudioMeasurement.Broadcast(M);
    if(Managers.Contains(Manager)&&Manager->CanPublish(Manager->GetSensor(M.SensorId)))OnNativeLogicalAudioMeasurement.Broadcast(M);
}

void USensorWorldSubsystem::Publish(USensorManagerComponent* Manager,const FEnvironmentalMeasurement& M)
{
    check(IsInGameThread());if(!Managers.Contains(Manager))return;
    RecordMeasurement(Manager,M);
    OnEnvironmentalMeasurement.Broadcast(M);
    if(Managers.Contains(Manager)&&Manager->CanPublish(Manager->GetSensor(M.SensorId)))OnNativeEnvironmentalMeasurement.Broadcast(M);
}

void USensorWorldSubsystem::Publish(USensorManagerComponent* Manager,const FTouchMeasurement& M)
{
    check(IsInGameThread());if(!Managers.Contains(Manager)||!Manager->CanPublish(Manager->GetSensor(M.SensorId)))return;
    RecordMeasurement(Manager,M);
    OnTouchMeasurement.Broadcast(M);
    if(Managers.Contains(Manager)&&Manager->CanPublish(Manager->GetSensor(M.SensorId)))OnNativeTouchMeasurement.Broadcast(M);
}

void USensorWorldSubsystem::Publish(USensorManagerComponent* Manager,const FOpticalFlowMeasurement& M)
{
    check(IsInGameThread());if(!Managers.Contains(Manager)||!Manager->CanPublish(Manager->GetSensor(M.SensorId)))return;
    RecordMeasurement(Manager,M);OnOpticalFlowMeasurement.Broadcast(M);
    if(Managers.Contains(Manager)&&Manager->CanPublish(Manager->GetSensor(M.SensorId)))OnNativeOpticalFlowMeasurement.Broadcast(M);
}
