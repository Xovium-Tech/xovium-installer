#include "SensorManagerComponent.h"
#include "SimSensorComponent.h"
#include "ImuSensorComponent.h"
#include "LogicalCameraSensorComponent.h"
#include "LogicalAudioSensorComponent.h"
#include "EnvironmentalSensorComponent.h"
#include "TouchSensorComponent.h"
#include "StandardSensorComponents.h"
#include "DvlSensorComponent.h"
#include "ForceTorqueSensorComponent.h"
#include "SensorDefinition.h"
#include "SensorWorldSubsystem.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Misc/Paths.h"

USensorManagerComponent::USensorManagerComponent() { PrimaryComponentTick.bCanEverTick = false; }
void USensorManagerComponent::OnRegister()
{
    Super::OnRegister();
    if (!VehicleId.IsValid()) VehicleId = FGuid::NewGuid();
    if (GetWorld())
    {
        Bus = GetWorld()->GetSubsystem<USensorWorldSubsystem>();
        if (Bus) Bus->RegisterManager(this);
    }
}
bool USensorManagerComponent::SetPhysicsRateHz(double Rate)
{
    if (!FMath::IsFinite(Rate) || Rate < .01 || Rate > 1000) return Reject(TEXT("Physics provider rate must be 0.01–1000 Hz."));
    if (LastTimeUs>=0 || !Sensors.IsEmpty() || HasPendingChanges()) return Reject(TEXT("Set physics rate before adding sensors or submitting states."));
    PhysicsRateHz=Rate; LastError.Reset(); return true;
}
bool USensorManagerComponent::ValidateConfiguration(const FSimSensorConfiguration& C, FString& Error) const
{
    if (!C.Validate(Error)) return false;
    if (C.UpdateRateHz>PhysicsRateHz)
    { Error=FString::Printf(TEXT("Sensor rate %.6g Hz exceeds the provider's %.6g Hz completed physics steps."),C.UpdateRateHz,PhysicsRateHz); return false; }
    return true;
}
bool USensorManagerComponent::Reject(const FString& Error) { LastError = Error; return false; }
FString USensorManagerComponent::AddSensor(TSubclassOf<USimSensorComponent> Class, FSimSensorConfiguration C)
{
    check(IsInGameThread());
    if (bShuttingDown) return FString();
    if (C.SensorId.IsEmpty()) C.SensorId = FGuid::NewGuid().ToString(EGuidFormats::DigitsWithHyphens);
    FString Error;
    if (!Class || Class->HasAnyClassFlags(CLASS_Abstract) || !Class->GetDefaultObject<USimSensorComponent>()->SupportsKind(C.Kind) || !ValidateConfiguration(C, Error) || ReservedIds.Contains(C.SensorId))
    {
        Reject(Error.IsEmpty() ? TEXT("A concrete sensor class and unique ID are required.") : Error);
        return FString();
    }
    FPendingSensorCommand Command;
    Command.Config = C; Command.SensorClass = Class;
    if (!Class->GetDefaultObject<USimSensorComponent>()->PrepareConfiguration(C, Command.Resources, Error)) { Reject(Error); return FString(); }
    Pending.Add(Command); ReservedIds.Add(C.SensorId); LastError.Reset();
    return C.SensorId;
}
FString USensorManagerComponent::AddFromDefinition(USensorDefinition* Definition)
{
    ESimSensorKind Kind;
    if (!Definition || !XoviumSensors::ParseKind(Definition->MeasurementType.ToString(), Kind))
    { Reject(TEXT("Select a supported sensor definition.")); return FString(); }
    auto C = Definition->Defaults; C.Kind = Kind;
    C.SensorId.Reset(); C.SensorName = Definition->DisplayName; C.DefinitionPath = Definition->GetPathName();
    return AddSensor(Definition->SensorClass, C);
}
FString USensorManagerComponent::AddGenericImu()
{
    if (auto* Definition = LoadObject<USensorDefinition>(nullptr, TEXT("/XoviumSensors/DA_GenericIMU.DA_GenericIMU")))
        return AddFromDefinition(Definition);
    // Native fallback also supports isolated C++ automation worlds without sample content.
    return AddSensor(UImuSensorComponent::StaticClass(), FSimSensorConfiguration());
}
USimSensorComponent* USensorManagerComponent::GetSensor(const FString& Id) const
{
    for (const auto& S : Sensors) if (IsValid(S) && S->Configuration.SensorId == Id) return S;
    return nullptr;
}
TArray<USimSensorComponent*> USensorManagerComponent::GetAllSensors() const
{
    TArray<USimSensorComponent*> Result;
    for (const auto& S : Sensors) if (IsValid(S)) Result.Add(S);
    return Result;
}
bool USensorManagerComponent::RemoveSensor(const FString& Id)
{
    if (bShuttingDown || !ReservedIds.Contains(Id)) return Reject(TEXT("Sensor does not exist."));
    FPendingSensorCommand C; C.Operation = 2; C.Config.SensorId = Id;
    Pending.Add(C); PendingRemoval.Add(Id); LastError.Reset(); return true;
}
bool USensorManagerComponent::ConfigureSensor(const FString& Id, const FSimSensorConfiguration& Config)
{
    FString Error;
    if (bShuttingDown || !ReservedIds.Contains(Id) || PendingRemoval.Contains(Id)) return Reject(TEXT("Sensor does not exist or is being removed."));
    if (Config.SensorId != Id) return Reject(TEXT("A sensor's stable ID cannot be changed."));
    if (!ValidateConfiguration(Config,Error)) return Reject(Error);
    if (auto* Sensor = GetSensor(Id); Sensor && !Sensor->SupportsKind(Config.Kind)) return Reject(TEXT("Sensor type cannot change; add a new sensor instead."));
    const USimSensorComponent* Prototype = GetSensor(Id);
    if (!Prototype) for (const auto& Queued : Pending)
        if (Queued.Operation == 0 && Queued.Config.SensorId == Id && Queued.SensorClass) { Prototype = Queued.SensorClass->GetDefaultObject<USimSensorComponent>(); break; }
    if (!Prototype || !Prototype->SupportsKind(Config.Kind)) return Reject(TEXT("Sensor type cannot change; add a new sensor instead."));
    FPendingSensorCommand C; C.Operation = 1; C.Config = Config;
    if (!Prototype->PrepareConfiguration(Config, C.Resources, Error)) return Reject(Error);
    Pending.Add(C); LastError.Reset(); return true;
}
bool USensorManagerComponent::EnableSensor(const FString& Id, bool Enabled)
{
    if (auto* S = GetSensor(Id)) { auto C = S->Configuration; C.bEnabled = Enabled; return ConfigureSensor(Id, C); }
    return Reject(TEXT("Sensor has not been created yet."));
}
bool USensorManagerComponent::MoveSensor(const FString& Id, FVector P, FVector R)
{
    if (auto* S = GetSensor(Id)) { auto C = S->Configuration; C.PositionFluM = P; C.RotationFluRad = R; return ConfigureSensor(Id, C); }
    return Reject(TEXT("Sensor has not been created yet."));
}
bool USensorManagerComponent::ResetSensor(const FString& Id)
{
    if (bShuttingDown || !ReservedIds.Contains(Id)) return Reject(TEXT("Sensor does not exist."));
    FPendingSensorCommand C; C.Operation = 3; C.Config.SensorId = Id; Pending.Add(C); LastError.Reset(); return true;
}
void USensorManagerComponent::ResetAllSensors() { for (auto* S : GetAllSensors()) ResetSensor(S->Configuration.SensorId); }
bool USensorManagerComponent::CanPublish(const USimSensorComponent* S) const
{
    return !bShuttingDown && IsValid(S) && Sensors.Contains(S) && !PendingRemoval.Contains(S->Configuration.SensorId);
}
void USensorManagerComponent::Publish(const FImuMeasurement& M) { if (Bus && !bShuttingDown) Bus->Publish(this, M); }
void USensorManagerComponent::ForgetSensor(USimSensorComponent* S)
{
    if (S && !bShuttingDown)
    {
        FPendingSensorCommand C; C.Operation = 2; C.Config.SensorId = S->Configuration.SensorId;
        PendingRemoval.Add(C.Config.SensorId); Pending.Add(C);
    }
    // Sampling can be on the stack when a Blueprint destroys its component directly.
    // Keep array iteration stable; invalid entries are collected at the next boundary.
}
void USensorManagerComponent::RemoveInternal(const FString& Id)
{
    CancelTriggersFor(Id);
    auto* S = GetSensor(Id);
    if (S)
    {
        if(Bus)Bus->RecordSensorEvent(this,TEXT("removed"),S->Configuration,S->GetClass()->GetPathName());
        Sensors.Remove(S);
        S->Shutdown();
        GetOwner()->RemoveInstanceComponent(S);
        S->DestroyComponent();
    }
    ReservedIds.Remove(Id); PendingRemoval.Remove(Id);
}
void USensorManagerComponent::ApplyPending()
{
    Sensors.RemoveAll([](const auto& S) { return !IsValid(S); });
    // Callbacks may enqueue commands; they must wait for the next boundary.
    Applying = MoveTemp(Pending);
    Pending.Reset();
    for (const auto& C : Applying)
    {
        if (bShuttingDown) break;
        const auto Id = C.Config.SensorId;
        if (C.Operation == 4)
        {
            for (auto* S : GetAllSensors()) RemoveInternal(S->Configuration.SensorId);
        }
        else if (C.Operation == 0)
        {
            auto* S = NewObject<USimSensorComponent>(GetOwner(), C.SensorClass);
            GetOwner()->AddInstanceComponent(S);
            S->SetupAttachment(GetOwner()->GetRootComponent());
            S->RegisterComponent();
            Sensors.Add(S); ReservedIds.Add(Id);
            if(Bus)Bus->RecordSensorEvent(this,TEXT("created"),C.Config,S->GetClass()->GetPathName());
            S->InitializeSensor(this, C.Config, C.Resources);
        }
        else if (C.Operation == 5)
        {
            bool Valid=true;
            for(const auto& TriggerId:C.TriggerIds)
            {auto* Sensor=GetSensor(TriggerId);Valid&=Sensor&&CanPublish(Sensor)&&Sensor->Configuration.bEnabled&&Sensor->Configuration.Camera.bTriggered;}
            if(Valid)
            {
                ScheduledTriggers.Add(C);
                for(const auto& TriggerId:C.TriggerIds){auto& Status=GetSensor(TriggerId)->TriggerStatus;++Status.Requests;++Status.PendingRequests;}
            }
            else Reject(TEXT("Trigger group cancelled because a camera was removed, disabled or left triggered mode."));
        }
        else if (C.Operation == 2) RemoveInternal(Id);
        else if (auto* S = GetSensor(Id))
        {
            if (C.Operation == 1 || C.Operation == 3) CancelTriggersFor(Id);
            if(Bus&&(C.Operation==1||C.Operation==3))Bus->RecordSensorEvent(this,C.Operation==1?TEXT("configured"):TEXT("reset"),C.Operation==1?C.Config:S->Configuration,S->GetClass()->GetPathName());
            if (C.Operation == 1) S->ApplyConfiguration(C.Config, C.Resources);
            else if (C.Operation == 3) S->ResetInternal();
            else if(C.Operation==6)if(auto* Touch=Cast<UTouchSensorComponent>(S))Touch->ApplyTouchArmed(C.bTouchArmed);
        }
    }
    Applying.Reset();
}
void USensorManagerComponent::Advance(const FSensorPhysicsState& S)
{
    if (bShuttingDown || bAdvancing) return;
    if (!S.IsValid()) { Reject(TEXT("Sensor physics state is not finite or has invalid attitude/time.")); return; }
    if (S.TimeUs <= LastTimeUs) return; // Paused/repeated state never generates measurements.
    TGuardValue<bool> Guard(bAdvancing, true);
    LastTimeUs = S.TimeUs;
    ApplyPending();
    auto Shared=S;if (Shared.PhysicsStepSeconds==0) Shared.PhysicsStepSeconds=1/PhysicsRateHz;
    for (const auto& Sensor : Sensors) if (IsValid(Sensor) && !bShuttingDown) Sensor->PrepareStep(Shared);
    DispatchTriggers(Shared);
    for (const auto& Sensor : Sensors) if (IsValid(Sensor) && !bShuttingDown) Sensor->Sample(Shared);
}
void USensorManagerComponent::SubmitPhysicsState(const FSensorPhysicsState& State) { if (Bus) Bus->SubmitState(this, State); }
void USensorManagerComponent::SetProfileIdentity(const FString& Key, int32 Instance)
{
    ModelKey = FPaths::MakeValidFileName(Key);
    if (ModelKey.IsEmpty()) ModelKey = TEXT("vehicle");
    ProfileInstance = FMath::Max(0, Instance);
}
FString USensorManagerComponent::GetProfilePath() const
{
    return FPaths::Combine(FPaths::ProjectSavedDir(), TEXT("SensorProfiles"), FString::Printf(TEXT("%s-%d.json"), *ModelKey, ProfileInstance));
}
void USensorManagerComponent::Shutdown()
{
    if (bShuttingDown) return;
    bShuttingDown = true;
    if (Bus) Bus->UnregisterManager(this);
    Pending.Reset();ScheduledTriggers.Reset();
    for (const auto& S : Sensors) if (IsValid(S))
    {
        S->Shutdown();
        if (GetOwner()) GetOwner()->RemoveInstanceComponent(S);
        S->DestroyComponent();
    }
    // A subscriber may destroy the manager during sampling: retain iterator storage.
    if (!bAdvancing) Sensors.Reset();
}
void USensorManagerComponent::EndPlay(const EEndPlayReason::Type Reason) { Shutdown(); Super::EndPlay(Reason); }
void USensorManagerComponent::OnComponentDestroyed(bool Hierarchy) { Shutdown(); Super::OnComponentDestroyed(Hierarchy); }

void USensorManagerComponent::Publish(const FGpsMeasurement& M) { if (Bus && !bShuttingDown) Bus->Publish(this, M); }
void USensorManagerComponent::Publish(const FBarometerMeasurement& M) { if (Bus && !bShuttingDown) Bus->Publish(this, M); }
void USensorManagerComponent::Publish(const FMagnetometerMeasurement& M) { if (Bus && !bShuttingDown) Bus->Publish(this, M); }
void USensorManagerComponent::Publish(const FAirspeedMeasurement& M) { if (Bus && !bShuttingDown) Bus->Publish(this, M); }
void USensorManagerComponent::Publish(const FLidarMeasurement& M) { if (Bus && !bShuttingDown) Bus->Publish(this, M); }
void USensorManagerComponent::Publish(const FContactMeasurement& M) { if (Bus && !bShuttingDown) Bus->Publish(this, M); }
void USensorManagerComponent::Publish(const FImageMeasurement& M) { if (Bus && !bShuttingDown) Bus->Publish(this, M); }

void USensorManagerComponent::Publish(const FOpticalFlowMeasurement& M){if(Bus&&!bShuttingDown)Bus->Publish(this,M);}
TSubclassOf<USimSensorComponent> USensorManagerComponent::ClassForKind(ESimSensorKind Kind)
{
    switch (Kind)
    {
        case ESimSensorKind::OpticalFlow:return LoadClass<USimSensorComponent>(nullptr,TEXT("/Script/XoviumSensorRendering.OpticalFlowSensorComponent"));
        case ESimSensorKind::LogicalCamera: return ULogicalCameraSensorComponent::StaticClass();
        case ESimSensorKind::LogicalAudio: return ULogicalAudioSensorComponent::StaticClass();
        case ESimSensorKind::Environmental: return UEnvironmentalSensorComponent::StaticClass();
        case ESimSensorKind::Touch: return UTouchSensorComponent::StaticClass();
        case ESimSensorKind::Imu: return UImuSensorComponent::StaticClass();
        case ESimSensorKind::Dvl: return UDvlSensorComponent::StaticClass();
        case ESimSensorKind::ForceTorque: return UForceTorqueSensorComponent::StaticClass();
        case ESimSensorKind::Altimeter: return UAltimeterSensorComponent::StaticClass();
        case ESimSensorKind::Gps: return UGpsSensorComponent::StaticClass();
        case ESimSensorKind::Barometer: return UBarometerSensorComponent::StaticClass();
        case ESimSensorKind::Magnetometer: return UMagnetometerSensorComponent::StaticClass();
        case ESimSensorKind::Airspeed: return UAirspeedSensorComponent::StaticClass();
        case ESimSensorKind::Lidar: return ULidarSensorComponent::StaticClass();
        case ESimSensorKind::RayLidar:
            return FindObject<UClass>(nullptr, TEXT("/Script/XoviumRayLidar.RayLidarSensorComponent"));
        case ESimSensorKind::GpuLidar: return LoadClass<USimSensorComponent>(nullptr,TEXT("/Script/XoviumSensorRendering.GpuLidarSensorComponent"));
        case ESimSensorKind::Contact: return UContactSensorComponent::StaticClass();
        case ESimSensorKind::WideAngleCamera:
            return LoadClass<USimSensorComponent>(nullptr,TEXT("/Script/XoviumSensorRendering.WideAngleSensorComponent"));
        case ESimSensorKind::ThermalCamera:
            return LoadClass<USimSensorComponent>(nullptr,TEXT("/Script/XoviumSensorRendering.ThermalSensorComponent"));
        case ESimSensorKind::BoundingBoxCamera:
            return LoadClass<USimSensorComponent>(nullptr,TEXT("/Script/XoviumSensorRendering.BoundingBoxSensorComponent"));
        case ESimSensorKind::SegmentationCamera:
            return LoadClass<USimSensorComponent>(nullptr,TEXT("/Script/XoviumSensorRendering.SegmentationSensorComponent"));
        case ESimSensorKind::OpticalTactile:
            return LoadClass<USimSensorComponent>(nullptr,TEXT("/Script/XoviumSensorRendering.OpticalTactileSensorComponent"));
        case ESimSensorKind::Camera: case ESimSensorKind::DepthCamera: case ESimSensorKind::RgbdCamera:
            return LoadClass<USimSensorComponent>(nullptr, TEXT("/Script/XoviumSensorRendering.CameraSensorComponent"));
    }
    return nullptr;
}
FString USensorManagerComponent::AddGenericSensor(ESimSensorKind Kind)
{
    if (Kind == ESimSensorKind::Imu) return AddGenericImu();
    return AddSensor(ClassForKind(Kind), XoviumSensors::Defaults(Kind));
}

void USensorManagerComponent::Publish(const FAltimeterMeasurement& M) { if (Bus && !bShuttingDown) Bus->Publish(this, M); }

void USensorManagerComponent::Publish(const FDvlMeasurement& M) { if (Bus&&!bShuttingDown) Bus->Publish(this,M); }

void USensorManagerComponent::Publish(const FForceTorqueMeasurement& M) { if (Bus&&!bShuttingDown) Bus->Publish(this,M); }

void USensorManagerComponent::Publish(const FOpticalTactileMeasurement& M) { if (Bus&&!bShuttingDown) Bus->Publish(this,M); }

void USensorManagerComponent::Publish(const FRgbdMeasurement& M){if(Bus&&!bShuttingDown)Bus->Publish(this,M);}
void USensorManagerComponent::Publish(const FSegmentationMeasurement& M){if(Bus&&!bShuttingDown)Bus->Publish(this,M);}
void USensorManagerComponent::Publish(const FBoundingBoxMeasurement& M){if(Bus&&!bShuttingDown)Bus->Publish(this,M);}
void USensorManagerComponent::Publish(const FThermalMeasurement& M){if(Bus&&!bShuttingDown)Bus->Publish(this,M);}
void USensorManagerComponent::Publish(const FOrganizedPointCloudMeasurement& M){if(Bus&&!bShuttingDown)Bus->Publish(this,M);}

bool USensorManagerComponent::TriggerSensor(const FString& Id,int64 AtTimeUs)
{return TriggerSensors({Id},AtTimeUs);}
bool USensorManagerComponent::TriggerSensors(const TArray<FString>& Ids,int64 AtTimeUs)
{
    if(bShuttingDown||Ids.IsEmpty()||Ids.Num()>1024||AtTimeUs< -1||ScheduledTriggers.Num()+Pending.Num()+Applying.Num()>=1024)
        return Reject(TEXT("Trigger requires 1–1024 camera IDs, a nonnegative simulation timestamp or -1, and space in the bounded 1024-request queue."));
    TSet<FString> Unique;
    for(const auto& Id:Ids)
    {
        auto* S=GetSensor(Id);
        if(!S||!CanPublish(S)||!S->Configuration.bEnabled||!S->Configuration.Camera.bTriggered||!USimSensorComponent::SupportsTriggeredCapture(S->Configuration.Kind)||Unique.Contains(Id))
            return Reject(TEXT("Every trigger ID must identify a distinct enabled camera in triggered mode."));
        Unique.Add(Id);
    }
    FPendingSensorCommand C;C.Operation=5;C.TriggerIds=Ids;C.TriggerTimeUs=AtTimeUs;Pending.Add(MoveTemp(C));LastError.Reset();return true;
}
void USensorManagerComponent::CancelTriggersFor(const FString& Id)
{
    for(int32 I=ScheduledTriggers.Num()-1;I>=0;--I)if(ScheduledTriggers[I].TriggerIds.Contains(Id))
    {
        for(const auto& Member:ScheduledTriggers[I].TriggerIds)if(auto* S=GetSensor(Member)){--S->TriggerStatus.PendingRequests;++S->TriggerStatus.Cancelled;}
        ScheduledTriggers.RemoveAt(I);
    }
    if(auto* S=GetSensor(Id))
    {
        if(S->Configuration.Camera.bTriggered&&S->HasPendingCapture())++S->TriggerStatus.Cancelled;
        S->bTriggerPending=false;
    }
}
void USensorManagerComponent::DispatchTriggers(const FSensorPhysicsState& State)
{
    // PrepareStep delivered completed readbacks first. A group is dispatched only
    // when every camera can accept a new snapshot at this exact physics boundary.
    for(int32 I=0;I<ScheduledTriggers.Num();)
    {
        const auto& C=ScheduledTriggers[I];
        if(C.TriggerTimeUs>State.TimeUs){++I;continue;}
        bool Valid=true,Ready=true;
        for(const auto& Id:C.TriggerIds)
        {
            auto* S=GetSensor(Id);
            Valid&=S&&CanPublish(S)&&S->Configuration.bEnabled&&S->Configuration.Camera.bTriggered;
            if(S)Ready&=!S->HasPendingCapture()&&S->PrepareTriggeredCapture(State);
        }
        if(Valid&&!Ready){++I;continue;}
        for(const auto& Id:C.TriggerIds)if(auto* S=GetSensor(Id))
        {
            --S->TriggerStatus.PendingRequests;
            if(!Valid)++S->TriggerStatus.Cancelled;
            else{if(S->bTriggerPending)++S->TriggerStatus.Coalesced;S->bTriggerPending=true;}
        }
        ScheduledTriggers.RemoveAt(I);
    }
}

void USensorManagerComponent::Publish(const FLogicalCameraMeasurement& M){if(Bus&&!bShuttingDown)Bus->Publish(this,M);}

void USensorManagerComponent::Publish(const FLogicalAudioMeasurement& M){if(Bus&&!bShuttingDown)Bus->Publish(this,M);}

void USensorManagerComponent::Publish(const FEnvironmentalMeasurement& M){if(Bus&&!bShuttingDown)Bus->Publish(this,M);}

void USensorManagerComponent::Publish(const FTouchMeasurement& M){if(Bus&&!bShuttingDown)Bus->Publish(this,M);}
bool USensorManagerComponent::ArmTouchSensor(const FString& Id,bool bArmed)
{
    check(IsInGameThread());
    if(bShuttingDown||!ReservedIds.Contains(Id)||PendingRemoval.Contains(Id))return Reject(TEXT("Touch sensor does not exist or is being removed."));
    bool bTouch=Cast<UTouchSensorComponent>(GetSensor(Id))!=nullptr;
    if(!GetSensor(Id))for(const auto& C:Pending)if(C.Operation==0&&C.Config.SensorId==Id&&C.SensorClass)bTouch=C.SensorClass->IsChildOf(UTouchSensorComponent::StaticClass());
    if(!bTouch)return Reject(TEXT("Select a touch sensor before arming or disarming."));
    FPendingSensorCommand C;C.Operation=6;C.Config.SensorId=Id;C.bTouchArmed=bArmed;Pending.Add(C);LastError.Reset();return true;
}
