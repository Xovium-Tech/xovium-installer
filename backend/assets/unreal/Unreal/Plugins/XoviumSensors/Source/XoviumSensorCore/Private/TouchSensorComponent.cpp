// Gazebo TouchPlugin semantics; Copyright 2019 OSRF, Apache-2.0. See NOTICE.
// Native addition: shared Chaos contacts, typed diagnostics and queued lifecycle.
#include "TouchSensorComponent.h"
#include "SensorManagerComponent.h"

bool UTouchSensorComponent::SetTouchArmed(bool bArmed)
{return GetSensorManager()&&GetSensorManager()->ArmTouchSensor(Configuration.SensorId,bArmed);}
void UTouchSensorComponent::ApplyTouchArmed(bool bArmed)
{Tracker.Arm(bArmed);Frame.bArmed=Tracker.bArmed;Frame.bTriggered=false;Frame.TouchStartUs=Tracker.TouchStartUs;Frame.ContactDurationSeconds=Tracker.ContactDurationSeconds;}
void UTouchSensorComponent::SensorReset()
{Tracker.Reset(Configuration.Touch.bInitiallyArmed);Frame=FTouchMeasurement();Frame.TargetSubstring=Configuration.Touch.TargetSubstring;Frame.RequiredDurationSeconds=Configuration.Touch.DurationSeconds;Frame.bArmed=Tracker.bArmed;}
void UTouchSensorComponent::ConfigurationApplied()
{
    const auto& C=Configuration;
    if(bHasConfiguration)
    {
        if(C.Touch.bInitiallyArmed!=BoundConfiguration.Touch.bInitiallyArmed)Tracker.Arm(C.Touch.bInitiallyArmed);
        if(C.Touch.TargetSubstring!=BoundConfiguration.Touch.TargetSubstring||C.Touch.DurationSeconds!=BoundConfiguration.Touch.DurationSeconds
            ||C.Contact.CollisionNames!=BoundConfiguration.Contact.CollisionNames||C.Contact.OtherComponentNames!=BoundConfiguration.Contact.OtherComponentNames
            ||C.Contact.bIncludeSameActor!=BoundConfiguration.Contact.bIncludeSameActor||C.CollisionName!=BoundConfiguration.CollisionName
            ||C.bEnabled!=BoundConfiguration.bEnabled)Tracker.InterruptContact();
    }
    BoundConfiguration=C;bHasConfiguration=true;Frame.bTriggered=false;
}
void UTouchSensorComponent::PreparePhysicsState(const FSensorPhysicsState& S)
{
    Super::PreparePhysicsState(S);Frame=FTouchMeasurement();Frame.TimeUs=S.TimeUs;
    Frame.VehicleId=GetSensorVehicleId();Frame.SensorId=Configuration.SensorId;
    Frame.TargetSubstring=Configuration.Touch.TargetSubstring;Frame.RequiredDurationSeconds=Configuration.Touch.DurationSeconds;
    if(!Configuration.bEnabled)Tracker.InterruptContact();
    else
    {
        const auto Contacts=QueryContacts(S);Frame.bDataAvailable=Contacts.bValid&&Contacts.bDataAvailable;Frame.bTruncated=Contacts.bTruncated;Frame.Diagnostic=Contacts.Diagnostic;
        if(Frame.bDataAvailable)for(const auto& P:Contacts.Points)
            for(const auto* Name:{&P.CollisionComponent,&P.OtherComponent})
                if(Name->Contains(Frame.TargetSubstring,ESearchCase::CaseSensitive))Frame.MatchingCollisions.AddUnique(*Name);
        Frame.MatchingCollisions.Sort();Frame.bInContact=!Frame.MatchingCollisions.IsEmpty();
        // Unavailable/truncated negative data cannot prove continuous touch.
        // Positive contact is sufficient even if other contacts are truncated.
        Frame.bTriggered=Tracker.Advance(S.TimeUs,Frame.RequiredDurationSeconds,Frame.bInContact&&Frame.bDataAvailable);
        if(Frame.bTruncated&&!Frame.bInContact)Frame.Diagnostic=TEXT("Touch contact data is truncated; continuous contact cannot be established.");
    }
    Frame.bArmed=Tracker.bArmed;Frame.TouchStartUs=Tracker.TouchStartUs;Frame.ContactDurationSeconds=Tracker.ContactDurationSeconds;
    Frame.EventCount=Tracker.EventCount;Frame.LastEventTimeUs=Tracker.LastEventTimeUs;
    if(!Frame.Diagnostic.IsEmpty())SetDiagnostic(Frame.Diagnostic);
}
void UTouchSensorComponent::OnSampleSensor_Implementation(const FSensorPhysicsState&)
{
    const auto Measurement=Frame;Frame.bTriggered=false;
    PublishTouchMeasurement(Measurement);
}
void UTouchSensorComponent::ReleaseResources()
{Super::ReleaseResources();Frame=FTouchMeasurement();Tracker.Reset(false);bHasConfiguration=false;}
