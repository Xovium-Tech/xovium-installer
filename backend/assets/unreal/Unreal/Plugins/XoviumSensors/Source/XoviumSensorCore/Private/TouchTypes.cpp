// Duration/arming semantics adapted from gz-sim TouchPlugin.cc.
// Copyright 2019 Open Source Robotics Foundation, Apache-2.0. See ThirdParty/NOTICE.
#include "TouchTypes.h"
#include "Dom/JsonObject.h"

bool FTouchConfiguration::Validate(FString& Error) const
{
    Error.Reset();
    if(TargetSubstring.TrimStartAndEnd().IsEmpty()||TargetSubstring.Len()>256)
        Error=TEXT("Touch target must be a nonempty case-sensitive substring of at most 256 characters.");
    else if(!FMath::IsFinite(DurationSeconds)||DurationSeconds<0)
        Error=TEXT("Touch duration must be finite and nonnegative seconds.");
    return Error.IsEmpty();
}
bool FTouchConfiguration::LoadJson(const TSharedPtr<FJsonObject>& Json,FString& Error)
{
    Error.Reset();if(!Json){Error=TEXT("Touch configuration requires an object.");return false;}
    auto Next=*this;TSet<FName> Seen;
    for(const auto& Field:Json->Values)
    {
        const FName Key(*Field.Key);bool Valid=false;
        if(Seen.Contains(Key)||!Field.Value){Error=TEXT("Duplicate touch option: ")+Field.Key;return false;}Seen.Add(Key);
        if(Key==TEXT("targetSubstring"))Valid=Field.Value->Type==EJson::String&&Field.Value->TryGetString(Next.TargetSubstring);
        else if(Key==TEXT("durationSeconds"))Valid=Field.Value->Type==EJson::Number&&Field.Value->TryGetNumber(Next.DurationSeconds);
        else if(Key==TEXT("bInitiallyArmed"))Valid=Field.Value->Type==EJson::Boolean&&Field.Value->TryGetBool(Next.bInitiallyArmed);
        if(!Valid){Error=TEXT("Unknown or invalid touch option: ")+Field.Key;return false;}
    }
    if(!Next.Validate(Error))return false;*this=MoveTemp(Next);return true;
}
bool FTouchMeasurement::Validate() const
{
    if(TimeUs<0||TouchStartUs<0||TouchStartUs>TimeUs||EventCount<0||LastEventTimeUs< -1||LastEventTimeUs>TimeUs
        ||TargetSubstring.TrimStartAndEnd().IsEmpty()||TargetSubstring.Len()>256||!FMath::IsFinite(RequiredDurationSeconds)||RequiredDurationSeconds<0
        ||!FMath::IsFinite(ContactDurationSeconds)||ContactDurationSeconds<0||MatchingCollisions.Num()>131072
        ||(bInContact!=!MatchingCollisions.IsEmpty())||(!bDataAvailable&&bInContact)
        ||(EventCount==0)!=(LastEventTimeUs==-1))return false;
    if(bTriggered&&(bArmed||!bInContact||!bDataAvailable||EventCount==0||LastEventTimeUs!=TimeUs||ContactDurationSeconds<=RequiredDurationSeconds))return false;
    for(const auto& Name:MatchingCollisions)if(!Name.Contains(TargetSubstring,ESearchCase::CaseSensitive))return false;
    return true;
}
void FTouchTracker::Reset(bool bInitiallyArmed)
{*this=FTouchTracker();bArmed=bInitiallyArmed;}
void FTouchTracker::Arm(bool bEnabled)
{bArmed=bEnabled;if(bEnabled)InterruptContact();}
void FTouchTracker::InterruptContact()
{TouchStartUs=0;ContactDurationSeconds=0;}
bool FTouchTracker::Advance(int64 TimeUs,double DurationSeconds,bool bTouching,bool bPaused)
{
    if(bPaused||TimeUs<0||TimeUs<=LastStepUs||!FMath::IsFinite(DurationSeconds)||DurationSeconds<0)return false;
    LastStepUs=TimeUs;if(!bArmed)return false;
    if(!bTouching){InterruptContact();return false;}
    if(TouchStartUs==0)TouchStartUs=TimeUs;
    ContactDurationSeconds=double(TimeUs)/1.e6-double(TouchStartUs)/1.e6;
    if(ContactDurationSeconds<=DurationSeconds)return false;
    ++EventCount;LastEventTimeUs=TimeUs;bArmed=false;return true;
}
