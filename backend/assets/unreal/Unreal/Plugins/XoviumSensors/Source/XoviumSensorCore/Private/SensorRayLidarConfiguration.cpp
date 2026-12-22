#include "SensorLidarTypes.h"
#include "Dom/JsonObject.h"

bool FRayLidarConfiguration::Validate(FString& Error) const
{
    Error.Reset();
    if (!FMath::IsFinite(DivergenceMrad) || DivergenceMrad < 0 || DivergenceMrad > 100)
        Error = TEXT("Beam divergence must be between 0 and 100 mrad.");
    else if (SubRays < 1 || SubRays > 32 || MaxReturns < 1 || MaxReturns > 4)
        Error = TEXT("Ray LiDAR supports 1–32 sub-rays and 1–4 returns per beam.");
    else if (!FMath::IsFinite(ResolutionM) || ResolutionM < .001 || ResolutionM > 10)
        Error = TEXT("Echo separation must be between 0.001 and 10 m.");
    else if (!FMath::IsFinite(Threshold) || Threshold < 0 || Threshold > 1.e6 ||
             !FMath::IsFinite(ExtinctionPerM) || ExtinctionPerM < 0 || ExtinctionPerM > 10 ||
             VisibilityMask < 0 || VisibilityMask > MAX_uint32)
        Error = TEXT("Invalid Ray LiDAR threshold, extinction coefficient or visibility mask.");
    return Error.IsEmpty();
}

bool FRayLidarConfiguration::LoadJson(const TSharedPtr<FJsonObject>& Json, FString& Error)
{
    Error = TEXT("Expected a Ray LiDAR settings object.");
    if (!Json) return false;
    auto Next = *this;
    TSet<FName> Seen;
    for (const auto& Pair : Json->Values)
    {
        const FName Key(*Pair.Key);
        Error = TEXT("Unknown, duplicate or invalid Ray LiDAR setting: ") + Pair.Key;
        if (Seen.Contains(Key) || !Pair.Value) return false;
        Seen.Add(Key);
        if (Key == TEXT("bStrongest"))
        {
            if (Pair.Value->Type != EJson::Boolean || !Pair.Value->TryGetBool(Next.bStrongest)) return false;
            continue;
        }
        double V;
        if (Pair.Value->Type != EJson::Number || !Pair.Value->TryGetNumber(V) || !FMath::IsFinite(V)) return false;
        if (Key == TEXT("DivergenceMrad")) Next.DivergenceMrad = V;
        else if (Key == TEXT("ResolutionM")) Next.ResolutionM = V;
        else if (Key == TEXT("Threshold")) Next.Threshold = V;
        else if (Key == TEXT("ExtinctionPerM")) Next.ExtinctionPerM = V;
        else if (V < 0 || V > MAX_uint32 || V != FMath::FloorToDouble(V)) return false;
        else if (Key == TEXT("SubRays") && V <= 32) Next.SubRays = int32(V);
        else if (Key == TEXT("MaxReturns") && V <= 4) Next.MaxReturns = int32(V);
        else if (Key == TEXT("VisibilityMask")) Next.VisibilityMask = int64(V);
        else return false;
    }
    if (!Next.Validate(Error)) return false;
    *this = Next;
    return true;
}
