#include "SensorGpuLidarTypes.h"
#include "Dom/JsonObject.h"

bool FGpuLidarConfiguration::Validate(FString& Error) const
{
    Error.Reset();
    if(FaceSize!=0&&(FaceSize<128||FaceSize>1024||!FMath::IsPowerOfTwo(FaceSize)))Error=TEXT("GPU LiDAR face size must be 0 or a power of two from 128 to 1024.");
    else if(VisibilityMask<0||VisibilityMask>MAX_uint32)Error=TEXT("GPU LiDAR visibility mask must be an unsigned 32-bit value.");
    return Error.IsEmpty();
}
bool FGpuLidarConfiguration::LoadJson(const TSharedPtr<FJsonObject>& Json,FString& Error)
{
    Error.Reset();if(!Json){Error=TEXT("GPU LiDAR configuration requires a JSON object.");return false;}
    auto Next=*this;TSet<FName> Seen;
    for(const auto& Field:Json->Values)
    {
        const FName Key(*Field.Key);double Number=0;
        if(Seen.Contains(Key)||!Field.Value||Field.Value->Type!=EJson::Number||!Field.Value->TryGetNumber(Number)
            ||!FMath::IsFinite(Number)||Number<0||Number>MAX_uint32||FMath::FloorToDouble(Number)!=Number)
        {Error=TEXT("GPU LiDAR options require unique integer fields: ")+Field.Key;return false;}
        Seen.Add(Key);
        if(Key==TEXT("FaceSize")&&Number<=1024)Next.FaceSize=int32(Number);
        else if(Key==TEXT("VisibilityMask"))Next.VisibilityMask=int64(Number);
        else {Error=TEXT("Unknown or invalid GPU LiDAR option: ")+Field.Key;return false;}
    }
    if(!Next.Validate(Error))return false;*this=Next;return true;
}
bool FSensorLidarSurfaceConfiguration::Validate(FString& Error) const
{
    Error.Reset();
    if(SourceId.IsEmpty()||SourceId.Len()>256)Error=TEXT("LiDAR surface source ID must contain 1-256 characters.");
    else if(!FMath::IsFinite(LaserRetro)||!FMath::IsFinite(float(LaserRetro)))Error=TEXT("LiDAR reflectivity must be finite and representable as a float.");
    else if(VisibilityMask<0||VisibilityMask>MAX_uint32)Error=TEXT("LiDAR surface visibility mask must be an unsigned 32-bit value.");
    TSet<FName> Seen;
    for(FName Name:ComponentSelectors){if(Name.IsNone()||Seen.Contains(Name)){Error=TEXT("LiDAR component selectors must be unique, nonempty names or tags.");break;}Seen.Add(Name);}
    return Error.IsEmpty();
}
