#include "SensorAnnotationTypes.h"
bool FSegmentationConfiguration::Validate(FString& Error) const
{
    Error.Reset();
    if(uint8(Mode)>uint8(ESensorSegmentationMode::Panoptic)||BackgroundLabel<0||BackgroundLabel>255||BackgroundColorSrgb.ContainsNaN()||BackgroundColorSrgb.GetMin()<0||BackgroundColorSrgb.GetMax()>1)Error=TEXT("Segmentation needs semantic/panoptic mode, background label 0-255 and normalized sRGB background channels.");
    return Error.IsEmpty();
}
bool FSegmentationMeasurement::ReadLabel(int32 X,int32 Y,int32& ClassId,int32& InstanceId) const
{
    ClassId=InstanceId=0;const int64 Count=int64(Width)*Height;if(X<0||Y<0||X>=Width||Y>=Height||Count>8388608||LabelsRgb8.Num()!=Count*3)return false;
    const int32 I=(Y*Width+X)*3;ClassId=LabelsRgb8[I+2];if(Mode==ESensorSegmentationMode::Panoptic)InstanceId=LabelsRgb8[I]+256*LabelsRgb8[I+1];return true;
}
bool FSegmentationMeasurement::Validate() const
{
    const int64 N=int64(Width)*Height;
    if(Width<1||Height<1||N>8388608||LabelsRgb8.Num()!=N*3||(!ColoredRgb8.IsEmpty()&&ColoredRgb8.Num()!=N*3)||TimeUs<0||DeliveryTimeUs<0||SkippedCaptures<0||uint8(Mode)>uint8(ESensorSegmentationMode::Panoptic)||BackgroundLabel<0||BackgroundLabel>255||!Calibration.Effective.Validate()||CapturePositionNedM.ContainsNaN()||CaptureFrdToNed.ContainsNaN()||!CaptureFrdToNed.IsNormalized())return false;
    TSet<FString> Keys;TSet<uint32> Identities;TSet<int32> Tokens;bool Classes[256]{};Classes[BackgroundLabel]=true;
    for(const auto& O:VisibleObjects)
    {
        const uint32 Id=(uint32(O.ClassId)<<16)|O.InstanceId;
        if(O.ObjectKey.IsEmpty()||O.ClassId<0||O.ClassId>255||O.InstanceId<1||O.InstanceId>65535||O.CaptureToken<1||O.CaptureToken>0xffffff||Keys.Contains(O.ObjectKey)||Identities.Contains(Id)||Tokens.Contains(O.CaptureToken))return false;
        Keys.Add(O.ObjectKey);Identities.Add(Id);Tokens.Add(O.CaptureToken);Classes[O.ClassId]=true;
    }
    for(int32 I=0;I<N;++I)
    {
        const uint8* P=LabelsRgb8.GetData()+I*3;
        if(Mode==ESensorSegmentationMode::Semantic){if(P[0]!=P[1]||P[1]!=P[2]||!Classes[P[0]])return false;}
        else {const uint32 Instance=P[0]+256*P[1];if(Instance==0){if(P[2]!=BackgroundLabel)return false;}else if(!Identities.Contains((uint32(P[2])<<16)|Instance))return false;}
    }
    return true;
}
