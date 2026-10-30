#include "OpticalTactileTypes.h"
bool FOpticalTactileConfiguration::Validate(FString& Error) const
{
    Error.Reset();
    if (SensorSizeM.ContainsNaN() || SensorSizeM.GetMin()<=0 || SensorSizeM.GetMax()>1000
        || !FMath::IsFinite(CameraOffsetM) || CameraOffsetM<0 || CameraOffsetM>1000
        || !FMath::IsFinite(ExtendedSensingM) || ExtendedSensingM<0 || ExtendedSensingM>1000
        || PixelStride<1 || PixelStride>4096 || !FMath::IsFinite(DepthNoiseStdDevM) || DepthNoiseStdDevM<0)
        Error=TEXT("Optical tactile requires positive size <=1000 m, finite offset/extension in [0,1000] m, pixel stride 1–4096 and nonnegative finite depth noise.");
    return Error.IsEmpty();
}
bool FOpticalTactileMeasurement::Validate() const
{
    const int64 N=int64(Width)*Height;
    if(Width<3||Height<3||N>1048576||TimeUs<0||NormalsFrd.Num()!=N||PointsFrdM.Num()!=N||ValidPixels.Num()!=N)return false;
    int32 Count=0;
    for(int32 I=0;I<N;++I)
    {
        if(ValidPixels[I]>1||NormalsFrd[I].ContainsNaN()||PointsFrdM[I].ContainsNaN())return false;
        if(ValidPixels[I]){if(!FMath::IsNearlyEqual(NormalsFrd[I].SizeSquared(),1.,1.e-5))return false;++Count;}
        else if(!NormalsFrd[I].IsZero()||!PointsFrdM[I].IsZero())return false;
    }
    return Count==ValidPixelCount;
}
