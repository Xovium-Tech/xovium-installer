#include "SensorCameraTypes.h"
bool FCameraIntrinsics::Validate() const
{return FMath::IsFinite(Fx)&&FMath::IsFinite(Fy)&&Fx>0&&Fy>0&&Fx<=1.e9&&Fy<=1.e9&&FMath::IsFinite(Cx)&&FMath::IsFinite(Cy)&&FMath::IsFinite(Skew)&&FMath::Abs(Cx)<=1.e9&&FMath::Abs(Cy)<=1.e9&&FMath::Abs(Skew)<=1.e9;}
bool FCameraConfiguration::Validate(FString& Error) const
{
    Error.Reset();
    if(static_cast<uint8>(ColorFormat)>static_cast<uint8>(ECameraPixelFormat::BayerGrbg8))Error=TEXT("Color camera encoding must be RGB8, Mono8, Mono16 or an 8-bit Bayer pattern; depth is always R32F metres.");
    else if((bCustomIntrinsics&&!Intrinsics.Validate())||(bCustomProjection&&(!Projection.Validate()||Projection.Skew!=0)))Error=TEXT("Camera calibration requires finite positive focal lengths and finite principal point/skew. Projection skew must be zero, matching SDF.");
    else if(!FMath::IsFinite(ProjectionTx)||!FMath::IsFinite(ProjectionTy)||OpticalFrameId.Len()>256||!FMath::IsFinite(NoiseMean)||!FMath::IsFinite(NoiseStdDev)||NoiseStdDev<0)Error=TEXT("Camera metadata/noise must be finite, deviation nonnegative, and optical frame ID at most 256 characters.");
    else if(!FMath::IsFinite(DepthNearM)||!FMath::IsFinite(DepthFarM)||DepthNearM<=0||DepthFarM<=0||(bOverrideDepthNear&&bOverrideDepthFar&&DepthNearM>=DepthFarM))Error=TEXT("RGBD depth clip values must be finite, positive and ordered when both are enabled.");
    else if(RangeBackgroundSrgb.ContainsNaN()||RangeBackgroundSrgb.GetMin()<0||RangeBackgroundSrgb.GetMax()>1)Error=TEXT("RGBD range background channels must be normalized sRGB values in [0,1].");
    if(Error.IsEmpty())Distortion.Validate(Error);
    if(Error.IsEmpty()&&(VisibilityMask<0||VisibilityMask>4294967295LL))Error=TEXT("Camera visibility mask must be a 32-bit unsigned integer (0–4294967295).");
    return Error.IsEmpty();
}
FCameraIntrinsics FCameraConfiguration::EffectiveIntrinsics(int32 W,int32 H,double Fov) const
{
    if(bCustomProjection)return Projection;if(bCustomIntrinsics)return Intrinsics;
    FCameraIntrinsics K;K.Fx=K.Fy=.5*W/FMath::Tan(.5*Fov);K.Cx=.5*W;K.Cy=.5*H;return K;
}
int32 XoviumSensors::CameraBytesPerPixel(ECameraPixelFormat F)
{
    switch(F){case ECameraPixelFormat::Rgb8:return 3;case ECameraPixelFormat::Mono16:return 2;case ECameraPixelFormat::Depth32f:return 4;default:return 1;}
}
FVector XoviumSensors::CameraRayFrd(const FCameraIntrinsics& K,double X,double Y)
{const double Down=(Y-K.Cy)/K.Fy;return FVector(1,(X-K.Cx-K.Skew*Down)/K.Fx,Down);}

bool FOrganizedPointCloudMeasurement::ReadPoint(int32 X,int32 Y,FVector& Position,FColor& Color) const
{
    Position=FVector::ZeroVector;Color=FColor::Black;
    if(X<0||Y<0||X>=Width||Y>=Height||PointStrideBytes!=16||RowStrideBytes!=int64(Width)*16||Data.Num()!=int64(RowStrideBytes)*Height)return false;
    const uint8* P=Data.GetData()+int64(Y)*RowStrideBytes+X*16;float XYZ[3];FMemory::Memcpy(XYZ,P,12);Position=FVector(XYZ[0],XYZ[1],XYZ[2]);Color=FColor(P[14],P[13],P[12],255);return !Position.ContainsNaN();
}
bool FOrganizedPointCloudMeasurement::Validate() const
{
    if(Width<1||Height<1||int64(Width)*Height>8388608||PointStrideBytes!=16||RowStrideBytes!=int64(Width)*16||Data.Num()!=int64(RowStrideBytes)*Height||TimeUs<0||!Calibration.Validate()||Calibration.Distortion.bApplyToImage||CapturePositionNedM.ContainsNaN()||CaptureFrdToNed.ContainsNaN()||!CaptureFrdToNed.IsNormalized())return false;
    bool Dense=true;for(int64 I=0;I<int64(Width)*Height;++I){float XYZ[3];FMemory::Memcpy(XYZ,Data.GetData()+I*16,12);if(!FMath::IsFinite(XYZ[0])||!FMath::IsFinite(XYZ[1])||!FMath::IsFinite(XYZ[2])){Dense=false;break;}}
    return Dense==bIsDense;
}

bool FCameraCalibration::Validate() const
{
    FString Error;if(!Distortion.Validate(Error)||(bWideAngle&&Distortion.bApplyToImage)||VisibilityMask<0||VisibilityMask>4294967295LL)return false;
    if(!bWideAngle)return Effective.Validate();
    auto Finite=[](const FCameraIntrinsics& K){return FMath::IsFinite(K.Fx)&&FMath::IsFinite(K.Fy)&&FMath::IsFinite(K.Cx)&&FMath::IsFinite(K.Cy)&&FMath::IsFinite(K.Skew);};
    return Lens.Validate()&&Finite(Effective)&&Finite(Intrinsics)&&Finite(Projection)&&FMath::IsFinite(ProjectionTx)&&FMath::IsFinite(ProjectionTy);
}
