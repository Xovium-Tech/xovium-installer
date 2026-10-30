// Lens functions and inverse mapping adapted from gz-rendering 10.0.2.
// Copyright (C) 2021-2022 Open Source Robotics Foundation, Apache-2.0.
// Native changes: finite validation, explicit FRD rays and safe singular/outside pixels.
#include "SensorWideAngleTypes.h"
namespace
{
double Map(EWideAngleFunction F,double V){return F==EWideAngleFunction::Sin?FMath::Sin(V):F==EWideAngleFunction::Tan?FMath::Tan(V):V;}
}
void FWideAngleConfiguration::Effective(double H,double& A,double& B,double& O,double& F,EWideAngleFunction& Fun) const
{
    A=1;B=1;O=0;F=1;Fun=EWideAngleFunction::Identity;
    switch(Model)
    {
        case EWideAngleLens::Gnomonic:Fun=EWideAngleFunction::Tan;break;
        case EWideAngleLens::Stereographic:A=B=2;Fun=EWideAngleFunction::Tan;break;
        case EWideAngleLens::Equidistant:break;
        case EWideAngleLens::EquisolidAngle:A=B=2;Fun=EWideAngleFunction::Sin;break;
        case EWideAngleLens::Orthographic:Fun=EWideAngleFunction::Sin;break;
        case EWideAngleLens::Custom:A=C1;B=C2;O=C3;F=FocalScale;Fun=Function;break;
    }
    if(bScaleToHorizontalFov)F=1/(A*Map(Fun,(H*.5)/B+O));
}
bool FWideAngleConfiguration::Validate(double H,FString& Error) const
{
    Error.Reset();
    if(uint8(Model)>uint8(EWideAngleLens::Custom)||uint8(Function)>uint8(EWideAngleFunction::Identity))Error=TEXT("Unknown wide-angle lens/function.");
    else if(!FMath::IsFinite(H)||H<.01||H>=2*UE_DOUBLE_PI)Error=TEXT("Wide-angle horizontal FOV must be in [0.01,2*pi) radians.");
    else if(EnvironmentSize<16||EnvironmentSize>2048||!FMath::IsPowerOfTwo(EnvironmentSize))Error=TEXT("Wide-angle environment faces require a power-of-two size from 16 to 2048.");
    else if(!FMath::IsFinite(CutoffAngleRad)||CutoffAngleRad<=0||CutoffAngleRad>UE_DOUBLE_PI)Error=TEXT("Lens cutoff must be in (0,pi] radians.");
    else if(!FMath::IsFinite(C1)||!FMath::IsFinite(C2)||!FMath::IsFinite(C3)||!FMath::IsFinite(FocalScale)||C1<=0||C2<=0||FocalScale<=0||C1>1000||C2>1000||FocalScale>1000||FMath::Abs(C3)>UE_DOUBLE_PI/2)Error=TEXT("Lens coefficients must be finite; C1, C2 and focal scale are in (0,1000], C3 within +/-pi/2.");
    if(Error.IsEmpty())
    {
        double A,B,O,F;EWideAngleFunction Fun;Effective(H,A,B,O,F,Fun);
        const double End=CutoffAngleRad/B+O,Half=(H*.5)/B+O;
        if(!FMath::IsFinite(F)||F<=0||F>1.e9)Error=TEXT("Lens normalization has no finite positive focal scale.");
        else if((Fun==EWideAngleFunction::Sin&&(End>UE_DOUBLE_PI/2+1.e-12||O<-UE_DOUBLE_PI/2||(bScaleToHorizontalFov&&Half>UE_DOUBLE_PI/2+1.e-12)))
            ||(Fun==EWideAngleFunction::Tan&&(End>UE_DOUBLE_PI/2+1.e-12||O<=-UE_DOUBLE_PI/2||(bScaleToHorizontalFov&&Half>=UE_DOUBLE_PI/2))))Error=TEXT("Lens interval crosses a non-invertible sine/tangent branch.");
        else if(End<=0)Error=TEXT("Lens cutoff maps to an empty image.");
    }
    return Error.IsEmpty();
}
bool FWideAngleConfiguration::SameProjection(const FWideAngleConfiguration& V) const
{return Model==V.Model&&bScaleToHorizontalFov==V.bScaleToHorizontalFov&&CutoffAngleRad==V.CutoffAngleRad&&EnvironmentSize==V.EnvironmentSize&&C1==V.C1&&C2==V.C2&&C3==V.C3&&FocalScale==V.FocalScale&&Function==V.Function;}
bool FWideAngleCalibration::Validate() const
{FString E;return Width>0&&Height>0&&Width<=4096&&Height<=4096&&int64(Width)*Height<=8388608&&Lens.Validate(HorizontalFovRad,E);}
bool FWideAngleCalibration::PixelRay(double X,double Y,FVector& Ray,double& Weight) const
{
    Ray=FVector::ZeroVector;Weight=0;
    if(!Validate()||!FMath::IsFinite(X)||!FMath::IsFinite(Y)||X<0||Y<0||X>Width||Y>Height)return false;
    const double U=2*(X-Width*.5)/Width,V=2*(Y-Height*.5)/Width,R=FMath::Sqrt(U*U+V*V);
    double A,B,O,F;EWideAngleFunction Fun;Lens.Effective(HorizontalFovRad,A,B,O,F,Fun);const double P=R/(A*F);
    if(Fun==EWideAngleFunction::Sin&&P>1)return false;
    const double Theta=((Fun==EWideAngleFunction::Sin?FMath::Asin(P):Fun==EWideAngleFunction::Tan?FMath::Atan(P):P)-O)*B;
    if(FMath::Abs(Theta)>UE_DOUBLE_PI)return false;
    // At the exact optical centre the source shader divides 0/0. Define forward.
    Ray=R<1.e-12?FVector::ForwardVector:FVector(FMath::Cos(Theta),FMath::Sin(Theta)*U/R,FMath::Sin(Theta)*V/R);
    const double End=Lens.CutoffAngleRad/B+O;
    const double Cut=Fun==EWideAngleFunction::Tan&&End>=UE_DOUBLE_PI/2-1.e-12?1.e20:A*F*Map(Fun,End);
    const double T=FMath::Clamp((R-(Cut-.02))/.02,0.,1.);Weight=1-T*T*(3-2*T);return Weight>0;
}
bool FWideAngleCalibration::Project(const FVector& Direction,FVector2D& Pixel,double& Radius) const
{
    Pixel=FVector2D::ZeroVector;Radius=0;if(!Validate()||Direction.ContainsNaN()||Direction.IsNearlyZero())return false;
    const auto D=Direction.GetSafeNormal();const double T=FMath::Atan2(FMath::Sqrt(D.Y*D.Y+D.Z*D.Z),D.X);
    double A,B,O,F;EWideAngleFunction Fun;Lens.Effective(HorizontalFovRad,A,B,O,F,Fun);const double Angle=T/B+O;
    if((Fun==EWideAngleFunction::Tan&&Angle>=UE_DOUBLE_PI/2)||(Fun==EWideAngleFunction::Sin&&Angle>UE_DOUBLE_PI/2))return false;
    Radius=A*F*Map(Fun,Angle);const double Length=FMath::Sqrt(D.Y*D.Y+D.Z*D.Z);
    // A nonzero custom angular offset maps forward to a ring, not one pixel.
    if(Length<=1.e-12&&FMath::Abs(Radius)>1.e-12)return false;
    Pixel=FVector2D(Width*.5,Height*.5)+(Length>1.e-12?FVector2D(D.Y,D.Z)*(Width*.5*Radius/Length):FVector2D::ZeroVector);
    return T<=Lens.CutoffAngleRad&&Pixel.X>=0&&Pixel.X<=Width&&Pixel.Y>=0&&Pixel.Y<=Height;
}
void XoviumSensors::WideAngleFaceAxes(int32 Face,FVector& F,FVector& R,FVector& D)
{
    static const FVector Forward[]={{1,0,0},{0,1,0},{-1,0,0},{0,-1,0},{0,0,-1},{0,0,1}};
    static const FVector Right[]={{0,1,0},{-1,0,0},{0,-1,0},{1,0,0},{0,1,0},{0,1,0}};
    static const FVector Down[]={{0,0,1},{0,0,1},{0,0,1},{0,0,1},{1,0,0},{-1,0,0}};
    F=Forward[FMath::Clamp(Face,0,5)];R=Right[FMath::Clamp(Face,0,5)];D=Down[FMath::Clamp(Face,0,5)];
}
int32 XoviumSensors::WideAngleCubeFace(const FVector& Ray,FVector2D& UV)
{
    if(Ray.ContainsNaN()||Ray.IsNearlyZero()){UV=FVector2D::ZeroVector;return INDEX_NONE;}
    const auto A=Ray.GetAbs();const int32 Face=A.X>=A.Y&&A.X>=A.Z?(Ray.X>=0?0:2):A.Y>=A.Z?(Ray.Y>=0?1:3):(Ray.Z>=0?5:4);
    FVector F,R,D;WideAngleFaceAxes(Face,F,R,D);const double Forward=FVector::DotProduct(Ray,F);UV=FVector2D(.5+.5*FVector::DotProduct(Ray,R)/Forward,.5+.5*FVector::DotProduct(Ray,D)/Forward);return Face;
}
