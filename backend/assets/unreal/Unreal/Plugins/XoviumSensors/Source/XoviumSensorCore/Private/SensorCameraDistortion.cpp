// Adapted from gz-rendering 10.0.2 ogre/src/OgreDistortionPass.cc.
// Copyright (C) 2021 Open Source Robotics Foundation
// Licensed under Apache-2.0; see ThirdParty/NOTICE and Gazebo-Apache-2.0.txt.
// Changes: immutable UE-native maps, bounded validation and reusable ray lookup.
#include "SensorCameraDistortion.h"
#include <cmath>

bool FCameraDistortion::Validate(FString& Error) const
{
    for(double V:{K1,K2,K3,P1,P2})if(!FMath::IsFinite(V)||FMath::Abs(V)>1000)
    {Error=TEXT("Brown distortion coefficients must be finite and within [-1000,1000].");return false;}
    if(Center.ContainsNaN()||Center.X<0||Center.X>1||Center.Y<0||Center.Y>1)
    {Error=TEXT("Brown distortion center must be finite normalized coordinates in [0,1].");return false;}
    return true;
}
bool FCameraDistortion::HasEffect() const
{return bApplyToImage&&(FMath::Abs(K1)>1.e-6||FMath::Abs(K2)>1.e-6||FMath::Abs(K3)>1.e-6||FMath::Abs(P1)>1.e-6||FMath::Abs(P2)>1.e-6);}
bool FCameraDistortion::Same(const FCameraDistortion& O) const
{return bApplyToImage==O.bApplyToImage&&K1==O.K1&&K2==O.K2&&K3==O.K3&&P1==O.P1&&P2==O.P2&&Center==O.Center;}
namespace XoviumSensors
{
namespace
{
double MapFov(int32 W,int32 H,double Fov)
{
    // Ogre stores vertical FOV and aspect as Real (float). Its map pass uses
    // vfov * aspect for landscape images, not the true horizontal angle.
    const float Aspect=float(double(W)/H);
    const float Vertical=float(2*std::atan(std::tan(Fov/2)/(double(W)/H)));
    return H>W?double(Vertical):double(Vertical*Aspect);
}
}
bool ValidateCameraDistortion(const FCameraDistortion& D,int32 W,int32 H,double Fov,FString& Error)
{
    if(!D.Validate(Error))return false;
    if(!D.HasEffect())return true;
    if(W<1||H<1||W>2048||H>2048||!FMath::IsFinite(Fov)||Fov<=0||Fov>=UE_DOUBLE_PI)
    {Error=TEXT("Applied Brown distortion requires image dimensions 1–2048 and a finite HFOV in (0,pi).");return false;}
    const double Angle=MapFov(W,H,Fov);
    if(Angle<=0||Angle>=UE_DOUBLE_PI-1.e-4)
    {Error=TEXT("Brown square-map FOV (Ogre vertical FOV times aspect for landscape) must be below pi; reduce HFOV or aspect ratio.");return false;}
    return true;
}
FVector2D BrownDistortUv(const FCameraDistortion& D,FVector2D In,double Size,double Focal)
{
    const FVector2D N=(In-D.Center)*(Size/Focal);
    const double R=N.SizeSquared();
    FVector2D P=N*(1+D.K1*R+D.K2*R*R+D.K3*R*R*R);
    P.X+=D.P2*(R+2*N.X*N.X)+2*D.P1*N.X*N.Y;
    P.Y+=D.P1*(R+2*N.Y*N.Y)+2*D.P2*N.X*N.Y;
    return (D.Center*Size+P*Focal)/Size;
}
bool FCameraDistortionMap::Matches(const FCameraDistortion& D,int32 W,int32 H,double Fov) const
{return Width==W&&Height==H&&HorizontalFovRad==Fov&&Configuration.Same(D);}
bool BuildCameraDistortionMap(const FCameraDistortion& D,int32 W,int32 H,double Fov,FCameraDistortionMap& Out,FString& Error)
{
    if(!ValidateCameraDistortion(D,W,H,Fov,Error))return false;
    Out={};Out.Width=W;Out.Height=H;Out.HorizontalFovRad=Fov;Out.Configuration=D;
    if(!D.HasEffect())return true;
    const int32 Size=FMath::Max(W,H);Out.Size=Size;
    const double Focal=Size/(2*std::tan(MapFov(W,H,Fov)/2)),Step=1./Size;
    TArray<FVector2D> Map;Map.Init(FVector2D(-1,-1),Size*Size);
    const FVector2D Center=D.Center*Size,Half(.5*Step,.5*Step);
    for(int32 Y=0;Y<Size;++Y)for(int32 X=0;X<Size;++X)
    {
        const FVector2D Uv(X*Step,Y*Step),Dest=BrownDistortUv(D,Uv,Size,Focal)*Size;
        // Bound before conversion, including enormous but finite lens mappings.
        if(Dest.ContainsNaN()||Dest.X<=-.5||Dest.Y<=-.5||Dest.X>=Size-.5||Dest.Y>=Size-.5)continue;
        const int32 Col=int32(std::round(Dest.X)),Row=int32(std::round(Dest.Y));
        auto& Current=Map[Row*Size+Col];
        if(Current.X<0||(FVector2D(X,Y)-Center).SizeSquared()<(Current*Size-Center).SizeSquared())Current=Uv+Half;
    }
    Out.Coordinates.SetNumUninitialized(Size*Size);
    const int32 DX[]{1,-1,0,0,1,-1,1,-1},DY[]{0,0,-1,1,1,1,-1,-1};
    for(int32 Y=0;Y<Size;++Y)for(int32 X=0;X<Size;++X)
    {
        FVector2D V=Map[Y*Size+X];
        if(V.X<-.5&&V.Y<-.5)
        {
            V=FVector2D::ZeroVector;double Weight=0;
            for(int32 I=0;I<8;++I)
            {
                const int32 Col=X+DX[I],Row=Y+DY[I];
                if(Col<0||Col>=Size||Row<0||Row>=Size)continue;
                const auto P=Map[Row*Size+Col];if(P.X<=-.5)continue;
                const double A=I<4?1:.707;V+=P*A;Weight+=A;
            }
            if(Weight>.5)V/=Weight;
            V.X=FMath::Clamp(V.X,0.,1.);V.Y=FMath::Clamp(V.Y,0.,1.);
        }
        Out.Coordinates[Y*Size+X]=FVector2f(V);
    }
    if(D.K1<0)
    {
        const FVector2D Scale=BrownDistortUv(D,FVector2D(1,1),Size,Focal)-BrownDistortUv(D,FVector2D(0,0),Size,Focal);
        // Match Ogre's identity fallback for a folded or degenerate crop.
        if(Scale.X>=1.e-7&&Scale.Y>=1.e-7)Out.CropScale=Scale;
    }
    return true;
}
FVector2D FCameraDistortionMap::SourceUv(FVector2D Uv) const
{
    if(Size==0)return Uv;
    Uv=(Uv-FVector2D(.5,.5))*CropScale+FVector2D(.5,.5);
    Uv.X-=FMath::FloorToDouble(Uv.X);Uv.Y-=FMath::FloorToDouble(Uv.Y);
    const FVector2D P=Uv*Size-FVector2D(.5,.5);
    const int32 X=FMath::FloorToInt(P.X),Y=FMath::FloorToInt(P.Y);
    auto At=[&](int32 Col,int32 Row){return FVector2D(Coordinates[((Row+Size)%Size)*Size+(Col+Size)%Size]);};
    return FMath::Lerp(FMath::Lerp(At(X,Y),At(X+1,Y),P.X-X),FMath::Lerp(At(X,Y+1),At(X+1,Y+1),P.X-X),P.Y-Y);
}
}
