#pragma once
#include "SensorCameraTypes.h"

namespace XoviumSensors
{
/** Immutable square inverse lookup, built once for a distortion/calibration edit. */
struct XOVIUMSENSORCORE_API FCameraDistortionMap
{
    int32 Width=0,Height=0,Size=0;
    double HorizontalFovRad=0;
    FCameraDistortion Configuration;
    FVector2D CropScale=FVector2D(1,1);
    TArray<FVector2f> Coordinates;
    bool Matches(const FCameraDistortion& D,int32 W,int32 H,double Fov) const;
    /** Bilinear lookup with Ogre's wrapping map sampler; UV is normalized. */
    FVector2D SourceUv(FVector2D OutputUv) const;
};
XOVIUMSENSORCORE_API bool ValidateCameraDistortion(const FCameraDistortion& D,int32 Width,int32 Height,double HorizontalFovRad,FString& Error);
XOVIUMSENSORCORE_API FVector2D BrownDistortUv(const FCameraDistortion& D,FVector2D Uv,double MapSize,double FocalLength);
XOVIUMSENSORCORE_API bool BuildCameraDistortionMap(const FCameraDistortion& D,int32 Width,int32 Height,double HorizontalFovRad,FCameraDistortionMap& Out,FString& Error);
}
