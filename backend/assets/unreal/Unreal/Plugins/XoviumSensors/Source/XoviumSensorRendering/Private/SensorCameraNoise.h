#pragma once
#include "CoreMinimal.h"
// gz-rendering Gaussian image shader (OSRF 2019-2020, Apache-2.0).
// Shared by ordinary color frames and the six pre-stitch wide-angle faces.
inline float SensorCameraShaderRandom(float X,float Y)
{
    const float Hash=FMath::Sin(X*12.9898f+Y*78.233f)*43758.5453f;
    const float Fraction=Hash-FMath::FloorToFloat(Hash);return Fraction==0.f?1.e-12f:Fraction;
}
inline float SensorCameraImageNoise(float PixelU,float PixelV,const FVector3f& Offset,double Mean,double StdDev)
{
    const float U=SensorCameraShaderRandom(PixelU+Offset.X,PixelV+Offset.X),V=SensorCameraShaderRandom(PixelU+Offset.Y,PixelV+Offset.Y),R=SensorCameraShaderRandom(PixelU+Offset.Z,PixelV+Offset.Z);
    const float Gaussian=FMath::Sqrt(-2.f*FMath::Loge(U))*(R<.5f?FMath::Sin(2.f*PI*V):FMath::Cos(2.f*PI*V));
    const double Z=Mean+StdDev*Gaussian;return FMath::Sign(Z)*FMath::Pow(FMath::Abs(Z),2.1);
}
