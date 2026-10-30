/*
 * Sampling and reflectivity adapted from gz-rendering 10.0.2 Ogre2GpuRays.cc
 * and gpu_rays_1st_pass_fs.glsl / gpu_rays_2nd_pass_fs.glsl.
 * Copyright (C) 2018 Open Source Robotics Foundation.
 * Licensed under the Apache License, Version 2.0.
 * https://www.apache.org/licenses/LICENSE-2.0
 * Distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND.
 * See ThirdParty/Gazebo-Apache-2.0.txt and ThirdParty/NOTICE.
 * Changes: native FRD face axes, cached bounded lookup, explicit metric axial
 * depth, transactional validation, and safe single-column angular stepping.
 */
#include "SensorGpuLidarTypes.h"
#include "SensorTypes.h"
#include <cmath>
#include <limits>

bool FSensorGpuLidarLookup::Matches(const FSimSensorConfiguration& C,int32 SizeOverride) const
{
    return !Taps.IsEmpty()&&Horizontal==C.HorizontalSamples&&Vertical==C.VerticalSamples
        &&HMin==C.HorizontalMinRad&&HMax==C.HorizontalMaxRad&&VMin==C.VerticalMinRad&&VMax==C.VerticalMaxRad&&Override==SizeOverride;
}

bool FSensorGpuLidarLookup::Configure(const FSimSensorConfiguration& C,FString& Error,int32 SizeOverride)
{
    Error.Reset();
    // Validate the common scan contract without imposing unrelated sensor-class,
    // rate, mount or noise settings on a reusable geometric lookup.
    auto Pattern=XoviumSensors::Defaults(ESimSensorKind::Lidar);
    Pattern.SensorId=TEXT("gpu-lidar-projection");Pattern.UpdateRateHz=.01;
    Pattern.HorizontalSamples=C.HorizontalSamples;Pattern.VerticalSamples=C.VerticalSamples;
    Pattern.HorizontalMinRad=C.HorizontalMinRad;Pattern.HorizontalMaxRad=C.HorizontalMaxRad;
    Pattern.VerticalMinRad=C.VerticalMinRad;Pattern.VerticalMaxRad=C.VerticalMaxRad;
    if(!Pattern.Validate(Error))return false;
    if(SizeOverride!=0&&(SizeOverride<128||SizeOverride>1024||!FMath::IsPowerOfTwo(SizeOverride)))
    {Error=TEXT("GPU LiDAR face size must be 0 (automatic) or a power of two from 128 to 1024.");return false;}
    if(Matches(C,SizeOverride))return true;
    FSensorGpuLidarLookup Next;Next.Horizontal=C.HorizontalSamples;Next.Vertical=C.VerticalSamples;
    Next.HMin=C.HorizontalMinRad;Next.HMax=C.HorizontalMaxRad;Next.VMin=C.VerticalMinRad;Next.VMax=C.VerticalMaxRad;Next.Override=SizeOverride;
    const double HSpan=FMath::Max(1.e-4,Next.HMax-Next.HMin);
    const double VSpan=Next.Vertical>1?FMath::Max(1.e-4,Next.VMax-Next.VMin):0;
    const int32 HS=HSpan<UE_DOUBLE_PI/2?Next.Horizontal:int32(UE_DOUBLE_PI/2/HSpan*Next.Horizontal);
    const int32 VS=VSpan<UE_DOUBLE_PI/2?Next.Vertical:int32(UE_DOUBLE_PI/2/VSpan*Next.Vertical);
    Next.FaceSize=SizeOverride?SizeOverride:int32(FMath::RoundUpToPowerOfTwo(uint32(FMath::Clamp(FMath::Max(HS,VS),128,1024))));
    const double HStep=Next.Horizontal>1?HSpan/(Next.Horizontal-1):0;
    const double VStep=Next.Vertical>1?VSpan/(Next.Vertical-1):0;
    Next.Taps.Reserve(Next.Horizontal*Next.Vertical);
    double Elevation=Next.VMin;
    for(int32 V=0;V<Next.Vertical;++V,Elevation+=VStep)
    {
        const FQuat Pitch(FVector(1,0,0),-Elevation);double Azimuth=Next.HMin;
        for(int32 H=0;H<Next.Horizontal;++H,Azimuth+=HStep)
        {
            // Source computes a Y-up lookup then writes UV as RGBA32_FLOAT.
            const FVector Direction=(FQuat(FVector(0,1,0),-Azimuth)*Pitch).RotateVector(FVector(0,0,1));
            const FVector Abs=Direction.GetAbs();FVector2D UV;int32 SourceFace;double Scale;
            if(Abs.Z>=Abs.X&&Abs.Z>=Abs.Y)
            {SourceFace=Direction.Z<0?5:4;Scale=.5/Abs.Z;UV=FVector2D(Direction.Z<0?-Direction.X:Direction.X,-Direction.Y);}
            else if(Abs.Y>=Abs.X)
            {SourceFace=Direction.Y<0?3:2;Scale=.5/Abs.Y;UV=FVector2D(Direction.X,Direction.Y<0?-Direction.Z:Direction.Z);}
            else
            {SourceFace=Direction.X<0?1:0;Scale=.5/Abs.X;UV=FVector2D(Direction.X<0?Direction.Z:-Direction.Z,-Direction.Y);}
            auto& Tap=Next.Taps.AddDefaulted_GetRef();Tap.UV=FVector2f(UV*Scale+FVector2D(.5,.5));Tap.SourceFace=SourceFace;
            static constexpr int32 NativeFaces[]={1,3,4,5,0,2};Tap.Face=NativeFaces[SourceFace];Next.NeededFaces[Tap.Face]=true;
            // The actual pinned Ogre material uses nearest filtering and WRAP,
            // including UV==1 at a face edge. Preserve that observable choice.
            auto Pixel=[&](float U){const int32 Index=FMath::FloorToInt(double(U)*Next.FaceSize);return (Index%Next.FaceSize+Next.FaceSize)%Next.FaceSize;};
            const int32 X=Pixel(Tap.UV.X),Y=Pixel(Tap.UV.Y);Tap.Pixel=Y*Next.FaceSize+X;
            FVector Forward,Right,Down;XoviumSensors::WideAngleFaceAxes(Tap.Face,Forward,Right,Down);
            const FVector RasterRay=Forward+Right*(2.*(X+.5)/Next.FaceSize-1)+Down*(2.*(Y+.5)/Next.FaceSize-1);
            Tap.AxialToRadial=RasterRay.Size();Tap.PixelDirectionFrd=RasterRay.GetSafeNormal();
        }
    }
    *this=MoveTemp(Next);return true;
}

float XoviumSensors::EncodeGpuLidarRetro(double Retro)
{
    if(!FMath::IsFinite(Retro))return 0;
    const float Normalized=FMath::Clamp(Retro,0.,2000.)/2000.;
    const int32 Code=FMath::RoundToInt(Normalized*65535.f);
    return (float(Code)/65535.f)*2000.f;
}

double XoviumSensors::ClampGpuLidarRange(double Range,double Min,double Max)
{
    return std::isnan(Range)?Max:std::isinf(Range)?Range:FMath::Clamp(Range,Min,Max);
}

bool FSensorGpuLidarLookup::Sample(const TConstArrayView<float> Depth[6],const TConstArrayView<float> Retro[6],
    double Min,double Max,TArray<float>& Ranges,TArray<float>& Intensities,FString& Error) const
{
    Error.Reset();
    if(&Ranges==&Intensities){Error=TEXT("GPU LiDAR range and intensity outputs must be separate arrays.");return false;}
    if(Taps.IsEmpty()||!FMath::IsFinite(Min)||!FMath::IsFinite(Max)||Min<=0||Max<=Min||Max>1000000)
    {Error=TEXT("GPU LiDAR requires a prepared lookup and finite 0 < minimum < maximum <= 1,000,000 metres.");return false;}
    for(int32 Face=0;Face<6;++Face)if(NeededFaces[Face])
    {
        if(Depth[Face].Num()!=FaceSize*FaceSize||(!Retro[Face].IsEmpty()&&Retro[Face].Num()!=FaceSize*FaceSize))
        {Error=TEXT("GPU LiDAR face dimensions do not match its prepared lookup.");return false;}
    }
    // Validate all accessed retro values before changing either destination.
    for(const auto& Tap:Taps)if(!Retro[Tap.Face].IsEmpty()&&!FMath::IsFinite(Retro[Tap.Face][Tap.Pixel]))
    {Error=TEXT("GPU LiDAR reflectivity must be finite.");return false;}
    TArray<float> NewRanges,NewIntensities;NewRanges.SetNumUninitialized(Taps.Num());NewIntensities.SetNumUninitialized(Taps.Num());
    constexpr float Inf=std::numeric_limits<float>::infinity();
    for(int32 I=0;I<Taps.Num();++I)
    {
        const auto& Tap=Taps[I];float Range=Depth[Tap.Face][Tap.Pixel]*Tap.AxialToRadial;
        if(Range>float(Max))Range=Inf;else if(Range<float(Min))Range=-Inf;
        NewRanges[I]=Range;NewIntensities[I]=Retro[Tap.Face].IsEmpty()?0:XoviumSensors::EncodeGpuLidarRetro(Retro[Tap.Face][Tap.Pixel]);
    }
    Ranges=MoveTemp(NewRanges);Intensities=MoveTemp(NewIntensities);return true;
}
