/*
 * Range/scan/cloud semantics adapted from gz-sensors 10.1.1 CpuLidarSensor.cc.
 * Copyright (C) 2026 Open Source Robotics Foundation.
 * Licensed under the Apache License, Version 2.0.
 * https://www.apache.org/licenses/LICENSE-2.0
 * Distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND.
 * See ThirdParty/Gazebo-Apache-2.0.txt and ThirdParty/NOTICE.
 * Changes: native Chaos queries, FRD/NED conversion, finite Blueprint point access,
 * packed metadata validation, per-sensor seeded noise and queued configuration.
 */
#include "StandardSensorComponents.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include <limits>

bool ULidarSensorComponent::PrepareRays()
{
    const auto& C=Configuration; FString Error;
    if(!C.Validate(Error)){SetDiagnostic(Error);return false;}
    if(Directions.Num()==C.HorizontalSamples*C.VerticalSamples && CachedHorizontal==C.HorizontalSamples
        && CachedVertical==C.VerticalSamples && CachedHMin==C.HorizontalMinRad && CachedHMax==C.HorizontalMaxRad
        && CachedVMin==C.VerticalMinRad && CachedVMax==C.VerticalMaxRad) return true;
    CachedHorizontal=C.HorizontalSamples; CachedVertical=C.VerticalSamples;
    CachedHMin=C.HorizontalMinRad; CachedHMax=C.HorizontalMaxRad; CachedVMin=C.VerticalMinRad; CachedVMax=C.VerticalMaxRad;
    Directions.Reset(C.HorizontalSamples*C.VerticalSamples);
    const double HStep=C.HorizontalSamples>1?(C.HorizontalMaxRad-C.HorizontalMinRad)/(C.HorizontalSamples-1):0;
    const double VStep=C.VerticalSamples>1?(C.VerticalMaxRad-C.VerticalMinRad)/(C.VerticalSamples-1):0;
    for(int32 V=0;V<C.VerticalSamples;++V) for(int32 H=0;H<C.HorizontalSamples;++H)
    {
        const double Yaw=C.HorizontalMinRad+H*HStep,Pitch=C.VerticalMinRad+V*VStep;
        Directions.Emplace(FMath::Cos(Pitch)*FMath::Cos(Yaw),-FMath::Cos(Pitch)*FMath::Sin(Yaw),-FMath::Sin(Pitch));
    }
    return true;
}

bool ULidarSensorComponent::GenerateLidarRays(TArray<FSensorLidarRay>& Out)
{
    if(!PrepareRays())return false;
    Out.SetNum(Directions.Num());
    for(int32 I=0;I<Directions.Num();++I){Out[I].StartFrdM=Directions[I]*Configuration.MinRangeM;Out[I].EndFrdM=Directions[I]*Configuration.MaxRangeM;}
    return true;
}

bool ULidarSensorComponent::QueryLidarRays(const FSensorPhysicsState& S,TArray<FSensorLidarRayResult>& Out)
{
    auto* World=GetWorld(); if(!World || !S.IsValid() || !PrepareRays())return false;
    const auto& C=Configuration; const FVector Origin=XoviumSensors::MountPosition(S,C); const FQuat Attitude=XoviumSensors::MountAttitude(S,C);
    FCollisionQueryParams Query(SCENE_QUERY_STAT(XoviumLidar),C.Lidar.bTraceComplex,C.Lidar.bIgnoreOwner?GetOwner():nullptr);
    Query.bFindInitialOverlaps=false; Query.bIgnoreTouches=true;
    Out.SetNum(Directions.Num());
    for(int32 I=0;I<Directions.Num();++I)
    {
        const FVector Direction=Attitude.RotateVector(Directions[I]); FHitResult Hit;
        const bool Blocked=World->LineTraceSingleByChannel(Hit,XoviumSensors::NedToUnreal(Origin+Direction*C.MinRangeM),
            XoviumSensors::NedToUnreal(Origin+Direction*C.MaxRangeM),C.Lidar.CollisionChannel,Query);
        auto& Result=Out[I]; Result=FSensorLidarRayResult();
        // A ray starting inside a closed collision has no entry surface (DART/Bullet semantics).
        Result.bHit=Blocked && !Hit.bStartPenetrating; Result.Fraction=Result.bHit?Hit.Time:0;
    }
    return true;
}

void ULidarSensorComponent::RebuildLidarPoints(FLidarMeasurement& M) const
{
    const int32 Count=Directions.Num(); M.PointsFrdM.SetNum(Count); M.Hits.SetNum(Count);
    M.PointStep=18; M.RowStep=M.HorizontalSamples*18; M.bIsDense=true;
    M.PointCloudData.SetNumUninitialized(Configuration.Lidar.bPublishPointCloud?Count*18:0);
    for(int32 I=0;I<Count;++I)
    {
        const double Range=M.RangesM[I]; M.Hits[I]=FMath::IsFinite(Range); M.bIsDense&=M.Hits[I];
        M.PointsFrdM[I]=M.Hits[I]?Directions[I]*Range:FVector::ZeroVector;
        if(!M.PointCloudData.IsEmpty())
        {
            // Scalar IEEE arithmetic avoids constructing an invalid Unreal FVector.
            const float Values[4]={float(Directions[I].X*Range),float(Directions[I].Y*Range),float(Directions[I].Z*Range),float(M.Intensities[I])};
            const uint16 Ring=I/M.HorizontalSamples; uint8* Data=M.PointCloudData.GetData()+I*18;
            FMemory::Memcpy(Data,Values,16); FMemory::Memcpy(Data+16,&Ring,2);
        }
    }
}

bool ULidarSensorComponent::BuildLidarMeasurement(const FSensorPhysicsState& S,const TArray<FSensorLidarRayResult>& Results,FLidarMeasurement& Out)
{
    if(!S.IsValid() || !PrepareRays() || Results.Num()!=Directions.Num())return false;
    for(const auto& R:Results)if(!FMath::IsFinite(R.Intensity) || !FMath::IsFinite(float(R.Intensity)))return false;
    const auto& C=Configuration; FLidarMeasurement M; M.bHasScanMetadata=true;
    M.TimeUs=S.TimeUs; M.FrameId=C.Lidar.FrameId.IsEmpty()?C.SensorId:C.Lidar.FrameId;
    M.PositionNedM=XoviumSensors::MountPosition(S,C); M.SensorFrdToNed=XoviumSensors::MountAttitude(S,C);
    M.HorizontalSamples=C.HorizontalSamples; M.VerticalSamples=C.VerticalSamples; M.MinRangeM=C.MinRangeM; M.MaxRangeM=C.MaxRangeM;
    M.HorizontalMinRad=C.HorizontalMinRad; M.HorizontalMaxRad=C.HorizontalMaxRad;
    M.VerticalMinRad=C.VerticalMinRad; M.VerticalMaxRad=C.VerticalMaxRad;
    M.HorizontalStepRad=C.HorizontalSamples>1?(C.HorizontalMaxRad-C.HorizontalMinRad)/(C.HorizontalSamples-1):0;
    M.VerticalStepRad=C.VerticalSamples>1?(C.VerticalMaxRad-C.VerticalMinRad)/(C.VerticalSamples-1):0;
    M.RangesM.SetNumUninitialized(Results.Num()); M.Intensities.SetNumUninitialized(Results.Num());
    constexpr double Inf=std::numeric_limits<double>::infinity();
    for(int32 I=0;I<Results.Num();++I)
    {
        const auto& R=Results[I]; double Range=Inf;
        if(R.bHit && FMath::IsFinite(R.Fraction))
        {
            Range=C.MinRangeM+R.Fraction*(C.MaxRangeM-C.MinRangeM);
            if(Range<C.MinRangeM)Range=-Inf; else if(Range>C.MaxRangeM)Range=Inf;
        }
        M.RangesM[I]=Range; M.Intensities[I]=R.Intensity;
    }
    RebuildLidarPoints(M); Out=MoveTemp(M); return true;
}

bool ULidarSensorComponent::ApplyLidarNoise(FLidarMeasurement& M)
{
    if(!PrepareRays() || !M.Validate() || !M.MatchesConfiguration(Configuration))return false;
    // Source uses one shared range stream, skips invalid returns, and supplies dt=0.
    for(double& Range:M.RangesM)if(FMath::IsFinite(Range))
        Range=FMath::Clamp(ApplyConfiguredNoise(TEXT("range"),Range,0,Configuration.NoiseStdDev)+Configuration.Bias,Configuration.MinRangeM,Configuration.MaxRangeM);
    RebuildLidarPoints(M); return true;
}

bool ULidarSensorComponent::ReadLidarPoint(const FLidarMeasurement& M,int32 H,int32 V,FVector& Point,double& Intensity)
{
    Point=FVector::ZeroVector; Intensity=0;
    if(H<0 || V<0 || H>=M.HorizontalSamples || V>=M.VerticalSamples)return false;
    const int64 Index=int64(V)*M.HorizontalSamples+H;
    if(Index>MAX_int32 || !M.Hits.IsValidIndex(Index) || !M.PointsFrdM.IsValidIndex(Index) || !M.Hits[Index] || M.PointsFrdM[Index].ContainsNaN())return false;
    Point=M.PointsFrdM[Index]; if(M.Intensities.IsValidIndex(Index))Intensity=M.Intensities[Index]; return true;
}

void ULidarSensorComponent::OnSampleSensor_Implementation(const FSensorPhysicsState& S)
{
    TArray<FSensorLidarRayResult> Results; FLidarMeasurement M;
    if(QueryLidarRays(S,Results) && BuildLidarMeasurement(S,Results,M) && ApplyLidarNoise(M)) PublishLidarMeasurement(MoveTemp(M));
    else SetDiagnostic(TEXT("CPU LiDAR could not produce a valid physics scan."));
}
