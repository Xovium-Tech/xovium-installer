// Surface-slope estimator adapted from Gazebo OpticalTactilePlugin.cc.
// Copyright (C) 2020 Open Source Robotics Foundation
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy at http://www.apache.org/licenses/LICENSE-2.0
// Unless required by applicable law or agreed to in writing, software distributed
// under the License is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
// CONDITIONS OF ANY KIND, either express or implied. See the License for the
// specific language governing permissions and limitations under the License.
// UE changes: native asynchronous GPU depth, FRD output, finite mask and noise.
#include "OpticalTactileSensorComponent.h"
#include "Engine/TextureRenderTarget2D.h"
#include "TextureResource.h"
#include "SensorGpuReadback.h"
#include "RenderingThread.h"
#include <atomic>
#include <limits>

void UOpticalTactileSensorComponent::ConfigurationApplied()
{
    // Discard frames captured with old configuration; preserve RNG continuity.
    Pending.Reset();Super::ConfigurationApplied();
}
void UOpticalTactileSensorComponent::SensorReset(){Pending.Reset();SkippedCaptures=0;}
void UOpticalTactileSensorComponent::ReleaseResources(){Pending.Reset();Super::ReleaseResources();}
void UOpticalTactileSensorComponent::PreparePhysicsState(const FSensorPhysicsState&){PollSensorReadback(Pending);}
void UOpticalTactileSensorComponent::OnSampleSensor_Implementation(const FSensorPhysicsState& State)
{
    if(Pending)
    {
        if(!Pending->Ready.load(std::memory_order_acquire))
        {++SkippedCaptures;SetDiagnostic(TEXT("Optical tactile GPU readback pending; capture skipped (bounded one-frame queue)."));return;}
        auto Complete=MoveTemp(Pending);
        if(Complete->bSuccess)
        {
            TArray<double> Depth;Depth.Reserve(Complete->DepthM.Num());for(float Value:Complete->DepthM)Depth.Add(Value);
            ApplyTactileDepthNoise(Depth);TArray<FVector> Points;FOpticalTactileMeasurement M;
            if(ReconstructDepthPoints(Depth,Points)&&CalculateOpticalTactile(Points,Complete->TimeUs,M))
            {M.SkippedCaptures=SkippedCaptures;PublishOpticalTactileMeasurement(M);}
        }
        else SetDiagnostic(TEXT("Optical tactile R32F GPU readback failed."));
    }
    if(!CaptureSnapshot(State,true))return;
    auto* Resource=Target->GameThread_GetRenderTargetResource();
    if(!Resource){SetDiagnostic(TEXT("Optical tactile render target unavailable."));return;}
    Pending=StartSensorReadback(Resource,Configuration.ImageWidth,Configuration.ImageHeight,State.TimeUs,true);
}
void UOpticalTactileSensorComponent::ApplyTactileDepthNoise(TArray<double>& DepthM)
{
    if(Configuration.OpticalTactile.DepthNoiseStdDevM==0)return;
    for(auto& D:DepthM)if(FMath::IsFinite(D)&&D>=Configuration.MinRangeM&&D<=Configuration.MaxRangeM)
        D+=GaussianNoise(Configuration.OpticalTactile.DepthNoiseStdDevM);
}
bool UOpticalTactileSensorComponent::ReconstructDepthPoints(const TArray<double>& Depth,TArray<FVector>& Points) const
{
    Points.Reset();const auto& C=Configuration;const int64 N=int64(C.ImageWidth)*C.ImageHeight;
    if(C.ImageWidth<3||C.ImageHeight<3||N>1048576||Depth.Num()!=N)return false;
    const auto K=C.Camera.EffectiveIntrinsics(C.ImageWidth,C.ImageHeight,C.HorizontalFovRad);
    if(!K.Validate())return false;
    Points.SetNumUninitialized(N);
    for(int32 Y=0;Y<C.ImageHeight;++Y)for(int32 X=0;X<C.ImageWidth;++X)
    {
        const int32 I=Y*C.ImageWidth+X;const double D=Depth[I];
        Points[I]=FMath::IsFinite(D)&&D>=C.MinRangeM&&D<=C.MaxRangeM
            ?D*XoviumSensors::CameraRayFrd(K,X+.5,Y+.5)
            :FVector(std::numeric_limits<double>::infinity());
    }
    return true;
}
bool UOpticalTactileSensorComponent::CalculateOpticalTactile(const TArray<FVector>& Points,int64 Time,FOpticalTactileMeasurement& M) const
{
    M=FOpticalTactileMeasurement();const auto& C=Configuration;const auto& T=C.OpticalTactile;const int64 N=int64(C.ImageWidth)*C.ImageHeight;
    FString Error;
    if(C.ImageWidth<3||C.ImageHeight<3||N>1048576||Points.Num()!=N||Time<0||!T.Validate(Error))return false;
    M.TimeUs=Time;M.Width=C.ImageWidth;M.Height=C.ImageHeight;M.NormalsFrd.Init(FVector::ZeroVector,N);M.PointsFrdM.Init(FVector::ZeroVector,N);M.ValidPixels.Init(0,N);
    const auto Inside=[&T](const FVector& P){return !P.ContainsNaN()&&P.X>=T.CameraOffsetM-T.ExtendedSensingM
        &&P.X<=T.CameraOffsetM+T.SensorSizeM.X+T.ExtendedSensingM
        &&FMath::Abs(P.Y)<=.5*T.SensorSizeM.Y+T.ExtendedSensingM&&FMath::Abs(P.Z)<=.5*T.SensorSizeM.Z+T.ExtendedSensingM;};
    // Equivalent to OpticalTactilePlugin::ComputeNormalForces after FLU->FRD.
    // Use its two central depth slopes, not a different cross-product estimator.
    for(int32 Y=1;Y<C.ImageHeight-1;Y+=T.PixelStride)for(int32 X=1;X<C.ImageWidth-1;X+=T.PixelStride)
    {
        const int32 I=Y*C.ImageWidth+X;const auto& R=Points[I+1];const auto& L=Points[I-1];const auto& D=Points[I+C.ImageWidth];const auto& U=Points[I-C.ImageWidth];
        if(!Inside(Points[I])||!Inside(R)||!Inside(L)||!Inside(D)||!Inside(U))continue;
        const double Dy=FMath::Abs(R.Y-L.Y),Dz=FMath::Abs(D.Z-U.Z);if(Dy<1.e-12||Dz<1.e-12)continue;
        const FVector Normal=FVector(-1,(R.X-L.X)/Dy,(D.X-U.X)/Dz).GetSafeNormal();
        if(Normal.ContainsNaN()||Normal.IsZero())continue;
        M.NormalsFrd[I]=Normal;M.PointsFrdM[I]=Points[I];M.ValidPixels[I]=1;++M.ValidPixelCount;
    }
    return true;
}
