// Camera noise and format behavior adapted from gz-rendering 10.0.2.
// Copyright (C) 2019-2020 Open Source Robotics Foundation
// Licensed under Apache-2.0; see ThirdParty/NOTICE and ThirdParty/Gazebo-Apache-2.0.txt.
// UE adaptation: deterministic per-sensor frame offsets, immutable SI images,
// native scene capture and standard GBRG/GRBG labels.
#include "CameraSensorComponent.h"
#include "Components/SceneCaptureComponent2D.h"
#include "Engine/TextureRenderTarget2D.h"
#include "TextureResource.h"
#include "GameFramework/Actor.h"
#include "Engine/World.h"
#include "Misc/App.h"
#include "RHI.h"
#include "SensorGpuReadback.h"
#include "SensorCameraNoise.h"
#include "SensorCameraDistortion.h"
#include "SensorWorldSubsystem.h"
#include "Components/PrimitiveComponent.h"
#include "Engine/Texture2D.h"
#include "Materials/Material.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "MaterialShared.h"
#include <limits>
#include "RenderingThread.h"

namespace
{
struct FCameraPreparedResources : FSensorPreparedResources
{TSharedPtr<const XoviumSensors::FCameraDistortionMap> Map;};
}
bool UCameraSensorComponent::PrepareConfiguration(const FSimSensorConfiguration& C,TSharedPtr<FSensorPreparedResources>& Resources,FString& Error) const
{
    auto Prepared=MakeShared<FCameraPreparedResources>();
    if(C.Camera.Distortion.HasEffect())
    {
        if(DistortionMap&&DistortionMap->Matches(C.Camera.Distortion,C.ImageWidth,C.ImageHeight,C.HorizontalFovRad))Prepared->Map=DistortionMap;
        else
        {
            auto Map=MakeShared<XoviumSensors::FCameraDistortionMap>();
            if(!XoviumSensors::BuildCameraDistortionMap(C.Camera.Distortion,C.ImageWidth,C.ImageHeight,C.HorizontalFovRad,*Map,Error))return false;
            Prepared->Map=Map;
        }
    }
    Resources=Prepared;return true;
}
void UCameraSensorComponent::ApplyPreparedResources(TSharedPtr<FSensorPreparedResources> Resources)
{
    auto Map=Resources?StaticCastSharedPtr<FCameraPreparedResources>(Resources)->Map:nullptr;
    if(Map!=DistortionMap)
    {
        if(Capture&&DistortionInstance)Capture->PostProcessSettings.RemoveBlendable(DistortionInstance);
        DistortionInstance=nullptr;DistortionTexture=nullptr;DistortionMap=Map;
    }
}
bool UCameraSensorComponent::PrepareDistortion(USceneCaptureComponent2D* SceneCapture)
{
    if(!Configuration.Camera.Distortion.HasEffect())return true;
    if(!DistortionMap){SetDiagnostic(TEXT("Brown distortion map is unavailable; configure this camera through its sensor manager."));return false;}
    if(!DistortionMaterial)DistortionMaterial=LoadObject<UMaterialInterface>(nullptr,TEXT("/XoviumSensors/M_SensorBrownDistortion.M_SensorBrownDistortion"));
    if(!DistortionMaterial){SetDiagnostic(TEXT("Brown distortion material missing; repair Xovium sensor assets."));return false;}
    auto* Material=DistortionMaterial->GetMaterial();auto* Resource=Material->GetMaterialResource(GetWorld()->GetFeatureLevel());
    if(!Resource||!Resource->IsGameThreadShaderMapComplete())
    {
#if WITH_EDITOR
        static TSet<TWeakObjectPtr<UMaterial>> Requested;
        if(!Requested.Contains(Material)){Requested.Add(Material);Material->ForceRecompileForRendering();}
#endif
        SetDiagnostic(TEXT("Brown distortion material shaders are not ready; waiting for compilation."));return false;
    }
    if(!DistortionTexture)
    {
        const auto& Map=*DistortionMap;
        DistortionTexture=UTexture2D::CreateTransient(Map.Size,Map.Size,PF_G32R32F);
        if(!DistortionTexture){SetDiagnostic(TEXT("Cannot allocate Brown distortion map texture."));return false;}
        DistortionTexture->SRGB=false;DistortionTexture->Filter=TF_Bilinear;
        DistortionTexture->AddressX=TA_Wrap;DistortionTexture->AddressY=TA_Wrap;
        auto& Mip=DistortionTexture->GetPlatformData()->Mips[0];void* Data=Mip.BulkData.Lock(LOCK_READ_WRITE);
        FMemory::Memcpy(Data,Map.Coordinates.GetData(),Map.Coordinates.Num()*sizeof(FVector2f));Mip.BulkData.Unlock();DistortionTexture->UpdateResource();
        DistortionInstance=UMaterialInstanceDynamic::Create(DistortionMaterial,this);
        DistortionInstance->SetTextureParameterValue(TEXT("DistortionMap"),DistortionTexture);
        DistortionInstance->SetVectorParameterValue(TEXT("CropScale"),FLinearColor(Map.CropScale.X,Map.CropScale.Y,0,0));
    }
    // On-demand captures need a view state for post-process blendables.
    SceneCapture->bAlwaysPersistRenderingState=true;
    SceneCapture->bCameraCutThisFrame=true;
    SceneCapture->ShowFlags.SetEyeAdaptation(false);
    SceneCapture->ShowFlags.SetTemporalAA(false);
    SceneCapture->ShowFlags.SetMotionBlur(false);
    SceneCapture->PostProcessSettings.AddBlendable(DistortionInstance,1.f);SceneCapture->PostProcessBlendWeight=1.f;
    return true;
}

void UCameraSensorComponent::ConfigurationApplied()
{
    PendingImage.Reset();PendingColor.Reset();
    // Only rebuild GPU resources for capture-affecting edits. Noise, rate, seed,
    // name and mounting edits do not require another allocation.
    const bool Depth=Configuration.Kind==ESimSensorKind::DepthCamera||Configuration.Kind==ESimSensorKind::OpticalTactile||Configuration.Kind==ESimSensorKind::RgbdCamera;
    if (Capture && (Capture->CaptureSource!=(Depth?SCS_SceneDepth:SCS_FinalColorLDR)
        || Target->SizeX!=Configuration.ImageWidth || Target->SizeY!=Configuration.ImageHeight
)) ReleaseResources();
    if(ColorCapture&&Configuration.Kind!=ESimSensorKind::RgbdCamera&&Configuration.Kind!=ESimSensorKind::BoundingBoxCamera){ColorCapture->DestroyComponent();ColorCapture=nullptr;ColorTarget=nullptr;}
}
void UCameraSensorComponent::ReleaseResources()
{
    DistortionTexture=nullptr;DistortionInstance=nullptr;
    PendingImage.Reset();PendingColor.Reset();
    if (Capture) { Capture->DestroyComponent(); Capture = nullptr; }
    Target = nullptr;
    if(ColorCapture){ColorCapture->DestroyComponent();ColorCapture=nullptr;}ColorTarget=nullptr;
}
void UCameraSensorComponent::OnComponentDestroyed(bool Hierarchy)
{
    ReleaseResources(); Super::OnComponentDestroyed(Hierarchy);
}
bool UCameraSensorComponent::CaptureSnapshot(const FSensorPhysicsState& State,bool bDepth)
{return CaptureSnapshotTo(State,bDepth,Capture,Target);}
void UCameraSensorComponent::ApplyCameraVisibility(USceneCaptureComponent2D* SceneCapture) const
{
    const uint32 Mask=uint32(Configuration.Camera.VisibilityMask);
    SceneCapture->HiddenComponents.Reset();SceneCapture->ShowOnlyComponents.Reset();SceneCapture->ShowOnlyActors.Reset();
    // Empty show-only mode excludes even unregistered primitives for mask zero.
    // Nonzero masks need only examine explicitly authored surface exceptions;
    // ordinary unregistered primitives have all bits set.
    SceneCapture->PrimitiveRenderMode=Mask?ESceneCapturePrimitiveRenderMode::PRM_RenderScenePrimitives:ESceneCapturePrimitiveRenderMode::PRM_UseShowOnlyList;
    if(!Mask)return;
    if(auto* World=GetWorld())if(auto* Bus=World->GetSubsystem<USensorWorldSubsystem>())
        for(const auto& Surface:Bus->GetLidarSurfaceSnapshot())
            if(Surface.Actor.IsValid()&&Surface.Configuration.bEnabled&&!(Mask&uint32(Surface.Configuration.VisibilityMask)))
                for(const auto& Component:Surface.Components)if(Component.IsValid())SceneCapture->HiddenComponents.Add(Component);
}
bool UCameraSensorComponent::CaptureSnapshotTo(const FSensorPhysicsState& State,bool bDepth,TObjectPtr<USceneCaptureComponent2D>& Capture,TObjectPtr<UTextureRenderTarget2D>& Target,bool bCaptureNow)
{
    if (!FApp::CanEverRender() || GUsingNullRHI || !GetWorld() || !GetWorld()->Scene)
    { SetDiagnostic(TEXT("Image capture unavailable with null RHI/headless; use a rendered or offscreen GPU session.")); return false; }
    const auto& C = Configuration;
    if (!Capture)
    {
        Target = NewObject<UTextureRenderTarget2D>(this);
        Target->RenderTargetFormat = bDepth ? RTF_R32f : RTF_RGBA8;
        Target->ClearColor = FLinearColor::Black; Target->InitAutoFormat(C.ImageWidth, C.ImageHeight);
        Capture = NewObject<USceneCaptureComponent2D>(GetOwner());
        Capture->SetupAttachment(this); Capture->bCaptureEveryFrame = false; Capture->bCaptureOnMovement = false;
        Capture->PrimaryComponentTick.bCanEverTick = false;
        Capture->TextureTarget = Target;
        Capture->CaptureSource = bDepth ? SCS_SceneDepth : SCS_FinalColorLDR;
        Capture->FOVAngle = FMath::RadiansToDegrees(C.HorizontalFovRad);
        Capture->bOverride_CustomNearClippingPlane = true; Capture->CustomNearClippingPlane = C.MinRangeM * 100;
        Capture->MaxViewDistanceOverride = C.MaxRangeM * 100;

        Capture->RegisterComponent();
    }
    Capture->FOVAngle=FMath::RadiansToDegrees(C.HorizontalFovRad);Capture->MaxViewDistanceOverride=C.MaxRangeM*100;
    Capture->HiddenActors.Reset();if(C.Camera.bHideOwner)Capture->HiddenActors.Add(GetOwner());
    ApplyCameraVisibility(Capture);
    // Ogre2 depth renders to 90% of near range before classifying too-close
    // surfaces. Objects wholly before that renderer plane remain clipped.
    Capture->CustomNearClippingPlane=CaptureNearRangeM(bDepth)*100;
    const auto K=C.Camera.EffectiveIntrinsics(C.ImageWidth,C.ImageHeight,C.HorizontalFovRad);
    Capture->bUseCustomProjectionMatrix=true;
    FMatrix Projection=FMatrix::Identity;
    Projection.M[0][0]=2*K.Fx/C.ImageWidth;Projection.M[0][1]=0;Projection.M[0][2]=0;Projection.M[0][3]=0;
    Projection.M[1][0]=-2*K.Skew/C.ImageWidth;Projection.M[1][1]=2*K.Fy/C.ImageHeight;Projection.M[1][2]=0;Projection.M[1][3]=0;
    const double Near=Capture->CustomNearClippingPlane,Far=C.MaxRangeM*100;
    Projection.M[2][0]=2*K.Cx/C.ImageWidth-1;Projection.M[2][1]=1-2*K.Cy/C.ImageHeight;Projection.M[2][2]=Near/(Near-Far);Projection.M[2][3]=1;
    Projection.M[3][0]=0;Projection.M[3][1]=0;Projection.M[3][2]=-Far*Near/(Near-Far);Projection.M[3][3]=0;
    Capture->CustomProjectionMatrix=Projection;
    // Explicit snapshot pose avoids scene-component interpolation changing the measurement mount.
    const auto Q = XoviumSensors::MountAttitude(State, C);
    Capture->SetWorldLocationAndRotation(XoviumSensors::NedToUnreal(XoviumSensors::MountPosition(State, C)), FQuat(-Q.X, -Q.Y, Q.Z, Q.W));
    const auto OriginalFlags=Capture->ShowFlags;const bool OriginalPersistence=Capture->bAlwaysPersistRenderingState;
    if(!bDepth&&C.Kind==ESimSensorKind::Camera&&!PrepareDistortion(Capture))return false;
    if(bCaptureNow)Capture->CaptureScene();
    // The queued view owns its settings. Restore the component so disabling
    // the pass returns to the ordinary no-history capture path on its next use.
    Capture->ShowFlags=OriginalFlags;Capture->bAlwaysPersistRenderingState=OriginalPersistence;
    return true;
}

void UCameraSensorComponent::SensorReset(){PendingImage.Reset();PendingColor.Reset();SkippedCaptures=0;}
void UCameraSensorComponent::PreparePhysicsState(const FSensorPhysicsState&){PollSensorReadback(PendingImage);PollSensorReadback(PendingColor);}
void UCameraSensorComponent::DeliverPendingCapture(const FSensorPhysicsState& State)
{
    const bool Rgbd=Configuration.Kind==ESimSensorKind::RgbdCamera;
    if(PendingImage)
    {
        if(!PendingImage->Ready.load(std::memory_order_acquire)||(PendingColor&&!PendingColor->Ready.load(std::memory_order_acquire)))
        {if(!Configuration.Camera.bTriggered)++SkippedCaptures;SetDiagnostic(Configuration.Camera.bTriggered?TEXT("GPU readback pending; awaiting capture delivery."):TEXT("Camera GPU readback pending; capture skipped (bounded one-frame queue)."));return;}
        auto Frame=MoveTemp(PendingImage);auto Colors=MoveTemp(PendingColor);
        if(Frame->bSuccess&&(!Rgbd||(Colors&&Colors->bSuccess)))
        {
            auto PoseImage=[&](FImageMeasurement& M,UTextureRenderTarget2D* Texture){M.Texture=Texture;M.CapturePositionNedM=XoviumSensors::MountPosition(PendingState,Configuration);M.CaptureFrdToNed=XoviumSensors::MountAttitude(PendingState,Configuration);M.SkippedCaptures=SkippedCaptures;};
            auto PoseCloud=[&](FOrganizedPointCloudMeasurement& M){M.CapturePositionNedM=XoviumSensors::MountPosition(PendingState,Configuration);M.CaptureFrdToNed=XoviumSensors::MountAttitude(PendingState,Configuration);};
            if(Rgbd)
            {
                FRgbdMeasurement M;if(BuildRgbdFrame(Colors->Colors,Frame->DepthM,Frame->TimeUs,M)){PoseImage(M.Color,ColorTarget);PoseImage(M.Depth,Target);if(M.bHasPointCloud)PoseCloud(M.PointCloud);PublishRgbdMeasurement(MoveTemp(M));}
            }
            else if(Frame->bDepth&&Configuration.Camera.bPublishPointCloud)
            {
                FImageMeasurement M;FOrganizedPointCloudMeasurement Cloud;if(BuildDepthImageAndCloud(Frame->DepthM,Frame->TimeUs,M,Cloud)){PoseImage(M,Target);PoseCloud(Cloud);PublishDepthFrame(MoveTemp(M),MoveTemp(Cloud));}
            }
            else
            {
                FImageMeasurement M;const bool Built=Frame->bDepth?BuildDepthImage(Frame->DepthM,Frame->TimeUs,M):BuildColorImage(Frame->Colors,Frame->TimeUs,M);
                if(Built){PoseImage(M,Target);PublishImageMeasurement(MoveTemp(M));}
            }
        }
        else SetDiagnostic(TEXT("Camera GPU image readback failed."));
    }
}
void UCameraSensorComponent::OnSampleSensor_Implementation(const FSensorPhysicsState& State)
{
    DeliverPendingCapture(State);
    if(HasPendingCapture())return;
    const bool Rgbd=Configuration.Kind==ESimSensorKind::RgbdCamera;
    if(!CanContinueSampling())return;
    const bool Depth=Configuration.Kind!=ESimSensorKind::Camera;
    if(!CaptureSnapshot(State,Depth))return;
    if(Rgbd&&!CaptureSnapshotTo(State,false,ColorCapture,ColorTarget))return;
    auto* Resource=Target->GameThread_GetRenderTargetResource();if(!Resource){SetDiagnostic(TEXT("Camera render target unavailable."));return;}
    PendingState=State;PendingImage=StartSensorReadback(Resource,Configuration.ImageWidth,Configuration.ImageHeight,State.TimeUs,Depth);
    if(Rgbd)PendingColor=StartSensorReadback(ColorTarget->GameThread_GetRenderTargetResource(),Configuration.ImageWidth,Configuration.ImageHeight,State.TimeUs,false);
}
FCameraCalibration UCameraSensorComponent::GetCameraCalibration() const
{
    const auto& C=Configuration;FCameraCalibration K;K.Effective=C.Camera.EffectiveIntrinsics(C.ImageWidth,C.ImageHeight,C.HorizontalFovRad);
    // Gazebo derives default intrinsics before applying a projection override.
    auto IntrinsicsOnly=C.Camera;IntrinsicsOnly.bCustomProjection=false;
    K.Intrinsics=IntrinsicsOnly.EffectiveIntrinsics(C.ImageWidth,C.ImageHeight,C.HorizontalFovRad);
    K.Projection=K.Effective;K.Projection.Skew=0;K.ProjectionTx=C.Camera.bCustomProjection?C.Camera.ProjectionTx:0;K.ProjectionTy=C.Camera.bCustomProjection?C.Camera.ProjectionTy:0;
    K.OpticalFrameId=C.Camera.OpticalFrameId.IsEmpty()?C.SensorId+TEXT("_optical"):C.Camera.OpticalFrameId;K.Distortion=C.Camera.Distortion;K.VisibilityMask=C.Camera.VisibilityMask;return K;
}
FVector UCameraSensorComponent::PixelRayFrd(double X,double Y) const
{
    if(Configuration.Camera.Distortion.HasEffect())
    {
        if(!DistortionMap||!FMath::IsFinite(X)||!FMath::IsFinite(Y))return FVector::ZeroVector;
        const auto Uv=DistortionMap->SourceUv(FVector2D(X/Configuration.ImageWidth,Y/Configuration.ImageHeight));
        X=Uv.X*Configuration.ImageWidth;Y=Uv.Y*Configuration.ImageHeight;
    }
    return XoviumSensors::CameraRayFrd(GetCameraCalibration().Effective,X,Y);
}
void UCameraSensorComponent::InitializeImage(int64 Time,ECameraPixelFormat Format,FImageMeasurement& M) const
{
    M=FImageMeasurement();M.TimeUs=Time;M.Width=Configuration.ImageWidth;M.Height=Configuration.ImageHeight;M.bDepth=Format==ECameraPixelFormat::Depth32f;M.PixelFormat=Format;M.Calibration=GetCameraCalibration();
    M.RowStrideBytes=M.Width*XoviumSensors::CameraBytesPerPixel(Format);M.Pixels.SetNumUninitialized(M.RowStrideBytes*M.Height);
}
bool UCameraSensorComponent::BuildColorImage(const TArray<FColor>& Colors,int64 Time,FImageMeasurement& M)
{return EncodeColorImage(Colors,Time,M,true);}
bool UCameraSensorComponent::EncodeColorImage(const TArray<FColor>& Colors,int64 Time,FImageMeasurement& M,bool ApplyNoise)
{
    const auto& C=Configuration;FString Error;const int64 N=int64(C.ImageWidth)*C.ImageHeight;
    if(C.ImageWidth<1||C.ImageHeight<1||N>8388608||Colors.Num()!=N||Time<0||!C.Camera.Validate(Error))return false;
    InitializeImage(Time,C.Camera.ColorFormat,M);
    const bool NoiseEnabled=ApplyNoise&&(C.Camera.NoiseMean!=0||C.Camera.NoiseStdDev!=0);
    const bool Mono=C.Camera.ColorFormat==ECameraPixelFormat::Mono8||C.Camera.ColorFormat==ECameraPixelFormat::Mono16;
    // Actual Ogre2 supplies three uniform offsets per image, not per pixel.
    const float OffsetX=NoiseEnabled?Random.GetFraction():0,OffsetY=NoiseEnabled?Random.GetFraction():0,OffsetZ=NoiseEnabled?Random.GetFraction():0;
    for(int32 I=0;I<N;++I)
    {
        const int32 X=I%C.ImageWidth,Y=I/C.ImageWidth;
        FColor Pixel=Colors[I];FLinearColor Linear;
        if(NoiseEnabled||Mono)Linear=FLinearColor::FromSRGBColor(Pixel);
        if(NoiseEnabled)
        {
            // Ogre2 RGB shader: one Gaussian value per pixel, shared channels,
            // signed abs(z)^2.1 perturbation in linear-light before sRGB encoding.
            const float PixelU=(X+.5f)/C.ImageWidth,PixelV=(Y+.5f)/C.ImageHeight;
            const float Noise=SensorCameraImageNoise(PixelU,PixelV,FVector3f(OffsetX,OffsetY,OffsetZ),C.Camera.NoiseMean,C.Camera.NoiseStdDev);
            Linear.R=FMath::Clamp(Linear.R+Noise,0.f,1.f);Linear.G=FMath::Clamp(Linear.G+Noise,0.f,1.f);Linear.B=FMath::Clamp(Linear.B+Noise,0.f,1.f);Pixel=Linear.ToFColorSRGB();
        }
        switch(C.Camera.ColorFormat)
        {
            case ECameraPixelFormat::Rgb8:M.Pixels[3*I]=Pixel.R;M.Pixels[3*I+1]=Pixel.G;M.Pixels[3*I+2]=Pixel.B;break;
            // Ogre2 maps L8/L16 to single-channel red, not weighted luminance.
            case ECameraPixelFormat::Mono8:M.Pixels[I]=FMath::RoundToInt(Linear.R*255);break;
            case ECameraPixelFormat::Mono16:{const uint16 V=FMath::RoundToInt(Linear.R*65535);M.Pixels[I*2]=V&255;M.Pixels[I*2+1]=V>>8;break;}
            default:
            {
                // RGB->Bayer layout from Gazebo's convertRGBToBayer.
                const bool OddX=X&1,OddY=Y&1;bool Red=false,Blue=false;
                if(C.Camera.ColorFormat==ECameraPixelFormat::BayerRggb8){Red=!OddX&&!OddY;Blue=OddX&&OddY;}
                if(C.Camera.ColorFormat==ECameraPixelFormat::BayerBggr8){Blue=!OddX&&!OddY;Red=OddX&&OddY;}
                if(C.Camera.ColorFormat==ECameraPixelFormat::BayerGbrg8){Blue=OddX&&!OddY;Red=!OddX&&OddY;}
                if(C.Camera.ColorFormat==ECameraPixelFormat::BayerGrbg8){Red=OddX&&!OddY;Blue=!OddX&&OddY;}
                M.Pixels[I]=Red?Pixel.R:Blue?Pixel.B:Pixel.G;break;
            }
        }
    }
    return true;
}
bool UCameraSensorComponent::BuildDepthImage(const TArray<float>& Values,int64 Time,FImageMeasurement& Image)
{return ProcessDepthFrame(Values,nullptr,Time,Image,nullptr,nullptr);}
bool UCameraSensorComponent::BuildDepthImageAndCloud(const TArray<float>& Values,int64 Time,FImageMeasurement& Image,FOrganizedPointCloudMeasurement& Cloud)
{return ProcessDepthFrame(Values,nullptr,Time,Image,&Cloud,nullptr);}
bool UCameraSensorComponent::BuildRgbdFrame(const TArray<FColor>& Colors,const TArray<float>& Values,int64 Time,FRgbdMeasurement& M)
{
    M=FRgbdMeasurement();M.bHasPointCloud=Configuration.Camera.bPublishPointCloud;M.TimeUs=Time;
    return ProcessDepthFrame(Values,&Colors,Time,M.Depth,M.bHasPointCloud?&M.PointCloud:nullptr,&M.Color);
}
bool UCameraSensorComponent::ProcessDepthFrame(const TArray<float>& Values,const TArray<FColor>* Colors,int64 Time,FImageMeasurement& M,FOrganizedPointCloudMeasurement* Cloud,FImageMeasurement* Color)
{
    const auto& C=Configuration;FString Error;const int64 N=int64(C.ImageWidth)*C.ImageHeight;
    if(C.ImageWidth<1||C.ImageHeight<1||N>8388608||Values.Num()!=N||Time<0||!C.Camera.Validate(Error)||(Colors&&(Colors->Num()!=N||!Color||C.Camera.ColorFormat!=ECameraPixelFormat::Rgb8)))return false;
    InitializeImage(Time,ECameraPixelFormat::Depth32f,M);if(Color)InitializeImage(Time,ECameraPixelFormat::Rgb8,*Color);
    if(Cloud){*Cloud=FOrganizedPointCloudMeasurement();Cloud->Width=M.Width;Cloud->Height=M.Height;Cloud->RowStrideBytes=M.Width*16;Cloud->Data.SetNumUninitialized(N*16);Cloud->TimeUs=Time;Cloud->Calibration=M.Calibration;Cloud->bIsDense=true;}
    const auto K=M.Calibration.Effective;const bool NoiseEnabled=C.Camera.NoiseMean!=0||C.Camera.NoiseStdDev!=0;
    const float OffsetX=NoiseEnabled?Random.GetFraction():0,OffsetY=NoiseEnabled?Random.GetFraction():0,OffsetZ=NoiseEnabled?Random.GetFraction():0;
    const FColor Background(FMath::RoundToInt(C.Camera.RangeBackgroundSrgb.X*255),FMath::RoundToInt(C.Camera.RangeBackgroundSrgb.Y*255),FMath::RoundToInt(C.Camera.RangeBackgroundSrgb.Z*255),255);
    float MaxDepth=0;
    for(int32 I=0;I<N;++I)
    {
        const int32 X=I%C.ImageWidth,Y=I/C.ImageWidth;float D=Values[I];FVector Point=XoviumSensors::CameraRayFrd(K,X+.5,Y+.5)*D;
        FColor Pixel=Colors?(*Colors)[I]:FColor::Black;
        if(FMath::IsFinite(D))
        {
            if(Point.Size()>C.MaxRangeM-1.e-6)D=std::numeric_limits<float>::infinity();
            else if(D<C.MinRangeM+1.e-6)D=-std::numeric_limits<float>::infinity();
        }
        if(!FMath::IsFinite(D)){Point=FVector(D,-D,-D);Pixel=Background;}
        // Same additive Gaussian perturbs all upstream FLU xyz coordinates and
        // encoded RGB. Preserve observed post-noise out-of-range main depths.
        if(NoiseEnabled)
        {
            const float Ux=(X+.5f)/C.ImageWidth,Uy=(Y+.5f)/C.ImageHeight;
            const float U=FMath::Clamp(SensorCameraShaderRandom(Ux+OffsetX,Uy+OffsetX),.001f,1.f),V=FMath::Clamp(SensorCameraShaderRandom(Ux+OffsetY,Uy+OffsetY),.001f,1.f),R=FMath::Clamp(SensorCameraShaderRandom(Ux+OffsetZ,Uy+OffsetZ),.001f,1.f);
            const float Gaussian=FMath::Sqrt(-2.f*FMath::Loge(U))*(R<.5f?FMath::Sin(2.f*PI*V):FMath::Cos(2.f*PI*V));
            const double Noise=C.Camera.NoiseMean+C.Camera.NoiseStdDev*Gaussian;D+=Noise;Point+=FVector(Noise,-Noise,-Noise);
            if(Colors){const double Delta=FMath::Sign(Noise)*FMath::Pow(FMath::Abs(Noise),2.1);auto Noisy=[&](uint8 Value){return uint8(FMath::Clamp(FMath::FloorToInt((Value/255.+Delta)*255),0,255));};Pixel=FColor(Noisy(Pixel.R),Noisy(Pixel.G),Noisy(Pixel.B),255);}
        }
        if(Colors)
        {
            if(C.Camera.bOverrideDepthFar&&D>C.Camera.DepthFarM)D=std::numeric_limits<float>::infinity();
            if(C.Camera.bOverrideDepthNear&&D<C.Camera.DepthNearM)D=-std::numeric_limits<float>::infinity();
            if(!FMath::IsFinite(D))Point=FVector(D,-D,-D);
        }
        FMemory::Memcpy(M.Pixels.GetData()+I*4,&D,4);if(FMath::IsFinite(D))MaxDepth=FMath::Max(MaxDepth,D);
        if(Color){Color->Pixels[3*I]=Pixel.R;Color->Pixels[3*I+1]=Pixel.G;Color->Pixels[3*I+2]=Pixel.B;}
        if(Cloud){uint8* P=Cloud->Data.GetData()+I*16;float XYZ[]{float(Point.X),float(Point.Y),float(Point.Z)};FMemory::Memcpy(P,XYZ,12);P[12]=Pixel.B;P[13]=Pixel.G;P[14]=Pixel.R;P[15]=0;Cloud->bIsDense=Cloud->bIsDense&&!Point.ContainsNaN();}
    }
    // DepthCameraSensor colors its cloud from the completed depth image using
    // per-frame inverse grayscale. It does not use the rendered RGB scene.
    if(Cloud&&!Colors)for(int32 I=0;I<N;++I){float D;FMemory::Memcpy(&D,M.Pixels.GetData()+I*4,4);const uint8 Gray=MaxDepth>0&&FMath::IsFinite(D)?uint8(FMath::Clamp(FMath::FloorToInt(255-D*(255./MaxDepth)),0,255)):0;uint8* P=Cloud->Data.GetData()+I*16;P[12]=P[13]=P[14]=Gray;}
    return true;
}
bool UCameraSensorComponent::ReadPixel(int32 X,int32 Y,FLinearColor& Color,double& DepthMetres)
{
    Color=FLinearColor::Black;DepthMetres=0;const auto& Status=GetNativeSensorStatus();const auto& M=Configuration.Kind==ESimSensorKind::RgbdCamera?Status.LastRgbd.Depth:Status.LastImage;
    if(X<0||Y<0||X>=M.Width||Y>=M.Height||M.Pixels.IsEmpty())return false;
    const int32 I=Y*M.Width+X;
    if(M.bDepth){float D;FMemory::Memcpy(&D,M.Pixels.GetData()+I*4,4);DepthMetres=D;Color=FLinearColor(D,0,0,1);return FMath::IsFinite(D);}
    if(M.PixelFormat==ECameraPixelFormat::Rgb8)Color=FLinearColor(M.Pixels[I*3]/255.f,M.Pixels[I*3+1]/255.f,M.Pixels[I*3+2]/255.f,1);
    else{const float V=M.PixelFormat==ECameraPixelFormat::Mono16?(M.Pixels[I*2]+256*M.Pixels[I*2+1])/65535.f:M.Pixels[I]/255.f;Color=FLinearColor(V,V,V,1);}
    return true;
}

bool UCameraSensorComponent::PrepareTriggeredCapture(const FSensorPhysicsState& State)
{
    // Null RHI is a permanent capture failure, not an indefinitely queued request.
    if(GUsingNullRHI||!FApp::CanEverRender())return true;
    const auto K=Configuration.Kind;
    if(K==ESimSensorKind::SegmentationCamera||K==ESimSensorKind::BoundingBoxCamera||K==ESimSensorKind::ThermalCamera)
        return PrepareLabelCapture(State);
    return true;
}
