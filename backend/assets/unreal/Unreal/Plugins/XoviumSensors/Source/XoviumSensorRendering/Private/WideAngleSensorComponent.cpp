// Lens mapping follows gz-rendering 10.0.2 (OSRF 2021-2022, Apache-2.0).
// Native implementation: bounded six-view GPU snapshots and FRD calibrated stitching.
#include "WideAngleSensorComponent.h"
#include "SensorGpuReadback.h"
#include "SensorCameraNoise.h"
#include "Components/SceneCaptureComponent2D.h"
#include "Engine/TextureRenderTarget2D.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Misc/App.h"
#include "RHI.h"
struct FSensorWideCapture
{FSensorGpuFramePtr Faces[6];FSensorPhysicsState State;};
struct FSensorWideLookup
{
    struct FTap{int32 Face=0,Index=0;float Weight=0;};
    struct FPixel{FTap Taps[4];float Fade=0;};
    FWideAngleCalibration Calibration;TArray<FPixel> Pixels;
    explicit FSensorWideLookup(const FWideAngleCalibration& K):Calibration(K)
    {
        const int32 N=K.Lens.EnvironmentSize;Pixels.SetNum(K.Width*K.Height);
        for(int32 Y=0;Y<K.Height;++Y)for(int32 X=0;X<K.Width;++X)
        {
            FVector Ray;double Fade;if(!K.PixelRay(X+.5,Y+.5,Ray,Fade))continue;auto& P=Pixels[Y*K.Width+X];P.Fade=Fade;
            FVector2D UV;const int32 Face=XoviumSensors::WideAngleCubeFace(Ray,UV);const double U=UV.X*N-.5,V=UV.Y*N-.5;const int32 X0=FMath::FloorToInt(U),Y0=FMath::FloorToInt(V);const double Dx=U-X0,Dy=V-Y0;
            for(int32 I=0;I<4;++I)
            {
                int32 SX=X0+(I&1),SY=Y0+(I>>1);auto& T=P.Taps[I];T.Face=Face;T.Weight=(I&1?Dx:1-Dx)*(I>>1?Dy:1-Dy);
                if(SX<0||SY<0||SX>=N||SY>=N)
                {
                    FVector F,R,D;XoviumSensors::WideAngleFaceAxes(Face,F,R,D);const auto Other=F+R*(2.*(SX+.5)/N-1)+D*(2.*(SY+.5)/N-1);T.Face=XoviumSensors::WideAngleCubeFace(Other,UV);SX=FMath::FloorToInt(UV.X*N);SY=FMath::FloorToInt(UV.Y*N);
                }
                T.Index=FMath::Clamp(SY,0,N-1)*N+FMath::Clamp(SX,0,N-1);
            }
        }
    }
};
FCameraCalibration UWideAngleSensorComponent::GetCameraCalibration() const
{
    const auto& C=Configuration;FCameraCalibration K;K.bWideAngle=true;K.Lens.Lens=C.WideAngle;K.Lens.Width=C.ImageWidth;K.Lens.Height=C.ImageHeight;K.Lens.HorizontalFovRad=C.HorizontalFovRad;
    // Gazebo's wide sensor publishes SDF default pinhole metadata without deriving K.
    K.Intrinsics={277,277,160,120,0};K.Projection=K.Intrinsics;
    if(C.Camera.bCustomIntrinsics){K.Intrinsics=C.Camera.Intrinsics;K.Intrinsics.Skew=0;}
    if(C.Camera.bCustomProjection)K.Projection=C.Camera.Projection;
    K.Effective=K.Intrinsics;K.ProjectionTx=C.Camera.ProjectionTx;K.ProjectionTy=C.Camera.ProjectionTy;K.OpticalFrameId=C.Camera.OpticalFrameId.IsEmpty()?C.SensorId+TEXT("_optical"):C.Camera.OpticalFrameId;K.Distortion=C.Camera.Distortion;K.VisibilityMask=C.Camera.VisibilityMask;return K;
}
bool UWideAngleSensorComponent::GetLensRay(double X,double Y,FVector& Ray,double& Weight) const{return GetCameraCalibration().Lens.PixelRay(X,Y,Ray,Weight);}
FVector UWideAngleSensorComponent::PixelRayFrd(double X,double Y) const{FVector Ray;double W;return GetLensRay(X,Y,Ray,W)?Ray:FVector::ZeroVector;}
bool UWideAngleSensorComponent::ProjectDirection(FVector D,FVector2D& P,double& R) const{return GetCameraCalibration().Lens.Project(D,P,R);}
void UWideAngleSensorComponent::SensorReset(){PendingWide.Reset();SkippedWide=0;Super::SensorReset();}
void UWideAngleSensorComponent::ConfigurationApplied()
{
    PendingWide.Reset();const auto K=GetCameraCalibration().Lens;
    if(Lookup&&(Lookup->Calibration.Width!=K.Width||Lookup->Calibration.Height!=K.Height||Lookup->Calibration.HorizontalFovRad!=K.HorizontalFovRad||!Lookup->Calibration.Lens.SameProjection(K.Lens)))Lookup.Reset();
    if(!FaceTargets.IsEmpty()&&FaceTargets[0]->SizeX!=Configuration.WideAngle.EnvironmentSize)ReleaseResources();
    Super::ConfigurationApplied();
}
void UWideAngleSensorComponent::ReleaseResources(){PendingWide.Reset();Lookup.Reset();for(const auto& C:FaceCaptures)if(C)C->DestroyComponent();FaceCaptures.Reset();FaceTargets.Reset();Super::ReleaseResources();}
void UWideAngleSensorComponent::PreparePhysicsState(const FSensorPhysicsState&){if(PendingWide)for(const auto& F:PendingWide->Faces)PollSensorReadback(F);}
bool UWideAngleSensorComponent::BuildWideAngleFrame(const TArray<FWideAngleFaceImage>& Faces,const FSensorPhysicsState& State,FImageMeasurement& M)
{
    if(Faces.Num()!=6)return false;TArrayView<const FColor> Views[6];for(int32 I=0;I<6;++I)Views[I]=Faces[I].Colors;return BuildFrame(Views,State,M);
}
bool UWideAngleSensorComponent::BuildFrame(const TArrayView<const FColor> Faces[6],const FSensorPhysicsState& State,FImageMeasurement& M)
{
    const auto K=GetCameraCalibration();FString Error;if(!State.IsValid()||!K.Validate()||!Configuration.Camera.Validate(Error))return false;
    const int32 N=Configuration.WideAngle.EnvironmentSize;for(int32 I=0;I<6;++I)if(Faces[I].Num()!=N*N)return false;
    if(!Lookup)Lookup=MakeShared<FSensorWideLookup>(K.Lens);
    const bool Noise=Configuration.Camera.NoiseMean!=0||Configuration.Camera.NoiseStdDev!=0;const auto Previous=Random;FVector3f Offset=FVector3f::ZeroVector;if(Noise){Offset.X=Random.GetFraction();Offset.Y=Random.GetFraction();Offset.Z=Random.GetFraction();}
    TArray<FColor> Colors;Colors.SetNumUninitialized(Lookup->Pixels.Num());
    for(int32 I=0;I<Colors.Num();++I)
    {
        const auto& P=Lookup->Pixels[I];FLinearColor Color(0,0,0,1);
        if(P.Fade>0)for(const auto& Tap:P.Taps)
        {
            FLinearColor Value=FLinearColor::FromSRGBColor(Faces[Tap.Face][Tap.Index]);
            if(Noise)
            {
                const float Delta=SensorCameraImageNoise(((Tap.Index%N)+.5f)/N,((Tap.Index/N)+.5f)/N,Offset,Configuration.Camera.NoiseMean,Configuration.Camera.NoiseStdDev);
                Value.R=FMath::Clamp(Value.R+Delta,0.f,1.f);Value.G=FMath::Clamp(Value.G+Delta,0.f,1.f);Value.B=FMath::Clamp(Value.B+Delta,0.f,1.f);
                // Source face noise renders to RGBA8 before interpolation.
                Value=FLinearColor::FromSRGBColor(Value.ToFColorSRGB());
            }
            Color+=Value*Tap.Weight;
        }
        Colors[I]=(Color*P.Fade).ToFColorSRGB();Colors[I].A=255;
    }
    FImageMeasurement Result;if(!EncodeColorImage(Colors,State.TimeUs,Result,false)){Random=Previous;return false;}
    Result.CapturePositionNedM=XoviumSensors::MountPosition(State,Configuration);Result.CaptureFrdToNed=XoviumSensors::MountAttitude(State,Configuration);Result.SkippedCaptures=SkippedWide;M=MoveTemp(Result);return true;
}
bool UWideAngleSensorComponent::PrepareFaces(const FSensorPhysicsState& State)
{
    auto* W=GetWorld();if(!FApp::CanEverRender()||GUsingNullRHI||!W||!W->Scene){SetDiagnostic(TEXT("Wide-angle capture unavailable with null RHI/headless; use a rendered or offscreen GPU session."));return false;}
    const auto& C=Configuration;const int32 N=C.WideAngle.EnvironmentSize;
    if(FaceCaptures.IsEmpty())for(int32 I=0;I<6;++I)
    {
        auto* T=NewObject<UTextureRenderTarget2D>(this);// FinalColorLDR applies the display curve; hardware sRGB would encode twice.
        T->RenderTargetFormat=RTF_RGBA8;T->TargetGamma=2.2f;T->ClearColor=FLinearColor::Black;T->InitAutoFormat(N,N);FaceTargets.Add(T);
        auto* Camera=NewObject<USceneCaptureComponent2D>(GetOwner());Camera->SetupAttachment(this);Camera->bCaptureEveryFrame=Camera->bCaptureOnMovement=false;Camera->PrimaryComponentTick.bCanEverTick=false;Camera->TextureTarget=T;Camera->CaptureSource=SCS_FinalColorLDR;Camera->FOVAngle=90;
        Camera->ShowFlags.SetAntiAliasing(false);Camera->ShowFlags.SetTemporalAA(false);Camera->ShowFlags.SetMotionBlur(false);Camera->bAlwaysPersistRenderingState=false;Camera->RegisterComponent();FaceCaptures.Add(Camera);
    }
    const auto Q=XoviumSensors::MountAttitude(State,C);const FQuat Mount(-Q.X,-Q.Y,Q.Z,Q.W);const auto Location=XoviumSensors::NedToUnreal(XoviumSensors::MountPosition(State,C));
    for(int32 I=0;I<6;++I)
    {
        auto* Camera=FaceCaptures[I].Get();FVector F,R,D;XoviumSensors::WideAngleFaceAxes(I,F,R,D);const FQuat Local=FRotationMatrix::MakeFromXZ(FVector(F.X,F.Y,-F.Z),FVector(-D.X,-D.Y,D.Z)).ToQuat();Camera->SetWorldLocationAndRotation(Location,Mount*Local);
        Camera->HiddenActors.Reset();if(C.Camera.bHideOwner)Camera->HiddenActors.Add(GetOwner());Camera->MaxViewDistanceOverride=C.MaxRangeM*100;Camera->bOverride_CustomNearClippingPlane=true;Camera->CustomNearClippingPlane=C.MinRangeM*100;
        ApplyCameraVisibility(Camera);
        const double Near=C.MinRangeM*100,Far=C.MaxRangeM*100;FMatrix P=FMatrix::Identity;P.M[2][2]=Near/(Near-Far);P.M[2][3]=1;P.M[3][2]=-Far*Near/(Near-Far);P.M[3][3]=0;Camera->bUseCustomProjectionMatrix=true;Camera->CustomProjectionMatrix=P;
    }
    return true;
}
void UWideAngleSensorComponent::DeliverPendingCapture(const FSensorPhysicsState& State)
{
    if(PendingWide)
    {
        bool Ready=true;for(const auto& F:PendingWide->Faces)Ready&=F->Ready.load(std::memory_order_acquire);
        if(!Ready){if(!Configuration.Camera.bTriggered)++SkippedWide;SetDiagnostic(Configuration.Camera.bTriggered?TEXT("GPU readback pending; awaiting capture delivery."):TEXT("Wide-angle GPU readback pending; capture skipped (bounded six-face snapshot)."));return;}
        auto Frame=MoveTemp(PendingWide);bool Valid=true;TArrayView<const FColor> Faces[6];for(int32 I=0;I<6;++I){Valid&=Frame->Faces[I]->bSuccess;Faces[I]=Frame->Faces[I]->Colors;}
        FImageMeasurement M;if(Valid&&BuildFrame(Faces,Frame->State,M))PublishImageMeasurement(MoveTemp(M));else SetDiagnostic(TEXT("Wide-angle readback/stitch failed; no image published."));
    }
}
void UWideAngleSensorComponent::OnSampleSensor_Implementation(const FSensorPhysicsState& State)
{
    DeliverPendingCapture(State);
    if(HasPendingCapture())return;
    if(!CanContinueSampling()||!PrepareFaces(State))return;auto Next=MakeShared<FSensorWideCapture>();Next->State=State;
    for(int32 I=0;I<6;++I){FaceCaptures[I]->CaptureScene();Next->Faces[I]=StartSensorReadback(FaceTargets[I]->GameThread_GetRenderTargetResource(),Configuration.WideAngle.EnvironmentSize,Configuration.WideAngle.EnvironmentSize,State.TimeUs,false);}
    PendingWide=MoveTemp(Next);
}
