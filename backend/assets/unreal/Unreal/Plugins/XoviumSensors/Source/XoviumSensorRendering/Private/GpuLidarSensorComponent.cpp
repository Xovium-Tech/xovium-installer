// Native GPU capture; source projection/retro/clip semantics are documented in
// GpuLidarSourceFindings.rst and attributed in SensorGpuLidarTypes.cpp / NOTICE.
#include "GpuLidarSensorComponent.h"
#include "SensorWorldSubsystem.h"
#include "SensorGpuReadback.h"
#include "Components/PrimitiveComponent.h"
#include "Components/SceneCaptureComponent2D.h"
#include "Engine/TextureRenderTarget2D.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Materials/Material.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "MaterialShared.h"
#include "UObject/UObjectIterator.h"
#include "Misc/App.h"
#include "RHI.h"
#include "Particles/ParticleSystemComponent.h"
#include <limits>

struct FSensorGpuLidarCapture
{
    FSensorGpuFramePtr Faces[6];
    FSensorPhysicsState State;
    FString Diagnostic;
};
namespace
{
/** Material substitutions exist only while enqueueing this sensor's views. */
struct FScopedLidarMaterials
{
    struct FSlot{UPrimitiveComponent* Component;int32 Index;UMaterialInterface* Original;};
    UWorld* World;TArray<FSlot> Slots;
    FScopedLidarMaterials(UWorld* W,const TMap<UPrimitiveComponent*,UMaterialInterface*>& Overrides):World(W)
    {
        for(const auto& Entry:Overrides)for(int32 I=0;I<Entry.Key->GetNumMaterials();++I)
        {Slots.Add({Entry.Key,I,Entry.Key->GetMaterial(I)});Entry.Key->SetMaterial(I,Entry.Value);}
        World->SendAllEndOfFrameUpdates();
    }
    ~FScopedLidarMaterials(){for(const auto& S:Slots)S.Component->SetMaterial(S.Index,S.Original);World->SendAllEndOfFrameUpdates();}
};
}

void UGpuLidarSensorComponent::SensorReset(){Pending.Reset();SkippedCaptures=0;Super::SensorReset();}
void UGpuLidarSensorComponent::ConfigurationApplied()
{
    Pending.Reset();Super::ConfigurationApplied();FString Error;
    if(!Lookup.Configure(Configuration,Error,Configuration.GpuLidar.FaceSize)){SetDiagnostic(Error);return;}
    for(int32 I=0;I<Captures.Num();++I)if(Captures[I]&&(!Lookup.NeedsFace(I)||Targets[I]->SizeX!=Lookup.GetFaceSize()))
    {Captures[I]->DestroyComponent();Captures[I]=nullptr;Targets[I]=nullptr;}
}
void UGpuLidarSensorComponent::ReleaseResources()
{
    Pending.Reset();for(const auto& Capture:Captures)if(Capture)Capture->DestroyComponent();Captures.Reset();Targets.Reset();SurfaceInstances.Reset();Super::ReleaseResources();
}
void UGpuLidarSensorComponent::PreparePhysicsState(const FSensorPhysicsState&)
{if(Pending)for(const auto& Face:Pending->Faces)PollSensorReadback(Face);}

bool UGpuLidarSensorComponent::BuildGpuLidarMeasurement(const FSensorPhysicsState& State,const TArray<float>& Ranges,const TArray<float>& Intensities,FLidarMeasurement& Out,bool Noise)
{
    const auto& C=Configuration;FString Error;
    if(C.Kind!=ESimSensorKind::GpuLidar||!C.Validate(Error)||!State.IsValid()||Ranges.Num()!=C.HorizontalSamples*C.VerticalSamples||Intensities.Num()!=Ranges.Num())return false;
    for(float I:Intensities)if(!FMath::IsFinite(I)||I<0||I>2000)return false;
    if(!Lookup.Configure(C,Error,C.GpuLidar.FaceSize))return false;
    TArray<FSensorLidarRayResult> Results;Results.SetNum(Ranges.Num());
    for(int32 I=0;I<Ranges.Num();++I)Results[I].Intensity=Intensities[I];
    FLidarMeasurement M;if(!Super::BuildLidarMeasurement(State,Results,M))return false;
    M.bGpuRendered=true;M.RenderFaceSize=Lookup.GetFaceSize();M.SkippedCaptures=SkippedCaptures;
    const auto* Model=C.NoiseModels.Find(TEXT("range"));
    // Lidar::Load activates Gaussian noise from these five parameters. Upstream
    // does not include BiasStdDev in that activation check.
    const auto Nonzero=[](double V){return !FMath::IsNearlyZero(V,1.e-6);};
    const bool DrawNoise=Noise&&(Model?(Model->Type==ESensorNoiseType::Gaussian&&
        (Nonzero(Model->Mean)||Nonzero(Model->StdDev)||Nonzero(Model->BiasMean)||Nonzero(Model->DynamicBiasStdDev)||Nonzero(Model->DynamicBiasCorrelationTime))):C.NoiseStdDev>0);
    for(int32 I=0;I<Ranges.Num();++I)
    {
        // GPU source applies noise to every raw value, including infinities.
        const double Value=DrawNoise?ApplyConfiguredNoise(TEXT("range"),Ranges[I],0,C.NoiseStdDev):Ranges[I];
        M.RangesM[I]=XoviumSensors::ClampGpuLidarRange(Value+(Noise?C.Bias:0),C.MinRangeM,C.MaxRangeM);
    }
    RebuildLidarPoints(M);Out=MoveTemp(M);return true;
}

bool UGpuLidarSensorComponent::PrepareCapture(const FSensorPhysicsState& State)
{
    auto* W=GetWorld();if(!FApp::CanEverRender()||GUsingNullRHI||!W||!W->Scene){SetDiagnostic(TEXT("GPU LiDAR unavailable with null RHI/headless; use a rendered or offscreen GPU session."));return false;}
    FString Error;if(!Lookup.Configure(Configuration,Error,Configuration.GpuLidar.FaceSize)){SetDiagnostic(Error);return false;}
    if(!SurfaceMaterial)SurfaceMaterial=LoadObject<UMaterialInterface>(nullptr,TEXT("/XoviumSensors/M_SensorLidarSurface.M_SensorLidarSurface"));
    if(!SurfaceMaterial){SetDiagnostic(TEXT("GPU LiDAR material missing; repair Xovium sensor assets."));return false;}
    auto* Material=SurfaceMaterial->GetMaterial();auto* Resource=Material->GetMaterialResource(W->GetFeatureLevel());
    if(!Resource||!Resource->IsGameThreadShaderMapComplete())
    {
#if WITH_EDITOR
        if(!bRequestedShaders){bRequestedShaders=true;Material->ForceRecompileForRendering();}
#endif
        SetDiagnostic(TEXT("GPU LiDAR surface shaders are not ready; waiting for compilation."));return false;
    }
    const auto& C=Configuration;const int32 N=Lookup.GetFaceSize();Captures.SetNum(6);Targets.SetNum(6);
    const FVector Position=XoviumSensors::NedToUnreal(XoviumSensors::MountPosition(State,C));const auto Q=XoviumSensors::MountAttitude(State,C);const FQuat Mount(-Q.X,-Q.Y,Q.Z,Q.W);
    for(int32 I=0;I<6;++I)if(Lookup.NeedsFace(I))
    {
        if(!Captures[I])
        {
            auto* Target=NewObject<UTextureRenderTarget2D>(this);Target->RenderTargetFormat=RTF_RGBA32f;Target->TargetGamma=1;Target->ClearColor=FLinearColor(0,0,0,1.e8);Target->InitAutoFormat(N,N);Targets[I]=Target;
            auto* Camera=NewObject<USceneCaptureComponent2D>(GetOwner());Camera->SetupAttachment(this);Camera->bCaptureEveryFrame=Camera->bCaptureOnMovement=false;Camera->PrimaryComponentTick.bCanEverTick=false;Camera->TextureTarget=Target;Camera->CaptureSource=SCS_SceneColorSceneDepth;Camera->FOVAngle=90;Camera->bAlwaysPersistRenderingState=false;
            Camera->ShowFlags.SetAntiAliasing(false);Camera->ShowFlags.SetTemporalAA(false);Camera->ShowFlags.SetMotionBlur(false);Camera->ShowFlags.SetLighting(false);Camera->ShowFlags.SetEyeAdaptation(false);Camera->ShowFlags.SetBloom(false);Camera->ShowFlags.SetTonemapper(false);Camera->ShowFlags.SetFog(false);Camera->ShowFlags.SetAtmosphere(false);Camera->ShowFlags.SetVolumetricFog(false);
            Camera->RegisterComponent();Captures[I]=Camera;
        }
        auto* Camera=Captures[I].Get();FVector F,R,D;XoviumSensors::WideAngleFaceAxes(I,F,R,D);const FQuat Local=FRotationMatrix::MakeFromXZ(FVector(F.X,F.Y,-F.Z),FVector(-D.X,-D.Y,D.Z)).ToQuat();Camera->SetWorldLocationAndRotation(Position,Mount*Local);
        Camera->HiddenActors.Reset();Camera->HiddenComponents.Reset();if(C.Lidar.bIgnoreOwner)Camera->HiddenActors.Add(GetOwner());
        const double Near=C.MinRangeM*100/FMath::Sqrt(3.),Far=C.MaxRangeM*100;Camera->MaxViewDistanceOverride=Far;Camera->bOverride_CustomNearClippingPlane=true;Camera->CustomNearClippingPlane=Near;
        FMatrix P=FMatrix::Identity;P.M[2][2]=Near/(Near-Far);P.M[2][3]=1;P.M[3][2]=-Far*Near/(Near-Far);P.M[3][3]=0;Camera->bUseCustomProjectionMatrix=true;Camera->CustomProjectionMatrix=P;
    }
    return true;
}

void UGpuLidarSensorComponent::OnSampleSensor_Implementation(const FSensorPhysicsState& State)
{
    DeliverPendingCapture(State);if(Pending||!CanContinueSampling()||!PrepareCapture(State))return;
    auto* W=GetWorld();auto* Bus=W->GetSubsystem<USensorWorldSubsystem>();if(!Bus)return;
    const auto& C=Configuration;TMap<UPrimitiveComponent*,FSensorLidarSurfaceConfiguration> Properties;
    for(const auto& Surface:Bus->GetLidarSurfaceSnapshot())if(Surface.Configuration.bEnabled&&Surface.Actor.IsValid())for(const auto& Weak:Surface.Components)if(auto* P=Weak.Get())Properties.Add(P,Surface.Configuration);
    TMap<UPrimitiveComponent*,UMaterialInterface*> Overrides;TSet<int32> ActiveCodes;int32 Deformed=0,Particles=0;
    const FVector Position=XoviumSensors::NedToUnreal(XoviumSensors::MountPosition(State,C));
    for(TObjectIterator<UPrimitiveComponent> It;It;++It)
    {
        auto* P=*It;if(P->GetWorld()!=W||!P->IsRegistered()||P->GetNumMaterials()==0)continue;
        const auto* Property=Properties.Find(P);const uint32 Mask=Property?uint32(Property->VisibilityMask):MAX_uint32;
        if(!(Mask&uint32(C.GpuLidar.VisibilityMask))){for(const auto& Camera:Captures)if(Camera)Camera->HiddenComponents.Add(P);continue;}
        if(!P->IsVisible()||(C.Lidar.bIgnoreOwner&&P->GetOwner()==GetOwner()))continue;
        if(P->IsA<UFXSystemComponent>())
        {
            // A particle sprite is not a solid laser return. Source scattering
            // needs a separate particle-depth/probability path, still pending.
            ++Particles;for(const auto& Camera:Captures)if(Camera)Camera->HiddenComponents.Add(P);continue;
        }
        for(int32 I=0;I<P->GetNumMaterials();++I)if(auto* Original=P->GetMaterial(I))
            if(auto* R=Original->GetMaterialResource(W->GetFeatureLevel()))if(R->MaterialUsesWorldPositionOffset_GameThread()){++Deformed;break;}
        const double Retro=Property?Property->LaserRetro:0;const int32 Code=FMath::RoundToInt(XoviumSensors::EncodeGpuLidarRetro(Retro)*65535.f/2000.f);ActiveCodes.Add(Code);
        auto* Instance=SurfaceInstances.FindRef(Code).Get();
        if(!Instance){Instance=UMaterialInstanceDynamic::Create(SurfaceMaterial,this);Instance->SetVectorParameterValue(TEXT("EncodedRetro"),FLinearColor((Code&255)/255.f,(Code>>8)/255.f,1));SurfaceInstances.Add(Code,Instance);}
        Overrides.Add(P,Instance);
    }
    for(auto It=SurfaceInstances.CreateIterator();It;++It)
    {
        if(!ActiveCodes.Contains(It.Key())){It.RemoveCurrent();continue;}
        It.Value()->SetVectorParameterValue(TEXT("SensorPositionCm"),FLinearColor(Position.X,Position.Y,Position.Z));It.Value()->SetScalarParameterValue(TEXT("NearCm"),C.MinRangeM*100);
    }
    auto Next=MakeShared<FSensorGpuLidarCapture>();Next->State=State;
    if(Deformed)Next->Diagnostic=FString::Printf(TEXT("GPU LiDAR approximates %d material-deformed primitives using their undisplaced mesh geometry. "),Deformed);
    if(Particles)Next->Diagnostic+=FString::Printf(TEXT("GPU LiDAR particle scattering is not implemented; %d particle components excluded."),Particles);
    {
        FScopedLidarMaterials Scope(W,Overrides);
        for(int32 I=0;I<6;++I)if(Lookup.NeedsFace(I)){Captures[I]->CaptureScene();Next->Faces[I]=StartSensorFloatReadback(Targets[I]->GameThread_GetRenderTargetResource(),Lookup.GetFaceSize(),Lookup.GetFaceSize(),State.TimeUs);}
    }
    Pending=MoveTemp(Next);
}

void UGpuLidarSensorComponent::DeliverPendingCapture(const FSensorPhysicsState&)
{
    if(!Pending)return;
    for(const auto& F:Pending->Faces)if(F&&!F->Ready.load(std::memory_order_acquire)){++SkippedCaptures;SetDiagnostic(TEXT("GPU LiDAR readback pending; capture skipped (bounded one-scan queue)."));return;}
    auto Frame=MoveTemp(Pending);const int32 N=Lookup.GetFaceSize();TArray<float> Depth[6],Retro[6];TConstArrayView<float> D[6],R[6];bool Valid=true;
    for(int32 I=0;I<6;++I)if(Frame->Faces[I])
    {
        const auto& F=Frame->Faces[I];Valid&=F->bSuccess&&F->Width==N&&F->Height==N&&F->TimeUs==Frame->State.TimeUs&&F->LinearColors.Num()==N*N;if(!Valid)break;
        Depth[I].SetNumUninitialized(N*N);Retro[I].SetNumUninitialized(N*N);
        for(int32 P=0;P<N*N;++P)
        {
            const auto Color=F->LinearColors[P];const int32 Low=FMath::Clamp(FMath::RoundToInt(Color.R*255),0,255),High=FMath::Clamp(FMath::RoundToInt(Color.G*255),0,255);
            Depth[I][P]=Color.B>.5f?Color.A*.01f:std::numeric_limits<float>::infinity();Retro[I][P]=(Low+(High<<8))*2000.f/65535.f;
        }
        D[I]=Depth[I];R[I]=Retro[I];
    }
    TArray<float> Ranges,Intensities;FLidarMeasurement M;FString Error;
    if(Valid&&Lookup.Sample(D,R,Configuration.MinRangeM,Configuration.MaxRangeM,Ranges,Intensities,Error)&&BuildGpuLidarMeasurement(Frame->State,Ranges,Intensities,M)){M.Diagnostic=Frame->Diagnostic;PublishLidarMeasurement(MoveTemp(M));}
    else SetDiagnostic(TEXT("GPU LiDAR readback/measurement failed; no scan published. ")+Error);
}
