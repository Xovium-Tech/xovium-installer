// Thermal semantics follow gz-rendering 10.0.2 (OSRF 2019/2021, Apache-2.0).
// See ThirdParty/NOTICE. Native UE capture, immutable property snapshots and
// functional Kelvin noise are independent of ordinary visible RGB lighting.
#include "ThermalSensorComponent.h"
#include "SensorWorldSubsystem.h"
#include "SensorGpuReadback.h"
#include "Components/PrimitiveComponent.h"
#include "Components/SceneCaptureComponent2D.h"
#include "Engine/Texture2D.h"
#include "Engine/TextureRenderTarget2D.h"
#include "Engine/World.h"
#include "Materials/Material.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "MaterialShared.h"
#include "UObject/UObjectIterator.h"
#include "RHI.h"
#include "Misc/App.h"
#include "HAL/IConsoleManager.h"

struct FSensorThermalCapture
{
    TArray<FSensorGpuFramePtr> Planes;
    FSensorGpuFramePtr Signature,Ambient;
    TArray<FThermalSurfaceConfiguration> Surfaces;
    FSensorPhysicsState State;
};
namespace
{
// Match the source's opaque heat surfaces without changing the ordinary scene.
// Unassigned translucent objects use explicit opaque thermal occlusion; this
// differs from Ogre's alpha-blended heat/ambient classification hack.
struct FScopedThermalMaterials
{
    struct FSlot{UPrimitiveComponent* Component;int32 Index;UMaterialInterface* Original;};
    UWorld* World;TArray<FSlot> Slots;
    FScopedThermalMaterials(UWorld* W,const TMap<UPrimitiveComponent*,UMaterialInterface*>& Overrides):World(W)
    {
        for(TObjectIterator<UPrimitiveComponent> It;It;++It)
        {
            auto* P=*It;if(P->GetWorld()!=W||!P->IsRegistered())continue;
            auto* const* Override=Overrides.Find(P);
            for(int32 I=0;I<P->GetNumMaterials();++I)
            {
                auto* Original=P->GetMaterial(I);
                if(!Override&&(!Original||!IsTranslucentBlendMode(Original->GetBlendMode())))continue;
                Slots.Add({P,I,Original});P->SetMaterial(I,Override?*Override:UMaterial::GetDefaultMaterial(MD_Surface));
            }
        }
        World->SendAllEndOfFrameUpdates();
    }
    ~FScopedThermalMaterials(){for(const auto& Slot:Slots)Slot.Component->SetMaterial(Slot.Index,Slot.Original);World->SendAllEndOfFrameUpdates();}
};
void RawCaptureFlags(USceneCaptureComponent2D* C)
{
    C->bAlwaysPersistRenderingState=false;
    C->ShowFlags.SetAntiAliasing(false);C->ShowFlags.SetTemporalAA(false);C->ShowFlags.SetMotionBlur(false);
    C->ShowFlags.SetLighting(false);C->ShowFlags.SetEyeAdaptation(false);
}
}
void UThermalSensorComponent::SensorReset(){Pending.Reset();SkippedCaptures=0;Super::SensorReset();}
void UThermalSensorComponent::ConfigurationApplied(){Pending.Reset();Super::ConfigurationApplied();}
void UThermalSensorComponent::ReleaseResources()
{
    Pending.Reset();SignatureInstances.Reset();
    if(SignatureCapture){SignatureCapture->DestroyComponent();SignatureCapture=nullptr;}SignatureTarget=nullptr;
    if(AmbientCapture){AmbientCapture->DestroyComponent();AmbientCapture=nullptr;}AmbientTarget=nullptr;
    Super::ReleaseResources();
}
void UThermalSensorComponent::PreparePhysicsState(const FSensorPhysicsState&)
{if(Pending){for(const auto& P:Pending->Planes)PollSensorReadback(P);PollSensorReadback(Pending->Signature);PollSensorReadback(Pending->Ambient);}}
bool UThermalSensorComponent::PrepareSignatureMaterial()
{
    if(!SignatureMaterial)SignatureMaterial=LoadObject<UMaterialInterface>(nullptr,TEXT("/XoviumSensors/M_SensorThermalSignature.M_SensorThermalSignature"));
    if(!SignatureMaterial){SetDiagnostic(TEXT("Thermal signature material missing; repair Xovium sensor assets."));return false;}
    auto* M=SignatureMaterial->GetMaterial();auto* R=M->GetMaterialResource(GetWorld()->GetFeatureLevel());
    if(!R||!R->IsGameThreadShaderMapComplete())
    {
#if WITH_EDITOR
        if(!bRequestedSignatureShader){bRequestedSignatureShader=true;M->ForceRecompileForRendering();}
#endif
        SetDiagnostic(TEXT("Thermal signature shaders are not ready; waiting for compilation."));return false;
    }
    return true;
}
bool UThermalSensorComponent::BuildThermalFrame(const TArray<int32>& Indices,const TArray<FThermalSurfaceConfiguration>& Surfaces,const TArray<float>& SignatureRed,const TArray<FColor>& AmbientColors,const FSensorPhysicsState& State,FThermalMeasurement& M)
{
    const auto& C=Configuration;const auto& T=C.Thermal;FString Error;
    const int64 N=int64(C.ImageWidth)*C.ImageHeight;
    if(N<1||N>8388608||Indices.Num()!=N||!State.IsValid()||!T.Validate(C.Camera.ColorFormat,Error))return false;
    bool Signature=false;TSet<FString> Ids;
    for(const auto& S:Surfaces){if(!S.Validate(Error)||!S.bEnabled||Ids.Contains(S.SourceId))return false;Ids.Add(S.SourceId);}
    for(int32 I:Indices){if(I<0||I>Surfaces.Num())return false;if(I)Signature|=Surfaces[I-1].bUseHeatSignature;}
    if((Signature&&SignatureRed.Num()!=N)||(T.AmbientRangeK>0&&AmbientColors.Num()!=N))return false;
    if(Signature)for(float R:SignatureRed)if(!FMath::IsFinite(R)||R<0||R>1)return false;
    FThermalMeasurement Result;Result.TimeUs=State.TimeUs;Result.Width=C.ImageWidth;Result.Height=C.ImageHeight;
    Result.PixelFormat=C.Camera.ColorFormat;Result.LinearResolutionK=T.EffectiveResolution(Result.PixelFormat);
    Result.AmbientTemperatureK=T.bUseWorldAmbient?State.Atmosphere.SeaLevelTemperatureK:T.AmbientTemperatureK;
    Result.bGazeboHeatQuantization=T.bGazeboHeatQuantization;Result.Calibration=GetCameraCalibration();
    Result.CapturePositionNedM=XoviumSensors::MountPosition(State,C);Result.CaptureFrdToNed=XoviumSensors::MountAttitude(State,C);
    const int32 Bytes=Result.PixelFormat==ECameraPixelFormat::Mono8?1:2;Result.RowStrideBytes=C.ImageWidth*Bytes;Result.Pixels.SetNumUninitialized(N*Bytes);
    const FRandomStream Before=Random;
    for(int32 I=0;I<N;++I)
    {
        const auto* S=Indices[I]?&Surfaces[Indices[I]-1]:nullptr;
        const double Kelvin=S?(S->bUseHeatSignature?XoviumSensors::HeatSignatureTemperature(*S,SignatureRed[I],Result.PixelFormat,Result.LinearResolutionK):S->TemperatureK):0;
        const FColor Rgb=AmbientColors.Num()==N?AmbientColors[I]:FColor::Black;
        int32 Code=0;
        if(!XoviumSensors::EncodeThermalPixel(T,Result.PixelFormat,Result.AmbientTemperatureK,S!=nullptr,Kelvin,FVector(Rgb.R/255.,Rgb.G/255.,Rgb.B/255.),GaussianNoise(T.NoiseStdDevK),Code))
        {Random=Before;return false;}
        Result.Pixels[I*Bytes]=Code&255;if(Bytes==2)Result.Pixels[I*Bytes+1]=Code>>8;
    }
    if(!Result.Validate()){Random=Before;return false;}M=MoveTemp(Result);return true;
}
void UThermalSensorComponent::DeliverPendingCapture(const FSensorPhysicsState& State)
{
    if(Pending)
    {
        bool Ready=(!Pending->Signature||Pending->Signature->Ready.load(std::memory_order_acquire))&&(!Pending->Ambient||Pending->Ambient->Ready.load(std::memory_order_acquire));
        for(const auto& P:Pending->Planes)Ready&=P->Ready.load(std::memory_order_acquire);
        if(!Ready){if(!Configuration.Camera.bTriggered)++SkippedCaptures;SetDiagnostic(Configuration.Camera.bTriggered?TEXT("GPU readback pending; awaiting capture delivery."):TEXT("Thermal GPU readback pending; capture skipped (bounded one-frame queue)."));return;}
        auto Frame=MoveTemp(Pending);TArray<int32> Indices;TArray<float> Red;FString Error;
        bool Valid=DecodeSensorLabelPlanes(Frame->Planes,Indices,Error);
        if(Frame->Signature)
        {
            Valid&=Frame->Signature->bSuccess&&Frame->Signature->LinearColors.Num()==Indices.Num();
            if(Valid){Red.Reserve(Indices.Num());for(const auto& P:Frame->Signature->LinearColors){const int32 R=FMath::Clamp(FMath::RoundToInt(P.R*255.f),0,255),G=FMath::Clamp(FMath::RoundToInt(P.G*255.f),0,255),B=FMath::Clamp(FMath::RoundToInt(P.B*255.f),0,255);Red.Add(float(R+(G<<8)+(B<<16))/16777215.f);}}
        }
        if(Frame->Ambient)Valid&=Frame->Ambient->bSuccess&&Frame->Ambient->Colors.Num()==Indices.Num();
        const TArray<FColor> Empty;FThermalMeasurement M;
        if(Valid&&BuildThermalFrame(Indices,Frame->Surfaces,Red,Frame->Ambient?Frame->Ambient->Colors:Empty,Frame->State,M))
        {M.SkippedCaptures=SkippedCaptures;PublishThermalMeasurement(MoveTemp(M));}
        else SetDiagnostic(TEXT("Thermal capture or numeric conversion failed; no temperature image published. ")+Error);
    }
}
void UThermalSensorComponent::OnSampleSensor_Implementation(const FSensorPhysicsState& State)
{
    DeliverPendingCapture(State);
    if(HasPendingCapture())return;
    if(!CanContinueSampling())return;
    auto* World=GetWorld();auto* Bus=World?World->GetSubsystem<USensorWorldSubsystem>():nullptr;if(!Bus)return;
    if(!FApp::CanEverRender()||GUsingNullRHI||!World->Scene){SetDiagnostic(TEXT("Thermal capture unavailable with null RHI/headless; use a rendered or offscreen GPU session."));return;}
    if(Configuration.Thermal.AmbientRangeK>0)
    {
        const auto* Forward=IConsoleManager::Get().FindConsoleVariable(TEXT("r.ForwardShading"));
        if(Forward&&Forward->GetInt()!=0){SetDiagnostic(TEXT("Thermal unlit ambient-color variation requires deferred rendering; set AmbientRangeK=0 for forward rendering."));return;}
    }
    auto Next=MakeShared<FSensorThermalCapture>();Next->State=State;
    TMap<UPrimitiveComponent*,int32> Tokens;TMap<UPrimitiveComponent*,UMaterialInterface*> Overrides;TSet<FString> ActiveSignatures;
    for(const auto& Surface:Bus->GetThermalSurfaceSnapshot())
    {
        const auto& C=Surface.Configuration;if(!C.bEnabled||!Surface.Actor.IsValid())continue;
        Next->Surfaces.Add(C);const int32 Index=Next->Surfaces.Num();UMaterialInstanceDynamic* Instance=nullptr;
        if(C.bUseHeatSignature)
        {
            if(!PrepareSignatureMaterial())return;
            ActiveSignatures.Add(C.SourceId);Instance=SignatureInstances.FindRef(C.SourceId);
            UTexture* Existing=nullptr;if(Instance)Instance->GetTextureParameterValue(TEXT("HeatSignature"),Existing);
            if(!Existing||Existing->GetPathName()!=C.HeatSignature.ToString())
            {
                auto* Texture=Cast<UTexture2D>(C.HeatSignature.TryLoad());
                if(!Texture||Texture->SRGB){SetDiagnostic(TEXT("Thermal heat signature must be a linear (sRGB disabled) Texture2D: ")+C.HeatSignature.ToString());return;}
                if(!Texture->GetResource()){SetDiagnostic(TEXT("Thermal heat signature texture resource is not ready."));return;}
                if(!Instance){Instance=UMaterialInstanceDynamic::Create(SignatureMaterial,this);SignatureInstances.Add(C.SourceId,Instance);}
                Instance->SetTextureParameterValue(TEXT("HeatSignature"),Texture);
            }
        }
        for(const auto& Weak:Surface.Components)if(auto* P=Weak.Get()){Tokens.Add(P,Index);if(Instance)Overrides.Add(P,Instance);}
    }
    for(auto It=SignatureInstances.CreateIterator();It;++It)if(!ActiveSignatures.Contains(It.Key()))It.RemoveCurrent();
    if(!CaptureLabelSnapshot(State,Tokens,Next->Planes))return;
    if(!Overrides.IsEmpty())
    {
        const bool NewTarget=!SignatureCapture;
        if(!CaptureSnapshotTo(State,false,SignatureCapture,SignatureTarget,false))return;
        if(NewTarget){SignatureTarget->RenderTargetFormat=RTF_RGBA16f;SignatureTarget->InitAutoFormat(Configuration.ImageWidth,Configuration.ImageHeight);}
        SignatureTarget->TargetGamma=1.f;SignatureCapture->CaptureSource=SCS_SceneColorHDRNoAlpha;RawCaptureFlags(SignatureCapture);
        {FScopedThermalMaterials Scope(World,Overrides);SignatureCapture->CaptureScene();Next->Signature=StartSensorLinearReadback(SignatureTarget->GameThread_GetRenderTargetResource(),Configuration.ImageWidth,Configuration.ImageHeight,State.TimeUs);}
    }
    if(Configuration.Thermal.AmbientRangeK>0)
    {
        if(!CaptureSnapshotTo(State,false,AmbientCapture,AmbientTarget,false))return;
        AmbientTarget->TargetGamma=1.f;AmbientCapture->CaptureSource=SCS_BaseColor;RawCaptureFlags(AmbientCapture);
        {FScopedThermalMaterials Scope(World,{});AmbientCapture->CaptureScene();Next->Ambient=StartSensorReadback(AmbientTarget->GameThread_GetRenderTargetResource(),Configuration.ImageWidth,Configuration.ImageHeight,State.TimeUs,false);}
    }
    Pending=MoveTemp(Next);
}
