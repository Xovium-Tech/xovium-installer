#include "CameraSensorComponent.h"
#include "SensorGpuReadback.h"
#include "Components/PrimitiveComponent.h"
#include "Components/SceneCaptureComponent2D.h"
#include "Engine/TextureRenderTarget2D.h"
#include "Engine/World.h"
#include "Materials/Material.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "MaterialShared.h"
#include "HAL/IConsoleManager.h"
#include "UObject/UObjectIterator.h"
namespace
{
struct FScopedLabelPrimitives
{
    struct FMaterialSlot{int32 Index;UMaterialInterface* Original;};
    struct FEntry{UPrimitiveComponent* Component;bool Enabled;int32 Stencil;ERendererStencilMask Mask;int32 Token;TArray<FMaterialSlot> Materials;};
    UWorld* World;TArray<FEntry> Entries;
    FScopedLabelPrimitives(UWorld* W,const TMap<UPrimitiveComponent*,int32>& Tokens):World(W)
    {
        // Clear unrelated custom-stencil values only for these captures. Every
        // component is restored before control returns to the game loop.
        for(TObjectIterator<UPrimitiveComponent> It;It;++It)
        {
            auto* C=*It;if(C->GetWorld()!=W||!C->IsRegistered())continue;
            TArray<FMaterialSlot> Transparent;
            for(int32 I=0;I<C->GetNumMaterials();++I)if(auto* M=C->GetMaterial(I);M&&IsTranslucentBlendMode(M->GetBlendMode()))Transparent.Add({I,M});
            const int32* Token=Tokens.Find(C);if(!Token&&!C->bRenderCustomDepth&&Transparent.IsEmpty())continue;
            Entries.Add({C,bool(C->bRenderCustomDepth),C->CustomDepthStencilValue,C->CustomDepthStencilWriteMask,Token?*Token:0,MoveTemp(Transparent)});
            // Gazebo's label pass treats transparent surfaces as opaque. Apply
            // that only while enqueueing this capture, including unlabeled
            // foreground occluders; restore original material slots afterward.
            for(const auto& Slot:Entries.Last().Materials)C->SetMaterial(Slot.Index,UMaterial::GetDefaultMaterial(MD_Surface));
            C->SetRenderCustomDepth(Token!=nullptr);C->SetCustomDepthStencilWriteMask(ERendererStencilMask::ERSM_Default);
        }
    }
    void Plane(int32 Shift){for(const auto& E:Entries)E.Component->SetCustomDepthStencilValue((E.Token>>Shift)&255);}
    ~FScopedLabelPrimitives()
    {
        for(const auto& E:Entries){for(const auto& Slot:E.Materials)E.Component->SetMaterial(Slot.Index,Slot.Original);E.Component->SetRenderCustomDepth(E.Enabled);E.Component->SetCustomDepthStencilValue(E.Stencil);E.Component->SetCustomDepthStencilWriteMask(E.Mask);}
        World->SendAllEndOfFrameUpdates();
    }
};
}
bool UCameraSensorComponent::PrepareLabelCapture(const FSensorPhysicsState& State)
{
    if(!CaptureSnapshotTo(State,false,Capture,Target,false))return false;
    const auto* Mode=IConsoleManager::Get().FindConsoleVariable(TEXT("r.CustomDepth"));
    if(!Mode||Mode->GetInt()!=3){SetDiagnostic(TEXT("Label capture requires project Custom Depth-Stencil Pass: Enabled with Stencil (r.CustomDepth=3)."));return false;}
    if(!LabelMaterial)LabelMaterial=LoadObject<UMaterialInterface>(nullptr,TEXT("/XoviumSensors/M_SensorSegmentationStencil.M_SensorSegmentationStencil"));
    if(!LabelMaterial){SetDiagnostic(TEXT("Label capture material missing; repair Xovium sensor assets."));return false;}
    auto* Material=LabelMaterial->GetMaterial();auto* Resource=Material->GetMaterialResource(GetWorld()->GetFeatureLevel());
    if(!Resource||!Resource->IsGameThreadShaderMapComplete())
    {
#if WITH_EDITOR
        static TSet<TWeakObjectPtr<UMaterial>> Requested;
        if(!Requested.Contains(Material)){Requested.Add(Material);Material->ForceRecompileForRendering();}
#endif
        SetDiagnostic(TEXT("Label capture material shaders are not ready; waiting for compilation."));return false;
    }
    if(!LabelInstance)LabelInstance=UMaterialInstanceDynamic::Create(LabelMaterial,this);
    LabelInstance->SetScalarParameterValue(TEXT("NearCm"),CaptureNearRangeM(false)*100);LabelInstance->SetScalarParameterValue(TEXT("FarCm"),Configuration.MaxRangeM*100);
    Target->TargetGamma=1.f;Capture->bAlwaysPersistRenderingState=true;
    Capture->ShowFlags.SetAntiAliasing(false);Capture->ShowFlags.SetTemporalAA(false);Capture->ShowFlags.SetMotionBlur(false);
    Capture->PostProcessSettings.WeightedBlendables.Array.Reset();Capture->PostProcessSettings.AddBlendable(LabelInstance,1.f);Capture->PostProcessBlendWeight=1.f;
    return true;
}
bool UCameraSensorComponent::CaptureLabelSnapshot(const FSensorPhysicsState& State,const TMap<UPrimitiveComponent*,int32>& Tokens,TArray<TSharedPtr<FSensorGpuFrame,ESPMode::ThreadSafe>>& Frames)
{
    Frames.Reset();int32 MaxToken=0;
    for(const auto& Entry:Tokens)
    {
        if(!IsValid(Entry.Key)||Entry.Key->GetWorld()!=GetWorld()||Entry.Value<1||Entry.Value>0xffffff){SetDiagnostic(TEXT("Label capture needs live world primitives and 24-bit nonzero tokens."));return false;}
        MaxToken=FMath::Max(MaxToken,Entry.Value);
    }
    if(!PrepareLabelCapture(State))return false;
    FScopedLabelPrimitives Scope(GetWorld(),Tokens);const int32 Count=MaxToken>65535?3:MaxToken>255?2:1;
    for(int32 I=0;I<Count;++I){Scope.Plane(I*8);Capture->CaptureScene();Frames.Add(StartSensorReadback(Target->GameThread_GetRenderTargetResource(),Configuration.ImageWidth,Configuration.ImageHeight,State.TimeUs,false));}
    return true;
}
