// Label layout and palette follow gz-rendering 10.0.2 segmentation.
// Copyright (C) 2021 Open Source Robotics Foundation
// Licensed under Apache-2.0; see ThirdParty/NOTICE and Gazebo-Apache-2.0.txt.
// UE changes: persistent object IDs, native stencil passes, bounded async output.
#include "SegmentationSensorComponent.h"
#include "SensorWorldSubsystem.h"
#include "SensorGpuReadback.h"
#include "Components/PrimitiveComponent.h"
#include "Engine/World.h"

struct FSensorSegmentationCapture
{
    TArray<FSensorGpuFramePtr> Planes;
    TArray<FSensorObjectIdentity> Objects;
    FSensorPhysicsState State;
};
namespace
{
FColor LabelColor(uint32 Id)
{
    // Explicit minstd_rand0 + libstdc++ uniform_int_distribution(0,255).
    // Avoid platform-dependent default_random_engine and upstream collision recursion.
    uint64 State=Id%2147483647; if(State==0)State=1;
    auto Channel=[&](){uint32 V;do{State=State*16807%2147483647;V=State-1;}while(V>=8388607u*256u);return uint8(V/8388607u);};
    const uint8 R=Channel(),G=Channel(),B=Channel();return FColor(R,G,B,255);
}

}
void USegmentationSensorComponent::SensorReset(){Pending.Reset();SkippedCaptures=0;Super::SensorReset();}
void USegmentationSensorComponent::ConfigurationApplied(){Pending.Reset();Super::ConfigurationApplied();}
void USegmentationSensorComponent::ReleaseResources(){Pending.Reset();Super::ReleaseResources();}
void USegmentationSensorComponent::PreparePhysicsState(const FSensorPhysicsState&){if(Pending)for(const auto& P:Pending->Planes)PollSensorReadback(P);}

void USegmentationSensorComponent::DeliverPendingCapture(const FSensorPhysicsState& State)
{
    if(Pending)
    {
        for(const auto& P:Pending->Planes)if(!P->Ready.load(std::memory_order_acquire)){if(!Configuration.Camera.bTriggered)++SkippedCaptures;SetDiagnostic(Configuration.Camera.bTriggered?TEXT("GPU readback pending; awaiting capture delivery."):TEXT("Segmentation GPU readback pending; capture skipped (bounded one-frame queue)."));return;}
        auto Complete=MoveTemp(Pending);TArray<int32> Tokens;FString Failure;const bool Valid=DecodeSensorLabelPlanes(Complete->Planes,Tokens,Failure);
        FSegmentationMeasurement M;
        if(Valid&&BuildSegmentationFrame(Tokens,Complete->Objects,Complete->State.TimeUs,M))
        {
            M.SkippedCaptures=SkippedCaptures;M.CapturePositionNedM=XoviumSensors::MountPosition(Complete->State,Configuration);M.CaptureFrdToNed=XoviumSensors::MountAttitude(Complete->State,Configuration);PublishSegmentationMeasurement(MoveTemp(M));
        }
        else
        {
            if(Failure.IsEmpty())for(int32 Token:Tokens)if(Token&&!Complete->Objects.ContainsByPredicate([&](const auto& O){return O.CaptureToken==Token;})){Failure=FString::Printf(TEXT("Unknown stencil token %d."),Token);break;}
            SetDiagnostic(TEXT("Segmentation capture failed exact label validation; no mask published. ")+Failure);
        }
    }
}
void USegmentationSensorComponent::OnSampleSensor_Implementation(const FSensorPhysicsState& State)
{
    DeliverPendingCapture(State);
    if(HasPendingCapture())return;
    if(!CanContinueSampling())return;
    auto* World=GetWorld();auto* Bus=World->GetSubsystem<USensorWorldSubsystem>();if(!Bus)return;
    auto Next=MakeShared<FSensorSegmentationCapture>();Next->State=State;TMap<UPrimitiveComponent*,int32> Tokens;
    for(const auto& Object:Bus->GetVisualLabelSnapshot())
    {
        Next->Objects.Add(Object.Identity);
        for(const auto& Weak:Object.Components)if(auto* C=Weak.Get())
        {
            Tokens.Add(C,Object.Identity.CaptureToken);
        }
    }
    if(!CaptureLabelSnapshot(State,Tokens,Next->Planes))return;
    Pending=MoveTemp(Next);
}
bool USegmentationSensorComponent::BuildSegmentationFrame(const TArray<int32>& Tokens,const TArray<FSensorObjectIdentity>& Objects,int64 Time,FSegmentationMeasurement& M) const
{
    M=FSegmentationMeasurement();const auto& C=Configuration;FString Error;
    const int64 N=int64(C.ImageWidth)*C.ImageHeight;if(C.ImageWidth<1||C.ImageHeight<1||N>8388608||Tokens.Num()!=N||Time<0||!C.Segmentation.Validate(Error))return false;
    TMap<int32,const FSensorObjectIdentity*> ByToken;TSet<FString> Keys;TSet<uint32> Identities;TMap<int32,FColor> Colors;
    const bool Panoptic=C.Segmentation.Mode==ESensorSegmentationMode::Panoptic;
    for(const auto& O:Objects)
    {
        const uint32 Id=(uint32(O.ClassId)<<16)|O.InstanceId;
        if(O.ObjectKey.IsEmpty()||O.ClassId<0||O.ClassId>255||O.InstanceId<1||O.InstanceId>65535||O.CaptureToken<1||O.CaptureToken>0xffffff||ByToken.Contains(O.CaptureToken)||Keys.Contains(O.ObjectKey)||Identities.Contains(Id))return false;
        ByToken.Add(O.CaptureToken,&O);Keys.Add(O.ObjectKey);Identities.Add(Id);Colors.Add(O.CaptureToken,LabelColor(Panoptic?Id:O.ClassId));
    }
    M.Width=C.ImageWidth;M.Height=C.ImageHeight;M.TimeUs=Time;M.Mode=C.Segmentation.Mode;M.BackgroundLabel=C.Segmentation.BackgroundLabel;M.Calibration=GetCameraCalibration();M.LabelsRgb8.SetNumUninitialized(N*3);if(C.Segmentation.bPublishColoredMap)M.ColoredRgb8.SetNumUninitialized(N*3);
    const auto B=C.Segmentation.BackgroundColorSrgb;const FColor Background(uint8(B.X*255),uint8(B.Y*255),uint8(B.Z*255),255);TSet<int32> Visible;
    for(int32 I=0;I<N;++I)
    {
        const auto* Found=ByToken.Find(Tokens[I]);if(Tokens[I]!=0&&!Found)return false;
        const auto* O=Found?*Found:nullptr;const int32 Class=O?O->ClassId:M.BackgroundLabel,Instance=O?O->InstanceId:0;
        uint8* P=M.LabelsRgb8.GetData()+3*I;P[0]=Panoptic?(Instance&255):Class;P[1]=Panoptic?(Instance>>8):Class;P[2]=Class;
        if(O)Visible.Add(O->CaptureToken);
        if(!M.ColoredRgb8.IsEmpty()){const FColor Color=O&&(Panoptic?((Class<<16)|Instance):Class)!=M.BackgroundLabel?Colors[O->CaptureToken]:Background;uint8* R=M.ColoredRgb8.GetData()+3*I;R[0]=Color.R;R[1]=Color.G;R[2]=Color.B;}
    }
    for(const auto& O:Objects)if(Visible.Contains(O.CaptureToken))M.VisibleObjects.Add(O);
    return M.Validate();
}
