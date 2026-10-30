#pragma once
#include "CoreMinimal.h"
#include <atomic>
class FRHIGPUTextureReadback;
class FTextureRenderTargetResource;
/** Shared by camera families. One native record per in-flight frame; no UObject crosses threads. */
struct FSensorGpuFrame
{
    FSensorGpuFrame();~FSensorGpuFrame();
    TUniquePtr<FRHIGPUTextureReadback> Readback;
    TArray<float> DepthM;
    TArray<FColor> Colors;
    /** Raw linear channels; no exposure, gamma or SI conversion in readback. */
    TArray<FLinearColor> LinearColors;
    int32 Width=0,Height=0;
    int64 TimeUs=0;
    bool bDepth=false,bLinearColor=false,bFullPrecision=false,bSuccess=false;
    std::atomic<bool> Ready{false},PollQueued{false};
};
using FSensorGpuFramePtr=TSharedPtr<FSensorGpuFrame,ESPMode::ThreadSafe>;
FSensorGpuFramePtr StartSensorReadback(FTextureRenderTargetResource* Resource,int32 Width,int32 Height,int64 TimeUs,bool bDepth);
FSensorGpuFramePtr StartSensorLinearReadback(FTextureRenderTargetResource* Resource,int32 Width,int32 Height,int64 TimeUs);
/** Raw RGBA32F, including metric data packed by a capture pass. */
FSensorGpuFramePtr StartSensorFloatReadback(FTextureRenderTargetResource* Resource,int32 Width,int32 Height,int64 TimeUs);
void PollSensorReadback(const FSensorGpuFramePtr& Frame);

/** Decode exact grayscale stencil bytes, least significant plane first. */
bool DecodeSensorLabelPlanes(const TArray<FSensorGpuFramePtr>& Planes,TArray<int32>& Tokens,FString& Error);
