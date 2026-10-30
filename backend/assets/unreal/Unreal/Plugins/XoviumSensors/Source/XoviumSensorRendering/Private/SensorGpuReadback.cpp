#include "SensorGpuReadback.h"
#include "TextureResource.h"
#include "RHIGPUReadback.h"
#include "RenderingThread.h"
#include "Math/Float16Color.h"
FSensorGpuFrame::FSensorGpuFrame()=default;
FSensorGpuFrame::~FSensorGpuFrame()=default;
namespace
{
FSensorGpuFramePtr StartReadback(FTextureRenderTargetResource* Resource,int32 W,int32 H,int64 Time,bool Depth,bool Linear,bool FullPrecision=false)
{
    auto Frame=MakeShared<FSensorGpuFrame,ESPMode::ThreadSafe>();Frame->Width=W;Frame->Height=H;Frame->TimeUs=Time;Frame->bDepth=Depth;Frame->bLinearColor=Linear;Frame->bFullPrecision=FullPrecision;
    if(!Resource||W<1||H<1||int64(W)*H>8388608){Frame->Ready.store(true,std::memory_order_release);return Frame;}
    ENQUEUE_RENDER_COMMAND(XoviumSensorCapture)([Frame,Resource](FRHICommandListImmediate& Commands)
    {
        const auto Texture=Resource->GetRenderTargetTexture();
        const EPixelFormat Expected=Frame->bDepth?PF_R32_FLOAT:Frame->bFullPrecision?PF_A32B32G32R32F:Frame->bLinearColor?PF_FloatRGBA:PF_B8G8R8A8;
        if(!Texture||Texture->GetFormat()!=Expected||Texture->GetSizeX()!=Frame->Width||Texture->GetSizeY()!=Frame->Height)
        {Frame->Ready.store(true,std::memory_order_release);return;}
        Frame->Readback=MakeUnique<FRHIGPUTextureReadback>(TEXT("XoviumSensorImage"));Frame->Readback->EnqueueCopy(Commands,Texture);
    });
    return Frame;
}
}
FSensorGpuFramePtr StartSensorReadback(FTextureRenderTargetResource* Resource,int32 W,int32 H,int64 Time,bool Depth)
{return StartReadback(Resource,W,H,Time,Depth,false);}
FSensorGpuFramePtr StartSensorLinearReadback(FTextureRenderTargetResource* Resource,int32 W,int32 H,int64 Time)
{return StartReadback(Resource,W,H,Time,false,true);}
FSensorGpuFramePtr StartSensorFloatReadback(FTextureRenderTargetResource* Resource,int32 W,int32 H,int64 Time)
{return StartReadback(Resource,W,H,Time,false,true,true);}
void PollSensorReadback(const FSensorGpuFramePtr& Frame)
{
    if(!Frame||Frame->Ready.load(std::memory_order_acquire)||Frame->PollQueued.exchange(true))return;
    ENQUEUE_RENDER_COMMAND(XoviumSensorPoll)([Frame](FRHICommandListImmediate& Commands)
    {
        if(Frame->Readback&&Frame->Readback->IsReady())
        {
            int32 Pitch=0,Rows=0;const void* Data=Frame->Readback->Lock(Pitch,&Rows);
            if(Data&&Pitch>=Frame->Width&&Rows>=Frame->Height)
            {
                if(Frame->bDepth)
                {
                    Frame->DepthM.SetNumUninitialized(Frame->Width*Frame->Height);const float* Values=static_cast<const float*>(Data);
                    for(int32 Y=0;Y<Frame->Height;++Y)for(int32 X=0;X<Frame->Width;++X)Frame->DepthM[Y*Frame->Width+X]=Values[Y*Pitch+X]*.01f;
                }
                else if(Frame->bFullPrecision)
                {
                    Frame->LinearColors.SetNumUninitialized(Frame->Width*Frame->Height);const FLinearColor* Values=static_cast<const FLinearColor*>(Data);
                    for(int32 Y=0;Y<Frame->Height;++Y)FMemory::Memcpy(Frame->LinearColors.GetData()+Y*Frame->Width,Values+Y*Pitch,Frame->Width*sizeof(FLinearColor));
                }
                else if(Frame->bLinearColor)
                {
                    Frame->LinearColors.SetNumUninitialized(Frame->Width*Frame->Height);const FFloat16Color* Values=static_cast<const FFloat16Color*>(Data);
                    for(int32 Y=0;Y<Frame->Height;++Y)for(int32 X=0;X<Frame->Width;++X)Frame->LinearColors[Y*Frame->Width+X]=Values[Y*Pitch+X].GetFloats();
                }
                else
                {
                    Frame->Colors.SetNumUninitialized(Frame->Width*Frame->Height);const FColor* Values=static_cast<const FColor*>(Data);
                    for(int32 Y=0;Y<Frame->Height;++Y)FMemory::Memcpy(Frame->Colors.GetData()+Y*Frame->Width,Values+Y*Pitch,Frame->Width*sizeof(FColor));
                }
                Frame->bSuccess=true;
            }
            Frame->Readback->Unlock();Frame->Readback.Reset();Frame->Ready.store(true,std::memory_order_release);
        }
        Frame->PollQueued.store(false);
    });
}

bool DecodeSensorLabelPlanes(const TArray<FSensorGpuFramePtr>& Planes,TArray<int32>& Tokens,FString& Error)
{
    Tokens.Reset();Error.Reset();
    if(Planes.IsEmpty()||Planes.Num()>3||!Planes[0]){Error=TEXT("Missing label capture planes.");return false;}
    const auto& First=Planes[0];const int64 N=int64(First->Width)*First->Height;
    if(First->Width<1||First->Height<1||N>8388608){Error=TEXT("Invalid label capture extent.");return false;}
    Tokens.Init(0,N);
    for(int32 Plane=0;Plane<Planes.Num();++Plane)
    {
        const auto& P=Planes[Plane];if(!P||!P->Ready.load(std::memory_order_acquire)||!P->bSuccess||P->Width!=First->Width||P->Height!=First->Height||P->TimeUs!=First->TimeUs||P->Colors.Num()!=N){Error=TEXT("Incomplete or mismatched label capture planes.");Tokens.Reset();return false;}
        for(int32 I=0;I<N;++I){const auto C=P->Colors[I];if(C.R!=C.G||C.R!=C.B){Error=FString::Printf(TEXT("Unexpected stencil RGB at pixel %d: %d,%d,%d."),I,C.R,C.G,C.B);Tokens.Reset();return false;}Tokens[I]|=int32(C.R)<<(Plane*8);}
    }
    return true;
}
