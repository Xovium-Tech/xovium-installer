#pragma once

#include "CoreMinimal.h"
#include "Async/Async.h"
#include "DynamicTerrainActor.h"
#include "HAL/FileManager.h"
#include "Materials/MaterialInterface.h"
#include "ProceduralMeshComponent.h"
#include "UObject/StrongObjectPtr.h"

DECLARE_LOG_CATEGORY_EXTERN(LogOpenScene,Log,All);
namespace OpenScene
{
inline int32 ViewStride(int32 PhysicsHz,float TargetHz)
{
    if (!FMath::IsFinite(TargetHz) || TargetHz<=0.f || TargetHz>=PhysicsHz) return 1;
    return FMath::Max(1,FMath::RoundToInt(PhysicsHz/FMath::Max(1.f,TargetHz)));
}

// Measure lateness in seconds at the end of each physics tick. Change only
// the spacing of main viewport draws. Never change a simulation time step.
struct FViewPacer
{
    int32 Target=0, Stride=0, Remaining=0;
    double Last=0., Behind=0., OverSince=0., NextAdjust=0., RecoverAt=0.;
    bool bAdaptive=false;

    bool Advance(int32 Hz,int32 Requested,bool Adapt,double Now,bool Force)
    {
        const double Elapsed=Now-Last;
        if (Target!=Requested || bAdaptive!=Adapt || Elapsed<0. || Elapsed>.5)
        {
            // A pause, map change or explicit console override starts fresh.
            Target=Stride=Requested;
            bAdaptive=Adapt;
            Behind=OverSince=NextAdjust=RecoverAt=0.;
            Remaining=0;
        }
        else if (Adapt && Requested>1)
        {
            // PX4 starts its clock after terrain startup. Forget a constant
            // time offset even if subsequent ticks are paced exactly at Hz.
            Behind=FMath::Clamp(Behind*(1.-.5/Hz)+Elapsed-1./Hz,0.,.12);
            const int32 Step=FMath::Max(1,Hz/250);
            // Ignore isolated readbacks and upload spikes. If the flight
            // stays late, space draws up to 32 ms apart at the default rate.
            if (Behind>.018)
            {
                if (!OverSince) OverSince=Now;
                if (Now-OverSince>=.064)
                {
                    // Only sustained pressure should postpone recovery. A
                    // readback every 240 ms otherwise keeps a slow rate latched.
                    RecoverAt=Now+.42;
                    if (Now>=NextAdjust)
                    {
                        Stride=FMath::Min(Stride+Step,FMath::Max(Requested,8*Step));
                        NextAdjust=Now+.08;
                    }
                }
            }
            else OverSince=0.;
            // Require headroom before restoring each presentation step.
            if (Stride>Requested && Behind<.012 && Now>=RecoverAt)
            {
                Stride=FMath::Max(Stride-Step,Requested);
                RecoverAt=Now+.42;
                NextAdjust=Now;
            }
        }
        Last=Now;
        if (Remaining>0 && !Force)
        {
            --Remaining;
            return false;
        }
        // A requested screenshot counts as a draw. Reuse its presentation
        // slot instead of drawing a second, nearly identical frame next tick.
        Remaining=Stride-1;
        return true;
    }
};

constexpr int32 TileMetres=400;
constexpr double TileCm=TileMetres*100.;
constexpr int32 MeshRadius=2, PointRadius=1;
struct FHeader { char Tag[4]; int32 North, East, Count; };
// Match the physical near-terrain radius. OuterVisualRadiusM describes the
// planet-scale backdrop, not the range of individual ground objects.
inline double SceneRadius(double Metres)
{
    // The UE bridge caps at 15 km, then native normalizeConfig applies 1 km.
    return FMath::IsFinite(Metres) ? FMath::Clamp(Metres,1000.,15000.) : 0.;
}

inline int32 BlockBudget(double Radius)
{
    // Inverse area keeps the total number of distant boxes bounded even
    // on a dense city flight. About 650 per Zürich cell, 18 at 15 km.
    return FMath::Clamp(FMath::RoundToInt(4.e9/FMath::Max(1., Radius*Radius)), 18, 4096);
}

inline bool InRange(int32 X, int32 Y, double Metres)
{
    const int32 DX=FMath::Max(0,FMath::Abs(X)-1), DY=FMath::Max(0,FMath::Abs(Y)-1);
    return double(DX*DX+DY*DY)*TileMetres*TileMetres < Metres*Metres;
}

inline bool DenseCanopy(const FIntPoint& Cell, const FVector& Position, bool AlreadyDense)
{
    // Use the nearest edge of the tile. Both sides of a crossing are dense,
    // with an extra 65 m before demotion to avoid churn while circling.
    const double X=FMath::Max(0.,FMath::Abs(Position.X/100.-Cell.X*TileMetres)-TileMetres*.5);
    const double Y=FMath::Max(0.,FMath::Abs(Position.Y/100.-Cell.Y*TileMetres)-TileMetres*.5);
    return X*X+Y*Y <= FMath::Square(AlreadyDense ? 140. : 75.);
}

struct FProxyRecord
{
    float N,E,Bottom,Top,AxisN,AxisE,HalfWidth,Tint;
    float Salience() const
    {
        return (Top-Bottom)*HalfWidth*FMath::Sqrt(AxisN*AxisN+AxisE*AxisE);
    }
    bool Valid() const
    {
        return FMath::Abs(N)<20000 && FMath::Abs(E)<20000 && FMath::Abs(Bottom)<20000 &&
            FMath::Abs(Top)<20000 && Top>Bottom && FMath::Abs(AxisN)<20000 &&
            FMath::Abs(AxisE)<20000 && (AxisN!=0 || AxisE!=0) &&
            HalfWidth>0 && HalfWidth<20000 && Tint>=0 && Tint<=1;
    }
};
static_assert(sizeof(FProxyRecord)==32);

struct FProxyMesh
{
    FIntVector Key;
    TArray<FVector> Vertices;
    TArray<int32> Indices;
    TArray<FColor> Colors;

    void Vertex(FVector P,FColor C)
    {
        Vertices.Add(P*100.);
        Colors.Add(C);
    }

    void Block(const FProxyRecord& R)
    {
        const FVector A(R.AxisN,R.AxisE,0), B=FVector(-R.AxisE,R.AxisN,0).GetSafeNormal()*R.HalfWidth;
        const FVector Offset[]={-A-B,A-B,A+B,-A+B};
        const int32 I=Vertices.Num();
        const int32 Tone=int32(R.Tint*47);
        const FColor Lower(18+Tone/2,17+Tone/2,16+Tone/2,0), Upper(62+Tone,57+Tone,50+Tone,0);
        const FColor Roof=R.Tint<.21f ? FColor(73,34,21) : FColor(19+Tone,18+Tone,17+Tone);
        for (const FVector& D:Offset) Vertex(FVector(R.N,R.E,R.Bottom)+D,Lower);
        for (const FVector& D:Offset) Vertex(FVector(R.N,R.E,R.Top)+D,Upper);
        for (const FVector& D:Offset) Vertex(FVector(R.N,R.E,R.Top)+D,Roof);
        for (int32 J=0; J<4; ++J)
        {
            const int32 L=I+J, H=I+(J+1)%4;
            Indices.Append({L,L+4,H,H,L+4,H+4});
        }
        Indices.Append({I+8,I+10,I+9,I+8,I+11,I+10});
    }

    void Crown(const FProxyRecord& R, float Scale)
    {
        const int32 I=Vertices.Num();
        const float Height=R.Top-R.Bottom;
        const float Radius=R.AxisN*Scale;
        const int32 Tone=int32(R.Tint*12);
        Vertex({R.N,R.E,R.Bottom}, FColor(2,5,2,128));
        for (int32 J=0; J<4; ++J)
        {
            const float Angle=(R.Tint+J)*1.57079633f;
            const float N=FMath::Cos(Angle), E=FMath::Sin(Angle);
            const int32 Light=int32(7*(1.f-.8f*N+.5f*E));
            Vertex({R.N+N*Radius,R.E+E*Radius*.93f,R.Bottom+Height*(.38f+.09f*N)},
                   FColor(3+Tone/2+Light,10+Tone+Light,4+Light/2,128));
            Vertex({R.N+(.76f*N-.29f*E)*Radius,R.E+(.76f*E+.29f*N)*Radius,
                    R.Bottom+Height*(.76f+.08f*E)},FColor(8+Tone+Light,21+Tone+Light,6+Light,128));
        }
        Vertex({R.N+.12f*Radius,R.E,R.Top},FColor(22+Tone,39+Tone,12+Tone/2,128));
        for (int32 J=0; J<4; ++J)
        {
            const int32 L=I+1+J*2, H=I+1+((J+1)%4)*2;
            Indices.Append({L,H,I,L,L+1,H,H,L+1,H+1,L+1,I+9,H+1});
        }
    }

    bool Read(const FString& Path, double Radius)
    {
        TUniquePtr<FArchive> File(IFileManager::Get().CreateFileReader(*Path,FILEREAD_Silent));
        if (!File || File->TotalSize()<16) return false;
        FHeader H;
        File->Serialize(&H,sizeof(H));
        if (File->IsError() || FMemory::Memcmp(H.Tag,Key.Z ? "XTR1" : "XBL1",4) ||
            H.North!=Key.X || H.East!=Key.Y || H.Count<0 || H.Count>4096 ||
            File->TotalSize()!=int64(16+H.Count*sizeof(FProxyRecord))) return false;
        TArray<FProxyRecord> Rows;
        Rows.SetNumUninitialized(H.Count);
        if (H.Count) File->Serialize(Rows.GetData(),H.Count*sizeof(FProxyRecord));
        if (File->IsError() || Rows.ContainsByPredicate([](const FProxyRecord& R){return !R.Valid();}))
            return false;
        if (!Key.Z)
        {
            const int32 Limit=BlockBudget(Radius);
            if (Rows.Num()>Limit)
            {
                Rows.Sort([](const FProxyRecord& A,const FProxyRecord& B){return A.Salience()>B.Salience();});
                Rows.SetNum(Limit,EAllowShrinking::No);
            }
            Vertices.Reserve(12*Rows.Num());
            Colors.Reserve(12*Rows.Num());
            Indices.Reserve(30*Rows.Num());
            for (const auto& R:Rows) Block(R);
        }
        else
        {
            // One dominant crown per bin. Coarsen the bins for wider scenes
            // to keep distant canopy vertex counts bounded as range increases.
            const int32 Bins=FMath::Clamp(FMath::RoundToInt(50000./Radius),4,40);
            TArray<const FProxyRecord*> Tops;
            Tops.SetNumZeroed(Bins*Bins);
            for (const auto& R:Rows)
            {
                const int32 X=FMath::Clamp(int32((R.N/TileMetres+.5f)*Bins),0,Bins-1);
                const int32 Y=FMath::Clamp(int32((R.E/TileMetres+.5f)*Bins),0,Bins-1);
                auto& Top=Tops[X*Bins+Y];
                if (!Top || R.Top>Top->Top) Top=&R;
            }
            const int32 Max=FMath::Min(Bins*Bins,H.Count);
            Vertices.Reserve(10*Max);
            Colors.Reserve(10*Max);
            Indices.Reserve(48*Max);
            for (const auto* R:Tops) if (R) Crown(*R,FMath::Clamp(24.f/Bins,1.f,2.4f));
        }
        return true;
    }
};

// A separate async reader keeps missing horizon tiles out of the near loader.
// All distance meshes are visual only and carry no sensor or collision tags.
class FHorizon
{
    using FBatch=TArray<TSharedPtr<FProxyMesh>>;
    struct FPage
    {
        TWeakObjectPtr<UProceduralMeshComponent> Mesh;
        int32 Tris=0;
    };
    TStrongObjectPtr<UMaterialInterface> Material;
    TMap<FIntVector,FPage> Pages;
    TSet<FIntVector> Wanted;
    TArray<FIntVector> Queue;
    TFuture<FBatch> Reading;
    FBatch Ready;
    FIntPoint Centre=FIntPoint(MAX_int32,MAX_int32);
    double Radius=-1, NextScan=0, NextStats=0;
    bool bVegetation=false;
    bool bCanopySource=false;
    bool bChanged=false;

    void RequestMissing(double Now)
    {
        Queue.Reset();
        for (const auto& K:Wanted)
            if (!Pages.Contains(K)) Queue.Add(K);
        auto Priority=[this](const FIntVector& K){
            return FMath::Square(K.X-Centre.X)+FMath::Square(K.Y-Centre.Y);
        };
        Queue.Sort([&](const FIntVector& A,const FIntVector& B){return Priority(A)>Priority(B);});
        NextScan=Now+.8;
    }

public:
    void Init()
    {
        const FString Asset=FPlatformMisc::GetEnvironmentVariable(TEXT("XOVIUM_UE_LOD_MATERIAL"));
        bCanopySource=FPlatformMisc::GetEnvironmentVariable(TEXT("XOVIUM_SCENE_VEGETATION"))==TEXT("1");
        if (!Asset.IsEmpty()) Material.Reset(LoadObject<UMaterialInterface>(nullptr,*Asset));
    }
    ~FHorizon()
    {
        if (Reading.IsValid()) Reading.Wait();
        for (auto& Pair:Pages) if (auto* C=Pair.Value.Mesh.Get()) C->DestroyComponent();
    }

    void SetNear(const FIntVector& Key,bool Present)
    {
        if (auto* Page=Pages.Find(Key))
            if (auto* Mesh=Page->Mesh.Get()) Mesh->SetVisibility(!Present);
    }

    void Tick(ADynamicTerrainActor* Actor,const FString& Directory,FIntPoint Cell,int32 Mode,
              const TMap<FIntVector,TWeakObjectPtr<UPrimitiveComponent>>& Near,double Now)
    {
        if (!Material.IsValid()) return;
        const double NewRadius=SceneRadius(Actor->RadiusM);
        const bool Vegetation=bCanopySource && Mode==1;
        if (Cell!=Centre || Radius!=NewRadius || Vegetation!=bVegetation)
        {
            Centre=Cell; Radius=NewRadius; bVegetation=Vegetation;
            Wanted.Reset();
            const int32 Range=FMath::CeilToInt(Radius/TileMetres);
            for (int32 X=-Range; X<=Range; ++X)
                for (int32 Y=-Range; Y<=Range; ++Y)
                {
                    if (!InRange(X,Y,Radius)) continue;
                    const int32 Ring=FMath::Max(FMath::Abs(X),FMath::Abs(Y));
                    if (Ring>=MeshRadius) Wanted.Add(FIntVector(Cell.X+X,Cell.Y+Y,0));
                    if (Vegetation && Ring>=PointRadius) Wanted.Add(FIntVector(Cell.X+X,Cell.Y+Y,1));
                }
            for (auto It=Pages.CreateIterator();It;++It)
                if (!Wanted.Contains(It.Key()))
                {
                    if (auto* C=It.Value().Mesh.Get()) C->DestroyComponent();
                    It.RemoveCurrent();
                }
            Ready.Reset();
            RequestMissing(Now);
            bChanged=true;
        }
        if (Reading.IsValid() && Reading.IsReady()) Ready=Reading.Consume();
        // Bound game-thread work even when a whole ring is already cached.
        // Always allow the first upload so slow frames cannot starve the queue.
        const double Deadline=FPlatformTime::Seconds()+.00065;
        for (int32 I=0; I<4 && !Ready.IsEmpty() && (I==0 || FPlatformTime::Seconds()<Deadline); ++I)
        {
            auto Page=Ready.Pop(EAllowShrinking::No);
            const auto K=Page->Key;
            if (Wanted.Contains(K) && !Pages.Contains(K))
            {
                auto& Entry=Pages.Add(K);
                if (Page->Vertices.Num())
                {
                    auto* M=NewObject<UProceduralMeshComponent>(Actor,NAME_None,RF_Transient);
                    M->SetCollisionEnabled(ECollisionEnabled::NoCollision);
                    M->SetCanEverAffectNavigation(false);
                    M->SetCastShadow(false);
                    M->SetMaterial(0,Material.Get());
                    M->SetWorldLocation(FVector(K.X*TileCm,K.Y*TileCm,0));
                    M->ComponentTags.Add(TEXT("XoviumVisualLOD"));
                    M->CreateMeshSection(0,Page->Vertices,Page->Indices,{},{},Page->Colors,{},false);
                    M->SetVisibility(!Near.Contains(K));
                    M->RegisterComponent();
                    Entry.Mesh=M;
                    Entry.Tris=Page->Indices.Num()/3;
                }
                bChanged=true;
            }
        }
        if (Ready.IsEmpty() && !Reading.IsValid() && Pages.Num()!=Wanted.Num())
        {
            if (Queue.IsEmpty() && Now>=NextScan) RequestMissing(Now);
            if (!Queue.IsEmpty())
            {
                TArray<FIntVector> Batch;
                while (Batch.Num()<8 && !Queue.IsEmpty()) Batch.Add(Queue.Pop(EAllowShrinking::No));
                Reading=Async(EAsyncExecution::ThreadPool,[Batch=MoveTemp(Batch),Directory,Metres=Radius]{
                    FBatch Result;
                    for (const auto& K:Batch)
                    {
                        const FString Path=Directory/FString::Printf(TEXT("%d_%d.%s"),K.X,K.Y,
                            K.Z ? TEXT("crowns") : TEXT("blocks"));
                        if (!IFileManager::Get().FileExists(*Path)) continue;
                        auto Page=MakeShared<FProxyMesh>();
                        Page->Key=K;
                        if (Page->Read(Path,Metres)) Result.Add(Page);
                    }
                    return Result;
                });
            }
        }
        if (bChanged && (Now>=NextStats || Pages.Num()==Wanted.Num()))
        {
            int32 Buildings=0,Trees=0,Tris=0;
            for (auto& P:Pages)
                if (auto* M=P.Value.Mesh.Get(); M && M->IsVisible())
                {
                    P.Key.Z ? ++Trees : ++Buildings;
                    Tris+=P.Value.Tris;
                }
            UE_LOG(LogOpenScene,Display,TEXT("Horizon N=%d E=%d radius=%.1fm ready=%d/%d buildings=%d canopy=%d triangles=%d"),
                Cell.X,Cell.Y,Radius,Pages.Num(),Wanted.Num(),Buildings,Trees,Tris);
            NextStats=Now+1.;
            bChanged=false;
        }
    }
};
}
