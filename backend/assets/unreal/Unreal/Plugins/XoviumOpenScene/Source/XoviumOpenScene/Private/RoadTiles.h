#pragma once

#include "SceneLOD.h"
#include "Engine/Texture2D.h"
#include "Materials/MaterialInstanceDynamic.h"

namespace OpenScene
{
struct FRoadVertex
{
    float N,E,Z,Cross,Along,Half,Kind;
    bool Valid() const
    {
        return FMath::Abs(N)<260 && FMath::Abs(E)<260 && FMath::Abs(Z)<20000 &&
            FMath::Abs(Cross)<30 && FMath::Abs(Along)<210000 && Half>0 && Half<=15 &&
            (Kind==1 || Kind==2 || Kind==3 || Kind==4);
    }
};
static_assert(sizeof(FRoadVertex)==28);

struct FRoadTile
{
    FIntPoint Key;
    // Ground strips are visual overlays. Only elevated decks and their
    // structure have collision. Build the buffers off the game thread.
    FProcMeshSection Sections[2];
    int32 Decks=0;

    static FVector2D Swatch(double N,double E)
    {
        return FVector2D(.5+E/512.,.5-N/512.);
    }

    bool Read(const FString& Path)
    {
        TUniquePtr<FArchive> File(IFileManager::Get().CreateFileReader(*Path,FILEREAD_Silent));
        if (!File || File->TotalSize()<sizeof(FHeader)) return false;
        FHeader H;
        File->Serialize(&H,sizeof(H));
        if (File->IsError() || FMemory::Memcmp(H.Tag,"XRD1",4) ||
            H.North!=Key.X || H.East!=Key.Y || H.Count<0 || H.Count>450000 || H.Count%3 ||
            File->TotalSize()!=int64(sizeof(H)+H.Count*sizeof(FRoadVertex))) return false;
        TArray<FRoadVertex> Raw;
        Raw.SetNumUninitialized(H.Count);
        if (H.Count) File->Serialize(Raw.GetData(),H.Count*sizeof(FRoadVertex));
        if (File->IsError() || Raw.ContainsByPredicate([](const FRoadVertex& V){return !V.Valid();}))
            return false;
        Sections[1].bEnableCollision=true;
        for (int32 I=0;I<H.Count;I+=3)
        {
            const float Kind=Raw[I].Kind;
            if (Raw[I+1].Kind!=Kind || Raw[I+2].Kind!=Kind) return false;
            auto& Section=Sections[Kind==1 ? 0 : 1];
            FVector P[3];
            for (int32 J=0;J<3;++J)
            {
                const auto& R=Raw[I+J];
                P[J]=FVector(R.N,R.E,R.Z)*100.;
            }
            const FVector Normal=FVector::CrossProduct(P[2]-P[0],P[1]-P[0]).GetSafeNormal();
            if (Normal.IsNearlyZero()) continue;
            if (Kind==2) ++Decks;
            for (int32 J=0;J<3;++J)
            {
                const auto& R=Raw[I+J];
                Section.ProcIndexBuffer.Add(Section.ProcVertexBuffer.Num());
                auto& V=Section.ProcVertexBuffer.AddDefaulted_GetRef();
                V.Position=P[J];
                V.Normal=Normal;
                V.Color=FColor::White;
                V.UV0=Swatch(R.N,R.E);
                V.UV1=FVector2D(R.Cross,R.Along);
                V.UV2=FVector2D(-Kind,R.Half);
                Section.SectionLocalBox+=P[J];
            }
        }
        return true;
    }
};

class FRoadStream
{
    struct FPage
    {
        TWeakObjectPtr<UProceduralMeshComponent> Mesh;
        TWeakObjectPtr<UMaterialInstanceDynamic> Surface;
        TWeakObjectPtr<UTexture> Bound;
        FLinearColor Transform=FLinearColor(1,1,0,0);
        bool bOrtho=false;
        int32 Decks=0;
    };
    TMap<FIntPoint,FPage> Pages;
    TFuture<TSharedPtr<FRoadTile>> Reading;
    FIntPoint Centre=FIntPoint(MAX_int32,MAX_int32);
    double NextRead=0, NextBind=0;

    static int32 Ring(FIntPoint K,FIntPoint C)
    {
        return FMath::Max(FMath::Abs(K.X-C.X),FMath::Abs(K.Y-C.Y));
    }

    // The fallback texture is the terrain actor's existing north-up page.
    // Rebind after a page swap. No new imagery provider or readback required.
    static UTexture* GroundPage(ADynamicTerrainActor* Actor,FIntPoint Cell,FLinearColor& Mapping)
    {
        auto* Terrain=Actor->Terrain.Get();
        if (!Terrain) return nullptr;
        const FVector Origin(Cell.X*TileCm,Cell.Y*TileCm,0);
        const FTransform T=Terrain->GetComponentTransform();
        const FVector Local=T.InverseTransformPosition(Origin);
        for (int32 I=0;I<Terrain->GetNumSections();++I)
        {
            const auto* Section=Terrain->GetProcMeshSection(I);
            if (!Section || !Section->SectionLocalBox.IsInsideOrOnXY(Local) ||
                Section->ProcVertexBuffer.Num()<4) continue;
            auto* Ground=Cast<UMaterialInstanceDynamic>(Terrain->GetMaterial(I));
            if (!Ground) continue;
            UTexture* Texture=Ground->K2_GetTextureParameterValue(TEXT("TerrainTexture"));
            if (!Texture) continue;
            const auto& A=Section->ProcVertexBuffer[0];
            const auto& B=Section->ProcVertexBuffer.Last();
            const auto P=T.TransformPosition(A.Position), Q=T.TransformPosition(B.Position);
            if (FMath::Abs(Q.X-P.X)<100. || FMath::Abs(Q.Y-P.Y)<100.) continue;
            const double U=(B.UV0.X-A.UV0.X)/(Q.Y-P.Y);
            const double V=(B.UV0.Y-A.UV0.Y)/(Q.X-P.X);
            Mapping=FLinearColor(51200.*U,-51200.*V,
                A.UV0.X+(Origin.Y-25600.-P.Y)*U,A.UV0.Y+(Origin.X+25600.-P.X)*V);
            return Texture;
        }
        return nullptr;
    }

    void Bind(ADynamicTerrainActor* Actor,FIntPoint K,FPage& Page,UTexture2D* Ortho)
    {
        auto* MID=Page.Surface.Get();
        if (!MID) return;
        FLinearColor Mapping(1,1,0,0);
        UTexture* Tex=Ortho ? Ortho : GroundPage(Actor,K,Mapping);
        if (Page.Bound.Get()==Tex && Page.Transform==Mapping && Page.bOrtho==(Ortho!=nullptr)) return;
        if (Tex)
        {
            MID->SetTextureParameterValue(TEXT("RoofPhoto"),Tex);
            MID->SetVectorParameterValue(TEXT("PhotoTransform"),Mapping);
        }
        // Coarse terrain imagery can be several metres per texel. Keep road
        // markings legible until a higher-resolution orthophoto arrives.
        MID->SetScalarParameterValue(TEXT("UseRoofPhoto"),Ortho ? 1.f : Tex ? .50f : 0.f);
        Page.Bound=Tex;
        Page.bOrtho=Ortho!=nullptr;
        Page.Transform=Mapping;
        if (Page.Decks && Tex)
            UE_LOG(LogOpenScene,Display,TEXT("Bridge N=%d E=%d deckTriangles=%d texture=%s"),
                K.X,K.Y,Page.Decks,Ortho ? TEXT("ortho") : TEXT("terrain"));
    }

public:
    ~FRoadStream()
    {
        if (Reading.IsValid()) Reading.Wait();
        for (auto& Pair:Pages) if (auto* C=Pair.Value.Mesh.Get()) C->DestroyComponent();
    }

    bool HasRoad(FIntPoint Cell) const
    {
        const auto* Found=Pages.Find(Cell);
        return Found && Found->Mesh.IsValid();
    }

    void SetImage(ADynamicTerrainActor* Actor,FIntPoint Cell,UTexture2D* Tex)
    {
        if (auto* Page=Pages.Find(Cell)) Bind(Actor,Cell,*Page,Tex);
    }

    void Tick(ADynamicTerrainActor* Actor,const FString& Directory,FIntPoint Cell,
              UMaterialInterface* Material,const TMap<FIntPoint,TWeakObjectPtr<UTexture2D>>& Photos,double Now)
    {
        if (Centre!=Cell)
        {
            Centre=Cell;
            for (auto It=Pages.CreateIterator();It;++It)
                if (Ring(It.Key(),Cell)>MeshRadius)
                {
                    if (auto* Mesh=It.Value().Mesh.Get()) Mesh->DestroyComponent();
                    It.RemoveCurrent();
                }
            NextRead=0;
        }
        if (Now>=NextBind)
        {
            NextBind=Now+.5;
            for (auto& P:Pages)
                if (!P.Value.bOrtho) Bind(Actor,P.Key,P.Value,Photos.FindRef(P.Key).Get());
        }
        if (Reading.IsValid())
        {
            if (!Reading.IsReady()) return;
            auto Data=Reading.Consume();
            if (!Data) NextRead=Now+.4;
            if (Data && Ring(Data->Key,Cell)<=MeshRadius && !Pages.Contains(Data->Key))
            {
                const auto K=Data->Key;
                auto& Page=Pages.Add(K);
                Page.Decks=Data->Decks;
                const int32 Ground=Data->Sections[0].ProcIndexBuffer.Num()/3;
                const int32 Bridge=Data->Sections[1].ProcIndexBuffer.Num()/3;
                if (Ground || Bridge)
                {
                    auto* Mesh=NewObject<UProceduralMeshComponent>(Actor,NAME_None,RF_Transient);
                    Page.Mesh=Mesh;
                    Mesh->SetCanEverAffectNavigation(false);
                    Mesh->SetWorldLocation(FVector(K.X*TileCm,K.Y*TileCm,0));
                    Mesh->ComponentTags.Add(TEXT("XoviumRoad"));
                    Mesh->bUseAsyncCooking=true;
                    Mesh->bUseComplexAsSimpleCollision=true;
                    Mesh->SetCastShadow(Bridge>0);
                    if (Bridge) Mesh->SetCollisionProfileName(TEXT("BlockAll"));
                    else Mesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
                    auto* MID=UMaterialInstanceDynamic::Create(Material,Mesh);
                    Page.Surface=MID;
                    for (int32 I=0;I<2;++I)
                        if (Data->Sections[I].ProcIndexBuffer.Num())
                        {
                            Mesh->SetMaterial(I,MID);
                            Mesh->SetProcMeshSection(I,Data->Sections[I]);
                        }
                    Bind(Actor,K,Page,Photos.FindRef(K).Get());
                    Mesh->RegisterComponent();
                }
                UE_LOG(LogOpenScene,Display,TEXT("Roads N=%d E=%d ground=%d bridge=%d tiles=%d"),
                       K.X,K.Y,Ground,Bridge,Pages.Num());
            }
        }
        if (Now<NextRead || Pages.Num()==(2*MeshRadius+1)*(2*MeshRadius+1)) return;
        TArray<FIntPoint> Queue;
        for (int32 R=0;R<=MeshRadius;++R)
            for (int32 X=-R;X<=R;++X)
                for (int32 Y=-R;Y<=R;++Y)
                {
                    const auto K=Centre+FIntPoint(X,Y);
                    if (Ring(K,Centre)==R && !Pages.Contains(K)) Queue.Add(K);
                }
        Reading=Async(EAsyncExecution::ThreadPool,[Directory,Queue=MoveTemp(Queue)]()->TSharedPtr<FRoadTile>{
            for (FIntPoint K:Queue)
            {
                const FString Path=Directory/FString::Printf(TEXT("%d_%d.roads"),K.X,K.Y);
                if (!IFileManager::Get().FileExists(*Path)) continue;
                auto Tile=MakeShared<FRoadTile>();
                Tile->Key=K;
                if (Tile->Read(Path)) return Tile;
            }
            return {};
        });
    }
};
}
