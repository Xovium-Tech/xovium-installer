// The terrain actor and its FollowActor use centimetres north, east, up.
// Downloading, projecting and triangulating never run in Unreal.
#include "Async/Async.h"
#include "BuildingSurfaces.h"
#include "SceneLOD.h"
#include "RoadTiles.h"
#include "DynamicTerrainActor.h"
#include "Engine/Texture2D.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "HAL/FileManager.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformMisc.h"
#include "LidarPointCloud.h"
#include "LidarPointCloudComponent.h"
#include "Materials/MaterialInterface.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "UnrealClient.h"
#include "Misc/FileHelper.h"
#include "Modules/ModuleManager.h"
#include "ProceduralMeshComponent.h"
#include "UObject/StrongObjectPtr.h"
#include "Vegetation.h"

DEFINE_LOG_CATEGORY(LogOpenScene);
namespace OpenScene
{
static TAutoConsoleVariable<int32> PointMode(TEXT("xov.Scene.Points"), 1,
    TEXT("0 buildings and roads, 1 survey or satellite vegetation, 2 all survey or building samples."));
static TAutoConsoleVariable<float> ViewHz(TEXT("xov.Scene.ViewHz"), 62.5f,
    TEXT("Target main viewport rate in real-time PX4 flight, rounded to a whole physics interval. 0 draws every step."));
static TAutoConsoleVariable<int32> AdaptiveView(TEXT("xov.Scene.AdaptiveView"), 1,
    TEXT("Temporarily space out main viewport draws when real-time PX4 falls behind. 0 keeps a fixed interval."));

static_assert(sizeof(FHeader) == 16 && sizeof(FSample) == 16 && sizeof(FVector3f) == 12);

// Key Z selects mesh (0), canopy (1), all points (2), or a roof texture (3).
constexpr int32 RoofLayer = 3, RecolourLayer = 4, PhotoSize = 1024;
constexpr int32 PhotoBytes = 4*((4*PhotoSize*PhotoSize-1)/3);
struct FTile
{
    FIntVector Key;
    TArray<FVector> Vertices, Normals;
    TArray<int32> Indices;
    FBuildingSurfaces Surfaces;
    TArray<uint8> Photo;
    TArray<FLidarPointCloudPoint> Points;
    bool bSampledPhoto = false;
    bool bDense = true;
    int32 ImageWidth = PhotoSize;
    int32 Measured=0, Estimated=0, Trunks=0, Bushes=0, Coloured=0;

    bool Read(const FString& Path)
    {
        TUniquePtr<FArchive> File(IFileManager::Get().CreateFileReader(*Path, FILEREAD_Silent));
        if (!File || File->TotalSize() < int64(sizeof(FHeader))) return false;
        FHeader H;
        File->Serialize(&H, sizeof(H));
        if (Key.Z == RoofLayer)
        {
            if (File->IsError() || FMemory::Memcmp(H.Tag, "XRF1", 4) || H.North != Key.X ||
                H.East != Key.Y || H.Count != PhotoSize ||
                File->TotalSize() != int64(sizeof(H)) + PhotoBytes) return false;
            const int32 Bytes=4*((4*ImageWidth*ImageWidth-1)/3);
            File->Seek(sizeof(H)+PhotoBytes-Bytes);
            Photo.SetNumUninitialized(Bytes);
            File->Serialize(Photo.GetData(), Bytes);
            return !File->IsError();
        }
        const int32 Size = Key.Z ? sizeof(FSample) : sizeof(FVector3f);
        if (File->IsError() || FMemory::Memcmp(H.Tag, Key.Z==1 ? "XVG1" : Key.Z ? "XPC1" : "XMB1", 4) ||
            H.North != Key.X || H.East != Key.Y || H.Count < 0 ||
            H.Count > (Key.Z ? 240000 : 1500000) || (!Key.Z && H.Count % 3) ||
            File->TotalSize() != int64(sizeof(H)) + int64(H.Count) * Size) return false;
        if (!H.Count) return true;
        if (Key.Z)
        {
            TArray<FSample> Input;
            Input.SetNumUninitialized(H.Count);
            File->Serialize(Input.GetData(), H.Count * Size);
            if (File->IsError()) return false;
            if (Key.Z == 1)
            {
                for (const FSample& P : Input)
                {
                    FVector3f V(P.North,P.East,P.Up);
                    if (V.ContainsNaN() || V.GetAbsMax()>20000.f) return false;
                    if (P.Class>=131 && P.Class<=133) ++Estimated;
                }
                FVegetation Canopy(Photo, PhotoSize, Key, Points,bDense);
                Canopy.Build(Input);
                Measured=Canopy.Measured-Estimated;
                Trunks=Canopy.Trunks;
                Bushes=Canopy.Bushes;
                Coloured=Canopy.PhotoSamples;
                bSampledPhoto=!Photo.IsEmpty();
                Photo.Empty();
                return true;
            }
            Points.Reserve(H.Count);
            for (const FSample& P : Input)
            {
                FVector3f V(P.North, P.East, P.Up);
                if (V.ContainsNaN() || V.GetAbsMax() > 20000.f) return false;
                Points.Emplace(V * 100.f, P.Red, P.Green, P.Blue, uint8(255), P.Class);
            }
            return true;
        }

        TArray<FVector3f> Input;
        Input.SetNumUninitialized(H.Count);
        File->Serialize(Input.GetData(), H.Count * Size);
        if (File->IsError()) return false;
        Vertices.Reserve(H.Count);
        Normals.Reserve(H.Count);
        Indices.Reserve(H.Count);
        for (int32 I = 0; I < H.Count; I += 3)
        {
            const FVector Normal = FVector::CrossProduct(FVector(Input[I+2] - Input[I]),
                FVector(Input[I+1] - Input[I])).GetSafeNormal();
            for (int32 J = I; J < I + 3; ++J)
            {
                if (Input[J].ContainsNaN() || Input[J].GetAbsMax() > 20000.f) return false;
                Vertices.Add(FVector(Input[J]) * 100.);
                Indices.Add(J);
                Normals.Add(Normal);
            }
        }
        Surfaces.Build(Path, Input, Normals);
        return true;
    }

    UTexture2D* UploadPhoto() const
    {
        UTexture2D* Tex = UTexture2D::CreateTransient(ImageWidth, ImageWidth, PF_B8G8R8A8);
        if (!Tex) return nullptr;
        Tex->SRGB = true;
        Tex->NeverStream = true;
        Tex->AddressX = Tex->AddressY = TA_Clamp;
        auto& Mips = Tex->GetPlatformData()->Mips;
        int32 Offset = 0;
        for (int32 Size = ImageWidth; Size; Size >>= 1)
        {
            if (Size < ImageWidth) Mips.Add(new FTexture2DMipMap(Size, Size, 1));
            auto& Bulk = Mips.Last().BulkData;
            const int32 Bytes = Size*Size*4;
            Bulk.Lock(LOCK_READ_WRITE);
            FMemory::Memcpy(Bulk.Realloc(Bytes), Photo.GetData()+Offset, Bytes);
            Bulk.Unlock();
            Offset += Bytes;
        }
        Tex->UpdateResource();
        return Tex;
    }
};

static int32 PhotoWidth(const FIntVector& K,FIntPoint Centre)
{
    return FMath::Max(FMath::Abs(K.X-Centre.X),FMath::Abs(K.Y-Centre.Y))<=1 ? PhotoSize : 256;
}

static TSharedPtr<FTile> ReadNext(const FString& Directory, const FString& PhotoDir, const FString& Channel,
    const FString& Request, const TArray<FIntVector>& Wanted,const TSet<FIntPoint>& Dense,FIntPoint Centre)
{
    if (!Request.IsEmpty())
    {
        const FString Temp = Channel + TEXT(".tmp");
        if (FFileHelper::SaveStringToFile(Request, *Temp, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM))
            IFileManager::Get().Move(*Channel, *Temp, true, true);
    }
    for (const FIntVector& Key : Wanted)
    {
        const bool Roof = Key.Z == RoofLayer;
        const FString Path = (Roof ? PhotoDir : Directory) / FString::Printf(TEXT("%d_%d.%s"), Key.X, Key.Y,
            Roof ? TEXT("roof") : Key.Z==2 ? TEXT("points") : Key.Z ? TEXT("flora") : TEXT("mesh"));
        if (!IFileManager::Get().FileExists(*Path)) continue;
        TSharedPtr<FTile> Tile = MakeShared<FTile>();
        Tile->Key = Key;
        if (Roof) Tile->ImageWidth=PhotoWidth(Key,Centre);
        Tile->bDense=Dense.Contains(FIntPoint(Key.X,Key.Y));
        if ((Key.Z == 1 || Key.Z == RecolourLayer) && !PhotoDir.IsEmpty())
        {
            const FString Image = PhotoDir / FString::Printf(TEXT("%d_%d.roof"),Key.X,Key.Y);
            FTile Source;
            Source.Key = FIntVector(Key.X,Key.Y,RoofLayer);
            if (IFileManager::Get().FileExists(*Image) && Source.Read(Image))
                Tile->Photo=MoveTemp(Source.Photo);
            else if (Key.Z == RecolourLayer) continue;
            Tile->Key.Z=1;
        }
        if (Tile->Read(Path)) return Tile;
        UE_LOG(LogOpenScene, Warning, TEXT("Skipping invalid cell %s"), *Path);
    }
    return {};
}

class FStream
{
    FHorizon Horizon;
    FRoadStream Roads;
    FString Directory, Channel;
    FString PhotoDir;
    TMap<FIntPoint,TWeakObjectPtr<UTexture2D>> Textured;
    TSet<FIntPoint> Painted;
    TSet<FIntPoint> DenseWanted,DenseLive;
    TStrongObjectPtr<UMaterialInterface> GroundMaterial;
    double NextDensity=0;
    TSet<TWeakObjectPtr<UMaterialInstanceDynamic>> BoundGround;
    TStrongObjectPtr<UTexture2D> EmptyPage;
    double NextGround = 0;
    TWeakObjectPtr<ADynamicTerrainActor> Actor;
    TStrongObjectPtr<UMaterialInterface> Material;
    TMap<FIntVector,TWeakObjectPtr<UPrimitiveComponent>> Resident;
    TFuture<TSharedPtr<FTile>> Reading;
    TFuture<bool> Inserting;
    TStrongObjectPtr<ULidarPointCloud> Cloud;
    TSharedPtr<FTile> Pending;
    FIntPoint Centre = FIntPoint(MAX_int32, MAX_int32);
    int32 Mode = -1;
    double NextRead = 0, NextReport = 0;

    // Share roof textures with the ground, without changing the streamed
    // terrain mesh or its collision. Terrain can replace a page MID on any tick.
    void RefreshGround(double Now)
    {
        if (!EmptyPage.IsValid() || Now < NextGround || !Actor->Terrain) return;
        NextGround = Now + .25;
        static_assert(MeshRadius == 2, "Keep the terrain material in sync with the active grid");
        TSet<TWeakObjectPtr<UMaterialInstanceDynamic>> Current;
        for (int32 I=0; I<Actor->Terrain->GetNumMaterials(); ++I)
        {
            auto* MID = Cast<UMaterialInstanceDynamic>(Actor->Terrain->GetMaterial(I));
            if (!MID || MID->Parent!=GroundMaterial.Get()) continue;
            Current.Add(MID);
            if (BoundGround.Contains(MID)) continue;
            for (int32 Index=0; Index<25; ++Index)
            {
                const FIntPoint Cell = Centre + FIntPoint(Index/5-2, Index%5-2);
                UTexture2D* Page = Textured.FindRef(Cell).Get();
                // Clear any reference to the previous occupant of an empty slot.
                MID->SetTextureParameterValue(*FString::Printf(TEXT("Ortho%d"),Index),
                                              Page ? Page : EmptyPage.Get());
            }
            MID->SetVectorParameterValue(TEXT("CentreMask"), FLinearColor(Centre.X,Centre.Y,1.f,0.f));
        }
        BoundGround = MoveTemp(Current);
    }

    bool Wanted(const FIntVector& Key) const
    {
        if (Key.Z == RoofLayer) return Resident.FindRef(FIntVector(Key.X,Key.Y,0)).IsValid() ||
            (Roads.HasRoad(FIntPoint(Key.X,Key.Y)) &&
             FMath::Max(FMath::Abs(Key.X-Centre.X),FMath::Abs(Key.Y-Centre.Y))<=MeshRadius);
        return (!Key.Z || Key.Z == Mode) &&
            FMath::Max(FMath::Abs(Key.X - Centre.X), FMath::Abs(Key.Y - Centre.Y)) <=
                (Key.Z ? PointRadius : MeshRadius);
    }

    void Publish()
    {
        const FIntVector K = Pending->Key;
        if (K.Z == RoofLayer)
        {
            // Textures can arrive after the solid. Never replace or recook
            // the building's collision when a photo becomes available.
            const FIntPoint Cell(K.X,K.Y);
            if (UTexture2D* Tex = Pending->UploadPhoto())
            {
                if (auto* Mesh = Resident.FindRef(FIntVector(K.X,K.Y,0)).Get())
                    if (auto* MID = Mesh->CreateDynamicMaterialInstance(0))
                    {
                        MID->SetTextureParameterValue(TEXT("RoofPhoto"), Tex);
                        MID->SetScalarParameterValue(TEXT("UseRoofPhoto"), 1.f);
                    }
                Roads.SetImage(Actor.Get(),Cell,Tex);
                Textured.Add(Cell, Tex);
                BoundGround.Reset();
                UE_LOG(LogOpenScene, Display, TEXT("Roof N=%d E=%d textured=%d size=%d"), K.X,K.Y,Textured.Num(),Pending->ImageWidth);
            }
            return;
        }
        UPrimitiveComponent* Component = nullptr;
        if (K.Z && Cloud.IsValid())
        {
            auto* P = NewObject<ULidarPointCloudComponent>(Actor.Get(), NAME_None, RF_Transient);
            P->SetCollisionEnabled(ECollisionEnabled::NoCollision);
            // Adaptive density can expand sparse returns into opaque walls
            // across the chase camera. Keep the samples small at any range.
            P->ScalingMethod = ELidarPointCloudScalingMethod::FixedScreenSize;
            const float Scale=Pending->Estimated>Pending->Measured ? 1.24f : 1.f;
            P->PointSize = K.Z == 1 ? Scale*(Pending->bDense ? 0.245f : 0.265f) : 0.18f;
            P->SetPointShape(ELidarPointCloudSpriteShape::Circle);
            if (K.Z == 1)
            {
                // Match unlit foliage to the exposed terrain in flight.
                // The survey view keeps the original sample colours.
                P->ColorTint = FLinearColor(0.70f, 0.67f, 0.70f);
                P->Saturation = FVector4(0.94, 0.94, 0.94, 1.0);
            }
            P->SetPointCloud(Cloud.Get());
            P->SetCastShadow(false);
            Component = P;
        }
        else if (!K.Z && Pending->Vertices.Num())
        {
            auto* M = NewObject<UProceduralMeshComponent>(Actor.Get(), NAME_None, RF_Transient);
            M->bUseAsyncCooking = true;
            M->bUseComplexAsSimpleCollision = true;
            M->SetCollisionProfileName(TEXT("BlockAll"));
            M->SetCanEverAffectNavigation(false);
            if (Material.IsValid()) M->SetMaterial(0, Material.Get());
            // A bridge can bring the shared image in before the building.
            if (UTexture2D* Tex=Textured.FindRef(FIntPoint(K.X,K.Y)).Get())
                if (auto* MID=M->CreateDynamicMaterialInstance(0))
                {
                    MID->SetTextureParameterValue(TEXT("RoofPhoto"),Tex);
                    MID->SetScalarParameterValue(TEXT("UseRoofPhoto"),1.f);
                }
            const auto& S = Pending->Surfaces;
            M->CreateMeshSection(0, Pending->Vertices, Pending->Indices, Pending->Normals,
                S.PhotoUV, S.DetailUV, S.Dimensions, S.Style, S.Colors, {}, true);
            Component = M;
        }
        if (Component)
        {
            Component->SetWorldLocation(FVector(K.X * TileCm, K.Y * TileCm, 0));
            Component->ComponentTags.Add(TEXT("XoviumOpenScene"));
            Component->RegisterComponent();
        }
        // A valid empty tile is a completed result, including over water.
        Horizon.SetNear(K,true);
        if (K.Z==1)
        {
            const FIntPoint Cell(K.X,K.Y);
            if (Pending->bSampledPhoto) Painted.Add(Cell);
            else Painted.Remove(Cell);
            if (Pending->bDense) DenseLive.Add(Cell);
            else DenseLive.Remove(Cell);
            const bool Update=Resident.Contains(K);
            UE_LOG(LogOpenScene, Display, TEXT("Vegetation N=%d E=%d measured=%d crowns=%d shrubReturns=%d sampled=%d display=%d refresh=%d dense=%d estimated=%d"),
                K.X,K.Y,Pending->Measured,Pending->Trunks,Pending->Bushes,Pending->Coloured,Pending->Points.Num(),Update ? 1 : 0,Pending->bDense ? 1 : 0,Pending->Estimated);
            // Replace the fallback only once the photo-coloured octree is ready.
            if (Update)
            {
                if (auto* Old=Resident.FindRef(K).Get()) Old->DestroyComponent();
                Resident.Add(K,Component);
                return;
            }
        }
        Resident.Add(K, Component);
        UE_LOG(LogOpenScene, Display, TEXT("Loaded N=%d E=%d triangles=%d points=%d resident=%d"),
            K.X, K.Y, Pending->Indices.Num()/3, Pending->Points.Num(), Resident.Num());
    }

public:
    FStream(const FString& InDirectory, const FString& InChannel, ADynamicTerrainActor* InActor)
        : Directory(InDirectory), Channel(InChannel), Actor(InActor)
    {
        FString Asset = FPlatformMisc::GetEnvironmentVariable(TEXT("XOVIUM_UE_BUILDING_MATERIAL"));
        if (Asset.IsEmpty()) Asset = TEXT("/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial");
        Material.Reset(LoadObject<UMaterialInterface>(nullptr, *Asset));
        PhotoDir = FPlatformMisc::GetEnvironmentVariable(TEXT("XOVIUM_ROOF_CACHE"));
        Horizon.Init();
        const FString Ground = FPlatformMisc::GetEnvironmentVariable(TEXT("XOVIUM_UE_GROUND_DETAIL"));
        if (!PhotoDir.IsEmpty() && !Ground.IsEmpty())
        {
            if (auto* Parent = LoadObject<UMaterialInterface>(nullptr, *Ground))
            {
                InActor->TerrainMaterial = Parent;
                GroundMaterial.Reset(Parent);
                // Empty cells use the same zero-alpha fallback as no-data areas.
                const uint8 Clear[4] = {};
                EmptyPage.Reset(UTexture2D::CreateTransient(1,1,PF_B8G8R8A8,NAME_None,TConstArrayView64<uint8>(Clear,4)));
                if (EmptyPage.IsValid()) EmptyPage->UpdateResource();
            }
        }
    }
    ~FStream()
    {
        if (Reading.IsValid()) Reading.Wait();
        if (Inserting.IsValid()) Inserting.Wait();
        for (auto& Pair : Resident) if (auto* C = Pair.Value.Get()) C->DestroyComponent();
    }
    bool Active(UWorld* World) const
    {
        return Actor.IsValid() && Actor->GetWorld() == World && Actor->bStreamTerrain;
    }
    void Tick()
    {
        const double Now = FPlatformTime::Seconds();
        const AActor* Target = IsValid(Actor->FollowActor) ? Actor->FollowActor.Get() : Actor.Get();
        const FVector P = Target->GetActorLocation();
        const FIntPoint Cell(FMath::FloorToInt(P.X/TileCm + .5), FMath::FloorToInt(P.Y/TileCm + .5));
        const int32 Requested = FMath::Clamp(PointMode.GetValueOnGameThread(), 0, 2);
        if (Centre != Cell || Requested != Mode)
        {
            Centre = Cell;
            Mode = Requested;
            BoundGround.Reset();
            NextGround = 0;
            for (auto It=Textured.CreateIterator();It;++It)
                if (FMath::Max(FMath::Abs(It.Key().X-Cell.X),FMath::Abs(It.Key().Y-Cell.Y))>MeshRadius)
                    It.RemoveCurrent();
            for (auto It = Resident.CreateIterator(); It; ++It)
            {
                if (Wanted(It.Key())) continue;
                Horizon.SetNear(It.Key(),false);
                if (It.Key().Z==1)
                {
                    Painted.Remove(FIntPoint(It.Key().X,It.Key().Y));
                    DenseLive.Remove(FIntPoint(It.Key().X,It.Key().Y));
                }
                if (auto* C = It.Value().Get()) C->DestroyComponent();
                It.RemoveCurrent();
            }
            UE_LOG(LogOpenScene, Display, TEXT("Centre N=%d E=%d mode=%d retained=%d"),
                Centre.X, Centre.Y, Mode, Resident.Num());
            NextRead = NextReport = NextDensity = 0;
        }
        if (Mode==1 && Now>=NextDensity)
        {
            NextDensity=Now+.2;
            TSet<FIntPoint> Next;
            for (int32 X=-PointRadius; X<=PointRadius; ++X)
                for (int32 Y=-PointRadius; Y<=PointRadius; ++Y)
                {
                    const FIntPoint K=Centre+FIntPoint(X,Y);
                    if (DenseCanopy(K,P,DenseWanted.Contains(K))) Next.Add(K);
                }
            DenseWanted=MoveTemp(Next);
        }
        Horizon.Tick(Actor.Get(),Directory,Centre,Mode,Resident,Now);
        if (Material.IsValid()) Roads.Tick(Actor.Get(),Directory,Centre,Material.Get(),Textured,Now);
        RefreshGround(Now);
        if (Inserting.IsValid())
        {
            if (!Inserting.IsReady()) return;
            if (Inserting.Consume() && Wanted(Pending->Key)) Publish();
            Pending.Reset();
            Cloud.Reset();
        }
        if (Reading.IsValid())
        {
            if (!Reading.IsReady()) return;
            Pending = Reading.Consume();
            if (Pending && Wanted(Pending->Key))
            {
                if (Pending->Points.Num())
                {
                    Cloud.Reset(NewObject<ULidarPointCloud>());
                    Inserting = Async(EAsyncExecution::ThreadPool, [Asset=Cloud.Get(), Tile=Pending] {
                        return Asset->SetData(Tile->Points.GetData(), Tile->Points.Num());
                    });
                    return;
                }
                Publish();
            }
            else if (!Pending) NextRead = Now + .2;
            Pending.Reset();
        }
        if (Now < NextRead && Now < NextReport) return;
        FString Report;
        if (Now >= NextReport)
        {
            // Periodic updates also follow turns within a single cell.
            const FVector V = Target->GetVelocity();
            Report = FString::Printf(TEXT("%d %d %.2f %.2f %.2f %.2f %d %.8f\n"),
                Centre.X, Centre.Y, P.X*.01, P.Y*.01, V.X*.01, V.Y*.01, Mode,SceneRadius(Actor->RadiusM));
            NextReport = Now + .5;
        }
        TArray<FIntVector> Missing;
        for (int R = 0; R <= MeshRadius; ++R)
            for (int X = -R; X <= R; ++X)
                for (int Y = -R; Y <= R; ++Y)
                {
                    if (FMath::Max(FMath::Abs(X), FMath::Abs(Y)) != R) continue;
                    FIntVector K(Centre.X+X, Centre.Y+Y, 0);
                    if (!Resident.Contains(K)) Missing.Add(K);
                    K.Z = Mode;
                    if (Mode && R<=PointRadius)
                    {
                        const FIntPoint XY(K.X,K.Y);
                        if (!Resident.Contains(K) || (Mode==1 && Resident.FindRef(K).IsValid() &&
                            DenseWanted.Contains(XY)!=DenseLive.Contains(XY))) Missing.Add(K);
                    }
                }
        // Check for new imagery only after all available solids and points.
        if (!PhotoDir.IsEmpty())
            for (int R=0; R<=MeshRadius; ++R)
                for (int X=-R; X<=R; ++X)
                    for (int Y=-R; Y<=R; ++Y)
                    {
                        if (FMath::Max(FMath::Abs(X),FMath::Abs(Y)) != R) continue;
                        const FIntVector K(Centre.X+X,Centre.Y+Y,RoofLayer);
                        UTexture2D* Tex=Textured.FindRef(FIntPoint(K.X,K.Y)).Get();
                        if (Wanted(K) && (!Tex || Tex->GetSizeX()!=PhotoWidth(K,Centre))) Missing.Add(K);
                        const FIntVector Canopy(K.X,K.Y,1);
                        if (Mode==1 && R<=PointRadius && Resident.FindRef(Canopy).IsValid() &&
                            !Painted.Contains(FIntPoint(K.X,K.Y)))
                            Missing.Emplace(K.X,K.Y,RecolourLayer);
                    }
        if (!Missing.Num() && Report.IsEmpty()) { NextRead = NextReport; return; }
        Reading = Async(EAsyncExecution::ThreadPool, [Directory=Directory, PhotoDir=PhotoDir, Channel=Channel,
                                                      Report, Missing=MoveTemp(Missing), Dense=DenseWanted, Cell=Centre] {
            return ReadNext(Directory, PhotoDir, Channel, Report, Missing,Dense,Cell);
        });
    }
};
}

class FXoviumOpenSceneModule : public IModuleInterface
{
    TUniquePtr<OpenScene::FStream> Stream;
    TWeakObjectPtr<UWorld> Owner;
    FString Directory, Channel;
    double NextSearch = 0;
    OpenScene::FViewPacer Pacer;
    int32 Hz = 0;
    void PaceViewport(UWorld* World, ELevelTick Type, float)
    {
        // Physics, 250 Hz MAVLink, rendering sensors and cell loading still run
        // on every scheduled step. Only the player's main view is decimated.
        if (Owner.Get()!=World || !Stream || Type!=LEVELTICK_All || World->IsPaused()) return;
        if (!FViewport::IsGameRenderingEnabled()) return;
        const int32 Target=OpenScene::ViewStride(Hz,OpenScene::ViewHz.GetValueOnGameThread());
        const int32 Previous=Pacer.Stride;
        const bool bCapture=FScreenshotRequest::IsScreenshotRequested() || GIsHighResScreenshot || GIsDumpingMovie;
        const bool bPresent=Pacer.Advance(Hz,Target,OpenScene::AdaptiveView.GetValueOnGameThread()!=0,
                                          FPlatformTime::Seconds(),bCapture);
        if (Pacer.Stride!=Previous)
        {
            UE_LOG(LogOpenScene,Display,TEXT("Flight viewport physics=%dHz stride=%d view=%.2fHz late=%.1fms"),
                Hz,Pacer.Stride,double(Hz)/Pacer.Stride,1000.*Pacer.Behind);
        }
        if (bPresent) return;
        // FViewport::Draw consumes the one-draw delay and re-enables itself.
        // Skipping the viewport this way keeps the previous picture on screen.
        FViewport::SetGameRenderingEnabled(false,1);
    }
    void Tick(UWorld* World, ELevelTick, float)
    {
        if (!World->IsGameWorld() || (Owner.IsValid() && Owner.Get() != World)) return;
        if (Stream && !Stream->Active(World)) Stream.Reset();
        if (!Stream && FPlatformTime::Seconds() >= NextSearch)
        {
            NextSearch = FPlatformTime::Seconds() + .5;
            for (TActorIterator<ADynamicTerrainActor> It(World); It; ++It)
            {
                if (!It->bStreamTerrain) continue;
                Owner = World;
                Stream = MakeUnique<OpenScene::FStream>(Directory, Channel, *It);
                break;
            }
        }
        if (Stream) Stream->Tick();
    }
    void Cleanup(UWorld* World, bool, bool)
    {
        if (Owner.Get() == World) { Stream.Reset(); Owner.Reset(); Pacer=OpenScene::FViewPacer{}; }
    }
public:
    virtual void StartupModule() override
    {
        Directory = FPlatformMisc::GetEnvironmentVariable(TEXT("XOVIUM_SCENE_CACHE"));
        Channel = FPlatformMisc::GetEnvironmentVariable(TEXT("XOVIUM_SCENE_CHANNEL"));
        if (Directory.IsEmpty() || Channel.IsEmpty()) return;
        FWorldDelegates::OnWorldPostActorTick.AddRaw(this, &FXoviumOpenSceneModule::Tick);
        double Speed=1.;
        FParse::Value(FCommandLine::Get(),TEXT("SimSpeed="),Speed);
        if (!GIsEditor && FApp::CanEverRender() && Speed==1. &&
            FParse::Value(FCommandLine::Get(),TEXT("SimHz="),Hz) && (Hz==250 || Hz==500 || Hz==1000))
            FWorldDelegates::OnWorldTickEnd.AddRaw(this,&FXoviumOpenSceneModule::PaceViewport);
        FWorldDelegates::OnWorldCleanup.AddRaw(this, &FXoviumOpenSceneModule::Cleanup);
    }
    virtual void ShutdownModule() override
    {
        FWorldDelegates::OnWorldPostActorTick.RemoveAll(this);
        FWorldDelegates::OnWorldTickEnd.RemoveAll(this);
        FWorldDelegates::OnWorldCleanup.RemoveAll(this);
        Stream.Reset();
    }
};
IMPLEMENT_MODULE(FXoviumOpenSceneModule, XoviumOpenScene)
