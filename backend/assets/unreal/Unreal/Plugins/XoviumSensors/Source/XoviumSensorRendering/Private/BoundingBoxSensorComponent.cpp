// Native UE renderer for the gz-sensors 10 bounding-box camera contract.
#include "BoundingBoxSensorComponent.h"
#include "SensorWorldSubsystem.h"
#include "SensorGpuReadback.h"
#include "Components/StaticMeshComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/SkinnedMeshComponent.h"
#include "Components/SkeletalMeshComponent.h"
#include "Rendering/SkeletalMeshRenderData.h"
#include "Rendering/SkeletalMeshLODRenderData.h"
#include "Rendering/SkinWeightVertexBuffer.h"
#include "Engine/StaticMesh.h"
#include "Engine/TextureRenderTarget2D.h"
#include "Engine/World.h"
#include "StaticMeshResources.h"
#include "ProceduralMeshComponent.h"

struct FSensorBoxMesh
{
    FGuid LightingGuid;
    const FStaticMeshRenderData* RenderData=nullptr;
    TArray<FVector3f> Vertices;
    TArray<int32> Indices;
    FBox Bounds=FBox(ForceInit);
    FString Error;
};
struct FSensorBoxMeshCache
{
    TMap<TWeakObjectPtr<UStaticMesh>,TSharedPtr<FSensorBoxMesh>> Meshes;
    TSharedPtr<FSensorBoxMesh> Get(UStaticMesh* Mesh)
    {
        if(!Mesh)return nullptr;const auto* Data=Mesh->GetRenderData();
        if(const auto* Old=Meshes.Find(Mesh);Old&&(*Old)->LightingGuid==Mesh->GetLightingGuid()&&(*Old)->RenderData==Data)return *Old;
        auto Out=MakeShared<FSensorBoxMesh>();Out->LightingGuid=Mesh->GetLightingGuid();Out->RenderData=Data;
        if(Data&&!Data->LODResources.IsEmpty())
        {
            const auto& Lod=Data->LODResources[0];const auto& Buffer=Lod.VertexBuffers.PositionVertexBuffer;
            if(Buffer.GetVertexData()&&Buffer.GetNumVertices()>0)
            {
                Out->Vertices.Reserve(Buffer.GetNumVertices());for(uint32 I=0;I<Buffer.GetNumVertices();++I){const auto P=Buffer.VertexPosition(I);Out->Vertices.Add(P);Out->Bounds+=FVector(P);}
                const auto Indices=Lod.IndexBuffer.GetArrayView();Out->Indices.Reserve(Indices.Num());for(int32 I=0;I<Indices.Num();++I)Out->Indices.Add(Indices[I]);
            }
        }
        if(Out->Vertices.IsEmpty())Out->Error=TEXT("LOD0 mesh positions are unavailable on the CPU. Enable Allow CPU Access on the static mesh before cooking.");
        for(auto It=Meshes.CreateIterator();It;++It)if(!It.Key().IsValid())It.RemoveCurrent();Meshes.Add(Mesh,Out);return Out;
    }
};
namespace
{
TSharedPtr<FSensorBoxMesh> CaptureSkinnedBoxMesh(USkinnedMeshComponent* Component)
{
    auto Out=MakeShared<FSensorBoxMesh>();
    auto Reject=[&](const TCHAR* Reason){Out->Vertices.Reset();Out->Indices.Reset();Out->Error=Reason;return Out;};
    const auto* Data=Component->GetSkeletalMeshRenderData();
    if(!Data||Data->LODRenderData.IsEmpty())return Reject(TEXT("Skinned mesh LOD0 render data is unavailable."));
    const auto& Lod=Data->LODRenderData[0];const auto* Weights=Component->GetSkinWeightBuffer(0);
    if(!Lod.StaticVertexBuffers.PositionVertexBuffer.GetVertexData()||!Weights||!Weights->GetDataVertexBuffer()->GetWeightData()||Weights->GetNumVertices()!=Lod.GetNumVertices()||(Weights->GetVariableBonesPerVertex()&&!Weights->GetLookupVertexBuffer()->GetLookupData())||!Lod.MultiSizeIndexContainer.IsIndexBufferValid())
        return Reject(TEXT("Skinned LOD0 positions/weights are unavailable on the CPU; retain CPU mesh data before cooking."));
    if(Component->GetMeshDeformerInstanceForLOD(0))return Reject(TEXT("Full/3D boxes cannot read GPU mesh-deformer geometry; use visible_2d or an explicit geometry provider."));
    for(const auto& Set:Component->GetExternalMorphSetsArray())if(!Set.IsEmpty())return Reject(TEXT("Full/3D boxes cannot read external GPU morph geometry."));
    for(const auto& Morph:Component->ActiveMorphTargets)
        if(Component->MorphTargetWeights.IsValidIndex(Morph.Value)&&FMath::Abs(Component->MorphTargetWeights[Morph.Value])>1.e-8)
            return Reject(TEXT("Full/3D skinned boxes require bone deformation without active morph targets; use visible_2d or an explicit geometry provider."));
    if(auto* Skeletal=Cast<USkeletalMeshComponent>(Component);Skeletal&&Skeletal->GetClothingSimulation()&&Skeletal->ClothBlendWeight>0)
        for(const auto& Section:Lod.RenderSections)if(Section.HasClothingData())return Reject(TEXT("Full/3D boxes cannot read cloth-simulated geometry."));
    TArray<FMatrix44f> Matrices;Component->GetCurrentRefToLocalMatrices(Matrices,0);
    TArray<FVector3f> Positions;USkinnedMeshComponent::ComputeSkinnedPositions(Component,Positions,Matrices,Lod,*Weights);
    TArray<uint32> Indices;Lod.MultiSizeIndexContainer.GetIndexBuffer(Indices);
    TMap<uint32,int32> Remap;
    for(const auto& Section:Lod.RenderSections)
    {
        if(Section.bDisabled||!Component->IsMaterialSectionShown(Section.MaterialIndex,0))continue;
        if(uint64(Section.BaseIndex)+uint64(Section.NumTriangles)*3>uint64(Indices.Num()))return Reject(TEXT("Skinned CPU triangle indices are unavailable or inconsistent."));
        for(uint32 I=Section.BaseIndex;I<Section.BaseIndex+Section.NumTriangles*3;++I)
        {
            const uint32 Vertex=Indices[I];if(!Positions.IsValidIndex(Vertex)||Positions[Vertex].ContainsNaN())return Reject(TEXT("Skinned capture contains an invalid vertex."));
            auto* New=Remap.Find(Vertex);if(!New){const int32 Index=Out->Vertices.Add(Positions[Vertex]);Out->Bounds+=FVector(Positions[Vertex]);New=&Remap.Add(Vertex,Index);}Out->Indices.Add(*New);
        }
    }
    if(Out->Vertices.IsEmpty())Out->Error=TEXT("Skinned mesh has no visible CPU geometry sections.");
    return Out;
}
}
struct FSensorBoxPartCapture
{
    FSensorBoxGeometry Geometry;
    TSharedPtr<FSensorBoxMesh> Mesh;
    FTransform Transform;
    // Empty for an ordinary mesh; populated at capture time for a compound ISM visual.
    TArray<FTransform> Instances;
};
struct FSensorBoundingBoxCapture
{
    TArray<FSensorGpuFramePtr> Planes;
    FSensorGpuFramePtr Color;
    TArray<FSensorBoxPartCapture> Parts;
    FSensorPhysicsState State;
};
void UBoundingBoxSensorComponent::InvalidateGeometryCache(){GeometryCache.Reset();}
void UBoundingBoxSensorComponent::SensorReset(){Pending.Reset();SkippedCaptures=0;Super::SensorReset();}
void UBoundingBoxSensorComponent::ConfigurationApplied(){Pending.Reset();Super::ConfigurationApplied();}
void UBoundingBoxSensorComponent::ReleaseResources(){Pending.Reset();GeometryCache.Reset();Super::ReleaseResources();}
void UBoundingBoxSensorComponent::PreparePhysicsState(const FSensorPhysicsState&)
{if(Pending){for(const auto& P:Pending->Planes)PollSensorReadback(P);PollSensorReadback(Pending->Color);}}
bool UBoundingBoxSensorComponent::BuildBoundingBoxFrame(const TArray<int32>& Tokens,const TArray<FSensorBoxGeometry>& Geometry,int64 Time,FBoundingBoxMeasurement& M,FString& Error) const
{
    if(Time<0){Error=TEXT("Bounding-box timestamp must be nonnegative.");return false;}
    if(!XoviumSensors::CalculateBoundingBoxes(Configuration.BoundingBox,GetCameraCalibration(),Configuration.ImageWidth,Configuration.ImageHeight,Configuration.MinRangeM,Tokens,Geometry,M,Error))return false;
    M.TimeUs=Time;return true;
}
bool UBoundingBoxSensorComponent::AnnotateBoundingBoxImage(FBoundingBoxMeasurement& M) const
{return XoviumSensors::DrawBoundingBoxes(M,Configuration.MinRangeM);}
void UBoundingBoxSensorComponent::DeliverPendingCapture(const FSensorPhysicsState& State)
{
    if(Pending)
    {
        bool Ready=!Pending->Color||Pending->Color->Ready.load(std::memory_order_acquire);for(const auto& P:Pending->Planes)Ready&=P->Ready.load(std::memory_order_acquire);
        if(!Ready){if(!Configuration.Camera.bTriggered)++SkippedCaptures;SetDiagnostic(Configuration.Camera.bTriggered?TEXT("GPU readback pending; awaiting capture delivery."):TEXT("Bounding-box GPU readback pending; capture skipped (bounded one-frame queue)."));return;}
        auto Complete=MoveTemp(Pending);TArray<int32> Tokens;FString Error;
        bool Valid=DecodeSensorLabelPlanes(Complete->Planes,Tokens,Error);
        const auto Pos=XoviumSensors::MountPosition(Complete->State,Configuration);const auto Rot=XoviumSensors::MountAttitude(Complete->State,Configuration);
        TSet<int32> Visible;for(int32 T:Tokens)if(T)Visible.Add(T);TArray<FSensorBoxGeometry> Geometry;Geometry.Reserve(Complete->Parts.Num());
        for(auto& P:Complete->Parts)
        {
            auto& G=P.Geometry;
            if(Visible.Contains(G.PrimitiveToken)&&P.Mesh&&!P.Mesh->Vertices.IsEmpty())
            {
                auto Convert=[&](const FVector& V){return Rot.UnrotateVector(XoviumSensors::UnrealToNed(P.Transform.TransformPosition(V))-Pos);};
                FBox Bounds=P.Mesh->Bounds;
                if(P.Instances.IsEmpty())
                {G.VerticesFrdM.Reserve(P.Mesh->Vertices.Num());for(const auto& V:P.Mesh->Vertices)G.VerticesFrdM.Add(Convert(FVector(V)));G.TriangleIndices=P.Mesh->Indices;}
                else
                {
                    // One ISM component is one labeled compound visual. Snapshot transforms
                    // before readback; expand only primitives that actually contributed pixels.
                    const int64 VertexCount=int64(P.Mesh->Vertices.Num())*P.Instances.Num(),IndexCount=int64(P.Mesh->Indices.Num())*P.Instances.Num();
                    if(VertexCount>MAX_int32||IndexCount>MAX_int32){G.Diagnostic=TEXT("Instanced box geometry exceeds array capacity.");Geometry.Add(MoveTemp(G));continue;}
                    G.VerticesFrdM.Reserve(VertexCount);G.TriangleIndices.Reserve(IndexCount);Bounds=FBox(ForceInit);
                    for(const auto& Instance:P.Instances)
                    {
                        const int32 Base=G.VerticesFrdM.Num();for(const auto& V:P.Mesh->Vertices){const auto Local=Instance.TransformPosition(FVector(V));Bounds+=Local;G.VerticesFrdM.Add(Convert(Local));}
                        for(int32 Index:P.Mesh->Indices)G.TriangleIndices.Add(Base+Index);
                    }
                }
                G.BoundsCenterFrdM=Convert(Bounds.GetCenter());G.BoundsSizeM=Bounds.GetSize()*P.Transform.GetScale3D().GetAbs()*.01;
                G.BoundsBoxToSensorFrd=(Rot.Inverse()*XoviumSensors::UnrealRotationToNed(P.Transform.GetRotation())).GetNormalized();G.bGeometryAvailable=true;
            }
            Geometry.Add(MoveTemp(G));
        }
        FBoundingBoxMeasurement M;
        if(Valid)Valid=BuildBoundingBoxFrame(Tokens,Geometry,Complete->State.TimeUs,M,Error);
        if(Valid&&Complete->Color)
        {
            const auto& F=*Complete->Color;Valid=F.bSuccess&&F.TimeUs==M.TimeUs&&F.Width==M.Width&&F.Height==M.Height&&F.Colors.Num()==int64(M.Width)*M.Height;
            if(Valid){M.Rgb8.SetNumUninitialized(F.Colors.Num()*3);for(int32 I=0;I<F.Colors.Num();++I){M.Rgb8[3*I]=F.Colors[I].R;M.Rgb8[3*I+1]=F.Colors[I].G;M.Rgb8[3*I+2]=F.Colors[I].B;}if(Configuration.BoundingBox.bDrawBoxes)Valid=AnnotateBoundingBoxImage(M);}
            else Error=TEXT("Synchronized bounding-box RGB capture failed.");
        }
        if(Valid){M.SkippedCaptures=SkippedCaptures;M.CapturePositionNedM=Pos;M.CaptureFrdToNed=Rot;PublishBoundingBoxMeasurement(MoveTemp(M));}
        else SetDiagnostic(TEXT("Bounding-box capture failed; no partial frame published. ")+Error);
    }
}
void UBoundingBoxSensorComponent::OnSampleSensor_Implementation(const FSensorPhysicsState& State)
{
    DeliverPendingCapture(State);
    if(HasPendingCapture())return;
    if(!CanContinueSampling())return;auto* W=GetWorld();auto* Bus=W?W->GetSubsystem<USensorWorldSubsystem>():nullptr;if(!Bus)return;
    if(!GeometryCache)GeometryCache=MakeShared<FSensorBoxMeshCache>();
    auto Next=MakeShared<FSensorBoundingBoxCapture>();Next->State=State;TMap<UPrimitiveComponent*,int32> Tokens;int32 Token=0;
    for(const auto& Object:Bus->GetVisualLabelSnapshot())for(const auto& Weak:Object.Components)if(auto* C=Weak.Get())
    {
        if(++Token>0xffffff){SetDiagnostic(TEXT("Bounding-box capture exceeds 24-bit primitive capacity."));return;}
        Tokens.Add(C,Token);auto& P=Next->Parts.AddDefaulted_GetRef();P.Geometry.Object=Object.Identity;P.Geometry.PrimitiveToken=Token;
        if(Configuration.BoundingBox.Mode!=ESensorBoundingBoxMode::Visible2D&&Object.Identity.ClassId!=255)
        {
            if(auto* Instanced=Cast<UInstancedStaticMeshComponent>(C))
            {
                P.Mesh=GeometryCache->Get(Instanced->GetStaticMesh());P.Transform=C->GetComponentTransform();
                const int32 Count=Instanced->GetInstanceCount();P.Instances.Reserve(Count);
                for(int32 I=0;I<Count;++I){FTransform Instance;if(!Instanced->GetInstanceTransform(I,Instance,false)){P.Mesh.Reset();P.Geometry.Diagnostic=TEXT("Instance transform unavailable at capture boundary.");break;}P.Instances.Add(Instance);}
                if(Count==0){P.Mesh.Reset();P.Geometry.Diagnostic=TEXT("Instanced component has no instances.");}
                if(P.Instances.Num()==1){P.Transform=P.Instances[0]*P.Transform;P.Instances.Reset();}
                if(P.Mesh)P.Geometry.Diagnostic=P.Mesh->Error;
            }
            else if(auto* Mesh=Cast<UStaticMeshComponent>(C))
            {P.Mesh=GeometryCache->Get(Mesh->GetStaticMesh());P.Transform=C->GetComponentTransform();if(P.Mesh)P.Geometry.Diagnostic=P.Mesh->Error;}
            else if(auto* Skinned=Cast<USkinnedMeshComponent>(C))
            {P.Mesh=CaptureSkinnedBoxMesh(Skinned);P.Transform=C->GetComponentTransform();P.Geometry.Diagnostic=P.Mesh->Error;}
            else if(auto* Proc=Cast<UProceduralMeshComponent>(C))
            {
                // Mutable procedural buffers are snapshotted once at this capture boundary.
                P.Mesh=MakeShared<FSensorBoxMesh>();P.Transform=C->GetComponentTransform();
                for(int32 S=0;S<Proc->GetNumSections();++S)if(const auto* Section=Proc->GetProcMeshSection(S);Section&&Section->bSectionVisible)
                {
                    const int32 Base=P.Mesh->Vertices.Num();for(const auto& V:Section->ProcVertexBuffer){P.Mesh->Vertices.Add(FVector3f(V.Position));P.Mesh->Bounds+=V.Position;}
                    for(uint32 I:Section->ProcIndexBuffer)P.Mesh->Indices.Add(Base+I);
                }
                if(P.Mesh->Vertices.IsEmpty())P.Geometry.Diagnostic=TEXT("Procedural mesh has no visible CPU geometry sections.");
            }
            else P.Geometry.Diagnostic=TEXT("Full/3D native boxes require static, instanced, bone-skinned or procedural mesh components; visible_2d supports any label-rendered primitive. Custom providers can use BuildBoundingBoxFrame.");
        }
    }
    if(!CaptureLabelSnapshot(State,Tokens,Next->Planes))return;
    if(Configuration.BoundingBox.bPublishImage)
    {
        if(!CaptureSnapshotTo(State,false,ColorCapture,ColorTarget))return;
        Next->Color=StartSensorReadback(ColorTarget->GameThread_GetRenderTargetResource(),Configuration.ImageWidth,Configuration.ImageHeight,State.TimeUs,false);
    }
    Pending=MoveTemp(Next);
}
