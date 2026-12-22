#include "PX4Plane.h"
#include "Components/BoxComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Dom/JsonObject.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"

namespace {
bool Numbers(const TSharedPtr<FJsonObject>& Object, const TCHAR* Name, int32 Count, TArray<double>& Values)
{
    const TArray<TSharedPtr<FJsonValue>>* Array = nullptr;
    if (!Object->TryGetArrayField(Name, Array) || Array->Num() != Count) return false;
    Values.Reset();
    for (const auto& Value : *Array) {
        double Number;
        if (!Value->TryGetNumber(Number) || !FMath::IsFinite(Number)) return false;
        Values.Add(Number);
    }
    return true;
}
bool Number(const TSharedPtr<FJsonObject>& Object, const TCHAR* Name, double& Value)
{
    return Object->TryGetNumberField(Name, Value) && FMath::IsFinite(Value);
}
}

bool APX4Plane::LoadAnimatedModel(const FString& Model, const FString& ScenePath, bool& bLoaded)
{
    bLoaded = false;
    if (ScenePath.IsEmpty()) return true;
    FString Text;
    TSharedPtr<FJsonObject> Scene;
    if (!FFileHelper::LoadFileToString(Text, *ScenePath) ||
        !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text), Scene) || !Scene) return false;
    const TArray<TSharedPtr<FJsonValue>>* Animations = nullptr;
    if (!Scene->TryGetArrayField(TEXT("animations"), Animations) || Animations->IsEmpty()) return true;
    TMap<FString, int32> JointByLink;
    for (const auto& Value : *Animations) {
        const auto Definition = Value->AsObject();
        if (!Definition) return false;
        FVisualJoint Joint;
        TArray<double> Pivot, Axis;
        double Control;
        if (!Definition->TryGetStringField(TEXT("link"), Joint.LinkName) ||
            !Numbers(Definition, TEXT("pivot"), 3, Pivot) || !Numbers(Definition, TEXT("axis"), 3, Axis) ||
            !Number(Definition, TEXT("control"), Control) || Control < 0 || Control > 3 || Control != FMath::FloorToDouble(Control) ||
            !Definition->TryGetBoolField(TEXT("motor"), Joint.State.motor) ||
            !Number(Definition, TEXT("gain"), Joint.State.gain) ||
            !Number(Definition, TEXT("lower"), Joint.State.lower) ||
            !Number(Definition, TEXT("upper"), Joint.State.upper) || Joint.State.lower > Joint.State.upper ||
            !Number(Definition, TEXT("time_up"), Joint.State.time_up) ||
            !Number(Definition, TEXT("time_down"), Joint.State.time_down)) return false;
        Joint.State.control = static_cast<int>(Control);
        if (Joint.State.motor && (Joint.State.time_up <= 0 || Joint.State.time_down <= 0)) return false;
        Joint.Pivot = FVector(Pivot[0], -Pivot[1], Pivot[2]) * 100;
        // Rotation axes are axial vectors: FLU -> Unreal reflects Y and
        // reverses handedness, hence det(S)*S rather than the position map.
        Joint.Axis = FVector(-Axis[0], Axis[1], -Axis[2]);
        if (!Joint.Axis.Normalize() || JointByLink.Contains(Joint.LinkName)) return false;
        JointByLink.Add(Joint.LinkName, VisualJoints.Add(Joint));
    }
    const TArray<TSharedPtr<FJsonValue>>* Meshes = nullptr;
    if (!Scene->TryGetArrayField(TEXT("meshes"), Meshes) || Meshes->IsEmpty()) return false;
    const FString Folder = FPaths::GetPath(Model);
    for (const auto& Value : *Meshes) {
        const auto Entry = Value->AsObject();
        if (!Entry) return false;
        FString Asset, LinkName;
        TArray<double> Position, Quaternion, Scale;
        if (!Entry->TryGetStringField(TEXT("asset"), Asset) || Asset.IsEmpty() ||
            !Entry->TryGetStringField(TEXT("link"), LinkName) ||
            !Numbers(Entry, TEXT("position"), 3, Position) ||
            !Numbers(Entry, TEXT("quaternion_wxyz"), 4, Quaternion) ||
            !Numbers(Entry, TEXT("scale"), 3, Scale)) return false;
        for (TCHAR C : Asset) if (!FChar::IsAlnum(C) && C != TEXT('_')) return false;
        const FString Path = Folder / TEXT("Parts") / Asset / (Asset + TEXT(".") + Asset);
        auto* Mesh = LoadObject<UStaticMesh>(nullptr, *Path);
        if (!Mesh) return false;
        FQuat Rotation(Quaternion[1], Quaternion[2], Quaternion[3], Quaternion[0]);
        if (Rotation.SizeSquared() < 1.e-12) return false;
        Rotation.Normalize();
        FVisualRest Rest;
        Rest.Transform = FTransform(Rotation, FVector(Position[0], Position[1], Position[2]), FVector(Scale[0], Scale[1], Scale[2]));
        if (const int32* Index = JointByLink.Find(LinkName)) Rest.Joint = *Index;
        auto* Visual = NewObject<UStaticMeshComponent>(this);
        AddInstanceComponent(Visual);
        Visual->SetupAttachment(Body);
        Visual->SetMobility(EComponentMobility::Movable);
        Visual->SetStaticMesh(Mesh);
        Visual->SetRelativeTransform(Rest.Transform);
        Visual->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Visual->RegisterComponent();
        AnimatedVisuals.Add(Visual);
        VisualRest.Add(Rest);
    }
    for (const auto& Visual : Visuals) Visual->SetVisibility(false);
    bLoaded = true;
    UE_LOG(LogTemp, Display, TEXT("Aircraft visual animation: %d parts, %d driven joints."), AnimatedVisuals.Num(), VisualJoints.Num());
    return true;
}

void APX4Plane::AnimateModel()
{
    const std::array<double, 4> Input{Controls.roll, Controls.pitch, Controls.yaw, Controls.throttle};
    for (auto& Joint : VisualJoints) Joint.State.step(Input, Controls.armed, StepSeconds);
    for (int32 Index = 0; Index < AnimatedVisuals.Num(); ++Index) {
        const auto& Rest = VisualRest[Index];
        if (Rest.Joint == INDEX_NONE) continue;
        const auto& Joint = VisualJoints[Rest.Joint];
        const FQuat Rotation(Joint.Axis, Joint.State.angle);
        FTransform Transform = Rest.Transform;
        Transform.SetLocation(Joint.Pivot + Rotation.RotateVector(Rest.Transform.GetLocation() - Joint.Pivot));
        Transform.SetRotation(Rotation * Rest.Transform.GetRotation());
        AnimatedVisuals[Index]->SetRelativeTransform(Transform);
    }
}
