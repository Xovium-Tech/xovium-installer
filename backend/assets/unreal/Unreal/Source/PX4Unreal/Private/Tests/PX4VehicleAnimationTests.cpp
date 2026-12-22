#include "Misc/AutomationTest.h"
#include "Misc/Paths.h"
#include "Engine/World.h"
#include "Engine/StaticMesh.h"
#include "Components/StaticMeshComponent.h"
#include "PX4Plane.h"

#if WITH_DEV_AUTOMATION_TESTS
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FPX4VehicleAnimationTest, "Xovium.Vehicle.Animation.Cessna",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FPX4VehicleAnimationTest::RunTest(const FString&)
{
    const auto Init = UWorld::InitializationValues().AllowAudioPlayback(false)
        .CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).CreateFXSystem(false);
    auto* World = UWorld::CreateWorld(EWorldType::Editor, false, NAME_None, nullptr,
                                    true, ERHIFeatureLevel::Num, &Init);
    auto* Plane = World->SpawnActor<APX4Plane>();
    bool Loaded = false;
    const FString Asset = TEXT("/Game/Models/rc_cessna/rc_cessna.rc_cessna");
    const bool Success = Plane->LoadAnimatedModel(Asset,
        FPaths::ProjectContentDir() / TEXT("Models/rc_cessna/scene.json"), Loaded);
    TestTrue(TEXT("Generated Cessna animated assets load"), Success && Loaded);
    if (Success && Loaded) {
        TestEqual(TEXT("All twelve source visuals remain"), Plane->AnimatedVisuals.Num(), 12);
        TestEqual(TEXT("Only four Gazebo-controlled joints move"), Plane->VisualJoints.Num(), 4);
        FBox Bounds(ForceInit);
        for (int32 I = 0; I < Plane->AnimatedVisuals.Num(); ++I)
            Bounds += Plane->AnimatedVisuals[I]->GetStaticMesh()->GetBoundingBox().TransformBy(Plane->VisualRest[I].Transform);
        auto* Combined = LoadObject<UStaticMesh>(nullptr, *Asset);
        TestNotNull(TEXT("Reference combined mesh"), Combined);
        if (Combined) {
            TestTrue(TEXT("Split parts preserve the combined mesh minimum"), Bounds.Min.Equals(Combined->GetBoundingBox().Min, .02));
            TestTrue(TEXT("Split parts preserve the combined mesh maximum"), Bounds.Max.Equals(Combined->GetBoundingBox().Max, .02));
        }
        Plane->Controls = {.roll=1, .pitch=-.5, .yaw=.7, .throttle=.8, .armed=true};
        for (int32 Step = 0; Step < 25; ++Step) Plane->AnimateModel();
        for (int32 I = 0; I < Plane->AnimatedVisuals.Num(); ++I) {
            const auto& Rest = Plane->VisualRest[I];
            const auto Actual = Plane->AnimatedVisuals[I]->GetRelativeTransform();
            if (Rest.Joint == INDEX_NONE) {
                TestTrue(TEXT("Uncontrolled visuals keep their original transform"), Actual.Equals(Rest.Transform));
                continue;
            }
            const auto& Joint = Plane->VisualJoints[Rest.Joint];
            TestFalse(TEXT("Driven visual changes transform"), Actual.Equals(Rest.Transform, 1e-5));
            const FVector LocalPivot = Rest.Transform.InverseTransformPosition(Joint.Pivot);
            TestTrue(TEXT("Joint pivot remains fixed"), Actual.TransformPosition(LocalPivot).Equals(Joint.Pivot, 1e-5));
            if (Joint.LinkName == TEXT("left_elevon")) TestEqual(TEXT("Left aileron sign and limit"), Joint.State.angle, -.78);
            if (Joint.LinkName == TEXT("right_elevon")) TestEqual(TEXT("Right aileron sign and limit"), Joint.State.angle, .78);
            if (Joint.State.motor) {
                TestTrue(TEXT("CW motor follows throttle"), Joint.State.velocity < -79);
                TestTrue(TEXT("FLU forward axis maps to Unreal axial -X"), Joint.Axis.Equals(FVector(-1,0,0), 1e-8));
            }
        }
        Plane->Controls = {};
        for (int32 Step = 0; Step < 250; ++Step) Plane->AnimateModel();
        for (const auto& Joint : Plane->VisualJoints)
            TestTrue(TEXT("Disarmed joints stop"), Joint.State.motor ? FMath::Abs(Joint.State.velocity) < 1e-10 : Joint.State.angle == 0);
    }
    World->DestroyWorld(false);
    return true;
}
#endif
