#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "SensorManagerWidget.h"
#include "SensorManagerComponent.h"
#include "SimSensorComponent.h"
#include "Components/ComboBoxString.h"
#include "Components/EditableTextBox.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "UObject/UnrealType.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRayLidarPanelTest,"Xovium.Sensors.RayLidar.Panel",
    EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FRayLidarPanelTest::RunTest(const FString&)
{
    const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false)
        .CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
    UWorld* W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);
    AActor* A=W->SpawnActor<AActor>();
    auto* Root=NewObject<USceneComponent>(A);
    A->SetRootComponent(Root);
    Root->RegisterComponent();
    auto* Manager=NewObject<USensorManagerComponent>(A);
    A->AddInstanceComponent(Manager);
    Manager->RegisterComponent();
    auto C=XoviumSensors::Defaults(ESimSensorKind::RayLidar);
    for (const auto Kind : {ESimSensorKind::Lidar,ESimSensorKind::GpuLidar})
    {
        const auto Other=XoviumSensors::Defaults(Kind);
        TestTrue(TEXT("CPU and depth LiDAR retain horizontal defaults"),Other.MaxRangeM==100 &&
            Other.VerticalSamples==1 && Other.VerticalMinRad==0 && Other.VerticalMaxRad==0 && Other.UpdateRateHz==20);
    }
    C.SensorId=TEXT("rt-panel");
    C.bEnabled=false;
    const auto Class=Manager->ClassForKind(C.Kind);
    FSensorPhysicsState State;
    if (Class)
    {
        Manager->AddSensor(Class,C);
        State.TimeUs=4000;
        Manager->SubmitPhysicsState(State);
    }
    auto* Panel=NewObject<USensorManagerWidget>(W);
    Panel->SetManager(Manager);
    Panel->Initialize();
    const auto Slate=Panel->TakeWidget();
    auto* Kind=FindFProperty<FObjectProperty>(Panel->GetClass(),TEXT("AddKind"));
    auto* Menu=Kind ? Cast<UComboBoxString>(Kind->GetObjectPropertyValue_InContainer(Panel)) : nullptr;
    TestTrue(TEXT("Ray LiDAR menu depends on installed module"),
             Menu && (Menu->FindOptionIndex(TEXT("rt_lidar"))!=INDEX_NONE)==(Class.Get()!=nullptr));
    if (Class)
    {
        auto* Property=FindFProperty<FMapProperty>(Panel->GetClass(),TEXT("Fields"));
        auto* Fields=Property->ContainerPtrToValuePtr<TMap<FName,TObjectPtr<UEditableTextBox>>>(Panel);
        auto* Apply=Panel->FindFunctionChecked(TEXT("Apply"));
        auto* Settings=Fields->FindRef(TEXT("rt_lidar")).Get();
        if (TestNotNull(TEXT("Ray LiDAR settings"),Settings))
        {
            Panel->ProcessEvent(Apply,nullptr);
            State.TimeUs+=4000;
            Manager->SubmitPhysicsState(State);
            if (const auto* Initial=Manager->GetSensor(C.SensorId))
            {
                const auto& Config=Initial->Configuration;
                TestTrue(TEXT("Airborne defaults survive panel apply"),Config.MaxRangeM==250 &&
                    FMath::IsNearlyEqual(Config.VerticalMinRad,FMath::DegreesToRadians(-75.),.00001) &&
                    FMath::IsNearlyEqual(Config.VerticalMaxRad,FMath::DegreesToRadians(-30.),.00001) &&
                    Config.RayLidar.Threshold==.0001 && Config.RayLidar.ResolutionM==1);
            }
            else AddError(TEXT("Missing RT sensor after applying default panel settings."));
            Settings->SetText(FText::FromString(TEXT(R"JSON({"divergenceMrad":4,"subRays":17,"maxReturns":3,"resolutionM":0.2,"threshold":0.002,"extinctionPerM":0.01,"visibilityMask":7,"bStrongest":true})JSON")));
            Panel->ProcessEvent(Apply,nullptr);
            TestTrue(TEXT("Edits queued"),Manager->HasPendingChanges());
            State.TimeUs+=4000;
            Manager->SubmitPhysicsState(State);
            auto* Sensor=Manager->GetSensor(C.SensorId);
            if (TestNotNull(TEXT("Configured sensor"),Sensor))
            {
                const auto& R=Sensor->Configuration.RayLidar;
                TestTrue(TEXT("Detector settings"),R.DivergenceMrad==4 && R.SubRays==17 && R.MaxReturns==3 &&
                    R.ResolutionM==.2 && R.Threshold==.002 && R.ExtinctionPerM==.01 && R.VisibilityMask==7 && R.bStrongest);
            }
            Settings->SetText(FText::FromString(TEXT(R"JSON({"subRays":0,"maxReturns":8})JSON")));
            Panel->ProcessEvent(Apply,nullptr);
            TestFalse(TEXT("Reject invalid detector settings"),Manager->HasPendingChanges());
        }
    }
    W->DestroyWorld(false);
    return true;
}
#endif
