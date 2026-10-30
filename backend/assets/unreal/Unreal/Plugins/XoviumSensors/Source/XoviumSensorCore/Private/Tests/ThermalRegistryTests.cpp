#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "SensorWorldSubsystem.h"
#include "SensorManagerComponent.h"
#include "ThermalSurfaceComponent.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Components/BoxComponent.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumThermalRegistry,"Xovium.Sensors.ThermalSurfaceTransactions",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumThermalRegistry::RunTest(const FString&)
{
    auto* W=UWorld::CreateWorld(EWorldType::Game,false);
    GEngine->CreateNewWorldContext(EWorldType::Game).SetCurrentWorld(W);
    auto* S=W->GetSubsystem<USensorWorldSubsystem>();
    auto Actor=[&]()
    {
        auto* A=W->SpawnActor<AActor>();auto* P=NewObject<UBoxComponent>(A,TEXT("Visual"));
        A->SetRootComponent(P);P->RegisterComponent();P->ComponentTags.Add(TEXT("hot"));return A;
    };
    auto* A=Actor();auto* B=Actor();
    auto Manager=[&](AActor* Owner)
    {
        auto* M=NewObject<USensorManagerComponent>(Owner);Owner->AddInstanceComponent(M);M->RegisterComponent();return M;
    };
    auto* M=Manager(A);auto* M2=Manager(B);int64 Time=0;
    auto Step=[&]() {FSensorPhysicsState State;State.TimeUs=(Time+=4000);M->SubmitPhysicsState(State);};
    FThermalSurfaceConfiguration C;C.SourceId=TEXT("temperature");C.TemperatureK=315.25;C.ComponentSelectors={TEXT("hot")};
    TestTrue(TEXT("Authored temperature queues"),S->SetThermalSurface(A,C));
    TestTrue(TEXT("Not visible before physics boundary"),S->EnumerateThermalSurfaces().IsEmpty());
    Step();TestEqual(TEXT("One surface at first boundary"),S->EnumerateThermalSurfaces().Num(),1);
    if(S->GetThermalSurfaceSnapshot().Num()!=1){GEngine->DestroyWorldContext(W);W->DestroyWorld(false);return false;}
    const auto Original=S->GetThermalSurfaceSnapshot()[0];
    TestEqual(TEXT("Temperature is physical kelvin"),Original.Configuration.TemperatureK,315.25);
    TestEqual(TEXT("Tag selects owning primitive"),Original.Components.Num(),1);
    auto Bad=C;Bad.TemperatureK=-1;TestFalse(TEXT("Negative kelvin rejected"),S->SetThermalSurface(A,Bad));
    Bad=C;Bad.ComponentSelectors.Add(TEXT("missing"));TestFalse(TEXT("Every selector must match"),S->SetThermalSurface(A,Bad));
    TestFalse(TEXT("Source identity cannot be stolen"),S->SetThermalSurface(B,C));
    Bad=C;Bad.SourceId=TEXT("overlap");TestFalse(TEXT("Overlapping property sources rejected"),S->SetThermalSurface(A,Bad));
    TestFalse(TEXT("Removal checks expected owner"),S->RemoveThermalSurface(C.SourceId,B));
    Step();TestEqual(TEXT("Invalid changes leave temperature intact"),S->EnumerateThermalSurfaces()[0].TemperatureK,315.25);
    C.TemperatureK=360;TestTrue(TEXT("Live temperature change queues"),S->SetThermalSurface(A,C));
    FSensorPhysicsState Same;Same.TimeUs=Time;M2->SubmitPhysicsState(Same);
    TestEqual(TEXT("Second vehicle sees the same boundary snapshot"),S->EnumerateThermalSurfaces()[0].TemperatureK,315.25);
    Step();TestEqual(TEXT("New temperature at next boundary"),S->EnumerateThermalSurfaces()[0].TemperatureK,360.);
    TestEqual(TEXT("Captured copy retains previous temperature"),Original.Configuration.TemperatureK,315.25);
    C.bEnabled=false;TestTrue(TEXT("Disable queues"),S->SetThermalSurface(A,C));Step();
    TestFalse(TEXT("Disabled state retained for configuration"),S->EnumerateThermalSurfaces()[0].bEnabled);
    Bad=C;Bad.SourceId=TEXT("disabled-overlap");TestFalse(TEXT("Disabled surface still owns its primitives"),S->SetThermalSurface(A,Bad));
    C.bEnabled=true;C.bUseHeatSignature=true;C.HeatSignature=FSoftObjectPath(TEXT("/XoviumSensors/T_Heat.T_Heat"));
    TestTrue(TEXT("Signature configuration queues without renderer dependency"),S->SetThermalSurface(A,C));Step();
    TestTrue(TEXT("Signature reference in snapshot"),S->EnumerateThermalSurfaces()[0].bUseHeatSignature);
    TestTrue(TEXT("Removal queues"),S->RemoveThermalSurface(C.SourceId,A));
    TestEqual(TEXT("Active snapshot retained until boundary"),S->EnumerateThermalSurfaces().Num(),1);Step();
    TestTrue(TEXT("Removal applied"),S->EnumerateThermalSurfaces().IsEmpty());
    auto* Component=NewObject<UThermalSurfaceComponent>(A);A->AddInstanceComponent(Component);Component->RegisterComponent();Step();
    const FString Id=Component->GetSourceId();FGuid Guid;
    TestTrue(TEXT("Component creates stable UUID"),FGuid::Parse(Id,Guid));
    TestFalse(TEXT("No per-component tick"),Component->PrimaryComponentTick.bCanEverTick);
    Bad=Component->Configuration;Bad.SourceId=TEXT("changed-identity");TestFalse(TEXT("Identity immutable while registered"),Component->ConfigureSurface(Bad));
    Bad=Component->Configuration;Bad.SignatureMaxTemperatureK=-1;TestFalse(TEXT("Component validates atomically"),Component->ConfigureSurface(Bad));
    TestEqual(TEXT("Invalid edit preserves component configuration"),Component->Configuration.SignatureMaxTemperatureK,350.);
    Component->UnregisterComponent();Step();TestTrue(TEXT("Component teardown removes surface"),S->EnumerateThermalSurfaces().IsEmpty());
    Component->RegisterComponent();Step();TestEqual(TEXT("Reregister preserves generated identity"),Component->GetSourceId(),Id);
    FThermalSurfaceConfiguration Other;Other.SourceId=TEXT("other");TestTrue(TEXT("Independent actor can register"),S->SetThermalSurface(B,Other));Step();
    W->DestroyActor(B,true);Step();TestEqual(TEXT("Destroyed actor removed"),S->EnumerateThermalSurfaces().Num(),1);
    GEngine->DestroyWorldContext(W);W->DestroyWorld(false);return true;
}
#endif
