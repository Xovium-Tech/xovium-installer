#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "SensorWorldSubsystem.h"
#include "SensorManagerComponent.h"
#include "SensorLabelComponent.h"
#include "Engine/World.h"
#include "Engine/Engine.h"
#include "Components/BoxComponent.h"
#include "GameFramework/Actor.h"
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumSensorLabels,"Xovium.Sensors.AnnotationIdentityTransactions",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumSensorLabels::RunTest(const FString&)
{
    auto* W=UWorld::CreateWorld(EWorldType::Game,false);GEngine->CreateNewWorldContext(EWorldType::Game).SetCurrentWorld(W);auto* S=W->GetSubsystem<USensorWorldSubsystem>();
    auto Actor=[&](){auto* A=W->SpawnActor<AActor>();auto* Root=NewObject<UBoxComponent>(A,TEXT("Visual"));A->SetRootComponent(Root);Root->RegisterComponent();return A;};auto* A=Actor();auto* B=Actor();auto* C=Actor();
    auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();int64 Time=0;auto Step=[&](){FSensorPhysicsState State;State.TimeUs=(Time+=4000);M->SubmitPhysicsState(State);};
    FSensorLabelConfiguration L;L.ObjectKey=TEXT("first");L.ClassId=10;TestTrue(TEXT("Queue first label"),S->SetVisualLabel(A,L));L.ObjectKey=TEXT("second");TestTrue(TEXT("Queue second label"),S->SetVisualLabel(B,L));TestTrue(TEXT("No partial visibility before boundary"),S->EnumerateVisualLabels().IsEmpty());Step();auto Labels=S->EnumerateVisualLabels();TestEqual(TEXT("Both labels applied together"),Labels.Num(),2);if(Labels.Num()!=2){GEngine->DestroyWorldContext(W);W->DestroyWorld(false);return false;}const auto First=Labels[0],Second=Labels[1];TestTrue(TEXT("Same class gets distinct persistent instances and tokens"),First.ClassId==Second.ClassId&&First.InstanceId!=Second.InstanceId&&First.CaptureToken!=Second.CaptureToken);
    L.ObjectKey=TEXT("third");L.InstanceId=First.InstanceId;TestFalse(TEXT("Explicit identity collision rejects"),S->SetVisualLabel(C,L));L.InstanceId=0;L.ComponentSelectors={TEXT("missing")};TestFalse(TEXT("Missing selector rejects the whole registration"),S->SetVisualLabel(C,L));L.ComponentSelectors.Reset();L.ObjectKey=TEXT("first");TestFalse(TEXT("Object key cannot be stolen by another actor"),S->SetVisualLabel(C,L));L.ObjectKey=TEXT("alias");TestFalse(TEXT("One primitive cannot carry overlapping object identities"),S->SetVisualLabel(A,L));Step();TestEqual(TEXT("Invalid edits leave registry intact"),S->EnumerateVisualLabels().Num(),2);
    TestTrue(TEXT("Queue first removal"),S->RemoveVisualLabel(First.ObjectKey,A));FSensorPhysicsState Same;Same.TimeUs=Time;M->SubmitPhysicsState(Same);TestEqual(TEXT("Pause/repeated boundary keeps active snapshot"),S->EnumerateVisualLabels().Num(),2);Step();Labels=S->EnumerateVisualLabels();TestEqual(TEXT("One survivor"),Labels.Num(),1);TestEqual(TEXT("Removal never renumbers the survivor"),Labels[0].InstanceId,Second.InstanceId);
    L.ObjectKey=TEXT("third");L.InstanceId=First.InstanceId;TestFalse(TEXT("Removed identity remains reserved"),S->SetVisualLabel(C,L));L.InstanceId=0;TestTrue(TEXT("New object gets a fresh identity"),S->SetVisualLabel(C,L));Step();Labels=S->EnumerateVisualLabels();TestTrue(TEXT("Fresh object does not reuse the deleted instance"),Labels.Last().InstanceId!=First.InstanceId&&Labels.Last().InstanceId!=Second.InstanceId);
    L.ObjectKey=TEXT("first");TestTrue(TEXT("Same stable key can rejoin"),S->SetVisualLabel(A,L));Step();Labels=S->EnumerateVisualLabels();TestTrue(TEXT("Rejoined object retains its instance and capture token"),Labels[0].InstanceId==First.InstanceId&&Labels[0].CaptureToken==First.CaptureToken);
    auto* Other=Actor();auto* Label=NewObject<USensorLabelComponent>(Other);Other->AddInstanceComponent(Label);Label->RegisterComponent();Step();const auto Generated=Label->GetObjectKey();FGuid Id;TestTrue(TEXT("Blueprint label component generates a UUID"),FGuid::Parse(Generated,Id));auto Bad=Label->Configuration;Bad.ClassId=256;TestFalse(TEXT("Label component rejects invalid class atomically"),Label->ConfigureLabel(Bad));TestEqual(TEXT("Failed edit preserves component configuration"),Label->Configuration.ClassId,1);Label->UnregisterComponent();Step();TestFalse(TEXT("Component teardown unregisters its identity"),S->EnumerateVisualLabels().ContainsByPredicate([&](const auto& X){return X.ObjectKey==Generated;}));
    W->DestroyActor(B,true);Step();TestFalse(TEXT("Destroyed actor does not survive in visual snapshot"),S->EnumerateVisualLabels().ContainsByPredicate([&](const auto& X){return X.ObjectKey==Second.ObjectKey;}));GEngine->DestroyWorldContext(W);W->DestroyWorld(false);return true;
}
#endif
