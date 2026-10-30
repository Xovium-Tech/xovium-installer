#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "LogicalCameraSensorComponent.h"
#include "SensorModelComponent.h"
#include "SensorManagerComponent.h"
#include "SensorWorldSubsystem.h"
#include "SensorDefinition.h"
#include "Engine/World.h"
#include "Engine/Engine.h"
#include "GameFramework/Actor.h"
#include "Components/BoxComponent.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"
#include "Serialization/JsonSerializer.h"
namespace
{
void PoseJson(const TArray<TSharedPtr<FJsonValue>>& A,FVector& P,FQuat& Q)
{P=FVector(A[0]->AsNumber(),A[1]->AsNumber(),A[2]->AsNumber());Q=FQuat(A[3]->AsNumber(),A[4]->AsNumber(),A[5]->AsNumber(),A[6]->AsNumber()).GetNormalized();}
void SaveLogicalEvidence(const TCHAR* Name,const TSharedPtr<FJsonObject>& J)
{FString Text;FJsonSerializer::Serialize(J.ToSharedRef(),TJsonWriterFactory<>::Create(&Text));const auto Dir=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorBenchmarks"));IFileManager::Get().MakeDirectory(*Dir,true);FFileHelper::SaveStringToFile(Text,*FPaths::Combine(Dir,Name));}
struct FLogicalWorld
{
    UWorld* W;USensorManagerComponent* M;USensorWorldSubsystem* Bus;int64 Time=0;
    FLogicalWorld()
    {const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);GEngine->CreateNewWorldContext(EWorldType::Game).SetCurrentWorld(W);Bus=W->GetSubsystem<USensorWorldSubsystem>();M=Manager();}
    AActor* Actor(FVector Location,bool Primitive)
    {auto* A=W->SpawnActor<AActor>();USceneComponent* R=Primitive?static_cast<USceneComponent*>(NewObject<UBoxComponent>(A)):NewObject<USceneComponent>(A);A->SetRootComponent(R);R->SetMobility(EComponentMobility::Movable);R->RegisterComponent();A->SetActorLocation(Location);return A;}
    USensorManagerComponent* Manager()
    {auto* A=Actor(FVector::ZeroVector,false);auto* Result=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(Result);Result->RegisterComponent();return Result;}
    void Model(AActor* A,const TCHAR* Key,const TCHAR* Name=TEXT("target"))
    {FSensorModelConfiguration C;C.ModelId=Key;C.Name=Name;check(Bus->SetLogicalModel(A,C));}
    FString Add(const TCHAR* Id=TEXT("logical"),double Rate=250)
    {auto C=XoviumSensors::Defaults(ESimSensorKind::LogicalCamera);C.SensorId=Id;C.UpdateRateHz=Rate;return M->AddSensor(ULogicalCameraSensorComponent::StaticClass(),C);}
    void Step(){FSensorPhysicsState S;S.TimeUs=(Time+=4000);M->SubmitPhysicsState(S);}
    const FLogicalCameraMeasurement& Read(const TCHAR* Id=TEXT("logical")){return M->GetSensor(Id)->GetNativeSensorStatus().LastLogicalCamera;}
    ~FLogicalWorld(){GEngine->DestroyWorldContext(W);W->DestroyWorld(false);}
};
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FLogicalReference,"Xovium.Sensors.LogicalCameraGazeboReference",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FLogicalReference::RunTest(const FString&)
{
    FString Text;TSharedPtr<FJsonObject> J;if(!TestTrue(TEXT("Actual Gazebo fixture exists"),FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/gazebo-logical-camera-reference.json")))))return false;
    if(!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),J)||!J)return false;TestEqual(TEXT("Pinned source"),J->GetStringField(TEXT("gz_sensors_version")),FString(TEXT("10.1.1")));
    auto* Sensor=NewObject<ULogicalCameraSensorComponent>();int32 Compared=0,Poses=0,Boundary=0,ZeroDifferences=0,TinyNearCorrections=0;double MaxPositionError=0;TArray<TSharedPtr<FJsonValue>> Reports;
    for(const auto& CaseValue:J->GetArrayField(TEXT("cases")))
    {
        auto Case=CaseValue->AsObject();const auto Name=Case->GetStringField(TEXT("name"));auto C=XoviumSensors::Defaults(ESimSensorKind::LogicalCamera);C.SensorId=TEXT("reference");C.MinRangeM=Case->GetNumberField(TEXT("near"));C.MaxRangeM=Case->GetNumberField(TEXT("far"));C.HorizontalFovRad=Case->GetNumberField(TEXT("hfov"));C.LogicalCamera.AspectRatio=Case->GetNumberField(TEXT("aspect"));Sensor->Configuration=C;
        FSensorPhysicsState State;State.TimeUs=Case->GetNumberField(TEXT("time_us"));PoseJson(Case->GetArrayField(TEXT("sensor_pose_ned")),State.PositionNedM,State.BodyFrdToNed);
        TArray<FSensorModelPose> Models;for(const auto& Item:Case->GetArrayField(TEXT("models"))){auto O=Item->AsObject();auto& M=Models.AddDefaulted_GetRef();M.ModelId=M.Name=O->GetStringField(TEXT("id"));PoseJson(O->GetArrayField(TEXT("pose_ned")),M.PositionNedM,M.OrientationFrdToNed);}
        TMap<FString,TSharedPtr<FJsonObject>> Expected;for(const auto& Item:Case->GetArrayField(TEXT("detections")))Expected.Add(Item->AsObject()->GetStringField(TEXT("id")),Item->AsObject());
        FLogicalCameraMeasurement M;if(!TestTrue(Name+TEXT(" computes"),Sensor->BuildLogicalFrame(State,Models,TEXT(""),M)))continue;
        TestTrue(Name+TEXT(" valid typed output"),M.Validate());TestEqual(Name+TEXT(" timestamp"),M.TimeUs,State.TimeUs);TestTrue(Name+TEXT(" world sensor origin"),M.PositionNedM.Equals(State.PositionNedM,1.e-10));
        FVector ReportedPosition;FQuat ReportedOrientation;PoseJson(Case->GetArrayField(TEXT("reported_sensor_pose_ned")),ReportedPosition,ReportedOrientation);
        TestTrue(Name+TEXT(" actual source world sensor pose"),M.PositionNedM.Equals(ReportedPosition,1.e-8)&&FMath::Abs(M.SensorFrdToNed|ReportedOrientation)>1-1.e-12);
        int32 CaseCompared=0,CaseBoundary=0,CaseDifferences=0,CaseTinyCorrections=0;
        for(const auto& Model:Models)
        {
            const auto P=State.BodyFrdToNed.UnrotateVector(Model.PositionNedM-State.PositionNedM);const double Width=P.X*FMath::Tan(C.HorizontalFovRad*.5);
            const double Margin=FMath::Min(FMath::Min(FMath::Abs(P.X-C.MinRangeM),FMath::Abs(C.MaxRangeM-P.X)),FMath::Min(FMath::Abs(Width-FMath::Abs(P.Y)),FMath::Abs(Width/C.LogicalCamera.AspectRatio-FMath::Abs(P.Z))));
            const auto* Actual=M.Detections.FindByPredicate([&](const auto& D){return D.ModelId==Model.ModelId;});const auto* Reference=Expected.Find(Model.ModelId);
            if(Name==TEXT("zero_near"))
            {
                if(Margin>=2.e-8)TestEqual(Name+TEXT(" mathematical frustum ")+Model.ModelId,bool(Actual),P.X>=0&&P.X<=C.MaxRangeM&&FMath::Abs(P.Y)<=Width&&FMath::Abs(P.Z)<=Width/C.LogicalCamera.AspectRatio);
                if(bool(Actual)!=bool(Reference)){++ZeroDifferences;++CaseDifferences;TestFalse(TEXT("Source degenerate planes admit outside origins"),bool(Actual));}
            }
            else if(Name==TEXT("tiny_near")&&Model.ModelId==TEXT("near_outside"))
            {
                // gz-math skips normalization for this tiny left-plane normal;
                // cancellation in its offset rejects this analytically interior point.
                const auto& Plane=Case->GetArrayField(TEXT("source_planes_ned"))[2]->AsArray();const FVector Normal(Plane[0]->AsNumber(),Plane[1]->AsNumber(),Plane[2]->AsNumber());
                TestTrue(TEXT("Actual source left plane is almost degenerate"),Normal.Size()>0&&Normal.Size()<1.e-6);
                TestTrue(TEXT("Actual source plane offset rejects interior origin"),FVector::DotProduct(Normal,Model.PositionNedM)-Plane[3]->AsNumber()<0);
                TestFalse(TEXT("Actual source rejects near-plane interior origin"),bool(Reference));TestTrue(TEXT("Native preserves near-plane interior origin"),bool(Actual));++TinyNearCorrections;++CaseTinyCorrections;
            }
            else if(Margin<2.e-8){++Boundary;++CaseBoundary;}
            else{++Compared;++CaseCompared;TestEqual(Name+TEXT(" origin inclusion ")+Model.ModelId,bool(Actual),bool(Reference));}
            if(Actual&&Reference)
            {
                FVector Pos;FQuat Q;PoseJson((*Reference)->GetArrayField(TEXT("pose_frd")),Pos,Q);const double Error=FVector::Distance(Actual->PositionFrdM,Pos);MaxPositionError=FMath::Max(MaxPositionError,Error);++Poses;
                TestTrue(Name+TEXT(" source relative position ")+Model.ModelId,Error<1.e-8);TestTrue(Name+TEXT(" source relative orientation ")+Model.ModelId,FMath::Abs(Actual->ModelFrdToSensorFrd|Q)>1-1.e-12);
            }
        }
        auto R=MakeShared<FJsonObject>();R->SetStringField(TEXT("case"),Name);R->SetNumberField(TEXT("source_detections"),Expected.Num());R->SetNumberField(TEXT("native_detections"),M.Detections.Num());R->SetNumberField(TEXT("compared_origins"),CaseCompared);R->SetNumberField(TEXT("boundary_ambiguous"),CaseBoundary);R->SetNumberField(TEXT("zero_near_corrections"),CaseDifferences);R->SetNumberField(TEXT("tiny_near_corrections"),CaseTinyCorrections);Reports.Add(MakeShared<FJsonValueObject>(R));
    }
    TestEqual(TEXT("Source zero-near false positives explicitly corrected"),ZeroDifferences,46);TestEqual(TEXT("Source tiny-near interior rejection explicitly corrected"),TinyNearCorrections,1);TestTrue(TEXT("Substantial actual-source inclusion comparisons"),Compared>1000);TestTrue(TEXT("Actual-source relative poses"),Poses>300);
    TestTrue(TEXT("Zero-near forward model retained"),Sensor->ContainsModelOrigin(FVector(1,0,0),0,10,1,1));TestFalse(TEXT("Zero-near behind camera excluded"),Sensor->ContainsModelOrigin(FVector(-1,0,0),0,10,1,1));TestFalse(TEXT("Zero-near far lateral model excluded"),Sensor->ContainsModelOrigin(FVector(1,100,0),0,10,1,1));
    auto Report=MakeShared<FJsonObject>();Report->SetArrayField(TEXT("cases"),Reports);Report->SetNumberField(TEXT("compared_origins"),Compared);Report->SetNumberField(TEXT("compared_relative_poses"),Poses);Report->SetNumberField(TEXT("boundary_ambiguous"),Boundary);Report->SetNumberField(TEXT("maximum_position_error_m"),MaxPositionError);Report->SetNumberField(TEXT("zero_near_corrections"),ZeroDifferences);Report->SetNumberField(TEXT("tiny_near_corrections"),TinyNearCorrections);SaveLogicalEvidence(TEXT("logical-comparison.json"),Report);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FLogicalLifecycle,"Xovium.Sensors.LogicalCameraLifecycle",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FLogicalLifecycle::RunTest(const FString&)
{
    FLogicalWorld W;auto* Target=W.Actor(FVector(500,0,0),true);W.Model(Target,TEXT("target"));auto* Marker=W.Actor(FVector(700,0,0),false);auto* Declaration=NewObject<USensorModelComponent>(Marker);Declaration->Configuration.ModelId=TEXT("marker");Declaration->Configuration.Name=TEXT("target");Declaration->RegisterComponent();
    auto* Huge=W.Actor(FVector(500,1000,0),true);Cast<UBoxComponent>(Huge->GetRootComponent())->SetBoxExtent(FVector(2000));W.Model(Huge,TEXT("huge"));auto* Occluder=W.Actor(FVector(200,0,0),true);FSensorModelConfiguration Hidden;Hidden.ModelId=TEXT("occluder");Hidden.bEnabled=false;W.Bus->SetLogicalModel(Occluder,Hidden);
    W.Add();W.Add(TEXT("peer"));W.Step();TestEqual(TEXT("Detects geometric and geometry-free models despite intervening geometry"),W.Read().Detections.Num(),2);TestTrue(TEXT("No individual Tick"),!W.M->GetSensor(TEXT("logical"))->PrimaryComponentTick.bCanEverTick);
    TestFalse(TEXT("Large intersecting box with outside origin excluded"),W.Read().Detections.ContainsByPredicate([](const auto& D){return D.ModelId==TEXT("huge");}));
    const int64 BeforeSnapshot=W.Bus->GetLogicalSnapshotBuildCount();bool Edited=false;TMap<FString,double> X;
    auto Handle=W.Bus->OnNativeLogicalCameraMeasurement.AddLambda([&](const FLogicalCameraMeasurement& M){const auto* D=M.Detections.FindByPredicate([](const auto& D){return D.ModelId==TEXT("target");});if(D)X.Add(M.SensorId,D->PositionFrdM.X);if(!Edited){Edited=true;Target->SetActorLocation(FVector(1000,0,0));FSensorModelConfiguration C;C.ModelId=TEXT("target");C.Name=TEXT("changed");W.Bus->SetLogicalModel(Target,C);}});
    W.Step();TestEqual(TEXT("First sensor receives original shared pose"),X[TEXT("logical")],5.);TestEqual(TEXT("Peer receives same immutable boundary pose"),X[TEXT("peer")],5.);TestEqual(TEXT("One world snapshot for two sensors"),W.Bus->GetLogicalSnapshotBuildCount()-BeforeSnapshot,int64(1));W.Bus->OnNativeLogicalCameraMeasurement.Remove(Handle);
    W.Step();TestTrue(TEXT("Next boundary applies pose and metadata"),W.Read().Detections.ContainsByPredicate([](const auto& D){return D.ModelId==TEXT("target")&&D.Name==TEXT("changed")&&D.PositionFrdM.X==10;}));
    Target->SetActorHiddenInGame(true);W.Step();TestEqual(TEXT("Logical detection ignores visual hidden state"),W.Read().Detections.Num(),2);
    auto* S=W.M->GetSensor(TEXT("logical"));auto Invalid=S->Configuration;Invalid.LogicalCamera.AspectRatio=0;TestFalse(TEXT("Invalid reconfiguration atomic"),W.M->ConfigureSensor(TEXT("logical"),Invalid));TestEqual(TEXT("Prior aspect preserved"),S->Configuration.LogicalCamera.AspectRatio,1.);
    W.M->EnableSensor(TEXT("logical"),false);const int64 Count=S->GetNativeSensorStatus().SampleCount;W.Step();TestEqual(TEXT("Disable cancels sampling"),S->GetNativeSensorStatus().SampleCount,Count);W.M->EnableSensor(TEXT("logical"),true);W.Step();TestEqual(TEXT("Re-enable resumes"),S->GetNativeSensorStatus().SampleCount,Count+1);
    W.M->MoveSensor(TEXT("logical"),FVector::ZeroVector,FVector(0,0,UE_DOUBLE_PI));W.Step();TestTrue(TEXT("Mount orientation rotates detection volume"),W.Read().Detections.IsEmpty());W.M->MoveSensor(TEXT("logical"),FVector(0,1,0),FVector::ZeroVector);W.Step();TestTrue(TEXT("FLU mounting offset included"),W.Read().Detections.ContainsByPredicate([](const auto& D){return D.ModelId==TEXT("target")&&FMath::IsNearlyEqual(D.PositionFrdM.Y,1.,1.e-9);}));
    Marker->Destroy();W.Step();TestEqual(TEXT("Destroyed model disappears"),W.Read().Detections.Num(),1);TestTrue(TEXT("Surviving identity remains stable"),W.Read().Detections[0].ModelId==TEXT("target"));
    FSensorModelConfiguration Duplicate;Duplicate.ModelId=TEXT("target");auto* DuplicateActor=W.Actor(FVector(900,0,0),false);TestFalse(TEXT("Duplicate active model ID rejected"),W.Bus->SetLogicalModel(DuplicateActor,Duplicate));
    int Calls=0;Handle=W.Bus->OnNativeLogicalCameraMeasurement.AddLambda([&](const auto& M){if(M.SensorId==TEXT("logical")){++Calls;W.M->RemoveSensor(M.SensorId);}});W.Step();W.Step();W.Step();TestEqual(TEXT("Callback removal cancels publication"),Calls,1);TestNull(TEXT("Removed logical sensor destroyed"),W.M->GetSensor(TEXT("logical")));W.Bus->OnNativeLogicalCameraMeasurement.Remove(Handle);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FLogicalProfiles,"Xovium.Sensors.LogicalCameraConfiguration",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FLogicalProfiles::RunTest(const FString&)
{
    FLogicalWorld W;auto* Definition=LoadObject<USensorDefinition>(nullptr,TEXT("/XoviumSensors/DA_GenericLogicalCamera.DA_GenericLogicalCamera"));if(!TestNotNull(TEXT("Logical Blueprint/definition assets"),Definition))return false;
    TestTrue(TEXT("Compiled Blueprint subclass"),Definition->SensorClass&&Definition->SensorClass->HasAnyClassFlags(CLASS_CompiledFromBlueprint));auto C=Definition->Defaults;C.SensorId=TEXT("logical");C.LogicalCamera.AspectRatio=2.3;C.LogicalCamera.bIncludeOwner=false;C.LogicalCamera.FrameId=TEXT("logical-frame");C.PositionFluM=FVector(.2,.3,.4);W.M->AddSensor(Definition->SensorClass,C);W.Step();
    W.M->SetProfileIdentity(FString(TEXT("logical-test-"))+FGuid::NewGuid().ToString(),0);TestTrue(TEXT("Profile save"),W.M->SaveSensorConfiguration());W.M->RemoveSensor(TEXT("logical"));W.Step();TestTrue(TEXT("Profile load"),W.M->LoadSensorConfiguration());W.Step();auto* S=W.M->GetSensor(TEXT("logical"));TestTrue(TEXT("Full logical configuration round trip"),S&&S->Configuration.LogicalCamera.AspectRatio==2.3&&!S->Configuration.LogicalCamera.bIncludeOwner&&S->Configuration.LogicalCamera.FrameId==TEXT("logical-frame")&&S->Configuration.PositionFluM==C.PositionFluM);IFileManager::Get().Delete(*W.M->GetProfilePath());
    auto* Other=W.Manager();TestEqual(TEXT("Same sensor ID on another vehicle"),Other->AddSensor(ULogicalCameraSensorComponent::StaticClass(),C),FString(TEXT("logical")));FSensorPhysicsState State;State.TimeUs=4000;Other->SubmitPhysicsState(State);TestTrue(TEXT("Vehicle identity disambiguates readings"),Other->GetSensor(TEXT("logical"))->GetNativeSensorStatus().LastLogicalCamera.VehicleId!=S->GetNativeSensorStatus().LastLogicalCamera.VehicleId);
    for(auto Mutate:{0,1,2,3}){auto Invalid=C;if(Mutate==0)Invalid.LogicalCamera.AspectRatio=0;if(Mutate==1)Invalid.MinRangeM=-1;if(Mutate==2)Invalid.HorizontalFovRad=UE_DOUBLE_PI;if(Mutate==3)Invalid.NoiseStdDev=.1;FString Error;TestFalse(TEXT("Invalid logical frustum or unsupported noise rejected"),Invalid.Validate(Error));}
    const auto Path=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorProfiles"),FGuid::NewGuid().ToString()+TEXT(".json"));
    const FString Json=TEXT(R"JSON({"frame":"FLU","units":"m","links":[{"name":"base_link","pose":[0,0,0,0,0,0]}],"sensors":[{"id":"imported-logical","name":"Logical","type":"logical_camera","parent":"base_link","pose":[0.1,0.2,0.3,0,0,0],"rate_hz":30,"enabled":true,"parameters":{"near":0,"far":30,"horizontal_fov":1.2,"aspect_ratio":1.8,"include_owner":false,"frame_id":"import-frame"}},{"id":"invalid-logical","name":"Invalid","type":"logical_camera","parent":"base_link","pose":[0,0,0,0,0,0],"rate_hz":30,"enabled":true,"parameters":{"unknown_field":1}},{"id":"imported-trigger","name":"Trigger","type":"camera","parent":"base_link","pose":[0,0,0,0,0,0],"rate_hz":1,"enabled":true,"parameters":{"triggered":true,"width":32,"height":24}}]})JSON");
    FFileHelper::SaveStringToFile(Json,*Path);TestTrue(TEXT("Existing model import accepts logical fields"),W.M->LoadModel(Path));W.Step();auto* Imported=W.M->GetSensor(TEXT("imported-logical"));TestTrue(TEXT("Imported complete logical configuration"),Imported&&Imported->Configuration.MinRangeM==0&&Imported->Configuration.LogicalCamera.AspectRatio==1.8&&!Imported->Configuration.LogicalCamera.bIncludeOwner&&Imported->Configuration.LogicalCamera.FrameId==TEXT("import-frame"));TestNull(TEXT("Unsupported import field rejected without partial instance"),W.M->GetSensor(TEXT("invalid-logical")));TestTrue(TEXT("Import diagnostic emitted"),!W.M->ImportDiagnostics.IsEmpty());TestTrue(TEXT("Raw model triggered flag is honored"),W.M->GetSensor(TEXT("imported-trigger"))->Configuration.Camera.bTriggered);IFileManager::Get().Delete(*Path);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FLogicalBenchmark,"Xovium.Sensors.LogicalCameraSharedSnapshotBenchmark",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FLogicalBenchmark::RunTest(const FString&)
{
    FLogicalWorld W;TArray<USensorManagerComponent*> Managers{W.M};for(int I=1;I<4;++I)Managers.Add(W.Manager());
    for(int I=0;I<500;++I){auto* A=W.Actor(FVector(1000+I%100*10,(I%5-2)*20,0),true);W.Model(A,*FString::Printf(TEXT("model-%04d"),I),*FString::Printf(TEXT("target-%04d"),I));}
    for(auto* M:Managers){M->SetPhysicsRateHz(1000);for(int I=0;I<2;++I){auto C=XoviumSensors::Defaults(ESimSensorKind::LogicalCamera);C.SensorId=FString::Printf(TEXT("logical-%d"),I);C.UpdateRateHz=100;M->AddSensor(ULogicalCameraSensorComponent::StaticClass(),C);}}
    int64 Frames=0,Detections=0;TSet<FGuid> Vehicles;const auto H=W.Bus->OnNativeLogicalCameraMeasurement.AddLambda([&](const auto& M){++Frames;Detections+=M.Detections.Num();Vehicles.Add(M.VehicleId);});
    const double Begin=FPlatformTime::Seconds();for(int I=1;I<=1000;++I){FSensorPhysicsState S;S.TimeUs=I*1000;for(auto* M:Managers)M->SubmitPhysicsState(S);}const double Wall=FPlatformTime::Seconds()-Begin;W.Bus->OnNativeLogicalCameraMeasurement.Remove(H);
    TestEqual(TEXT("Four vehicles routed"),Vehicles.Num(),4);TestEqual(TEXT("Eight cameras at 100Hz"),Frames,int64(800));TestEqual(TEXT("All 500 model origins retained"),Detections,int64(400000));TestEqual(TEXT("One shared scan per sampled boundary"),W.Bus->GetLogicalSnapshotBuildCount(),int64(100));
    auto R=MakeShared<FJsonObject>();R->SetNumberField(TEXT("vehicles"),4);R->SetNumberField(TEXT("cameras"),8);R->SetNumberField(TEXT("models"),500);R->SetNumberField(TEXT("frames"),Frames);R->SetNumberField(TEXT("detections"),Detections);R->SetNumberField(TEXT("shared_snapshots"),W.Bus->GetLogicalSnapshotBuildCount());R->SetNumberField(TEXT("wall_seconds"),Wall);R->SetStringField(TEXT("scope"),TEXT("One simulation second; CPU actor-pose snapshot and typed publication only; excludes physics/PX4."));SaveLogicalEvidence(TEXT("logical-benchmark.json"),R);return true;
}
#endif
