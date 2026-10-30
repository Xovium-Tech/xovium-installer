#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "BoundingBoxSensorComponent.h"
#include "SensorManagerComponent.h"
#include "SensorWorldSubsystem.h"
#include "SensorDefinition.h"
#include "Engine/World.h"
#include "Engine/Engine.h"
#include "Engine/StaticMesh.h"
#include "Components/StaticMeshComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/HierarchicalInstancedStaticMeshComponent.h"
#include "Components/PoseableMeshComponent.h"
#include "Engine/SkeletalMesh.h"
#include "GameFramework/Actor.h"
#include "Materials/Material.h"
#include "ProceduralMeshComponent.h"
#include "KismetProceduralMeshLibrary.h"
#include "MaterialShared.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"
#include "Serialization/JsonSerializer.h"
#include "RHI.h"
#include "RHICommandList.h"
#include "RenderingThread.h"
namespace
{
FVector Vec(const TArray<TSharedPtr<FJsonValue>>& V,int32 Offset=0){return FVector(V[Offset]->AsNumber(),V[Offset+1]->AsNumber(),V[Offset+2]->AsNumber());}
void FinishBoxShaders()
{
#if WITH_EDITOR
    if(!GUsingNullRHI)if(auto* M=LoadObject<UMaterial>(nullptr,TEXT("/XoviumSensors/M_SensorSegmentationStencil.M_SensorSegmentationStencil"))){M->ForceRecompileForRendering();M->GetMaterialResource(GMaxRHIFeatureLevel)->FinishCompilation();FlushRenderingCommands();}
#endif
}
FSimSensorConfiguration BoxConfig()
{auto C=XoviumSensors::Defaults(ESimSensorKind::BoundingBoxCamera);C.SensorId=TEXT("boxes");C.ImageWidth=64;C.ImageHeight=48;C.MinRangeM=.1;C.MaxRangeM=20;C.HorizontalFovRad=UE_DOUBLE_PI/3;return C;}
struct FBoxWorld
{
    UWorld* W;USensorManagerComponent* M;USensorWorldSubsystem* Bus;int64 Time=3996000;TMap<FString,AActor*> Actors;TMap<FString,UMeshComponent*> Parts;
    FBoxWorld(){const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);GEngine->CreateNewWorldContext(EWorldType::Game).SetCurrentWorld(W);auto* A=W->SpawnActor<AActor>();auto* R=NewObject<USceneComponent>(A);A->SetRootComponent(R);R->RegisterComponent();M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();Bus=W->GetSubsystem<USensorWorldSubsystem>();}
    void SetObjects(const TArray<TSharedPtr<FJsonValue>>& Objects)
    {
        for(const auto& Entry:Objects)
        {
            const auto O=Entry->AsObject();const FString Key=O->GetStringField(TEXT("key")),Group=O->GetStringField(TEXT("group"));AActor* A=Actors.FindRef(Group);
            if(!A){A=W->SpawnActor<AActor>();auto* Root=NewObject<USceneComponent>(A);A->SetRootComponent(Root);A->AddInstanceComponent(Root);Root->RegisterComponent();Actors.Add(Group,A);}
            auto* C=Parts.FindRef(Key);if(!C)
            {
                if(Group==TEXT("assembly"))
                {
                    // Match Gazebo's equally weighted cube corners. UE BasicShapes/Cube's
                    // imported vertex duplication weights corners differently for PCA.
                    auto* Proc=NewObject<UProceduralMeshComponent>(A);TArray<FVector> V,N;TArray<int32> I;TArray<FVector2D> U;TArray<FProcMeshTangent> T;UKismetProceduralMeshLibrary::GenerateBoxMesh(FVector(50),V,I,N,U,T);Proc->CreateMeshSection(0,V,I,N,U,TArray<FColor>(),T,false);C=Proc;
                }
                else{auto* Mesh=NewObject<UStaticMeshComponent>(A);Mesh->SetStaticMesh(LoadObject<UStaticMesh>(nullptr,O->GetStringField(TEXT("shape"))==TEXT("sphere")?TEXT("/Engine/BasicShapes/Sphere.Sphere"):TEXT("/Engine/BasicShapes/Cube.Cube")));C=Mesh;}
                A->AddInstanceComponent(C);C->RegisterComponent();Parts.Add(Key,C);if(O->GetNumberField(TEXT("transparency"))>0){auto* Material=NewObject<UMaterial>(C);Material->BlendMode=BLEND_Translucent;C->SetMaterial(0,Material);}
            }
            FSimSensorConfiguration Mount;const auto& Pose=O->GetArrayField(TEXT("pose_flu"));Mount.PositionFluM=Vec(Pose);Mount.RotationFluRad=Vec(Pose,3);auto Transform=XoviumSensors::MountToUnreal(Mount);Transform.SetScale3D(Vec(O->GetArrayField(TEXT("scale"))));C->SetWorldTransform(Transform);
            FSensorLabelConfiguration Label;Label.ObjectKey=Group;Label.ClassId=O->GetIntegerField(TEXT("label"));Label.InstanceId=1;Bus->SetVisualLabel(A,Label);
        }
    }
    void Step(){W->SendAllEndOfFrameUpdates();if(!GUsingNullRHI){ENQUEUE_RENDER_COMMAND(BoxTestWait)([](FRHICommandListImmediate& R){R.SubmitAndBlockUntilGPUIdle();});FlushRenderingCommands();}FSensorPhysicsState S;S.TimeUs=(Time+=4000);M->SubmitPhysicsState(S);}
    void Pump(int32 N=20){for(int32 I=0;I<N;++I)Step();}
    ~FBoxWorld(){GEngine->DestroyWorldContext(W);W->DestroyWorld(false);FlushRenderingCommands();}
};
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumBoundingBoxReference,"Xovium.Sensors.BoundingBoxGazeboRendered",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumBoundingBoxReference::RunTest(const FString&)
{
    FString Text;TSharedPtr<FJsonObject> Root;FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/gazebo-bounding-box-reference.json")));FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),Root);if(!TestTrue(TEXT("Actual Gazebo transport reference present"),Root.IsValid()))return false;
    TestEqual(TEXT("All source modes and 16 scene cases captured"),Root->GetArrayField(TEXT("cases")).Num(),48);if(GUsingNullRHI){AddInfo(TEXT("Actual geometry comparison requires rendered invocation."));return true;}FinishBoxShaders();TMap<FString,double> Errors2D;int32 Frames=0;
    for(const auto& Entry:Root->GetArrayField(TEXT("cases")))
    {
        const auto J=Entry->AsObject();const FString Mode=J->GetStringField(TEXT("mode")),Type=J->GetStringField(TEXT("type"));const FString Name=Type+TEXT("/")+Mode;FBoxWorld W;auto C=BoxConfig();C.BoundingBox.Mode=Type==TEXT("3d")?ESensorBoundingBoxMode::Oriented3D:Type==TEXT("full_2d")?ESensorBoundingBoxMode::Full2D:ESensorBoundingBoxMode::Visible2D;
        const auto& Pose=J->GetArrayField(TEXT("camera_pose_flu"));C.PositionFluM=Vec(Pose);C.RotationFluRad=Vec(Pose,3);
        if(Mode==TEXT("intrinsics")){C.Camera.bCustomIntrinsics=true;auto& K=C.Camera.Intrinsics;K.Fx=70;K.Fy=65;K.Cx=28;K.Cy=20;K.Skew=2;}
        if(Mode==TEXT("projection")){C.Camera.bCustomProjection=true;auto& K=C.Camera.Projection;K.Fx=68;K.Fy=62;K.Cx=29;K.Cy=21;}
        TestFalse(TEXT("Managed camera addition accepted"),W.M->AddSensor(UBoundingBoxSensorComponent::StaticClass(),C).IsEmpty());
        for(int32 F=0;F<3;++F)
        {
            const auto Expected=J->GetArrayField(TEXT("frames"))[F]->AsObject();W.SetObjects(Expected->GetArrayField(TEXT("objects")));W.M->ConfigureSensor(C.SensorId,C);W.Pump();const auto* S=W.M->GetSensor(C.SensorId);const auto& M=S->GetNativeSensorStatus().LastBoundingBox;
            if(!TestTrue(Name+TEXT(" complete native frame: ")+S->GetNativeSensorStatus().Diagnostic,M.Validate()&&M.Rgb8.Num()==64*48*3))continue;
            ++Frames;const auto& Boxes=Expected->GetArrayField(TEXT("boxes"));TestEqual(Name+TEXT(" source detection count"),M.Boxes.Num(),Boxes.Num());TestTrue(Name+TEXT(" RGB and boxes share one timestamp"),M.TimeUs%4000==0&&M.DeliveryTimeUs>M.TimeUs&&M.bHasOverlay);
            for(const auto& Box:Boxes)
            {
                const auto B=Box->AsObject();const int32 Class=B->GetIntegerField(TEXT("label"));const auto* Actual=M.Boxes.FindByPredicate([&](const auto& V){return V.Object.ClassId==Class;});if(!TestNotNull(Name+TEXT(" detected class ")+FString::FromInt(Class),Actual))continue;
                if(C.BoundingBox.Mode==ESensorBoundingBoxMode::Oriented3D)
                {
                    const auto Center=XoviumSensors::OgreViewToFrd(Vec(B->GetArrayField(TEXT("center_ogre"))));const auto Size=Vec(B->GetArrayField(TEXT("size")));const auto& Q=B->GetArrayField(TEXT("quaternion_wxyz"));const auto Rotation=XoviumSensors::OgreBoxRotationToFrd(FQuat(Q[1]->AsNumber(),Q[2]->AsNumber(),Q[3]->AsNumber(),Q[0]->AsNumber()));
                    TestTrue(Name+TEXT(" source FRD centre; native ")+Actual->CenterFrdM.ToString()+TEXT(" expected ")+Center.ToString(),Actual->CenterFrdM.Equals(Center,.0001));TestTrue(Name+TEXT(" source 3D size; native ")+Actual->SizeM.ToString()+TEXT(" expected ")+Size.ToString(),Actual->SizeM.Equals(Size,.0001));
                    // Quaternion signs and PCA axis signs are not unique; compare physical corners.
                    double Worst=0;for(int32 I=0;I<8;++I){const auto P=Actual->CenterFrdM+Actual->BoxToSensorFrd.RotateVector(Actual->SizeM*FVector(I&1?.5:-.5,I&2?.5:-.5,I&4?.5:-.5));double Best=1.e30;for(int32 T=0;T<8;++T){const auto R=Center+Rotation.RotateVector(Size*FVector(T&1?.5:-.5,T&2?.5:-.5,T&4?.5:-.5));Best=FMath::Min(Best,FVector::Distance(P,R));}Worst=FMath::Max(Worst,Best);}TestTrue(Name+TEXT(" source 3D box corners"),Worst<.0002);
                }
                else
                {
                    const auto& Min=B->GetArrayField(TEXT("min"));const auto& Max=B->GetArrayField(TEXT("max"));const FVector2D Lo(Min[0]->AsNumber(),Min[1]->AsNumber());FVector2D Hi(Max[0]->AsNumber(),Max[1]->AsNumber());
                    if(Type==TEXT("full_2d")&&Mode==TEXT("pose")&&Class==2){TestEqual(TEXT("Recorded upstream Y clamp exceeds final row"),Hi.Y,48.);Hi.Y=47.;}
                    const auto D0=(Actual->MinPixel-Lo).GetAbs(),D1=(Actual->MaxPixel-Hi).GetAbs();Errors2D.FindOrAdd(Name)=FMath::Max(Errors2D.FindOrAdd(Name),FMath::Max(FMath::Max(D0.X,D0.Y),FMath::Max(D1.X,D1.Y)));
                    // Mesh tessellation is renderer data, not a sensor algorithm. UE/Gazebo spheres differ.
                    const double Tolerance=Mode==TEXT("sphere")&&Type==TEXT("full_2d")?.05:.0001;
                    TestTrue(Name+TEXT(" source minimum; native ")+Actual->MinPixel.ToString()+TEXT(" source ")+Lo.ToString(),Actual->MinPixel.Equals(Lo,Tolerance));TestTrue(Name+TEXT(" source maximum; native ")+Actual->MaxPixel.ToString()+TEXT(" source ")+Hi.ToString(),Actual->MaxPixel.Equals(Hi,Tolerance));
                }
            }
        }
    }
    auto Report=MakeShared<FJsonObject>();auto Errors=MakeShared<FJsonObject>();for(const auto& Pair:Errors2D)Errors->SetNumberField(Pair.Key,Pair.Value);Report->SetObjectField(TEXT("max_pixel_error_after_documented_clip_correction"),Errors);Report->SetNumberField(TEXT("frames"),Frames);FString Output;FJsonSerializer::Serialize(Report,TJsonWriterFactory<>::Create(&Output));FFileHelper::SaveStringToFile(Output,*FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("BoundingBoxComparison.json")));
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumBoundingBoxLifecycle,"Xovium.Sensors.BoundingBoxLifecycleProfiles",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumBoundingBoxLifecycle::RunTest(const FString&)
{
    FinishBoxShaders();FBoxWorld W;auto C=BoxConfig();auto* Definition=LoadObject<USensorDefinition>(nullptr,TEXT("/XoviumSensors/DA_GenericBoundingBoxCamera.DA_GenericBoundingBoxCamera"));TestNotNull(TEXT("Compiled Blueprint and definition"),Definition);W.M->AddSensor(Definition?Definition->SensorClass.Get():UBoundingBoxSensorComponent::StaticClass(),C);W.Pump();auto* S=W.M->GetSensor(C.SensorId);if(!TestNotNull(TEXT("Managed box camera"),S))return false;
    if(GUsingNullRHI){TestEqual(TEXT("Headless no fabricated detections"),S->GetNativeSensorStatus().SampleCount,int64(0));TestTrue(TEXT("Headless explicit capture diagnostic"),S->GetNativeSensorStatus().Diagnostic.Contains(TEXT("headless")));}
    else
    {
        TestTrue(TEXT("Empty scene gives valid empty detection frame"),S->GetNativeSensorStatus().LastBoundingBox.Validate()&&S->GetNativeSensorStatus().LastBoundingBox.Boxes.IsEmpty());const auto Count=S->GetNativeSensorStatus().SampleCount;W.M->EnableSensor(C.SensorId,false);W.Pump();TestEqual(TEXT("Disable cancels pending readback"),S->GetNativeSensorStatus().SampleCount,Count);W.M->EnableSensor(C.SensorId,true);W.Pump();TestTrue(TEXT("Reenable resumes"),S->GetNativeSensorStatus().SampleCount>Count);
    }
    auto Bad=C;Bad.BoundingBox.Classes={255};TestFalse(TEXT("Invalid class filter rejects atomically"),W.M->ConfigureSensor(C.SensorId,Bad));Bad=C;Bad.Camera.NoiseStdDev=.1;TestFalse(TEXT("Unsupported image noise rejects"),W.M->ConfigureSensor(C.SensorId,Bad));Bad=C;Bad.UpdateRateHz=61;TestFalse(TEXT("Render rate limit enforced"),W.M->ConfigureSensor(C.SensorId,Bad));
    C.BoundingBox.Mode=ESensorBoundingBoxMode::Full2D;C.BoundingBox.Classes={0,1,42};C.BoundingBox.MinimumVisiblePixels=3;C.BoundingBox.bPublishImage=C.BoundingBox.bDrawBoxes=false;C.UpdateRateHz=19;C.ImageWidth=48;C.PositionFluM=FVector(.1,.2,.3);TestTrue(TEXT("Runtime configuration queues"),W.M->ConfigureSensor(C.SensorId,C));W.Pump();if(!GUsingNullRHI)TestTrue(TEXT("Detection-only configuration rebuilds extent and cancels image"),S->GetNativeSensorStatus().LastBoundingBox.Width==48&&S->GetNativeSensorStatus().LastBoundingBox.Rgb8.IsEmpty());
    W.M->SetProfileIdentity(TEXT("boxes-")+FGuid::NewGuid().ToString(),0);TestTrue(TEXT("Complete profile saves"),W.M->SaveSensorConfiguration());TestTrue(TEXT("Profile validates before replacing"),W.M->LoadSensorConfiguration());W.Pump();S=W.M->GetSensor(C.SensorId);TestTrue(TEXT("Profile preserves all box settings, class and mount"),S->Configuration.BoundingBox.Mode==C.BoundingBox.Mode&&S->Configuration.BoundingBox.Classes==C.BoundingBox.Classes&&S->Configuration.BoundingBox.MinimumVisiblePixels==3&&!S->Configuration.BoundingBox.bPublishImage&&S->Configuration.PositionFluM==C.PositionFluM);IFileManager::Get().Delete(*W.M->GetProfilePath());
    if(!GUsingNullRHI){int32 Calls=0;const auto H=W.Bus->OnNativeBoundingBoxMeasurement.AddLambda([&](const auto& M){++Calls;W.M->RemoveSensor(M.SensorId);});W.Pump(40);TestEqual(TEXT("Removal in callback cancels recapture/publication"),Calls,1);TestNull(TEXT("Removed sensor destroyed at boundary"),W.M->GetSensor(C.SensorId));W.Bus->OnNativeBoundingBoxMeasurement.Remove(H);}return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumBoundingBoxSnapshot,"Xovium.Sensors.BoundingBoxCaptureSnapshot",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumBoundingBoxSnapshot::RunTest(const FString&)
{
    if(GUsingNullRHI){AddInfo(TEXT("Capture-time geometry test requires rendered invocation."));return true;}FinishBoxShaders();FBoxWorld W;auto* A=W.W->SpawnActor<AActor>();auto* Mesh=NewObject<UProceduralMeshComponent>(A);A->SetRootComponent(Mesh);A->AddInstanceComponent(Mesh);TArray<FVector> V,N;TArray<int32> I;TArray<FVector2D> U;TArray<FProcMeshTangent> T;UKismetProceduralMeshLibrary::GenerateBoxMesh(FVector(50),V,I,N,U,T);Mesh->CreateMeshSection(0,V,I,N,U,TArray<FColor>(),T,false);Mesh->RegisterComponent();Mesh->SetWorldLocation(FVector(400,0,0));FSensorLabelConfiguration Label;Label.ObjectKey=TEXT("moving-mesh");Label.ClassId=42;W.Bus->SetVisualLabel(A,Label);
    auto C=BoxConfig();C.BoundingBox.Mode=ESensorBoundingBoxMode::Oriented3D;W.M->AddSensor(UBoundingBoxSensorComponent::StaticClass(),C);W.Step();
    Mesh->SetWorldLocation(FVector(600,0,0));for(auto& P:V)P*=2;Mesh->UpdateMeshSection(0,V,N,U,TArray<FColor>(),T);W.Pump(9);auto* S=W.M->GetSensor(C.SensorId);const auto Old=S->GetNativeSensorStatus().LastBoundingBox;
    TestTrue(TEXT("Pending capture retains original transform and procedural vertices"),Old.Boxes.Num()==1&&Old.Boxes[0].CenterFrdM.Equals(FVector(4,0,0),.0001)&&Old.Boxes[0].SizeM.Equals(FVector(1),.0001));W.Pump(10);const auto New=S->GetNativeSensorStatus().LastBoundingBox;TestTrue(TEXT("Next capture sees edited transform and mesh"),New.Boxes.Num()==1&&New.Boxes[0].CenterFrdM.Equals(FVector(6,0,0),.0001)&&New.Boxes[0].SizeM.Equals(FVector(2),.0001)&&New.TimeUs>Old.TimeUs);
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumBoundingBoxMultiVehicle,"Xovium.Sensors.BoundingBoxMultiVehicleGpu",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumBoundingBoxMultiVehicle::RunTest(const FString&)
{
    if(GUsingNullRHI){AddInfo(TEXT("Multi-vehicle throughput test requires rendered invocation."));return true;}FinishBoxShaders();FBoxWorld W;
    for(int32 I=0;I<257;++I){auto* A=W.W->SpawnActor<AActor>();auto* Mesh=NewObject<UStaticMeshComponent>(A);A->SetRootComponent(Mesh);A->AddInstanceComponent(Mesh);Mesh->SetStaticMesh(LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube.Cube")));Mesh->RegisterComponent();Mesh->SetWorldLocation(I==256?FVector(400,0,0):FVector(-1000-I*100,0,0));FSensorLabelConfiguration Label;Label.ObjectKey=FString::Printf(TEXT("object-%03d"),I);Label.ClassId=42;Label.InstanceId=I+1;W.Bus->SetVisualLabel(A,Label);}
    TArray<USensorManagerComponent*> Managers{W.M};for(int32 I=1;I<4;++I){auto* A=W.W->SpawnActor<AActor>();auto* Root=NewObject<USceneComponent>(A);A->SetRootComponent(Root);Root->RegisterComponent();auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();Managers.Add(M);}
    auto C=BoxConfig();C.SensorId=TEXT("same-model-id");C.BoundingBox.Mode=ESensorBoundingBoxMode::Full2D;C.ImageWidth=256;C.ImageHeight=192;for(auto* M:Managers)M->AddSensor(UBoundingBoxSensorComponent::StaticClass(),C);
    int64 Frames=0,Bytes=0,MaxLatency=0,Skipped=0;TSet<FGuid> Vehicles;TMap<FGuid,int64> LastTimes;bool BoxesCorrect=true,TimesCorrect=true;
    const auto H=W.Bus->OnNativeBoundingBoxMeasurement.AddLambda([&](const FBoundingBoxMeasurement& M){++Frames;Bytes+=M.Rgb8.Num();Vehicles.Add(M.VehicleId);MaxLatency=FMath::Max(MaxLatency,M.DeliveryTimeUs-M.TimeUs);Skipped=FMath::Max(Skipped,M.SkippedCaptures);BoxesCorrect&=M.Boxes.Num()==1&&M.Boxes[0].Object.ClassId==42&&M.Boxes[0].Object.InstanceId==257&&M.bHasOverlay;if(const auto* Time=LastTimes.Find(M.VehicleId))TimesCorrect&=M.TimeUs-*Time==32000||M.TimeUs-*Time==36000;LastTimes.Add(M.VehicleId,M.TimeUs);});
    const double Start=FPlatformTime::Seconds();for(int32 I=0;I<250;++I){W.Step();FSensorPhysicsState State;State.TimeUs=W.Time;for(int32 J=1;J<Managers.Num();++J)Managers[J]->SubmitPhysicsState(State);}const double Elapsed=FPlatformTime::Seconds()-Start;
    TestEqual(TEXT("Same model sensor ID routes to four distinct vehicle IDs"),Vehicles.Num(),4);TestEqual(TEXT("30 Hz bounded output on all vehicles"),Frames,int64(116));TestTrue(TEXT("Two stencil planes preserve visible primitive and stable instance"),BoxesCorrect);TestTrue(TEXT("Capture times retain fresh-state quantization"),TimesCorrect);TestEqual(TEXT("Test-driven GPU completion skips no captures"),Skipped,int64(0));
    auto J=MakeShared<FJsonObject>();J->SetNumberField(TEXT("vehicles"),4);J->SetNumberField(TEXT("labeled_objects"),257);J->SetNumberField(TEXT("stencil_passes"),2);J->SetNumberField(TEXT("rgb_passes"),1);J->SetNumberField(TEXT("width"),256);J->SetNumberField(TEXT("height"),192);J->SetNumberField(TEXT("frames"),Frames);J->SetNumberField(TEXT("rgb_bytes"),Bytes);J->SetNumberField(TEXT("elapsed_seconds"),Elapsed);J->SetNumberField(TEXT("max_delivery_latency_us"),MaxLatency);J->SetNumberField(TEXT("skipped_captures"),Skipped);FString Output;FJsonSerializer::Serialize(J,TJsonWriterFactory<>::Create(&Output));FFileHelper::SaveStringToFile(Output,*FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("BoundingBoxBenchmark.json")));W.Bus->OnNativeBoundingBoxMeasurement.Remove(H);return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumBoxInstancedGeometry,"Xovium.Sensors.BoundingBoxInstancedGeometry",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumBoxInstancedGeometry::RunTest(const FString&)
{
    if(GUsingNullRHI){AddInfo(TEXT("Instance geometry requires rendered invocation."));return true;}FinishBoxShaders();
    for(bool Hierarchical:{false,true})
    {
        FBoxWorld W;auto* A=W.W->SpawnActor<AActor>();auto* Mesh=Hierarchical?static_cast<UInstancedStaticMeshComponent*>(NewObject<UHierarchicalInstancedStaticMeshComponent>(A)):NewObject<UInstancedStaticMeshComponent>(A);
        A->SetRootComponent(Mesh);A->AddInstanceComponent(Mesh);Mesh->SetMobility(EComponentMobility::Movable);Mesh->SetStaticMesh(LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube.Cube")));Mesh->RegisterComponent();Mesh->SetWorldLocation(FVector(400,0,0));
        Mesh->AddInstance(FTransform(FVector(0,-100,0)));Mesh->AddInstance(FTransform(FVector(0,100,0)));
        if(Hierarchical)Cast<UHierarchicalInstancedStaticMeshComponent>(Mesh)->BuildTreeIfOutdated(false,true);
        FSensorLabelConfiguration Label;Label.ObjectKey=TEXT("instances");Label.ClassId=42;W.Bus->SetVisualLabel(A,Label);
        auto C=BoxConfig();C.BoundingBox.Mode=ESensorBoundingBoxMode::Oriented3D;W.M->AddSensor(UBoundingBoxSensorComponent::StaticClass(),C);W.Step();
        Mesh->UpdateInstanceTransform(1,FTransform(FVector(0,200,0)),false,true,true);
        if(Hierarchical)Cast<UHierarchicalInstancedStaticMeshComponent>(Mesh)->BuildTreeIfOutdated(false,true);
        W.Pump(9);auto* Sensor=W.M->GetSensor(C.SensorId);auto M=Sensor->GetNativeSensorStatus().LastBoundingBox;
        TestTrue(TEXT("Instance capture retains both original transforms: ")+Sensor->GetNativeSensorStatus().Diagnostic,M.Boxes.Num()==1&&M.Boxes[0].CenterFrdM.Equals(FVector(4,0,0),.0001)&&M.Boxes[0].SizeM.Equals(FVector(1,3,1),.0001));
        W.Pump(10);M=Sensor->GetNativeSensorStatus().LastBoundingBox;TestTrue(TEXT("Next capture sees instance edit"),M.Boxes.Num()==1&&M.Boxes[0].CenterFrdM.Equals(FVector(4,.5,0),.0001)&&M.Boxes[0].SizeM.Equals(FVector(1,4,1),.0001));
        C.BoundingBox.Mode=ESensorBoundingBoxMode::Full2D;W.M->ConfigureSensor(C.SensorId,C);W.Pump();M=Sensor->GetNativeSensorStatus().LastBoundingBox;
        const auto K=M.Calibration.Effective;const FVector2D Lo(K.Cx-K.Fx*1.5/3.5,K.Cy-K.Fy*.5/3.5),Hi(FMath::Min(63.,K.Cx+K.Fx*2.5/3.5),K.Cy+K.Fy*.5/3.5);
        TestTrue(TEXT("Full projection includes every compound instance"),M.Boxes.Num()==1&&M.Boxes[0].MinPixel.Equals(Lo,.0001)&&M.Boxes[0].MaxPixel.Equals(Hi,.0001));
        Mesh->RemoveInstance(1);if(Hierarchical)Cast<UHierarchicalInstancedStaticMeshComponent>(Mesh)->BuildTreeIfOutdated(false,true);C.BoundingBox.Mode=ESensorBoundingBoxMode::Oriented3D;W.M->ConfigureSensor(C.SensorId,C);W.Pump();M=Sensor->GetNativeSensorStatus().LastBoundingBox;
        TestTrue(TEXT("Removing an instance changes the next box"),M.Boxes.Num()==1&&M.Boxes[0].CenterFrdM.Equals(FVector(4,-1,0),.0001)&&M.Boxes[0].SizeM.Equals(FVector(1),.0001));
        Mesh->ClearInstances();if(Hierarchical)Cast<UHierarchicalInstancedStaticMeshComponent>(Mesh)->BuildTreeIfOutdated(false,true);W.Pump();TestTrue(TEXT("Empty instance collection publishes valid empty frame"),Sensor->GetNativeSensorStatus().LastBoundingBox.Validate()&&Sensor->GetNativeSensorStatus().LastBoundingBox.Boxes.IsEmpty());
    }
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumBoxSkinnedGeometry,"Xovium.Sensors.BoundingBoxSkinnedGeometry",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumBoxSkinnedGeometry::RunTest(const FString&)
{
    if(GUsingNullRHI){AddInfo(TEXT("Skinned geometry requires rendered invocation."));return true;}FinishBoxShaders();FBoxWorld W;
    auto* Asset=LoadObject<USkeletalMesh>(nullptr,TEXT("/Engine/EngineMeshes/SkeletalCube.SkeletalCube"));if(!TestNotNull(TEXT("Engine-owned skeletal cube fixture"),Asset))return false;
    auto* A=W.W->SpawnActor<AActor>();auto* Mesh=NewObject<UPoseableMeshComponent>(A);A->SetRootComponent(Mesh);A->AddInstanceComponent(Mesh);Mesh->SetSkinnedAssetAndUpdate(Asset);Mesh->RegisterComponent();Mesh->SetWorldLocation(FVector(400,0,0));Mesh->RefreshBoneTransforms();
    const FName Bone=Asset->GetRefSkeleton().GetBoneName(0);const auto Initial=Mesh->GetBoneTransformByName(Bone,EBoneSpaces::ComponentSpace);auto Pose=Initial;Pose.AddToTranslation(FVector(0,100,0));Mesh->SetBoneTransformByName(Bone,Pose,EBoneSpaces::ComponentSpace);Mesh->RefreshBoneTransforms();
    FSensorLabelConfiguration Label;Label.ObjectKey=TEXT("skinned");Label.ClassId=42;W.Bus->SetVisualLabel(A,Label);auto C=BoxConfig();C.BoundingBox.Mode=ESensorBoundingBoxMode::Oriented3D;W.M->AddSensor(UBoundingBoxSensorComponent::StaticClass(),C);W.Step();
    Pose.AddToTranslation(FVector(0,100,0));Mesh->SetBoneTransformByName(Bone,Pose,EBoneSpaces::ComponentSpace);Mesh->RefreshBoneTransforms();W.Pump(9);auto* Sensor=W.M->GetSensor(C.SensorId);auto M=Sensor->GetNativeSensorStatus().LastBoundingBox;
    const FVector Size=Asset->GetImportedBounds().BoxExtent*.02,BaseCenter=XoviumSensors::UnrealToNed(Asset->GetImportedBounds().Origin+FVector(400,0,0));
    TestTrue(TEXT("Capture preserves completed bone pose before readback: ")+Sensor->GetNativeSensorStatus().Diagnostic,M.Boxes.Num()==1&&M.Boxes[0].CenterFrdM.Equals(BaseCenter+FVector(0,1,0),.0001)&&M.Boxes[0].SizeM.Equals(Size,.0001));
    W.Pump(10);M=Sensor->GetNativeSensorStatus().LastBoundingBox;TestTrue(TEXT("Next frame follows animated bone translation"),M.Boxes.Num()==1&&M.Boxes[0].CenterFrdM.Equals(BaseCenter+FVector(0,2,0),.0001)&&M.Boxes[0].SizeM.Equals(Size,.0001));
    C.BoundingBox.Mode=ESensorBoundingBoxMode::Full2D;W.M->ConfigureSensor(C.SensorId,C);W.Pump();M=Sensor->GetNativeSensorStatus().LastBoundingBox;TestTrue(TEXT("Bone-skinned full projection publishes"),M.Validate()&&M.Boxes.Num()==1&&M.Boxes[0].MinPixel.X>32);
    Mesh->ShowMaterialSection(0,0,false,0);W.Pump();TestTrue(TEXT("Hidden skinned section disappears"),Sensor->GetNativeSensorStatus().LastBoundingBox.Boxes.IsEmpty());return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumBoxGeometryReference,"Xovium.Sensors.BoundingBoxGeometryGazeboReference",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumBoxGeometryReference::RunTest(const FString&)
{
    FString Text;TSharedPtr<FJsonObject> Root;FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/gazebo-box-geometry-reference.json")));FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),Root);
    if(!TestTrue(TEXT("Actual compound geometry fixture exists"),Root.IsValid()))return false;TestEqual(TEXT("Three source modes and six geometry scenes"),Root->GetArrayField(TEXT("cases")).Num(),18);
    if(GUsingNullRHI){AddInfo(TEXT("Compound source comparison requires rendered invocation."));return true;}FinishBoxShaders();int32 Frames=0;double MaxPixelError=0,MaxCornerError=0;
    for(const auto& Entry:Root->GetArrayField(TEXT("cases")))
    {
        const auto J=Entry->AsObject();const auto Mode=J->GetStringField(TEXT("mode")),Type=J->GetStringField(TEXT("type"));FBoxWorld W;auto C=BoxConfig();C.BoundingBox.Mode=Type==TEXT("3d")?ESensorBoundingBoxMode::Oriented3D:Type==TEXT("full_2d")?ESensorBoundingBoxMode::Full2D:ESensorBoundingBoxMode::Visible2D;
        auto* A=W.W->SpawnActor<AActor>();UMeshComponent* Component=nullptr;FVector BoneScale=FVector::OneVector,BoneOrigin=FVector::ZeroVector;
        if(Mode==TEXT("bone_shift"))
        {
            auto* Mesh=NewObject<UPoseableMeshComponent>(A);auto* Asset=LoadObject<USkeletalMesh>(nullptr,TEXT("/Engine/EngineMeshes/SkeletalCube.SkeletalCube"));Mesh->SetSkinnedAssetAndUpdate(Asset);Component=Mesh;A->SetRootComponent(Mesh);A->AddInstanceComponent(Mesh);Mesh->RegisterComponent();Mesh->RefreshBoneTransforms();
            BoneScale=FVector(50)/Asset->GetImportedBounds().BoxExtent;BoneOrigin=Asset->GetImportedBounds().Origin;const auto Bone=Asset->GetRefSkeleton().GetBoneName(0);auto Pose=Mesh->GetBoneTransformByName(Bone,EBoneSpaces::ComponentSpace);Pose.AddToTranslation(FVector(0,-100,0)/BoneScale);Mesh->SetBoneTransformByName(Bone,Pose,EBoneSpaces::ComponentSpace);Mesh->RefreshBoneTransforms();
        }
        else
        {
            auto* Mesh=NewObject<UInstancedStaticMeshComponent>(A);Component=Mesh;A->SetRootComponent(Mesh);A->AddInstanceComponent(Mesh);Mesh->SetStaticMesh(LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube.Cube")));Mesh->RegisterComponent();
            for(const auto& I:J->GetArrayField(TEXT("instances"))){auto V=I->AsObject();const auto& Pose=V->GetArrayField(TEXT("pose_flu"));FSimSensorConfiguration Mount;Mount.PositionFluM=Vec(Pose);Mount.RotationFluRad=Vec(Pose,3);auto T=XoviumSensors::MountToUnreal(Mount);T.SetScale3D(Vec(V->GetArrayField(TEXT("scale"))));Mesh->AddInstance(T);}
        }
        W.Actors.Add(TEXT("compound"),A);W.Parts.Add(TEXT("compound"),Component);W.M->AddSensor(UBoundingBoxSensorComponent::StaticClass(),C);
        for(const auto& Frame:J->GetArrayField(TEXT("frames")))
        {
            auto F=Frame->AsObject();W.SetObjects(F->GetArrayField(TEXT("objects")));if(Mode==TEXT("bone_shift")){auto T=Component->GetComponentTransform();T.SetScale3D(BoneScale);T.AddToTranslation(-T.TransformVector(BoneOrigin));Component->SetWorldTransform(T);}W.M->ConfigureSensor(C.SensorId,C);W.Pump();auto* S=W.M->GetSensor(C.SensorId);const auto M=S->GetNativeSensorStatus().LastBoundingBox;const auto Name=Type+TEXT("/")+Mode;
            if(!TestTrue(Name+TEXT(" valid complete frame: ")+S->GetNativeSensorStatus().Diagnostic,M.Validate()&&M.Rgb8.Num()==64*48*3))continue;
            ++Frames;const auto& Expected=F->GetArrayField(TEXT("boxes"));TestEqual(Name+TEXT(" source object count"),M.Boxes.Num(),Expected.Num());
            for(const auto& Item:Expected)
            {
                auto B=Item->AsObject();const auto* Actual=M.Boxes.FindByPredicate([&](const auto& V){return V.Object.ClassId==B->GetIntegerField(TEXT("label"));});if(!TestNotNull(Name+TEXT(" source class"),Actual))continue;
                if(C.BoundingBox.Mode==ESensorBoundingBoxMode::Oriented3D)
                {
                    const auto Center=XoviumSensors::OgreViewToFrd(Vec(B->GetArrayField(TEXT("center_ogre")))),Size=Vec(B->GetArrayField(TEXT("size")));const auto& Q=B->GetArrayField(TEXT("quaternion_wxyz"));const auto Rotation=XoviumSensors::OgreBoxRotationToFrd(FQuat(Q[1]->AsNumber(),Q[2]->AsNumber(),Q[3]->AsNumber(),Q[0]->AsNumber()));
                    double Worst=0;for(int32 I=0;I<8;++I){const auto P=Actual->CenterFrdM+Actual->BoxToSensorFrd.RotateVector(Actual->SizeM*FVector(I&1?.5:-.5,I&2?.5:-.5,I&4?.5:-.5));double Best=1.e30;for(int32 T=0;T<8;++T){const auto R=Center+Rotation.RotateVector(Size*FVector(T&1?.5:-.5,T&2?.5:-.5,T&4?.5:-.5));Best=FMath::Min(Best,FVector::Distance(P,R));}Worst=FMath::Max(Worst,Best);}MaxCornerError=FMath::Max(MaxCornerError,Worst);TestTrue(Name+TEXT(" actual source physical corners; error=")+FString::SanitizeFloat(Worst)+TEXT(" native center ")+Actual->CenterFrdM.ToString()+TEXT(" size ")+Actual->SizeM.ToString(),Worst<.0002);
                }
                else
                {
                    const auto& Lo=B->GetArrayField(TEXT("min"));const auto& Hi=B->GetArrayField(TEXT("max"));const auto D0=(Actual->MinPixel-FVector2D(Lo[0]->AsNumber(),Lo[1]->AsNumber())).GetAbs(),D1=(Actual->MaxPixel-FVector2D(Hi[0]->AsNumber(),Hi[1]->AsNumber())).GetAbs();const double Error=FMath::Max(FMath::Max(D0.X,D0.Y),FMath::Max(D1.X,D1.Y));MaxPixelError=FMath::Max(MaxPixelError,Error);
                    TestTrue(Name+TEXT(" source projected bounds; error=")+FString::SanitizeFloat(Error),Error<.0001);
                }
            }
        }
    }
    TestEqual(TEXT("All actual source frames compared"),Frames,54);auto R=MakeShared<FJsonObject>();R->SetNumberField(TEXT("frames"),Frames);R->SetNumberField(TEXT("maximum_pixel_error"),MaxPixelError);R->SetNumberField(TEXT("maximum_corner_error_m"),MaxCornerError);R->SetStringField(TEXT("bone_scope"),TEXT("Native bone-skinned unit cube against source equivalent baked final surface; not a claim of source skeletal animation equivalence."));FString Output;FJsonSerializer::Serialize(R,TJsonWriterFactory<>::Create(&Output));FFileHelper::SaveStringToFile(Output,*FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("BoundingBoxGeometryComparison.json")));return true;
}

#endif
