#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "SegmentationSensorComponent.h"
#include "SensorManagerComponent.h"
#include "SensorWorldSubsystem.h"
#include "SensorDefinition.h"
#include "Engine/World.h"
#include "Engine/Engine.h"
#include "Engine/StaticMesh.h"
#include "Components/StaticMeshComponent.h"
#include "GameFramework/Actor.h"
#include "Materials/Material.h"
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
TSharedPtr<FJsonObject> SegmentationReference()
{
    FString Text;TSharedPtr<FJsonObject> Root;FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/gazebo-segmentation-reference.json")));FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),Root);return Root;
}
void FinishSegmentationShaders()
{
#if WITH_EDITOR
    if(!GUsingNullRHI)if(auto* M=LoadObject<UMaterial>(nullptr,TEXT("/XoviumSensors/M_SensorSegmentationStencil.M_SensorSegmentationStencil"))){M->ForceRecompileForRendering();M->GetMaterialResource(GMaxRHIFeatureLevel)->FinishCompilation();FlushRenderingCommands();}
#endif
}
FSimSensorConfiguration SegmentationConfig()
{
    auto C=XoviumSensors::Defaults(ESimSensorKind::SegmentationCamera);C.SensorId=TEXT("segmentation");C.ImageWidth=32;C.ImageHeight=24;C.MinRangeM=.1;C.MaxRangeM=20;C.HorizontalFovRad=UE_DOUBLE_PI/3;C.Segmentation.BackgroundColorSrgb=FVector(.1,.2,.3);return C;
}
struct FSegmentationWorld
{
    UWorld* W;USensorManagerComponent* M;USensorWorldSubsystem* Bus;int64 Time=3996000;
    FSegmentationWorld(){const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);GEngine->CreateNewWorldContext(EWorldType::Game).SetCurrentWorld(W);auto* A=W->SpawnActor<AActor>();auto* R=NewObject<USceneComponent>(A);A->SetRootComponent(R);R->RegisterComponent();M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();Bus=W->GetSubsystem<USensorWorldSubsystem>();}
    UStaticMeshComponent* Box(FVector Position,int32 Class,int32 Instance,const FString& Key)
    {
        auto* A=W->SpawnActor<AActor>();auto* C=NewObject<UStaticMeshComponent>(A);A->SetRootComponent(C);A->AddInstanceComponent(C);C->RegisterComponent();C->SetStaticMesh(LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube.Cube")));C->SetWorldLocation(Position);
        if(Class>=0){FSensorLabelConfiguration Label;Label.ObjectKey=Key;Label.ClassId=Class;Label.InstanceId=Instance;Bus->SetVisualLabel(A,Label);}return C;
    }
    void Step(bool Gpu=true){W->SendAllEndOfFrameUpdates();if(Gpu&&!GUsingNullRHI){ENQUEUE_RENDER_COMMAND(SegmentationWait)([](FRHICommandListImmediate& R){R.SubmitAndBlockUntilGPUIdle();});FlushRenderingCommands();}FSensorPhysicsState S;S.TimeUs=(Time+=4000);M->SubmitPhysicsState(S);}
    void Pump(int32 N=20){for(int32 I=0;I<N;++I)Step();}
    ~FSegmentationWorld(){GEngine->DestroyWorldContext(W);W->DestroyWorld(false);FlushRenderingCommands();}
};
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumSegmentationEncoding,"Xovium.Sensors.SegmentationGazeboEncoding",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumSegmentationEncoding::RunTest(const FString&)
{
    const auto Root=SegmentationReference();if(!TestTrue(TEXT("Actual Gazebo segmentation transport reference"),Root.IsValid()))return false;
    for(const auto& Entry:Root->GetArrayField(TEXT("cases")))
    {
        const auto J=Entry->AsObject();const auto Mode=J->GetStringField(TEXT("mode"));const bool Panoptic=Mode.StartsWith(TEXT("panoptic"));auto* S=NewObject<USegmentationSensorComponent>();S->Configuration=SegmentationConfig();auto& C=S->Configuration;C.Segmentation.Mode=Panoptic?ESensorSegmentationMode::Panoptic:ESensorSegmentationMode::Semantic;if(Mode==TEXT("semantic_background"))C.Segmentation.BackgroundLabel=23;
        for(const auto& Value:J->GetArrayField(TEXT("frames")))
        {
            const auto Frame=Value->AsObject();const auto& Labels=Frame->GetArrayField(TEXT("labels"));const auto& Colors=Frame->GetArrayField(TEXT("colors"));TArray<int32> Tokens;TArray<FSensorObjectIdentity> Objects;TMap<uint32,int32> IdToToken;
            for(int32 I=0;I<768;++I)
            {
                const int32 Class=Labels[I*3+2]->AsNumber(),Instance=Panoptic?int32(Labels[I*3]->AsNumber())+256*int32(Labels[I*3+1]->AsNumber()):1;const uint32 Id=(Class<<16)|Instance;
                if((Panoptic&&Instance==0)||(!Panoptic&&Class==C.Segmentation.BackgroundLabel)){Tokens.Add(0);continue;}
                if(!IdToToken.Contains(Id)){FSensorObjectIdentity O;O.ObjectKey=FString::FromInt(Id);O.ClassId=Class;O.InstanceId=Instance;O.CaptureToken=0x10000+Objects.Num()+1;IdToToken.Add(Id,O.CaptureToken);Objects.Add(O);}Tokens.Add(IdToToken[Id]);
            }
            FSegmentationMeasurement M;TestTrue(TEXT("Blueprint mask builder accepts complete registry tokens"),S->BuildSegmentationFrame(Tokens,Objects,int64(Frame->GetNumberField(TEXT("stamp_ns")))/1000,M));if(M.LabelsRgb8.Num()!=2304)return false;
            bool LabelsMatch=true,ColorsMatch=true;for(int32 I=0;I<2304;++I){LabelsMatch&=M.LabelsRgb8[I]==int32(Labels[I]->AsNumber());ColorsMatch&=M.ColoredRgb8[I]==int32(Colors[I]->AsNumber());}
            TestTrue(Mode+TEXT(" exact actual-source RGB8 labels"),LabelsMatch);TestTrue(Mode+TEXT(" exact pinned GNU palette and background"),ColorsMatch);TestTrue(TEXT("Typed frame validates"),M.Validate());TestEqual(TEXT("Actual source labels/colors timestamp pairing"),Frame->GetNumberField(TEXT("stamp_ns")),Frame->GetNumberField(TEXT("color_stamp_ns")));
        }
    }
    auto* S=NewObject<USegmentationSensorComponent>();S->Configuration=SegmentationConfig();TArray<int32> Tokens;Tokens.Init(0,768);FSegmentationMeasurement M;TestTrue(TEXT("All-background frame valid"),S->BuildSegmentationFrame(Tokens,{},4000,M));Tokens[0]=42;TestFalse(TEXT("Unknown object token never becomes a fabricated label"),S->BuildSegmentationFrame(Tokens,{},4000,M));Tokens[0]=0;S->BuildSegmentationFrame(Tokens,{},4000,M);M.LabelsRgb8.Pop();TestFalse(TEXT("Truncated mask rejects"),M.Validate());int32 Class,Instance;TestFalse(TEXT("Truncated mask read is bounds safe"),M.ReadLabel(0,0,Class,Instance));TestFalse(TEXT("Unscheduled publication rejects"),S->PublishSegmentationMeasurement(M));return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumSegmentationGpuReference,"Xovium.Sensors.SegmentationGazeboRenderedMasks",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumSegmentationGpuReference::RunTest(const FString&)
{
    if(GUsingNullRHI){AddInfo(TEXT("Segmentation geometry comparison requires rendered invocation."));return true;}FinishSegmentationShaders();const auto Root=SegmentationReference();if(!Root)return false;
    for(const auto& Entry:Root->GetArrayField(TEXT("cases")))
    {
        const auto J=Entry->AsObject();const FString Mode=J->GetStringField(TEXT("mode"));
        FSegmentationWorld W;auto C=SegmentationConfig();C.Segmentation.Mode=Mode.StartsWith(TEXT("panoptic"))?ESensorSegmentationMode::Panoptic:ESensorSegmentationMode::Semantic;
        auto* Left=W.Box(FVector(500,-120,0),Mode==TEXT("semantic_limits")?0:10,Mode==TEXT("panoptic_multilink_named")?1:2,TEXT("left"));auto* Middle=W.Box(FVector(500,0,0),Mode==TEXT("semantic_unlabeled")?-1:Mode==TEXT("semantic_limits")?255:7,1,TEXT("middle"));auto* Right=W.Box(FVector(500,120,0),Mode==TEXT("semantic_limits")?254:10,Mode==TEXT("panoptic_multilink_named")?2:1,TEXT("right"));auto* Hidden=W.Box(FVector(700,0,0),9,1,TEXT("hidden"));
        if(Mode==TEXT("panoptic_multilink_named"))
        {
            auto* Part=NewObject<UStaticMeshComponent>(Left->GetOwner());Left->GetOwner()->AddInstanceComponent(Part);Part->RegisterComponent();Part->SetStaticMesh(Left->GetStaticMesh());Part->SetWorldLocation(Right->GetComponentLocation());Right->SetVisibility(false);W.Bus->RemoveVisualLabel(TEXT("right"));FSensorLabelConfiguration Label;Label.ObjectKey=TEXT("left");Label.ClassId=10;Label.InstanceId=1;W.Bus->SetVisualLabel(Left->GetOwner(),Label);
        }
        if(Mode==TEXT("semantic_near"))Middle->SetWorldLocation(FVector(55,0,0));if(Mode==TEXT("semantic_far")){Left->SetWorldLocation(FVector(2500,-120,0));Middle->SetWorldLocation(FVector(2500,0,0));Right->SetWorldLocation(FVector(2500,120,0));Hidden->SetWorldLocation(FVector(3000,0,0));}
        if(Mode==TEXT("semantic_transparent")){auto* Material=NewObject<UMaterial>(Middle);Material->BlendMode=BLEND_Translucent;Middle->SetMaterial(0,Material);}
        if(Mode==TEXT("semantic_background"))C.Segmentation.BackgroundLabel=23;
        if(Mode==TEXT("semantic_intrinsics")){C.Camera.bCustomIntrinsics=true;auto& K=C.Camera.Intrinsics;K.Fx=40;K.Fy=35;K.Cx=13;K.Cy=10;K.Skew=2;}
        if(Mode==TEXT("semantic_projection")){C.Camera.bCustomProjection=true;auto& K=C.Camera.Projection;K.Fx=39;K.Fy=34;K.Cx=12;K.Cy=11;}
        W.M->AddSensor(USegmentationSensorComponent::StaticClass(),C);W.Pump();auto* S=W.M->GetSensor(C.SensorId);
        for(int32 FrameIndex=0;FrameIndex<3;++FrameIndex)
        {
            if(FrameIndex>0)
            {
                if(Mode==TEXT("panoptic_motion"))Left->SetWorldLocation(FVector(500,FrameIndex==1?-10000:-120,0));
                if(Mode==TEXT("panoptic_remove"))Right->SetVisibility(FrameIndex!=1);
                // Discard in-flight pre-edit captures before taking the next scene snapshot.
                W.M->ConfigureSensor(C.SensorId,C);W.Pump();
            }
            const auto& M=S->GetNativeSensorStatus().LastSegmentation;const auto Expected=J->GetArrayField(TEXT("frames"))[FrameIndex]->AsObject();const auto& Pixels=Expected->GetArrayField(TEXT("labels"));
            if(!TestEqual(Mode+TEXT(" complete native mask; ")+S->GetNativeSensorStatus().Diagnostic,M.LabelsRgb8.Num(),2304))continue;
            int32 Wrong=0;for(int32 I=0;I<768;++I)if(M.LabelsRgb8[I*3+2]!=int32(Pixels[I*3+2]->AsNumber()))++Wrong;
            if(Mode==TEXT("semantic_intrinsics"))
            {
                // Pinned CameraSensorUtil builds +skew in an upward-Y projection,
                // giving the opposite image-space skew sign to standard K.
                // This scene is vertically symmetric around cy=10: reflecting
                // rows isolates that sign difference without changing geometry.
                TestEqual(TEXT("Captured upstream image-space skew sign deviation"),Wrong,16);
                int32 Corrected=0;for(int32 I=0;I<768;++I){const int32 Y=19-I/32;const int32 Class=Y>=0&&Y<24?Pixels[(Y*32+I%32)*3+2]->AsNumber():0;Corrected+=M.LabelsRgb8[I*3+2]!=Class;}TestEqual(TEXT("All class pixels agree after explicit upstream skew-sign correction"),Corrected,0);
            }
            else TestEqual(FString::Printf(TEXT("%s frame %d actual-source class pixels"),*Mode,FrameIndex),Wrong,0);
            if(C.Segmentation.Mode==ESensorSegmentationMode::Panoptic&&!(Mode==TEXT("panoptic_remove")&&FrameIndex==1))
            {bool Equal=true;for(int32 I=0;I<2304;++I)Equal&=M.LabelsRgb8[I]==int32(Pixels[I]->AsNumber());TestTrue(Mode+TEXT(" exact source instance IDs"),Equal);}
            TestTrue(TEXT("Native capture/delivery uses simulation boundaries"),M.TimeUs%4000==0&&M.DeliveryTimeUs>M.TimeUs);
        }
    }
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumSegmentationLifecycle,"Xovium.Sensors.SegmentationLifecycleProfiles",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumSegmentationLifecycle::RunTest(const FString&)
{
    FinishSegmentationShaders();FSegmentationWorld W;auto* Box=W.Box(FVector(500,0,0),42,513,TEXT("object"));Box->SetRenderCustomDepth(true);Box->SetCustomDepthStencilValue(183);auto C=SegmentationConfig();C.Segmentation.Mode=ESensorSegmentationMode::Panoptic;
    auto* Definition=LoadObject<USensorDefinition>(nullptr,TEXT("/XoviumSensors/DA_GenericSegmentationCamera.DA_GenericSegmentationCamera"));TestNotNull(TEXT("Compiled segmentation Blueprint and definition"),Definition);W.M->AddSensor(Definition?Definition->SensorClass.Get():USegmentationSensorComponent::StaticClass(),C);W.Pump();auto* S=W.M->GetSensor(C.SensorId);if(!TestNotNull(TEXT("Managed sensor created"),S))return false;
    if(GUsingNullRHI){TestEqual(TEXT("Headless no fabricated masks"),S->GetNativeSensorStatus().SampleCount,int64(0));TestTrue(TEXT("Headless explicit GPU diagnostic"),S->GetNativeSensorStatus().Diagnostic.Contains(TEXT("headless")));}
    else
    {
        auto M=S->GetNativeSensorStatus().LastSegmentation;int32 Class=0,Instance=0;TestTrue(TEXT("Live image readable"),M.ReadLabel(16,12,Class,Instance));TestTrue(TEXT("Full 16-bit instance output"),Class==42&&Instance==513);TestTrue(TEXT("Existing visual stencil restored"),Box->bRenderCustomDepth&&Box->CustomDepthStencilValue==183);TestFalse(TEXT("No individual sensor tick"),S->PrimaryComponentTick.bCanEverTick);
        const int64 Count=S->GetNativeSensorStatus().SampleCount;FSensorPhysicsState Same;Same.TimeUs=W.Time;W.M->SubmitPhysicsState(Same);TestEqual(TEXT("Pause does not duplicate image"),S->GetNativeSensorStatus().SampleCount,Count);
        W.M->EnableSensor(C.SensorId,false);W.Pump();TestEqual(TEXT("Disable cancels pending frame"),S->GetNativeSensorStatus().SampleCount,Count);W.M->EnableSensor(C.SensorId,true);W.Pump();TestTrue(TEXT("Reenable resumes capture"),S->GetNativeSensorStatus().SampleCount>Count);
        auto* Transparent=NewObject<UMaterial>(Box);Transparent->BlendMode=BLEND_Translucent;Box->SetMaterial(0,Transparent);W.M->ResetSensor(C.SensorId);W.Pump();TestTrue(TEXT("Transparent material is opaque only in the label capture"),S->GetNativeSensorStatus().LastSegmentation.ReadLabel(16,12,Class,Instance)&&Class==42&&Instance==513);TestTrue(TEXT("Original translucent material restored before returning"),Box->GetMaterial(0)==Transparent);auto* Foreground=W.Box(FVector(300,0,0),-1,0,TEXT("unlabeled-transparent"));Foreground->SetMaterial(0,Transparent);W.M->ResetSensor(C.SensorId);W.Pump();TestTrue(TEXT("Unlabeled transparent foreground occludes labeled geometry as in Gazebo"),S->GetNativeSensorStatus().LastSegmentation.ReadLabel(16,12,Class,Instance)&&Instance==0);TestTrue(TEXT("Unlabeled material also restored"),Foreground->GetMaterial(0)==Transparent);Foreground->SetVisibility(false);Box->SetMaterial(0,nullptr);
    }
    auto Bad=C;Bad.Segmentation.BackgroundLabel=256;TestFalse(TEXT("Invalid class rejects entire edit"),W.M->ConfigureSensor(C.SensorId,Bad));Bad=C;Bad.Camera.NoiseStdDev=.1;TestFalse(TEXT("Source does not apply image noise to IDs"),W.M->ConfigureSensor(C.SensorId,Bad));Bad=C;Bad.UpdateRateHz=61;TestFalse(TEXT("Rendering rate limit enforced"),W.M->ConfigureSensor(C.SensorId,Bad));Bad=C;Bad.Camera.bPublishPointCloud=true;TestFalse(TEXT("Unsupported cloud request diagnosed"),W.M->ConfigureSensor(C.SensorId,Bad));
    C.Segmentation.bPublishColoredMap=false;C.UpdateRateHz=19;C.ImageWidth=48;C.PositionFluM=FVector(.1,.2,.3);TestTrue(TEXT("Rate/extent/mount/output edit queued"),W.M->ConfigureSensor(C.SensorId,C));W.Pump();TestTrue(TEXT("Complete configuration applied"),S->Configuration.UpdateRateHz==19&&S->Configuration.ImageWidth==48&&!S->Configuration.Segmentation.bPublishColoredMap);if(!GUsingNullRHI)TestTrue(TEXT("New frame uses edited output extent"),S->GetNativeSensorStatus().LastSegmentation.LabelsRgb8.Num()==48*24*3&&S->GetNativeSensorStatus().LastSegmentation.ColoredRgb8.IsEmpty());
    W.M->SetProfileIdentity(TEXT("segmentation-")+FGuid::NewGuid().ToString(),0);TestTrue(TEXT("Profile writes complete sensor and class"),W.M->SaveSensorConfiguration());TestTrue(TEXT("Profile validates before replacement"),W.M->LoadSensorConfiguration());W.Pump();S=W.M->GetSensor(C.SensorId);TestTrue(TEXT("Profile preserves mode/output/mount/rate"),S->Configuration.Segmentation.Mode==C.Segmentation.Mode&&S->Configuration.PositionFluM==C.PositionFluM&&S->Configuration.UpdateRateHz==19&&!S->Configuration.Segmentation.bPublishColoredMap);IFileManager::Get().Delete(*W.M->GetProfilePath());
    if(!GUsingNullRHI){int32 Calls=0;const auto Handle=W.Bus->OnNativeSegmentationMeasurement.AddLambda([&](const auto& M){++Calls;W.M->RemoveSensor(M.SensorId);});W.Pump(40);TestEqual(TEXT("Removal in subscription prevents recapture/publication"),Calls,1);TestNull(TEXT("Removed component destroyed at boundary"),W.M->GetSensor(C.SensorId));W.Bus->OnNativeSegmentationMeasurement.Remove(Handle);}return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumSegmentationMultiVehicle,"Xovium.Sensors.SegmentationMultiVehicleGpu",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumSegmentationMultiVehicle::RunTest(const FString&)
{
    if(GUsingNullRHI){AddInfo(TEXT("Segmentation performance/multi-byte stencil test requires rendered invocation."));return true;}FinishSegmentationShaders();FSegmentationWorld W;
    for(int32 I=0;I<256;++I)W.Box(FVector(-1000-I*100,0,0),1,I+1,FString::Printf(TEXT("offscreen-%d"),I));W.Box(FVector(500,0,0),10,300,TEXT("visible"));
    TArray<USensorManagerComponent*> Managers{W.M};for(int32 I=1;I<4;++I){auto* A=W.W->SpawnActor<AActor>();auto* Root=NewObject<USceneComponent>(A);A->SetRootComponent(Root);Root->RegisterComponent();auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();Managers.Add(M);}
    auto C=SegmentationConfig();C.SensorId=TEXT("same-model-id");C.ImageWidth=256;C.ImageHeight=192;C.Segmentation.Mode=ESensorSegmentationMode::Panoptic;for(auto* M:Managers)M->AddSensor(USegmentationSensorComponent::StaticClass(),C);
    int64 Frames=0,Bytes=0,MaxLatency=0,Skipped=0;TSet<FGuid> Vehicles;TMap<FGuid,int64> LastTimes;bool LabelsCorrect=true,TimesCorrect=true;
    const auto H=W.Bus->OnNativeSegmentationMeasurement.AddLambda([&](const FSegmentationMeasurement& M){++Frames;Bytes+=M.LabelsRgb8.Num()+M.ColoredRgb8.Num();Vehicles.Add(M.VehicleId);MaxLatency=FMath::Max(MaxLatency,M.DeliveryTimeUs-M.TimeUs);Skipped=FMath::Max(Skipped,M.SkippedCaptures);int32 Class,Instance;LabelsCorrect&=M.ReadLabel(128,96,Class,Instance)&&Class==10&&Instance==300;if(const auto* Time=LastTimes.Find(M.VehicleId))TimesCorrect&=M.TimeUs-*Time==32000||M.TimeUs-*Time==36000;LastTimes.Add(M.VehicleId,M.TimeUs);});
    const double Start=FPlatformTime::Seconds();for(int32 I=0;I<250;++I){W.Step();FSensorPhysicsState State;State.TimeUs=W.Time;for(int32 J=1;J<Managers.Num();++J)Managers[J]->SubmitPhysicsState(State);}const double Elapsed=FPlatformTime::Seconds()-Start;
    TestEqual(TEXT("All vehicle routing identities stay distinct"),Vehicles.Num(),4);TestEqual(TEXT("30 Hz bounded async stream per vehicle"),Frames,int64(116));TestTrue(TEXT("Two stencil bytes preserve token 257 and instance 300"),LabelsCorrect);TestTrue(TEXT("30 Hz quantization remains at fresh physics boundaries"),TimesCorrect);TestEqual(TEXT("Test-driven GPU completion has no dropped captures"),Skipped,int64(0));
    auto J=MakeShared<FJsonObject>();J->SetNumberField(TEXT("vehicles"),4);J->SetNumberField(TEXT("labeled_objects"),257);J->SetNumberField(TEXT("stencil_passes"),2);J->SetNumberField(TEXT("width"),256);J->SetNumberField(TEXT("height"),192);J->SetNumberField(TEXT("frames"),Frames);J->SetNumberField(TEXT("bytes"),Bytes);J->SetNumberField(TEXT("elapsed_seconds"),Elapsed);J->SetNumberField(TEXT("max_delivery_latency_us"),MaxLatency);J->SetNumberField(TEXT("skipped_captures"),Skipped);FString Output;FJsonSerializer::Serialize(J,TJsonWriterFactory<>::Create(&Output));FFileHelper::SaveStringToFile(Output,*FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SegmentationBenchmark.json")));W.Bus->OnNativeSegmentationMeasurement.Remove(H);return true;
}
#endif
