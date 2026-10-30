#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "OpticalFlowSensorComponent.h"
#include "SensorManagerComponent.h"
#include "SensorWorldSubsystem.h"
#include "SensorDefinition.h"
#include "Engine/World.h"
#include "Engine/Engine.h"
#include "Engine/StaticMesh.h"
#include "Engine/Texture2D.h"
#include "Components/StaticMeshComponent.h"
#include "Materials/Material.h"
#include "MaterialShared.h"
#include "GameFramework/Actor.h"
#include "Misc/Base64.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"
#include "Serialization/JsonSerializer.h"
#include "RHI.h"
#include "RHICommandList.h"
#include "RenderingThread.h"
#if WITH_EDITOR
#include "Materials/MaterialExpressionTextureSampleParameter2D.h"
#endif
namespace
{
TSharedPtr<FJsonObject> FlowSensorReference()
{FString Text;TSharedPtr<FJsonObject> J;if(FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/px4-optical-flow-reference.json"))))FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),J);return J;}
struct FFlowWorld
{
    UWorld* W;USensorManagerComponent* Manager;USensorWorldSubsystem* Bus;int64 Time=0;
    FFlowWorld()
    {
        const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
        W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);GEngine->CreateNewWorldContext(EWorldType::Game).SetCurrentWorld(W);Manager=AddManager();Bus=W->GetSubsystem<USensorWorldSubsystem>();
    }
    USensorManagerComponent* AddManager()
    {auto* A=W->SpawnActor<AActor>();auto* R=NewObject<USceneComponent>(A);A->SetRootComponent(R);R->RegisterComponent();auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();return M;}
    void Step(FVector Angular=FVector::ZeroVector,bool Moving=false)
    {
        W->SendAllEndOfFrameUpdates();if(!GUsingNullRHI){ENQUEUE_RENDER_COMMAND(FlowTestWait)([](FRHICommandListImmediate& R){R.SubmitAndBlockUntilGPUIdle();});FlushRenderingCommands();}
        FSensorPhysicsState S;S.TimeUs=(Time+=4000);S.AngularVelocityNedRadps=Angular;if(Moving)S.PositionNedM.Y=(Time-4000)*1.e-6*.5;Manager->SubmitPhysicsState(S);
    }
    UOpticalFlowSensorComponent* Sensor(){return Cast<UOpticalFlowSensorComponent>(Manager->GetSensor(TEXT("flow")));}
    ~FFlowWorld(){GEngine->DestroyWorldContext(W);W->DestroyWorld(false);FlushRenderingCommands();}
};
FSimSensorConfiguration FlowConfiguration(){auto C=XoviumSensors::Defaults(ESimSensorKind::OpticalFlow);C.SensorId=TEXT("flow");return C;}
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFlowNodeTest,"Xovium.Sensors.OpticalFlowBlueprintNodes",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FFlowNodeTest::RunTest(const FString&)
{
    auto Ref=FlowSensorReference();if(!Ref)return false;auto* A=NewObject<UOpticalFlowSensorComponent>();auto* B=NewObject<UOpticalFlowSensorComponent>();
    auto C=FlowConfiguration();C.OpticalFlow.OutputRateHz=100;A->Configuration=B->Configuration=C;
    const auto& Frames=Ref->GetArrayField(TEXT("cases"))[2]->AsObject()->GetArrayField(TEXT("frames"));
    int32 Count=0;for(const auto& V:Frames)
    {
        const auto F=V->AsObject();TArray<uint8> Mono;FBase64::Decode(F->GetStringField(TEXT("mono8_base64")),Mono);
        FOpticalFlowCaptureInfo Info;Info.TimeUs=F->GetNumberField(TEXT("time_us"));Info.bGyroAvailable=true;Info.CumulativeGyroSensorFrdRad=FVector(.1,.2,.3)*(Info.TimeUs*1.e-6);
        FOpticalFlowMeasurement M,N;const bool HasA=A->ProcessMonoFrame(Mono,Info,M),HasB=B->ProcessMonoFrame(Mono,Info,N);
        TestEqual(TEXT("Identical inputs reproduce outputs"),HasA,HasB);
        if(HasA)
        {
            ++Count;TestTrue(TEXT("Typed image flow and capture metadata validate"),M.Validate());
            TestTrue(TEXT("Gyro integrates precisely the image interval"),M.bGyroAvailable&&M.IntegratedGyroSensorFrdRad.Equals(FVector(.001,.002,.003),1.e-12));
            TestTrue(TEXT("Independent component histories produce identical flow"),M.AngularFlowImageRad==N.AngularFlowImageRad&&M.Quality==N.Quality);
            TestFalse(TEXT("Blueprint cannot publish outside a managed sampling callback"),A->PublishOpticalFlowMeasurement(M));
        }
    }
    TestEqual(TEXT("First frame warms up then 31 measurements"),Count,31);
    FString Error;auto Bad=C;Bad.UpdateRateHz=251;TestFalse(TEXT("Capture rate above250 rejected"),Bad.Validate(Error));Bad=C;Bad.OpticalFlow.OutputRateHz=101;TestFalse(TEXT("Output cannot exceed image rate"),Bad.Validate(Error));Bad=C;Bad.Camera.ColorFormat=ECameraPixelFormat::Rgb8;TestFalse(TEXT("Flow requires Mono8"),Bad.Validate(Error));
    TSharedPtr<FJsonObject> Input;FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(TEXT("{\"features\":20.5}")),Input);TestFalse(TEXT("Fractional feature count rejected without narrowing"),C.OpticalFlow.LoadJson(Input,Error));return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFlowLifecycleTest,"Xovium.Sensors.OpticalFlowLifecycleProfiles",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FFlowLifecycleTest::RunTest(const FString&)
{
    FFlowWorld W;auto C=FlowConfiguration();C.OpticalFlow.bExternalImages=true;C.RotationFluRad=FVector(.2,-.3,.5);C.Seed=42;
    auto* Definition=LoadObject<USensorDefinition>(nullptr,TEXT("/XoviumSensors/DA_GenericOpticalFlow.DA_GenericOpticalFlow"));
    if(!TestTrue(TEXT("Compiled Blueprint definition is shipped"),Definition&&Definition->SensorClass&&Definition->Defaults.Kind==ESimSensorKind::OpticalFlow))return false;
    TestTrue(TEXT("Generic registry resolves native optical flow"),USensorManagerComponent::ClassForKind(C.Kind)==UOpticalFlowSensorComponent::StaticClass());
    TestFalse(TEXT("Blueprint optical flow creates through existing manager"),W.Manager->AddSensor(Definition->SensorClass,C).IsEmpty());W.Step();auto* S=W.Sensor();if(!TestNotNull(TEXT("Created component"),S))return false;
    TestFalse(TEXT("No individual Tick"),S->PrimaryComponentTick.bCanEverTick);W.Step(FVector(1,2,3));
    FSensorPhysicsState State;State.TimeUs=W.Time;const auto Info=S->GetOpticalFlowCaptureInfo(State);
    TestTrue(TEXT("Every shared physics step advances mounted gyro"),Info.bGyroAvailable&&Info.CumulativeGyroSensorFrdRad.Equals(XoviumSensors::MountAttitude(State,C).UnrotateVector(FVector(1,2,3))*.004,1.e-12));
    W.Manager->EnableSensor(C.SensorId,false);W.Step();TestFalse(TEXT("Disable applied at boundary"),S->GetNativeSensorStatus().bRunning);
    W.Manager->EnableSensor(C.SensorId,true);W.Step();State.TimeUs=W.Time;TestTrue(TEXT("Re-enable starts a fresh gyro history"),S->GetOpticalFlowCaptureInfo(State).CumulativeGyroSensorFrdRad.IsZero());
    auto Bad=C;Bad.ImageWidth=4096;TestFalse(TEXT("Invalid resource edit rejected atomically"),W.Manager->ConfigureSensor(C.SensorId,Bad));TestEqual(TEXT("Previous dimensions retained"),S->Configuration.ImageWidth,64);
    W.Manager->SetProfileIdentity(TEXT("flow-test-")+FGuid::NewGuid().ToString(),0);TestTrue(TEXT("Complete flow profile saves"),W.Manager->SaveSensorConfiguration());TestTrue(TEXT("Profile validates before replacement"),W.Manager->LoadSensorConfiguration());W.Step();S=W.Sensor();TestTrue(TEXT("Class, mount, seed and flow parameters survive profile"),S&&S->GetClass()->HasAnyClassFlags(CLASS_CompiledFromBlueprint)&&S->Configuration.OpticalFlow.bExternalImages&&S->Configuration.RotationFluRad==C.RotationFluRad&&S->Configuration.Seed==42);
    IFileManager::Get().Delete(*W.Manager->GetProfilePath());W.Manager->ResetSensor(C.SensorId);W.Step();TestEqual(TEXT("Explicit reset clears counters"),W.Sensor()->GetNativeSensorStatus().SampleCount,int64(0));W.Manager->RemoveSensor(C.SensorId);W.Step();TestNull(TEXT("Removed flow component is unregistered"),W.Sensor());return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFlowRenderedTest,"Xovium.Sensors.OpticalFlowRenderedLifecycle",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FFlowRenderedTest::RunTest(const FString&)
{
    FFlowWorld W;auto C=FlowConfiguration();
    if(GUsingNullRHI)
    {W.Manager->AddSensor(UOpticalFlowSensorComponent::StaticClass(),C);for(int32 I=0;I<20;++I)W.Step();TestTrue(TEXT("Null RHI diagnoses missing images without fabricating flow"),W.Sensor()&&W.Sensor()->GetNativeSensorStatus().SampleCount==0&&W.Sensor()->GetNativeSensorStatus().Diagnostic.Contains(TEXT("headless")));return true;}
#if WITH_EDITOR
    auto Ref=FlowSensorReference();if(!Ref)return false;TArray<uint8> Mono;FBase64::Decode(Ref->GetArrayField(TEXT("cases"))[0]->AsObject()->GetArrayField(TEXT("frames"))[0]->AsObject()->GetStringField(TEXT("mono8_base64")),Mono);
    auto* Texture=UTexture2D::CreateTransient(64,64,PF_B8G8R8A8);Texture->SRGB=false;auto* Pixels=static_cast<FColor*>(Texture->GetPlatformData()->Mips[0].BulkData.Lock(LOCK_READ_WRITE));for(int32 I=0;I<4096;++I)Pixels[I]=FColor(Mono[I],Mono[I],Mono[I],255);Texture->GetPlatformData()->Mips[0].BulkData.Unlock();Texture->UpdateResource();
    auto* Material=NewObject<UMaterial>();Material->SetShadingModel(MSM_Unlit);auto* Sample=NewObject<UMaterialExpressionTextureSampleParameter2D>(Material);Sample->ParameterName=TEXT("FlowTexture");Sample->Texture=Texture;Sample->SamplerType=SAMPLERTYPE_LinearColor;Material->GetExpressionCollection().AddExpression(Sample);Material->GetEditorOnlyData()->EmissiveColor.Expression=Sample;Material->ForceRecompileForRendering();Material->GetMaterialResource(GMaxRHIFeatureLevel)->FinishCompilation();
    auto* Actor=W.W->SpawnActor<AActor>();auto* Plane=NewObject<UStaticMeshComponent>(Actor);Actor->SetRootComponent(Plane);Plane->RegisterComponent();Plane->SetStaticMesh(LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube.Cube")));Plane->SetWorldLocation(FVector(1000,0,0));Plane->SetWorldScale3D(FVector(.01,4,4));Plane->SetMaterial(0,Material);
    W.Manager->AddSensor(UOpticalFlowSensorComponent::StaticClass(),C);
    int32 Frames=0,Valid=0;double FlowSum=0,Elapsed=0;bool Remove=false;
    auto Handle=W.Bus->OnNativeOpticalFlowMeasurement.AddLambda([&](const FOpticalFlowMeasurement& M)
    {
        ++Frames;TestTrue(TEXT("Published asynchronous flow is complete and correctly routed"),M.Validate()&&M.VehicleId==W.Manager->VehicleId&&M.SensorId==C.SensorId&&M.DeliveryTimeUs>=M.TimeUs&&M.DeliveryTimeUs<=W.Time);
        if(M.Quality>0){++Valid;FlowSum+=M.AngularFlowImageRad.X;Elapsed+=(M.TimeUs-M.IntegrationStartTimeUs)*1.e-6;}
        if(Remove)W.Manager->RemoveSensor(C.SensorId);
    });
    for(int32 I=0;I<200;++I)W.Step(FVector::ZeroVector,true);
    AddInfo(FString::Printf(TEXT("Rendered flow %d outputs, %d usable, integrated x %.9g rad / %.6g seconds, estimated lateral rate %.6g rad/s"),Frames,Valid,FlowSum,Elapsed,Elapsed>0?FlowSum/Elapsed:0));
    TestTrue(TEXT("Native images produce flow at the configured output rate"),Frames>=12&&Valid>=10);
    TestTrue(TEXT("Rendered motion agrees with 0.5m/s at 10m to within ten percent"),Elapsed>0&&FlowSum/Elapsed<-.045&&FlowSum/Elapsed>-.055);
    if(auto* S=W.Sensor())
    {
        W.Manager->EnableSensor(C.SensorId,false);W.Step();const int32 Before=Frames;for(int32 I=0;I<20;++I)W.Step();TestEqual(TEXT("Disable cancels pending image publication"),Frames,Before);
        W.Manager->EnableSensor(C.SensorId,true);Remove=true;for(int32 I=0;I<35;++I)W.Step();TestTrue(TEXT("Removal in a publication callback cancels subsequent captures"),Frames==Before+1&&W.Sensor()==nullptr);
    }
    W.Bus->OnNativeOpticalFlowMeasurement.Remove(Handle);
#endif
    return true;
}
#endif
