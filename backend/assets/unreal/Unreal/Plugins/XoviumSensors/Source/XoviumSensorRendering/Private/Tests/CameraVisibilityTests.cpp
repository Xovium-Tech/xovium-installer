#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "CameraSensorComponent.h"
#include "SensorManagerComponent.h"
#include "SensorWorldSubsystem.h"
#include "SensorSdfLibrary.h"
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
#include "RenderingThread.h"
#include "RHICommandList.h"
#if WITH_EDITOR
#include "Materials/MaterialExpressionConstant3Vector.h"
#endif
namespace
{
const ESimSensorKind Families[]={ESimSensorKind::Camera,ESimSensorKind::DepthCamera,ESimSensorKind::RgbdCamera,ESimSensorKind::ThermalCamera,ESimSensorKind::SegmentationCamera,ESimSensorKind::BoundingBoxCamera,ESimSensorKind::WideAngleCamera};
const TCHAR* Names[]={TEXT("rgb"),TEXT("depth"),TEXT("rgbd"),TEXT("thermal"),TEXT("segmentation"),TEXT("boxes"),TEXT("wide")};
TSharedPtr<FJsonObject> VisibilityReference()
{
    FString Text;TSharedPtr<FJsonObject> J;
    if(FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/gazebo-camera-visibility-reference.json"))))FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),J);
    return J;
}
struct FVisibilityWorld
{
    UWorld* W;USensorManagerComponent* M;USensorWorldSubsystem* Bus;int64 Time=0;
    FVisibilityWorld()
    {
        auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
        W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);GEngine->CreateNewWorldContext(EWorldType::Game).SetCurrentWorld(W);
        M=AddManager();Bus=W->GetSubsystem<USensorWorldSubsystem>();
    }
    USensorManagerComponent* AddManager()
    {auto* A=W->SpawnActor<AActor>();auto* R=NewObject<USceneComponent>(A);A->SetRootComponent(R);R->RegisterComponent();auto* Manager=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(Manager);Manager->RegisterComponent();return Manager;}
    void Step()
    {
        W->SendAllEndOfFrameUpdates();if(!GUsingNullRHI){ENQUEUE_RENDER_COMMAND(VisibilityWait)([](FRHICommandListImmediate& R){R.SubmitAndBlockUntilGPUIdle();});FlushRenderingCommands();}
        FSensorPhysicsState S;S.TimeUs=(Time+=4000);M->SubmitPhysicsState(S);
    }
    void Pump(int Count=20){for(int I=0;I<Count;++I)Step();}
    UStaticMeshComponent* Box(const TCHAR* Id,double X,int Label,const FLinearColor& Color,double Kelvin)
    {
        auto* A=W->SpawnActor<AActor>();auto* P=NewObject<UStaticMeshComponent>(A);A->SetRootComponent(P);A->AddInstanceComponent(P);P->RegisterComponent();P->SetStaticMesh(LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube.Cube")));P->SetWorldLocation(FVector(X*100,0,0));P->SetWorldScale3D(FVector(1,20,20));
#if WITH_EDITOR
        if(!GUsingNullRHI)
        {
            auto* Material=NewObject<UMaterial>(P);Material->SetShadingModel(MSM_Unlit);auto* Value=NewObject<UMaterialExpressionConstant3Vector>(Material);Value->Constant=Color;Material->GetExpressionCollection().AddExpression(Value);Material->GetEditorOnlyData()->EmissiveColor.Expression=Value;Material->ForceRecompileForRendering();Material->GetMaterialResource(GMaxRHIFeatureLevel)->FinishCompilation();P->SetMaterial(0,Material);
        }
#endif
        FSensorLabelConfiguration L;L.ObjectKey=Id;L.ClassId=Label;Bus->SetVisualLabel(A,L);
        FThermalSurfaceConfiguration T;T.SourceId=Id;T.TemperatureK=Kelvin;Bus->SetThermalSurface(A,T);return P;
    }
    bool Surface(UPrimitiveComponent* P,const TCHAR* Id,int64 Mask,bool Enabled=true)
    {FSensorLidarSurfaceConfiguration C;C.SourceId=Id;C.VisibilityMask=Mask;C.bEnabled=Enabled;return Bus->SetLidarSurface(P->GetOwner(),C);}
    ~FVisibilityWorld(){GEngine->DestroyWorldContext(W);W->DestroyWorld(false);FlushRenderingCommands();}
};
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FCameraVisibilityConfiguration,"Xovium.Sensors.CameraVisibilityConfiguration",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FCameraVisibilityConfiguration::RunTest(const FString&)
{
    FVisibilityWorld W;FSensorSdfImportOptions Options;TArray<FSensorSdfDiagnostic> Issues;FString Error;
    const TCHAR* Types[]={TEXT("camera"),TEXT("depth_camera"),TEXT("rgbd_camera"),TEXT("thermal_camera"),TEXT("segmentation_camera"),TEXT("boundingbox_camera"),TEXT("wide_angle_camera")};
    for(int I=0;I<7;++I)
    {
        const FString Xml=FString::Printf(TEXT("<sensor name='%s' type='%s'><update_rate>30</update_rate><camera><image><width>32</width><height>24</height><format>%s</format></image><visibility_mask>2</visibility_mask></camera></sensor>"),Names[I],Types[I],I==3?TEXT("L16"):TEXT("R8G8B8"));
        FSimSensorConfiguration C;
        if(!TestTrue(FString(Names[I])+TEXT(" imports mask"),USensorSdfLibrary::ParseSensor(Xml,Options,C,Issues)))continue;
        TestEqual(TEXT("Full integer preserved"),C.Camera.VisibilityMask,int64(2));
        bool Difference=false;for(const auto& D:Issues)Difference|=D.Message.Contains(TEXT("ignore the camera mask"));TestEqual(TEXT("Ogre2 ignored-mask difference explicit"),Difference,I>0&&I<6);
        for(const TCHAR* Bad:{TEXT("-1"),TEXT("4294967296"),TEXT("1.5"),TEXT("nan"),TEXT("bad")})TestFalse(TEXT("Invalid SDF mask rejected"),USensorSdfLibrary::ParseSensor(Xml.Replace(TEXT(">2</visibility_mask>"),*(FString(TEXT(">"))+Bad+TEXT("</visibility_mask>"))),Options,C,Issues));
        C=XoviumSensors::Defaults(Families[I]);C.SensorId=Names[I];C.bEnabled=false;C.ImageWidth=32;C.ImageHeight=24;C.Camera.VisibilityMask=2147483648LL;
        TestFalse(TEXT("Managed camera created"),W.M->AddSensor(W.M->ClassForKind(C.Kind),C).IsEmpty());W.Step();
        auto Bad=C;Bad.Camera.VisibilityMask=-1;TestFalse(TEXT("Negative runtime mask rejects"),W.M->ConfigureSensor(C.SensorId,Bad));Bad.Camera.VisibilityMask=4294967296LL;TestFalse(TEXT("Overflow runtime mask rejects"),W.M->ConfigureSensor(C.SensorId,Bad));W.Step();
        TestEqual(TEXT("Atomic rejection preserves mask"),W.M->GetSensor(C.SensorId)->Configuration.Camera.VisibilityMask,C.Camera.VisibilityMask);
        FCameraCalibration K;K.VisibilityMask=-1;TestFalse(TEXT("Malformed measurement mask rejects"),K.Validate());
    }
    W.M->SetProfileIdentity(TEXT("visibility-")+FGuid::NewGuid().ToString(EGuidFormats::Digits),0);const FString Path=W.M->GetProfilePath();TestTrue(TEXT("Save complete camera profiles"),W.M->SaveSensorConfiguration());TestTrue(TEXT("Load complete camera profiles"),W.M->LoadSensorConfiguration());W.Step();
    for(const TCHAR* Id:Names)if(auto* S=Cast<UCameraSensorComponent>(W.M->GetSensor(Id)))TestEqual(TEXT("Profile and calibration retain all bits"),S->GetCameraCalibration().VisibilityMask,int64(2147483648LL));
    IFileManager::Get().Delete(*Path);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FCameraVisibilityRendered,"Xovium.Sensors.CameraVisibilityRendered",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FCameraVisibilityRendered::RunTest(const FString&)
{
    auto Reference=VisibilityReference();if(!TestTrue(TEXT("Actual Ogre2 fixture present"),Reference.IsValid()))return false;
    const auto& Cases=Reference->GetArrayField(TEXT("cases"));TestEqual(TEXT("Seven actual camera passes"),Cases.Num(),7);
    for(int I=0;I<Cases.Num();++I)
    {
        auto J=Cases[I]->AsObject();TestEqual(TEXT("Actual Ogre usable bits"),int64(J->GetNumberField(TEXT("ogre_usable_bits"))),int64(0x3fffffff));const auto& Frames=J->GetArrayField(TEXT("frames"));TestEqual(TEXT("Actual mask/visual edits"),Frames.Num(),11);
        if(I>0&&I<6)for(int F=1;F<8;++F)
        {
            const TCHAR* Field=I==5?TEXT("labels"):TEXT("center");const auto& A=Frames[0]->AsObject()->GetArrayField(Field);const auto& B=Frames[F]->AsObject()->GetArrayField(Field);
            TestEqual(TEXT("Source custom pass ignores changed mask"),A[0]->AsNumber(),B[0]->AsNumber());
        }
    }
    if(GUsingNullRHI){AddInfo(TEXT("Source fixtures and configuration validated; rendered visibility requires a GPU."));return true;}
#if WITH_EDITOR
    for(const TCHAR* Path:{TEXT("/XoviumSensors/M_SensorSegmentationStencil.M_SensorSegmentationStencil")})
        if(auto* Material=LoadObject<UMaterial>(nullptr,Path)){Material->ForceRecompileForRendering();Material->GetMaterialResource(GMaxRHIFeatureLevel)->FinishCompilation();}
#endif
    FVisibilityWorld W;auto* Front=W.Box(TEXT("front"),3,11,FLinearColor(.8,.02,.01),320);auto* Back=W.Box(TEXT("back"),6,22,FLinearColor(.01,.02,.8),280);
    TArray<FString> Ids;
    for(int I=0;I<7;++I)
    {
        auto C=XoviumSensors::Defaults(Families[I]);C.SensorId=Names[I];C.ImageWidth=32;C.ImageHeight=24;C.HorizontalFovRad=UE_DOUBLE_PI/3;C.MinRangeM=.1;C.MaxRangeM=20;C.Camera.bTriggered=true;C.Camera.bHideOwner=false;C.Camera.bPublishPointCloud=I==2;C.Thermal.bUseWorldAmbient=false;C.Thermal.AmbientTemperatureK=250;C.WideAngle.Model=EWideAngleLens::Gnomonic;C.WideAngle.EnvironmentSize=64;Ids.Add(W.M->AddSensor(W.M->ClassForKind(C.Kind),C));
    }
    auto Observer=XoviumSensors::Defaults(ESimSensorKind::Camera);Observer.SensorId=TEXT("observer");Observer.ImageWidth=32;Observer.ImageHeight=24;Observer.Camera.bTriggered=true;W.M->AddSensor(W.M->ClassForKind(Observer.Kind),Observer);Ids.Add(Observer.SensorId);W.Step();
    const auto& Frames=Cases[0]->AsObject()->GetArrayField(TEXT("frames"));TArray<uint8> OriginalObserver;
    for(int Frame=0;Frame<Frames.Num();++Frame)
    {
        auto F=Frames[Frame]->AsObject();const int64 Mask=F->GetNumberField(TEXT("mask")),FrontMask=F->GetNumberField(TEXT("front_flags")),BackMask=F->GetNumberField(TEXT("back_flags"));
        TestTrue(TEXT("Front surface edit queues"),W.Surface(Front,TEXT("front"),FrontMask));TestTrue(TEXT("Back surface edit queues"),W.Surface(Back,TEXT("back"),BackMask));
        for(int I=0;I<7;++I){auto C=W.M->GetSensor(Names[I])->Configuration;C.Camera.VisibilityMask=Mask;TestTrue(TEXT("Camera edit queues"),W.M->ConfigureSensor(C.SensorId,C));}W.Step();
        TestTrue(TEXT("Synchronized captures queued"),W.M->TriggerSensors(Ids));W.Step();const int64 CaptureTime=W.Time;W.Pump();
        const int Expected=(Mask&FrontMask)?11:(Mask&BackMask)?22:0;const double ExpectedDepth=Expected==11?2.5:5.5;
        for(int I=0;I<7;++I)
        {
            const auto& S=W.M->GetSensor(Names[I])->GetNativeSensorStatus();const FString Name=FString::Printf(TEXT("%s mask %lld frame %d"),Names[I],Mask,Frame);TestEqual(Name+TEXT(" fresh capture boundary"),S.LastTimeUs,CaptureTime);TestEqual(Name+TEXT(" no skipped publication"),S.SampleCount,int64(Frame+1));
            const FCameraCalibration* K=nullptr;
            if(I==0||I==6)
            {
                const auto& Image=S.LastImage;K=&Image.Calibration;if(TestEqual(Name+TEXT(" complete RGB"),Image.Pixels.Num(),32*24*3))
                {
                    const int R=Image.Pixels[(12*32+16)*3],B=Image.Pixels[(12*32+16)*3+2];
                    TestTrue(Name+TEXT(" filtered foreground color"),Expected==11?R>B+100:Expected==22?B>R+100:R<2&&B<2);
                    // Compare visibility identity, not renderer-specific exposure/background colors.
                    if(Frame!=8&&Frame!=9){const auto& Source=Cases[I]->AsObject()->GetArrayField(TEXT("frames"))[Frame]->AsObject()->GetArrayField(TEXT("center"));const int SourceClass=Source[0]->AsNumber()>Source[2]->AsNumber()+100?11:Source[2]->AsNumber()>Source[0]->AsNumber()+100?22:0;TestEqual(Name+TEXT(" actual source visible object"),Expected,SourceClass);}
                }
            }
            if(I==1||I==2)
            {
                const auto& Image=I==1?S.LastImage:S.LastRgbd.Depth;K=&Image.Calibration;if(TestEqual(Name+TEXT(" full metric depth"),Image.Pixels.Num(),32*24*4)){float D;FMemory::Memcpy(&D,Image.Pixels.GetData()+(12*32+16)*4,4);TestTrue(Name+TEXT(" hidden foreground exposes back or infinity"),Expected?FMath::Abs(D-ExpectedDepth)<.001:!FMath::IsFinite(D)&&D>0);}
                if(I==2){TestEqual(Name+TEXT(" color/depth mask alignment"),S.LastRgbd.Color.Calibration.VisibilityMask,Mask);TestEqual(Name+TEXT(" cloud mask alignment"),S.LastRgbd.PointCloud.Calibration.VisibilityMask,Mask);}
            }
            if(I==3){K=&S.LastThermal.Calibration;double T=0;TestTrue(Name+TEXT(" thermal sample exists"),S.LastThermal.ReadTemperature(16,12,T));int32 Code=0;XoviumSensors::EncodeThermalPixel(W.M->GetSensor(Names[I])->Configuration.Thermal,ECameraPixelFormat::Mono16,250,Expected!=0,Expected==11?320:280,FVector::ZeroVector,0,Code);TestTrue(Name+TEXT(" filtered physical temperature"),FMath::Abs(T-Code*.01)<.02);}
            if(I==4){K=&S.LastSegmentation.Calibration;int Class=0,Instance=0;TestTrue(Name+TEXT(" label exists"),S.LastSegmentation.ReadLabel(16,12,Class,Instance));TestEqual(Name+TEXT(" visible label"),Class,Expected);}
            if(I==5){K=&S.LastBoundingBox.Calibration;TestEqual(Name+TEXT(" visible detection count"),S.LastBoundingBox.Boxes.Num(),Expected?1:0);if(!S.LastBoundingBox.Boxes.IsEmpty())TestEqual(Name+TEXT(" visible detection class"),S.LastBoundingBox.Boxes[0].Object.ClassId,Expected);}
            if(K)TestEqual(Name+TEXT(" immutable capture mask metadata"),K->VisibilityMask,Mask);
        }
        const auto& ObserverImage=W.M->GetSensor(Observer.SensorId)->GetNativeSensorStatus().LastImage;if(!Frame)OriginalObserver=ObserverImage.Pixels;else TestTrue(TEXT("Other camera remains byte-identical"),ObserverImage.Pixels==OriginalObserver);
        TestTrue(TEXT("World primitives remain globally visible"),Front->IsVisible()&&Back->IsVisible());
    }
    // Removed/disabled registrations restore ordinary all-bit visibility;
    // mask zero must still hide primitives without any registry entry.
    W.Bus->RemoveLidarSurface(TEXT("front"));W.Surface(Back,TEXT("back"),0,false);W.Step();
    auto C=W.M->GetSensor(TEXT("rgb"))->Configuration;C.Camera.VisibilityMask=0;W.M->ConfigureSensor(C.SensorId,C);W.Step();W.M->TriggerSensor(C.SensorId);W.Step();W.Pump();const auto Empty=W.M->GetSensor(C.SensorId)->GetNativeSensorStatus().LastImage.Pixels;
    TestTrue(TEXT("Mask zero hides unregistered primitives"),Empty.Num()==32*24*3&&Empty[(12*32+16)*3]==0);
    C.Camera.VisibilityMask=1;W.M->ConfigureSensor(C.SensorId,C);W.Step();W.M->TriggerSensor(C.SensorId);W.Step();W.Pump();TestTrue(TEXT("Removing registry restores default visibility"),W.M->GetSensor(C.SensorId)->GetNativeSensorStatus().LastImage.Pixels==OriginalObserver);
    return true;
}
#endif
