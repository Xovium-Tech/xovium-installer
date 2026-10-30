#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "WideAngleSensorComponent.h"
#include "SensorManagerComponent.h"
#include "SensorWorldSubsystem.h"
#include "SensorDefinition.h"
#include "Engine/World.h"
#include "Engine/Engine.h"
#include "Engine/StaticMesh.h"
#include "Engine/TextureRenderTarget2D.h"
#include "Components/StaticMeshComponent.h"
#include "Components/SceneCaptureComponent2D.h"
#include "Materials/Material.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "MaterialShared.h"
#include "GameFramework/Actor.h"
#include "HAL/FileManager.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/JsonSerializer.h"
#include "RHI.h"
#include "RHICommandList.h"
#include "RenderingThread.h"
#if WITH_EDITOR
#include "Materials/MaterialExpressionVectorParameter.h"
#endif
namespace
{
TSharedPtr<FJsonObject> WideReference()
{
    FString Text;TSharedPtr<FJsonObject> J;
    if(FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/gazebo-wide-angle-reference.json"))))FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),J);
    return J;
}
FVector JsonVector(const TArray<TSharedPtr<FJsonValue>>& A,int32 Offset=0){return FVector(A[Offset]->AsNumber(),A[Offset+1]->AsNumber(),A[Offset+2]->AsNumber());}
FSimSensorConfiguration WideConfig(const TSharedPtr<FJsonObject>& Case,const TSharedPtr<FJsonObject>& Frame)
{
    auto C=XoviumSensors::Defaults(ESimSensorKind::WideAngleCamera);C.SensorId=TEXT("wide");C.ImageWidth=Frame->GetIntegerField(TEXT("width"));C.ImageHeight=Frame->GetIntegerField(TEXT("height"));C.MinRangeM=.1;C.MaxRangeM=20;C.HorizontalFovRad=Frame->GetNumberField(TEXT("hfov"));
    auto L=Frame->GetObjectField(TEXT("lens"));C.WideAngle.Model=EWideAngleLens(L->GetIntegerField(TEXT("type")));C.WideAngle.C1=L->GetNumberField(TEXT("c1"));C.WideAngle.C2=L->GetNumberField(TEXT("c2"));C.WideAngle.C3=L->GetNumberField(TEXT("c3"));C.WideAngle.FocalScale=L->GetNumberField(TEXT("f"));
    C.WideAngle.Function=L->GetIntegerField(TEXT("fun"))==0?EWideAngleFunction::Identity:L->GetIntegerField(TEXT("fun"))==1?EWideAngleFunction::Sin:EWideAngleFunction::Tan;
    C.WideAngle.bScaleToHorizontalFov=L->GetBoolField(TEXT("scale"));C.WideAngle.CutoffAngleRad=L->GetNumberField(TEXT("cutoff"));C.WideAngle.EnvironmentSize=Frame->GetIntegerField(TEXT("env_size"));
    const auto& Pose=Frame->GetArrayField(TEXT("pose_flu"));C.PositionFluM=JsonVector(Pose);C.RotationFluRad=JsonVector(Pose,3);
    const auto Mode=Case->GetStringField(TEXT("mode"));if(Mode==TEXT("mono8"))C.Camera.ColorFormat=ECameraPixelFormat::Mono8;if(Mode==TEXT("mono16"))C.Camera.ColorFormat=ECameraPixelFormat::Mono16;
    C.Camera.NoiseMean=Case->GetNumberField(TEXT("noise_mean"));C.Camera.NoiseStdDev=Case->GetNumberField(TEXT("noise_stddev"));if(Mode==TEXT("intrinsics")){C.Camera.bCustomIntrinsics=true;C.Camera.Intrinsics={70,65,28,20,2};}return C;
}
struct FWideWorld
{
    UWorld* W;USensorManagerComponent* Manager;USensorWorldSubsystem* Bus;int64 Time=0;
    FWideWorld()
    {
        const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
        W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);GEngine->CreateNewWorldContext(EWorldType::Game).SetCurrentWorld(W);Manager=AddManager();Bus=W->GetSubsystem<USensorWorldSubsystem>();
    }
    USensorManagerComponent* AddManager()
    {auto* A=W->SpawnActor<AActor>();auto* R=NewObject<USceneComponent>(A);A->SetRootComponent(R);R->RegisterComponent();auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();return M;}
    UStaticMeshComponent* Box(FVector Location,FVector Scale,UMaterialInterface* Material)
    {auto* A=W->SpawnActor<AActor>();auto* P=NewObject<UStaticMeshComponent>(A);A->SetRootComponent(P);P->RegisterComponent();P->SetStaticMesh(LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube.Cube")));P->SetWorldLocation(Location);P->SetWorldScale3D(Scale);P->SetMaterial(0,Material);return P;}
    void Step()
    {
        W->SendAllEndOfFrameUpdates();if(!GUsingNullRHI){ENQUEUE_RENDER_COMMAND(WideTestWait)([](FRHICommandListImmediate& R){R.SubmitAndBlockUntilGPUIdle();});FlushRenderingCommands();}
        FSensorPhysicsState S;S.TimeUs=(Time+=4000);Manager->SubmitPhysicsState(S);
    }
    void Pump(int32 Count=20){for(int32 I=0;I<Count;++I)Step();}
    UWideAngleSensorComponent* Sensor(){return Cast<UWideAngleSensorComponent>(Manager->GetSensor(TEXT("wide")));}
    ~FWideWorld(){GEngine->DestroyWorldContext(W);W->DestroyWorld(false);FlushRenderingCommands();}
};
void SaveWideResult(const TCHAR* Name,const TSharedPtr<FJsonObject>& J)
{FString Text;FJsonSerializer::Serialize(J.ToSharedRef(),TJsonWriterFactory<>::Create(&Text));const auto Dir=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorBenchmarks"));IFileManager::Get().MakeDirectory(*Dir,true);FFileHelper::SaveStringToFile(Text,*FPaths::Combine(Dir,Name));}
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumWideLens,"Xovium.Sensors.WideAngleGazeboProjection",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumWideLens::RunTest(const FString&)
{
    auto Reference=WideReference();if(!TestTrue(TEXT("Pinned actual renderer fixture exists"),Reference.IsValid()))return false;
    TestEqual(TEXT("30 actual source scenarios"),Reference->GetArrayField(TEXT("cases")).Num(),30);int32 Compared=0;double Worst=0;
    for(const auto& Entry:Reference->GetArrayField(TEXT("cases")))for(const auto& Item:Entry->AsObject()->GetArrayField(TEXT("frames")))
    {
        auto J=Entry->AsObject(),F=Item->AsObject();const auto Mode=J->GetStringField(TEXT("mode"));auto* Sensor=NewObject<UWideAngleSensorComponent>();const auto C=WideConfig(J,F);Sensor->Configuration=C;FString Error;
        if(!TestTrue(Mode+TEXT(" native lens configuration: ")+Error,C.Validate(Error)))continue;
        const auto K=Sensor->GetCameraCalibration();const auto& Expected=F->GetArrayField(TEXT("intrinsics"));
        TestTrue(Mode+TEXT(" source pinhole metadata, separate calibrated lens"),K.bWideAngle&&K.Validate()&&K.Intrinsics.Fx==Expected[0]->AsNumber()&&K.Intrinsics.Fy==Expected[4]->AsNumber()&&K.Intrinsics.Cx==Expected[2]->AsNumber()&&K.Intrinsics.Cy==Expected[5]->AsNumber()&&K.Intrinsics.Skew==0);
        if(Mode==TEXT("near")||Mode==TEXT("far"))continue;
        const auto Mount=XoviumSensors::MountToUnreal(C);
        for(const auto& Marker:F->GetArrayField(TEXT("markers")))
        {
            auto M=Marker->AsObject();const auto P=JsonVector(M->GetArrayField(TEXT("position_flu")));const auto Local=Mount.InverseTransformPosition(FVector(P.X,-P.Y,P.Z)*100);const FVector Ray(Local.X,Local.Y,-Local.Z);FVector2D Pixel;double Radius;
            const bool Visible=Sensor->ProjectDirection(Ray,Pixel,Radius);if(!Visible)continue;
            const auto Ref=JsonVector(M->GetArrayField(TEXT("projected")));const double Delta=FMath::Max(FVector2D::Distance(Pixel,FVector2D(Ref.X,Ref.Y)),FMath::Abs(Radius-Ref.Z));Worst=FMath::Max(Worst,Delta);++Compared;
            // Custom offsets can produce signed angles: inverse rays remain exact
            // away from the intentionally well-defined optical-centre singularity.
            FVector Back;double Weight;if(Sensor->GetLensRay(Pixel.X,Pixel.Y,Back,Weight)&&Pixel!=FVector2D(C.ImageWidth*.5,C.ImageHeight*.5))TestTrue(TEXT("Lens ray inverts visible projection"),FVector::DotProduct(Back,Ray.GetSafeNormal())>1-1.e-8);
        }
    }
    AddInfo(FString::Printf(TEXT("Actual renderer projection: %d markers, worst error %.9g pixels"),Compared,Worst));TestTrue(TEXT("More than 400 independently projected markers"),Compared>400);TestTrue(TEXT("Projection within source float precision (0.0001px)"),Worst<.0001);
    FWideAngleCalibration K;K.Width=64;K.Height=48;FVector Ray;double Weight;
    TestTrue(TEXT("Exact optical centre explicitly points forward"),K.PixelRay(32,24,Ray,Weight)&&Ray==FVector::ForwardVector);
    K.Lens.Model=EWideAngleLens::Orthographic;TestFalse(TEXT("Undefined asin domain is black with no ray"),K.PixelRay(0,0,Ray,Weight));
    FString E;K.Lens.CutoffAngleRad=2;TestFalse(TEXT("Ambiguous sine branch rejects atomically"),K.Validate());K.Lens.Model=EWideAngleLens::Stereographic;K.Lens.EnvironmentSize=65;TestFalse(TEXT("Invalid environment allocation rejects"),K.Validate());return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumWideFrames,"Xovium.Sensors.WideAngleFormatsNoiseProfiles",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumWideFrames::RunTest(const FString&)
{
    auto Reference=WideReference();if(!Reference)return false;
    for(const auto& Entry:Reference->GetArrayField(TEXT("cases")))
    {
        const auto J=Entry->AsObject();const auto Mode=J->GetStringField(TEXT("mode"));if(Mode!=TEXT("empty")&&Mode!=TEXT("mono8")&&Mode!=TEXT("mono16")&&Mode!=TEXT("mean")&&Mode!=TEXT("noise"))continue;
        auto* S=NewObject<UWideAngleSensorComponent>();auto C=WideConfig(J,J->GetArrayField(TEXT("frames"))[1]->AsObject());S->Configuration=C;
        TArray<FWideAngleFaceImage> Faces;Faces.SetNum(6);for(auto& F:Faces)F.Colors.Init(FColor(124,170,203),C.WideAngle.EnvironmentSize*C.WideAngle.EnvironmentSize);
        FSensorPhysicsState State;State.TimeUs=4034000;FImageMeasurement M;if(!TestTrue(Mode+TEXT(" native stitch"),S->BuildWideAngleFrame(Faces,State,M)))continue;
        const auto Frame=J->GetArrayField(TEXT("frames"))[1]->AsObject();const auto& Bytes=Frame->GetArrayField(TEXT("bytes"));TestEqual(TEXT("Actual byte layout"),M.Pixels.Num(),Bytes.Num());TestEqual(TEXT("Actual row stride"),M.RowStrideBytes,Frame->GetIntegerField(TEXT("step")));
        if(Mode!=TEXT("noise")){int32 Worst=0;for(int32 I=0;I<Bytes.Num();++I)Worst=FMath::Max(Worst,FMath::Abs(int32(M.Pixels[I])-int32(Bytes[I]->AsNumber())));TestTrue(FString::Printf(TEXT("%s source encoding within 1 byte (%d)"),*Mode,Worst),Worst<=1);}
        else
        {
            const auto Stats=J->GetObjectField(TEXT("noise_stats"));const double RefMean=Stats->GetNumberField(TEXT("mean")),RefVar=Stats->GetNumberField(TEXT("variance"));double Sum=0,Square=0;int64 N=0;
            TestEqual(TEXT("128 independent source noise frames"),Stats->GetIntegerField(TEXT("frames")),128);
            for(int32 F=0;F<100;++F){S->BuildWideAngleFrame(Faces,State,M);for(int32 I=0;I<M.Pixels.Num();I+=3){const double V=M.Pixels[I]/255.;Sum+=V;Square+=V*V;++N;}}
            const double Var=Square/N-FMath::Square(Sum/N);
            AddInfo(FString::Printf(TEXT("Wide noise encoded mean/variance: UE %.8g / %.8g, actual Gazebo %.8g / %.8g"),Sum/N,Var,RefMean,RefVar));TestTrue(TEXT("Image noise distribution mean"),FMath::Abs(Sum/N-RefMean)<.002);TestTrue(TEXT("Noise before stitch has source variance within 20 percent"),FMath::Abs(Var/RefVar-1)<.2);
        }
        const auto Before=M.Pixels;TestFalse(TEXT("Invalid face layout rejected"),S->BuildWideAngleFrame({},State,M));TestTrue(TEXT("Rejected build preserves caller image"),M.Pixels==Before);
    }
    FWideWorld A,B;auto C=XoviumSensors::Defaults(ESimSensorKind::WideAngleCamera);C.SensorId=TEXT("wide");C.bEnabled=false;C.ImageWidth=32;C.ImageHeight=24;C.WideAngle.EnvironmentSize=32;C.Camera.NoiseStdDev=.1;
    auto* D=LoadObject<USensorDefinition>(nullptr,TEXT("/XoviumSensors/DA_GenericWideAngleCamera.DA_GenericWideAngleCamera"));TestNotNull(TEXT("Compiled Blueprint and definition exist"),D);
    for(auto* W:{&A,&B}){W->Manager->AddSensor(D?D->SensorClass.Get():UWideAngleSensorComponent::StaticClass(),C);W->Step();}
    auto* S=A.Sensor();auto* T=B.Sensor();if(!TestTrue(TEXT("Native factory supports wide Blueprint"),S&&T))return false;
    TArray<FWideAngleFaceImage> Faces;Faces.SetNum(6);for(auto& F:Faces)F.Colors.Init(FColor(124,170,203),32*32);FSensorPhysicsState State;FImageMeasurement X,Y;
    S->BuildWideAngleFrame(Faces,State,X);T->BuildWideAngleFrame(Faces,State,Y);TestTrue(TEXT("Same sensor identity and seed reproduce across vehicles"),X.Pixels==Y.Pixels);
    C.Seed=123;C.SensorName=TEXT("renamed");A.Manager->ConfigureSensor(C.SensorId,C);A.Step();S->BuildWideAngleFrame(Faces,State,X);T->BuildWideAngleFrame(Faces,State,Y);TestTrue(TEXT("Ordinary configuration preserves random stream"),X.Pixels==Y.Pixels);
    B.Manager->ConfigureSensor(C.SensorId,C);B.Step();for(auto* W:{&A,&B}){W->Manager->ResetSensor(C.SensorId);W->Step();}S->BuildWideAngleFrame(Faces,State,X);T->BuildWideAngleFrame(Faces,State,Y);TestTrue(TEXT("Explicit reset adopts seed reproducibly"),X.Pixels==Y.Pixels);
    const auto Prior=X.Pixels;C.WideAngle.Model=EWideAngleLens::Equidistant;C.WideAngle.CutoffAngleRad=.7;A.Manager->ConfigureSensor(C.SensorId,C);A.Step();S->BuildWideAngleFrame(Faces,State,X);TestTrue(TEXT("Live lens edit rebuilds ray lookup"),X.Pixels!=Prior);
    A.Manager->SetProfileIdentity(TEXT("wide-test-")+FGuid::NewGuid().ToString(),0);TestTrue(TEXT("Profile saves complete lens and class"),A.Manager->SaveSensorConfiguration());TestTrue(TEXT("Profile validates before replacement"),A.Manager->LoadSensorConfiguration());A.Step();S=A.Sensor();TestTrue(TEXT("Profile round trip retains Blueprint and lens"),S&&S->GetClass()->HasAnyClassFlags(CLASS_CompiledFromBlueprint)&&S->Configuration.WideAngle.Model==EWideAngleLens::Equidistant&&S->Configuration.WideAngle.CutoffAngleRad==.7);IFileManager::Get().Delete(*A.Manager->GetProfilePath());
    auto Bad=C;Bad.WideAngle.EnvironmentSize=31;TestFalse(TEXT("Invalid edit rejected before resource changes"),A.Manager->ConfigureSensor(C.SensorId,Bad));Bad=C;Bad.Camera.ColorFormat=ECameraPixelFormat::BayerRggb8;TestFalse(TEXT("Unsupported wide encoding explicit"),A.Manager->ConfigureSensor(C.SensorId,Bad));Bad=C;Bad.WideAngle.Model=EWideAngleLens::Orthographic;Bad.WideAngle.CutoffAngleRad=2;TestFalse(TEXT("Noninvertible lens rejected"),A.Manager->ConfigureSensor(C.SensorId,Bad));return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumWideRender,"Xovium.Sensors.WideAngleGazeboRendered",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumWideRender::RunTest(const FString&)
{
    if(GUsingNullRHI){FWideWorld W;auto C=XoviumSensors::Defaults(ESimSensorKind::WideAngleCamera);C.SensorId=TEXT("wide");W.Manager->AddSensor(UWideAngleSensorComponent::StaticClass(),C);W.Pump();TestTrue(TEXT("Headless publishes no fabricated images"),W.Sensor()&&W.Sensor()->GetNativeSensorStatus().SampleCount==0&&W.Sensor()->GetNativeSensorStatus().Diagnostic.Contains(TEXT("headless")));return true;}
#if WITH_EDITOR
    auto Reference=WideReference();if(!Reference)return false;
    auto* Base=NewObject<UMaterial>();Base->SetShadingModel(MSM_Unlit);auto* Tint=NewObject<UMaterialExpressionVectorParameter>(Base);Tint->ParameterName=TEXT("Tint");Base->GetExpressionCollection().AddExpression(Tint);Base->GetEditorOnlyData()->EmissiveColor.Expression=Tint;Base->ForceRecompileForRendering();Base->GetMaterialResource(GMaxRHIFeatureLevel)->FinishCompilation();
    auto* Background=NewObject<UMaterial>();Background->SetShadingModel(MSM_Unlit);Background->TwoSided=true;auto* BackTint=NewObject<UMaterialExpressionVectorParameter>(Background);BackTint->DefaultValue=FLinearColor(.2,.4,.6,1);Background->GetExpressionCollection().AddExpression(BackTint);Background->GetEditorOnlyData()->EmissiveColor.Expression=BackTint;Background->ForceRecompileForRendering();Background->GetMaterialResource(GMaxRHIFeatureLevel)->FinishCompilation();FlushRenderingCommands();
    TArray<TSharedPtr<FJsonValue>> Results;
    for(const auto& Entry:Reference->GetArrayField(TEXT("cases")))
    {
        const auto J=Entry->AsObject();const auto Mode=J->GetStringField(TEXT("mode"));if(Mode==TEXT("noise")||Mode==TEXT("mean"))continue;
        FWideWorld W;W.Box(FVector::ZeroVector,FVector(20),Background);const auto First=J->GetArrayField(TEXT("frames"))[0]->AsObject();
        for(const auto& Object:First->GetArrayField(TEXT("markers"))){auto O=Object->AsObject();const auto P=JsonVector(O->GetArrayField(TEXT("position_flu"))),Color=JsonVector(O->GetArrayField(TEXT("color")));auto* Material=UMaterialInstanceDynamic::Create(Base,W.W);Material->SetVectorParameterValue(TEXT("Tint"),FLinearColor(Color.X,Color.Y,Color.Z));W.Box(FVector(P.X,-P.Y,P.Z)*100,FVector(.22),Material);}
        for(int32 Frame=0;Frame<3;++Frame)
        {
            auto F=J->GetArrayField(TEXT("frames"))[Frame]->AsObject();auto C=WideConfig(J,F);if(Frame==0)W.Manager->AddSensor(UWideAngleSensorComponent::StaticClass(),C);else W.Manager->ConfigureSensor(C.SensorId,C);W.Step();auto* S=W.Sensor();if(!TestNotNull(Mode+TEXT(" native factory"),S))break;
            // Match the reference's unlit color scene, without changing runtime
            // captures' normal scene exposure policy.
            TArray<USceneCaptureComponent2D*> Captures;S->GetOwner()->GetComponents(Captures);for(auto* Capture:Captures){Capture->ShowFlags.SetTonemapper(false);Capture->ShowFlags.SetEyeAdaptation(false);Capture->ShowFlags.SetBloom(false);Capture->ShowFlags.SetVignette(false);}
            W.Pump();const auto& M=S->GetNativeSensorStatus().LastImage;const auto& Bytes=F->GetArrayField(TEXT("bytes"));
            if(!TestTrue(Mode+TEXT(" GPU image: ")+S->GetNativeSensorStatus().Diagnostic,M.Pixels.Num()==Bytes.Num()&&M.Calibration.bWideAngle))continue;
            int32 Bad=0,Outside=0;double Sum=0;const int32 Bpp=XoviumSensors::CameraBytesPerPixel(C.Camera.ColorFormat);int32 Compared=0;
            for(int32 I=0;I<C.ImageWidth*C.ImageHeight;++I)
            {
                FVector Ray;double Weight;if(!M.Calibration.Lens.PixelRay(I%C.ImageWidth+.5,I/C.ImageWidth+.5,Ray,Weight)&&C.WideAngle.Model==EWideAngleLens::Orthographic){++Outside;continue;}
                int32 Delta=0;for(int32 B=0;B<Bpp;++B)Delta=FMath::Max(Delta,FMath::Abs(int32(M.Pixels[I*Bpp+B])-int32(Bytes[I*Bpp+B]->AsNumber())));if(Bpp==2){const int32 Actual=M.Pixels[I*2]+int32(M.Pixels[I*2+1])*256,Expected=int32(Bytes[I*2]->AsNumber())+int32(Bytes[I*2+1]->AsNumber())*256;Delta=FMath::CeilToInt(FMath::Abs(Actual-Expected)/257.);}
                Sum+=Delta;++Compared;if(Delta>3)++Bad;
            }
            int32 MarkerPixels=0,MissingMarkerPixels=0;
            if(Bpp==3)for(int32 I=0;I<C.ImageWidth*C.ImageHeight;++I)
            {
                FVector Ray;double Weight;if(!M.Calibration.Lens.PixelRay(I%C.ImageWidth+.5,I/C.ImageWidth+.5,Ray,Weight)||Weight<.99)continue;
                const int32 R=Bytes[I*3]->AsNumber(),G=Bytes[I*3+1]->AsNumber(),B=Bytes[I*3+2]->AsNumber();const int32 Channel=R>G&&R>B?0:G>B?1:2;const int32 Peak=Channel==0?R:Channel==1?G:B;
                if(Peak-FMath::Max(int32(Bytes[I*3+(Channel+1)%3]->AsNumber()),int32(Bytes[I*3+(Channel+2)%3]->AsNumber()))<80)continue;
                ++MarkerPixels;bool Found=false;
                for(int32 DY=-1;DY<=1;++DY)for(int32 DX=-1;DX<=1;++DX){const int32 X=I%C.ImageWidth+DX,Y=I/C.ImageWidth+DY;if(X<0||Y<0||X>=C.ImageWidth||Y>=C.ImageHeight)continue;const int32 P=(Y*C.ImageWidth+X)*3;Found|=int32(M.Pixels[P+Channel])-FMath::Max(M.Pixels[P+(Channel+1)%3],M.Pixels[P+(Channel+2)%3])>50;}
                if(!Found)++MissingMarkerPixels;
            }
            TestTrue(FString::Printf(TEXT("%s actual colored geometry within one pixel (%d / %d unmatched)"),*Mode,MissingMarkerPixels,MarkerPixels),MissingMarkerPixels<=FMath::Max(1,MarkerPixels/10));
            const double Fraction=double(Bad)/Compared;
            TestTrue(FString::Printf(TEXT("%s frame %d matches actual geometry/color (%.5f >3-code pixel fraction, mean %.3f)"),*Mode,Frame,Fraction,Sum/Compared),Fraction<.04);
            TestTrue(TEXT("Image keeps immutable physics capture boundary"),M.TimeUs<W.Time&&M.TimeUs%4000==0&&M.DeliveryTimeUs>M.TimeUs);
            auto Result=MakeShared<FJsonObject>();Result->SetStringField(TEXT("mode"),Mode);Result->SetNumberField(TEXT("frame"),Frame);Result->SetNumberField(TEXT("different_pixel_fraction"),Fraction);Result->SetNumberField(TEXT("mean_max_channel_error"),Sum/Compared);Result->SetNumberField(TEXT("undefined_source_pixels_excluded"),Outside);Result->SetNumberField(TEXT("marker_pixels"),MarkerPixels);Result->SetNumberField(TEXT("unmatched_marker_pixels"),MissingMarkerPixels);Results.Add(MakeShared<FJsonValueObject>(Result));
        }
    }
    auto Report=MakeShared<FJsonObject>();Report->SetArrayField(TEXT("frames"),Results);SaveWideResult(TEXT("wide-angle-comparison.json"),Report);
#endif
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumWideLifecycle,"Xovium.Sensors.WideAngleNativeLifecycleBenchmark",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumWideLifecycle::RunTest(const FString&)
{
    if(GUsingNullRHI){AddInfo(TEXT("Wide-angle GPU lifecycle/benchmark requires rendered invocation."));return true;}
    FWideWorld W;auto C=XoviumSensors::Defaults(ESimSensorKind::WideAngleCamera);C.SensorId=TEXT("wide");C.ImageWidth=256;C.ImageHeight=192;C.WideAngle.EnvironmentSize=128;C.MinRangeM=.1;C.MaxRangeM=20;
    TArray<USensorManagerComponent*> Managers{W.Manager,W.AddManager()};for(auto* Manager:Managers)for(int32 I=0;I<2;++I){auto Config=C;Config.SensorId=I==0?TEXT("wide"):TEXT("wide-2");Manager->AddSensor(UWideAngleSensorComponent::StaticClass(),Config);}
    int64 Frames=0,Bytes=0,Latency=0,Skipped=0;TSet<FGuid> Vehicles;auto Handle=W.Bus->OnNativeImageMeasurement.AddLambda([&](const auto& M){if(!M.Calibration.bWideAngle)return;++Frames;Bytes+=M.Pixels.Num();Latency=FMath::Max(Latency,M.DeliveryTimeUs-M.TimeUs);Skipped=FMath::Max(Skipped,M.SkippedCaptures);Vehicles.Add(M.VehicleId);});
    const double Start=FPlatformTime::Seconds();for(int32 I=0;I<250;++I){W.Step();FSensorPhysicsState State;State.TimeUs=W.Time;Managers[1]->SubmitPhysicsState(State);}const double Elapsed=FPlatformTime::Seconds()-Start;
    TestTrue(TEXT("Four complete 30 Hz streams"),Frames>=112&&Frames<=120);TestEqual(TEXT("Stable model IDs isolated by vehicle"),Vehicles.Num(),2);TestEqual(TEXT("Complete RGB payloads"),Bytes,Frames*256*192*3);TestTrue(TEXT("Bounded capture latency"),Latency<=68000);
    auto Report=MakeShared<FJsonObject>();Report->SetNumberField(TEXT("vehicles"),2);Report->SetNumberField(TEXT("cameras"),4);Report->SetNumberField(TEXT("views_per_camera"),6);Report->SetNumberField(TEXT("face_size"),128);Report->SetNumberField(TEXT("width"),256);Report->SetNumberField(TEXT("height"),192);Report->SetNumberField(TEXT("rate_hz"),30);Report->SetNumberField(TEXT("frames"),Frames);Report->SetNumberField(TEXT("wall_seconds"),Elapsed);Report->SetNumberField(TEXT("max_latency_us"),Latency);Report->SetNumberField(TEXT("skipped"),Skipped);Report->SetStringField(TEXT("gpu"),GRHIAdapterName);Report->SetStringField(TEXT("scope"),TEXT("One simulated second, four cameras / 24 real native views, async readback and CPU stitch; deterministic test waits for GPU at each physics boundary. Empty scene, no vehicle physics/PX4 advancement. Runtime never blocks for this test synchronization."));SaveWideResult(TEXT("wide-angle-benchmark.json"),Report);W.Bus->OnNativeImageMeasurement.Remove(Handle);
    auto* S=W.Sensor();const auto Before=S->GetNativeSensorStatus().LastImage;TestTrue(TEXT("No sensor Tick"),!S->PrimaryComponentTick.bCanEverTick);
    TArray<USceneCaptureComponent2D*> Old;S->GetOwner()->GetComponents(Old);TestEqual(TEXT("Two cameras allocate twelve fixed views"),Old.Num(),12);TArray<UObject*> Targets;for(auto* V:Old)Targets.Add(V->TextureTarget);
    C.UpdateRateHz=20;C.Camera.NoiseStdDev=.01;W.Manager->ConfigureSensor(C.SensorId,C);W.Pump();TArray<USceneCaptureComponent2D*> After;S->GetOwner()->GetComponents(After);TestTrue(TEXT("Rate/noise edits reuse view objects"),Old==After);for(int32 I=0;I<After.Num();++I)TestTrue(TEXT("Rate/noise edit keeps target allocation"),Targets[I]==After[I]->TextureTarget);
    const int64 Count=S->GetNativeSensorStatus().SampleCount;W.Manager->EnableSensor(C.SensorId,false);W.Pump();TestEqual(TEXT("Disabled wide sensor publishes nothing"),S->GetNativeSensorStatus().SampleCount,Count);const int64 Resume=W.Time;W.Manager->EnableSensor(C.SensorId,true);W.Pump();TestTrue(TEXT("Resume captures fresh state"),S->GetNativeSensorStatus().LastImage.TimeUs>Resume);
    C.ImageWidth=80;C.ImageHeight=60;C.WideAngle.EnvironmentSize=64;C.WideAngle.Model=EWideAngleLens::Equidistant;C.PositionFluM=FVector(.2,.1,.3);C.RotationFluRad=FVector(.1,.2,.3);W.Manager->ConfigureSensor(C.SensorId,C);W.Pump();const auto& M=S->GetNativeSensorStatus().LastImage;FSensorPhysicsState State;
    TestTrue(TEXT("Resize and mount update captured lens/pose"),M.Width==80&&M.Height==60&&M.Calibration.Lens.Lens.EnvironmentSize==64&&M.Calibration.Lens.Lens.Model==EWideAngleLens::Equidistant&&M.CapturePositionNedM.Equals(XoviumSensors::MountPosition(State,C))&&M.CaptureFrdToNed.Equals(XoviumSensors::MountAttitude(State,C),1.e-9));TestTrue(TEXT("Prior image immutable after resize"),Before.Width==256&&Before.Pixels.Num()==256*192*3);
    int32 Calls=0;auto Remove=W.Bus->OnNativeImageMeasurement.AddLambda([&](const auto& Image){if(Image.VehicleId==W.Manager->VehicleId&&Image.SensorId==C.SensorId){++Calls;W.Manager->RemoveSensor(C.SensorId);}});W.Pump(50);TestEqual(TEXT("Callback removal cancels further frames"),Calls,1);TestNull(TEXT("Removed wide component"),W.Manager->GetSensor(C.SensorId));W.Bus->OnNativeImageMeasurement.Remove(Remove);return true;
}
#endif
