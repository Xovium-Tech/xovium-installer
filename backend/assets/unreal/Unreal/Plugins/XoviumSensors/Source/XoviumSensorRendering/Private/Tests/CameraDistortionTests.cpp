#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "CameraSensorComponent.h"
#include "SensorCameraDistortion.h"
#include "SensorManagerComponent.h"
#include "SensorWorldSubsystem.h"
#include "SensorSdfLibrary.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "ProceduralMeshComponent.h"
#include "Materials/Material.h"
#include "MaterialShared.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"
#include "Serialization/JsonSerializer.h"
#include "RenderingThread.h"
#include "RHICommandList.h"
#include <limits>
#if WITH_EDITOR
#include "Materials/MaterialExpressionVertexColor.h"
#endif
namespace
{
TSharedPtr<FJsonObject> BrownReference()
{
    FString Text;TSharedPtr<FJsonObject> J;
    if(FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/gazebo-brown-camera-reference.json"))))FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),J);
    return J;
}
FCameraDistortion BrownConfiguration(const TSharedPtr<FJsonObject>& J)
{
    FCameraDistortion D;D.bApplyToImage=true;const auto& A=J->GetArrayField(TEXT("coefficients"));D.K1=A[0]->AsNumber();D.K2=A[1]->AsNumber();D.K3=A[2]->AsNumber();D.P1=A[3]->AsNumber();D.P2=A[4]->AsNumber();const auto& C=J->GetArrayField(TEXT("center"));D.Center=FVector2D(C[0]->AsNumber(),C[1]->AsNumber());return D;
}
struct FBrownWorld
{
    UWorld* World;USensorManagerComponent* Manager;int64 Time=0;
    FBrownWorld()
    {
        auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
        World=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);auto* A=World->SpawnActor<AActor>();auto* Root=NewObject<USceneComponent>(A);A->SetRootComponent(Root);Root->RegisterComponent();Manager=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(Manager);Manager->RegisterComponent();
    }
    void Step()
    {
        World->SendAllEndOfFrameUpdates();
        if(!GUsingNullRHI){ENQUEUE_RENDER_COMMAND(BrownWait)([](FRHICommandListImmediate& R){R.SubmitAndBlockUntilGPUIdle();});FlushRenderingCommands();}
        FSensorPhysicsState State;State.TimeUs=(Time+=4000);Manager->SubmitPhysicsState(State);
    }
    void Pump(int32 Count=20){for(int32 I=0;I<Count;++I)Step();}
    ~FBrownWorld(){World->DestroyWorld(false);FlushRenderingCommands();}
};
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FBrownSource,"Xovium.Sensors.CameraBrownSource",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FBrownSource::RunTest(const FString&)
{
    auto Reference=BrownReference();if(!TestTrue(TEXT("Actual Ogre reference exists"),Reference.IsValid()))return false;
    for(const auto& Entry:Reference->GetArrayField(TEXT("cases")))
    {
        const auto J=Entry->AsObject();const FString Name=J->GetStringField(TEXT("mode"));auto D=BrownConfiguration(J);XoviumSensors::FCameraDistortionMap Map;FString Error;
        if(!TestTrue(Name+TEXT(" map builds"),XoviumSensors::BuildCameraDistortionMap(D,J->GetIntegerField(TEXT("width")),J->GetIntegerField(TEXT("height")),J->GetNumberField(TEXT("hfov")),Map,Error)))continue;
        const auto& Expected=J->GetArrayField(TEXT("map"));TestEqual(Name+TEXT(" source square map size"),Map.Size,J->GetIntegerField(TEXT("map_size")));TestEqual(Name+TEXT(" full map"),Map.Coordinates.Num(),Expected.Num());
        double MaxError=0;for(int32 I=0;I<Expected.Num();++I){const auto& V=Expected[I]->AsArray();MaxError=FMath::Max(MaxError,FVector2D::Distance(FVector2D(Map.Coordinates[I]),FVector2D(V[0]->AsNumber(),V[1]->AsNumber())));}
        TestTrue(Name+FString::Printf(TEXT(" entire GPU map agrees (max UV error %.9g)"),MaxError),MaxError<1.e-6);
        const auto& Crop=J->GetArrayField(TEXT("crop"));TestTrue(Name+TEXT(" automatic barrel crop agrees"),Map.CropScale.Equals(FVector2D(Crop[0]->AsNumber(),Crop[1]->AsNumber()),1.e-12));
        const auto& Forward=J->GetArrayField(TEXT("forward"));double MaxForward=0;
        for(int32 Y=0;Y<=8;++Y)for(int32 X=0;X<=8;++X){const auto& V=Forward[Y*9+X]->AsArray();auto P=XoviumSensors::BrownDistortUv(D,FVector2D(X/8.,Y/8.),Map.Size,J->GetNumberField(TEXT("focal")));MaxForward=FMath::Max(MaxForward,FVector2D::Distance(P,FVector2D(V[0]->AsNumber(),V[1]->AsNumber())));}
        TestTrue(Name+TEXT(" actual public Brown model agrees"),MaxForward<1.e-12);
        // Independently check the lookup's sampling convention against actual
        // upstream rendered images, before using it as the UE GPU oracle.
        const auto& Plain=J->GetArrayField(TEXT("plain"));const auto& Warped=J->GetArrayField(TEXT("distorted"));double ImageError=0;int32 Large=0,Changed=0;
        auto Value=[&](int32 X,int32 Y,int32 C){return X<0||Y<0||X>=Map.Width||Y>=Map.Height?0.:Plain[(Y*Map.Width+X)*3+C]->AsNumber();};
        for(int32 Y=0;Y<Map.Height;++Y)for(int32 X=0;X<Map.Width;++X)
        {
            const auto Uv=Map.SourceUv(FVector2D((X+.5)/Map.Width,(Y+.5)/Map.Height));const FVector2D P(Uv.X*Map.Width-.5,Uv.Y*Map.Height-.5);const int32 Col=FMath::FloorToInt(P.X),Row=FMath::FloorToInt(P.Y);
            for(int32 C=0;C<3;++C)
            {
                const double ExpectedPixel=FMath::Lerp(FMath::Lerp(Value(Col,Row,C),Value(Col+1,Row,C),P.X-Col),FMath::Lerp(Value(Col,Row+1,C),Value(Col+1,Row+1,C),P.X-Col),P.Y-Row);
                const int32 I=(Y*Map.Width+X)*3+C;const double Delta=FMath::Abs(ExpectedPixel-Warped[I]->AsNumber());ImageError+=Delta;Large+=Delta>8;Changed+=Plain[I]->AsNumber()!=Warped[I]->AsNumber();
            }
        }
        TestTrue(Name+TEXT(" actual Gazebo pixels follow lookup and black-border sampling"),ImageError/Warped.Num()<.2&&double(Large)/Warped.Num()<.001);
        TestTrue(Name+TEXT(" actual reference image contains a visible warp"),Changed>100);
    }
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FBrownConfiguration,"Xovium.Sensors.CameraBrownConfiguration",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FBrownConfiguration::RunTest(const FString&)
{
    const FString Xml=TEXT("<sensor name='brown' type='camera'><update_rate>30</update_rate><camera><horizontal_fov>1.047</horizontal_fov><image><width>64</width><height>48</height><format>R8G8B8</format></image><clip><near>.1</near><far>20</far></clip><distortion><k1>-.2</k1><k2>.01</k2><k3>.001</k3><p1>.003</p1><p2>-.004</p2><center>.35 .6</center></distortion></camera></sensor>");
    FSensorSdfImportOptions Options;FSimSensorConfiguration C;TArray<FSensorSdfDiagnostic> Issues;FString Error;
    TestTrue(TEXT("Brown SDF imports"),USensorSdfLibrary::ParseSensor(Xml,Options,C,Issues));TestTrue(TEXT("Ordinary camera applies Ogre Brown"),C.Camera.Distortion.bApplyToImage);TestTrue(TEXT("Center imported"),C.Camera.Distortion.Center==FVector2D(.35,.6));TestEqual(TEXT("Tangential coefficient imported"),C.Camera.Distortion.P2,-.004);
    bool Warned=false;for(const auto& D:Issues)Warned|=D.Message.Contains(TEXT("Ogre2"));TestTrue(TEXT("Renderer difference is visible"),Warned);
    FSimSensorConfiguration Depth;TestTrue(TEXT("Depth accepts metadata only"),USensorSdfLibrary::ParseSensor(Xml.Replace(TEXT("type='camera'"),TEXT("type='depth_camera'")),Options,Depth,Issues));TestFalse(TEXT("No invented depth warp"),Depth.Camera.Distortion.bApplyToImage);TestEqual(TEXT("Depth coefficients retained"),Depth.Camera.Distortion.K1,-.2);
    const FString Flow=Xml.Replace(TEXT("<height>48</height>"),TEXT("<height>64</height>")).Replace(TEXT("R8G8B8"),TEXT("L8")).Replace(TEXT("</sensor>"),TEXT("<plugin name='flow' filename='libgazebo_opticalflow_plugin.so'/></sensor>"));
    TestFalse(TEXT("Classic flow cannot silently lose its Brown projection"),USensorSdfLibrary::ParseSensor(Flow,Options,Depth,Issues));bool FlowError=false;for(const auto& D:Issues)FlowError|=D.Message.Contains(TEXT("undistorted pinhole"));TestTrue(TEXT("Explicit flow distortion diagnostic"),FlowError);
    auto Bad=C;Bad.Camera.Distortion.Center.X=std::numeric_limits<double>::quiet_NaN();TestFalse(TEXT("NaN distortion rejected"),Bad.Validate(Error));Bad=C;Bad.Camera.Distortion.K1=1001;TestFalse(TEXT("Unbounded coefficients rejected"),Bad.Validate(Error));Bad=C;Bad.ImageWidth=2049;TestFalse(TEXT("Oversize map rejected"),Bad.Validate(Error));Bad=C;Bad.ImageWidth=1024;Bad.ImageHeight=32;Bad.HorizontalFovRad=3;TestFalse(TEXT("Invalid Ogre square-map FOV rejected"),Bad.Validate(Error));Bad=C;Bad.Kind=ESimSensorKind::RgbdCamera;TestFalse(TEXT("RGBD cannot apply mismatched color distortion"),Bad.Validate(Error));
    FBrownWorld W;C.bEnabled=false;TestFalse(TEXT("Create through manager"),W.Manager->AddSensor(UCameraSensorComponent::StaticClass(),C).IsEmpty());W.Step();auto* Sensor=CastChecked<UCameraSensorComponent>(W.Manager->GetSensor(C.SensorId));
    TestFalse(TEXT("Invalid runtime edit rejected"),W.Manager->ConfigureSensor(C.SensorId,Bad));W.Step();TestTrue(TEXT("Rejected edit preserves configuration"),Sensor->Configuration.Camera.Distortion.Same(C.Camera.Distortion));
    const FVector Ray=Sensor->PixelRayFrd(16.5,12.5);TestTrue(TEXT("Disabled/headless sensor exposes calibrated warped ray"),!Ray.ContainsNaN()&&Ray.X==1);
    W.Manager->SetProfileIdentity(TEXT("brown-")+FGuid::NewGuid().ToString(EGuidFormats::Digits),0);const FString Path=W.Manager->GetProfilePath();TestTrue(TEXT("Save complete distortion profile"),W.Manager->SaveSensorConfiguration());TestTrue(TEXT("Load complete distortion profile"),W.Manager->LoadSensorConfiguration());W.Step();Sensor=CastChecked<UCameraSensorComponent>(W.Manager->GetSensor(C.SensorId));TestTrue(TEXT("Complete coefficients and application flag survive profile"),Sensor->GetCameraCalibration().Distortion.Same(C.Camera.Distortion));IFileManager::Get().Delete(*Path);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FBrownRendered,"Xovium.Sensors.CameraBrownRendered",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FBrownRendered::RunTest(const FString&)
{
    FBrownWorld W;
    if(GUsingNullRHI)
    {
        auto C=XoviumSensors::Defaults(ESimSensorKind::Camera);C.SensorId=TEXT("brown");C.ImageWidth=64;C.ImageHeight=48;C.Camera.Distortion.bApplyToImage=true;C.Camera.Distortion.K1=-.2;W.Manager->AddSensor(UCameraSensorComponent::StaticClass(),C);W.Pump();auto* Sensor=W.Manager->GetSensor(C.SensorId);TestEqual(TEXT("Null RHI produces no image"),Sensor->GetSensorStatus().SampleCount,int64(0));TestFalse(TEXT("Null RHI diagnostic"),Sensor->GetSensorStatus().Diagnostic.IsEmpty());return true;
    }
#if WITH_EDITOR
    auto* Material=NewObject<UMaterial>();Material->TwoSided=true;Material->SetShadingModel(MSM_Unlit);auto* Color=NewObject<UMaterialExpressionVertexColor>(Material);Material->GetExpressionCollection().AddExpression(Color);Material->GetEditorOnlyData()->EmissiveColor.Expression=Color;Material->ForceRecompileForRendering();Material->GetMaterialResource(GMaxRHIFeatureLevel)->FinishCompilation();
    auto* BrownMaterial=LoadObject<UMaterial>(nullptr,TEXT("/XoviumSensors/M_SensorBrownDistortion.M_SensorBrownDistortion"));if(!TestNotNull(TEXT("Shipped distortion material"),BrownMaterial))return false;BrownMaterial->ForceRecompileForRendering();BrownMaterial->GetMaterialResource(GMaxRHIFeatureLevel)->FinishCompilation();
    auto* A=W.World->SpawnActor<AActor>();auto* Mesh=NewObject<UProceduralMeshComponent>(A);A->SetRootComponent(Mesh);Mesh->RegisterComponent();
    TArray<FVector> Vertices,Normals;TArray<int32> Triangles;TArray<FVector2D> UVs;TArray<FLinearColor> Colors;TArray<FProcMeshTangent> Tangents;
    for(int32 Row=0;Row<10;++Row)for(int32 Col=0;Col<14;++Col)
    {
        const int32 Base=Vertices.Num();const FLinearColor C((Col%3+1)/4.f,(Row%3+1)/4.f,((Row+Col)%3+1)/4.f);
        for(const auto Offset:{FVector2D(0,0),FVector2D(1,0),FVector2D(1,1),FVector2D(0,1)}){Vertices.Add(FVector(500,(Col-7+Offset.X)*50,(Row-5+Offset.Y)*50));Normals.Add(FVector(-1,0,0));UVs.Add(Offset);Colors.Add(C);Tangents.Add(FProcMeshTangent(0,1,0));}
        Triangles.Append({Base,Base+2,Base+1,Base,Base+3,Base+2});
    }
    Mesh->CreateMeshSection_LinearColor(0,Vertices,Triangles,Normals,UVs,Colors,Tangents,false);Mesh->SetMaterial(0,Material);
    auto Reference=BrownReference();if(!TestTrue(TEXT("Actual source fixture"),Reference.IsValid()))return false;
    bool Created=false;UTextureRenderTarget2D* LastTarget=nullptr;FImageMeasurement Saved;
    for(const auto& Entry:Reference->GetArrayField(TEXT("cases")))
    {
        const auto J=Entry->AsObject();const FString Name=J->GetStringField(TEXT("mode"));auto C=XoviumSensors::Defaults(ESimSensorKind::Camera);C.SensorId=TEXT("plain");C.ImageWidth=J->GetIntegerField(TEXT("width"));C.ImageHeight=J->GetIntegerField(TEXT("height"));C.HorizontalFovRad=J->GetNumberField(TEXT("hfov"));C.MinRangeM=.1;C.MaxRangeM=20;
        if(!Created)W.Manager->AddSensor(UCameraSensorComponent::StaticClass(),C);else W.Manager->ConfigureSensor(C.SensorId,C);
        C.SensorId=TEXT("brown");C.Camera.Distortion=BrownConfiguration(J);if(!Created)W.Manager->AddSensor(UCameraSensorComponent::StaticClass(),C);else W.Manager->ConfigureSensor(C.SensorId,C);Created=true;W.Pump(30);
        auto* Sensor=CastChecked<UCameraSensorComponent>(W.Manager->GetSensor(C.SensorId));const auto& M=Sensor->GetNativeSensorStatus().LastImage;const auto& P=W.Manager->GetSensor(TEXT("plain"))->GetNativeSensorStatus().LastImage;
        if(!TestTrue(Name+TEXT(" complete native GPU captures"),M.Pixels.Num()==C.ImageWidth*C.ImageHeight*3&&P.Pixels.Num()==M.Pixels.Num())){AddError(Sensor->GetSensorStatus().Diagnostic);continue;}
        TSet<uint8> Levels;for(uint8 V:P.Pixels)Levels.Add(V);TestTrue(Name+TEXT(" Plain reference contains colored geometry"),Levels.Num()>=3);
        AddInfo(FString::Printf(TEXT("Brown reference %s: %d channel levels, center RGB %d %d %d"),*Name,Levels.Num(),P.Pixels[(P.Height/2*P.Width+P.Width/2)*3],P.Pixels[(P.Height/2*P.Width+P.Width/2)*3+1],P.Pixels[(P.Height/2*P.Width+P.Width/2)*3+2]));
        AddInfo(FString::Printf(TEXT("Brown output center RGB %d %d %d"),M.Pixels[(M.Height/2*M.Width+M.Width/2)*3],M.Pixels[(M.Height/2*M.Width+M.Width/2)*3+1],M.Pixels[(M.Height/2*M.Width+M.Width/2)*3+2]));
        XoviumSensors::FCameraDistortionMap Map;FString Error;XoviumSensors::BuildCameraDistortionMap(C.Camera.Distortion,C.ImageWidth,C.ImageHeight,C.HorizontalFovRad,Map,Error);
        double Sum=0,Changed=0;int32 Count=0,Large=0;
        for(int32 Y=1;Y<M.Height-1;++Y)for(int32 X=1;X<M.Width-1;++X)
        {
            const FVector2D Source=Map.SourceUv(FVector2D((X+.5)/M.Width,(Y+.5)/M.Height));const FVector2D Pixel(Source.X*M.Width-.5,Source.Y*M.Height-.5);const int32 SX=FMath::FloorToInt(Pixel.X),SY=FMath::FloorToInt(Pixel.Y);
            auto Value=[&](int32 Col,int32 Row,int32 Channel){return Col<0||Row<0||Col>=M.Width||Row>=M.Height?0.:double(P.Pixels[(Row*M.Width+Col)*3+Channel]);};
            for(int32 Channel=0;Channel<3;++Channel)
            {
                const double Expected=FMath::Lerp(FMath::Lerp(Value(SX,SY,Channel),Value(SX+1,SY,Channel),Pixel.X-SX),FMath::Lerp(Value(SX,SY+1,Channel),Value(SX+1,SY+1,Channel),Pixel.X-SX),Pixel.Y-SY);
                const int32 I=(Y*M.Width+X)*3+Channel;const double Difference=FMath::Abs(M.Pixels[I]-Expected);Sum+=Difference;Large+=Difference>8;++Count;Changed+=FMath::Abs(int32(M.Pixels[I])-P.Pixels[I]);
            }
        }
        AddInfo(FString::Printf(TEXT("Brown GPU %s: mean channel error %.5f, >8 levels %d/%d, mean warp change %.5f"),*Name,Sum/Count,Large,Count,Changed/Count));
        TestTrue(Name+TEXT(" GPU lookup matches actual Ogre map within image sampling tolerance"),Sum/Count<1.&&double(Large)/Count<.01);TestTrue(Name+TEXT(" Distortion changes visible geometry"),Changed/Count>2);
        TestTrue(Name+TEXT(" Image calibration carries distortion"),M.Calibration.Distortion.Same(C.Camera.Distortion));TestTrue(Name+TEXT(" Original capture timestamp"),M.TimeUs<M.DeliveryTimeUs&&M.TimeUs%4000==0);
        if(LastTarget&&Name!=TEXT("portrait")&&Name!=TEXT("square"))TestTrue(TEXT("Coefficient edits reuse capture target"),M.Texture==LastTarget);LastTarget=M.Texture;Saved=M;
    }
    auto* Sensor=CastChecked<UCameraSensorComponent>(W.Manager->GetSensor(TEXT("brown")));auto C=Sensor->Configuration;C.Camera.Distortion.bApplyToImage=false;W.Manager->ConfigureSensor(C.SensorId,C);W.Pump(30);
    TestTrue(TEXT("Turning distortion off restores pinhole pixels"),Sensor->GetNativeSensorStatus().LastImage.Pixels==W.Manager->GetSensor(TEXT("plain"))->GetNativeSensorStatus().LastImage.Pixels);TestTrue(TEXT("Previously delivered distorted image remains immutable"),Saved.Calibration.Distortion.bApplyToImage);
    auto* Bus=W.World->GetSubsystem<USensorWorldSubsystem>();int32 Removed=0;auto Handle=Bus->OnNativeImageMeasurement.AddLambda([&](const FImageMeasurement& M){if(M.SensorId==TEXT("brown")){++Removed;W.Manager->RemoveSensor(M.SensorId);}});W.Pump(30);Bus->OnNativeImageMeasurement.Remove(Handle);TestEqual(TEXT("Callback removal publishes exactly once"),Removed,1);TestNull(TEXT("Removal releases camera"),W.Manager->GetSensor(TEXT("brown")));
#endif
    return true;
}
#endif
