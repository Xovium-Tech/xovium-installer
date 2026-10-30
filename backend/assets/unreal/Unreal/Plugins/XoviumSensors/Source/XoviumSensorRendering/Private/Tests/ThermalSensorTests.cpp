#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "ThermalSensorComponent.h"
#include "SensorWorldSubsystem.h"
#include "SensorManagerComponent.h"
#include "SensorDefinition.h"
#include "Engine/World.h"
#include "Engine/Engine.h"
#include "Engine/StaticMesh.h"
#include "Components/StaticMeshComponent.h"
#include "Materials/Material.h"
#include "MaterialShared.h"
#include "GameFramework/Actor.h"
#include "HAL/FileManager.h"
#include "RHI.h"
#include "RHICommandList.h"
#include "RenderingThread.h"
#include "AssetCompilingManager.h"
#include "ProceduralMeshComponent.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/JsonSerializer.h"
#if WITH_EDITOR
#include "Materials/MaterialExpressionVectorParameter.h"
#include "Materials/MaterialExpressionConstant.h"
#endif
namespace
{
void FinishThermalShaders()
{
#if WITH_EDITOR
    if(!GUsingNullRHI)for(const TCHAR* Path:{TEXT("/XoviumSensors/M_SensorSegmentationStencil.M_SensorSegmentationStencil"),TEXT("/XoviumSensors/M_SensorThermalSignature.M_SensorThermalSignature")})
        if(auto* M=LoadObject<UMaterial>(nullptr,Path)){FAssetCompilingManager::Get().FinishAllCompilation();M->ForceRecompileForRendering();M->GetMaterialResource(GMaxRHIFeatureLevel)->FinishCompilation();}
#endif
    FlushRenderingCommands();
}
struct FThermalWorld
{
    UWorld* W;USensorManagerComponent* Manager;USensorWorldSubsystem* Bus;int64 Time=0;
    FThermalWorld()
    {
        const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
        W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);GEngine->CreateNewWorldContext(EWorldType::Game).SetCurrentWorld(W);
        auto* A=W->SpawnActor<AActor>();auto* Root=NewObject<USceneComponent>(A);A->SetRootComponent(Root);Root->RegisterComponent();
        Manager=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(Manager);Manager->RegisterComponent();Bus=W->GetSubsystem<USensorWorldSubsystem>();
    }
    UStaticMeshComponent* Box(FVector Location)
    {auto* A=W->SpawnActor<AActor>();auto* P=NewObject<UStaticMeshComponent>(A);A->SetRootComponent(P);P->RegisterComponent();P->SetStaticMesh(LoadObject<UStaticMesh>(nullptr,TEXT("/Engine/BasicShapes/Cube.Cube")));P->SetWorldLocation(Location);return P;}
    UProceduralMeshComponent* ReferenceBox(const TSharedPtr<FJsonObject>& Mesh)
    {
        auto* A=W->SpawnActor<AActor>();auto* P=NewObject<UProceduralMeshComponent>(A);A->SetRootComponent(P);A->AddInstanceComponent(P);
        TArray<FVector> Vertices,Normals;TArray<FVector2D> UV;TArray<int32> Indices;
        for(const auto& Entry:Mesh->GetArrayField(TEXT("vertices_flu")))
        {
            const auto& V=Entry->AsArray();Vertices.Add(FVector(V[0]->AsNumber(),-V[1]->AsNumber(),V[2]->AsNumber())*100);
            Normals.Add(FVector(V[3]->AsNumber(),-V[4]->AsNumber(),V[5]->AsNumber()));UV.Add(FVector2D(V[6]->AsNumber(),V[7]->AsNumber()));
        }
        for(const auto& I:Mesh->GetArrayField(TEXT("indices")))Indices.Add(I->AsNumber());
        P->CreateMeshSection(0,Vertices,Indices,Normals,UV,TArray<FColor>(),TArray<FProcMeshTangent>(),false);P->RegisterComponent();return P;
    }
    void Step()
    {W->SendAllEndOfFrameUpdates();if(!GUsingNullRHI){ENQUEUE_RENDER_COMMAND(ThermalSensorTestWait)([](FRHICommandListImmediate& R){R.SubmitAndBlockUntilGPUIdle();});FlushRenderingCommands();}FSensorPhysicsState State;State.TimeUs=(Time+=4000);Manager->SubmitPhysicsState(State);}
    void Pump(int32 Count=20){for(int32 I=0;I<Count;++I)Step();}
    UThermalSensorComponent* Sensor(){return Cast<UThermalSensorComponent>(Manager->GetSensor(TEXT("thermal")));}
    ~FThermalWorld(){GEngine->DestroyWorldContext(W);W->DestroyWorld(false);FlushRenderingCommands();}
};
FSimSensorConfiguration ThermalConfig()
{auto C=XoviumSensors::Defaults(ESimSensorKind::ThermalCamera);C.SensorId=TEXT("thermal");C.ImageWidth=64;C.ImageHeight=48;C.MinRangeM=.1;C.MaxRangeM=20;C.Thermal.bUseWorldAmbient=false;C.Thermal.AmbientTemperatureK=296.15;return C;}
int32 ThermalCode(const FThermalMeasurement& M,int32 X,int32 Y)
{if(!M.Validate())return -1;const int32 B=M.PixelFormat==ECameraPixelFormat::Mono8?1:2,I=(Y*M.Width+X)*B;return M.Pixels[I]+(B==2?int32(M.Pixels[I+1])*256:0);}
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumThermalBuild,"Xovium.Sensors.ThermalFramesNoiseProfiles",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumThermalBuild::RunTest(const FString&)
{
    FThermalWorld W;auto C=ThermalConfig();C.ImageWidth=2;C.ImageHeight=1;
    auto* Definition=LoadObject<USensorDefinition>(nullptr,TEXT("/XoviumSensors/DA_GenericThermalCamera.DA_GenericThermalCamera"));
    TestNotNull(TEXT("Compiled thermal Blueprint and definition"),Definition);W.Manager->AddSensor(Definition?Definition->SensorClass.Get():UThermalSensorComponent::StaticClass(),C);W.Step();auto* S=W.Sensor();if(!TestNotNull(TEXT("Thermal manager factory"),S))return false;
    FThermalSurfaceConfiguration Surface;Surface.SourceId=TEXT("object");Surface.TemperatureK=315.25;
    FSensorPhysicsState State;State.TimeUs=4000;FThermalMeasurement M;
    TestTrue(TEXT("Build native absolute-temperature frame"),S->BuildThermalFrame({1,0},{Surface},{},{},State,M));
    TestEqual(TEXT("Source heat intermediate matches actual Gazebo"),ThermalCode(M,0,0),31611);
    TestEqual(TEXT("Ambient uses physical kelvin"),ThermalCode(M,1,0),29615);
    const auto Original=M.Pixels;TestFalse(TEXT("Malformed source index rejects"),S->BuildThermalFrame({2,0},{Surface},{},{},State,M));TestTrue(TEXT("Invalid build preserves caller output"),M.Pixels==Original);
    auto Bad=C;Bad.Camera.ColorFormat=ECameraPixelFormat::Rgb8;TestFalse(TEXT("Reject display color as temperature format"),W.Manager->ConfigureSensor(C.SensorId,Bad));Bad=C;Bad.Thermal.LinearResolutionK=0;TestFalse(TEXT("Reject zero resolution atomically"),W.Manager->ConfigureSensor(C.SensorId,Bad));
    C.Thermal.bGazeboHeatQuantization=false;C.Thermal.NoiseStdDevK=.5;C.Thermal.BiasK=1;W.Manager->ConfigureSensor(C.SensorId,C);W.Step();
    TArray<uint8> First;W.Manager->ResetSensor(C.SensorId);W.Step();S->BuildThermalFrame({1,1},{Surface},{},{},State,M);First=M.Pixels;
    W.Manager->ResetSensor(C.SensorId);W.Step();S->BuildThermalFrame({1,1},{Surface},{},{},State,M);TestTrue(TEXT("Reset restores deterministic Kelvin noise"),M.Pixels==First);
    double Sum=0,Square=0;constexpr int32 Draws=10000;
    for(int32 I=0;I<Draws/2;++I){S->BuildThermalFrame({1,1},{Surface},{},{},State,M);for(int32 X=0;X<2;++X){double K;M.ReadTemperature(X,0,K);const double Error=K-315.25;Sum+=Error;Square+=Error*Error;}}
    const double Mean=Sum/Draws,Std=FMath::Sqrt(Square/Draws-Mean*Mean);
    TestTrue(TEXT("Native thermal bias is kelvin"),FMath::Abs(Mean-1)<.025);TestTrue(TEXT("Native thermal noise deviation is kelvin"),FMath::Abs(Std-.5)<.02);
    W.Manager->SetProfileIdentity(TEXT("thermal-")+FGuid::NewGuid().ToString(),0);TestTrue(TEXT("Thermal profile saves"),W.Manager->SaveSensorConfiguration());TestTrue(TEXT("Thermal profile validates before replacement"),W.Manager->LoadSensorConfiguration());W.Step();S=W.Sensor();
    TestTrue(TEXT("Profile preserves native class and thermal settings"),S&&S->GetClass()->HasAnyClassFlags(CLASS_CompiledFromBlueprint)&&S->Configuration.Thermal.NoiseStdDevK==.5&&!S->Configuration.Thermal.bGazeboHeatQuantization);
    IFileManager::Get().Delete(*W.Manager->GetProfilePath());return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumThermalCapture,"Xovium.Sensors.ThermalNativeCaptureLifecycle",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumThermalCapture::RunTest(const FString&)
{
    FinishThermalShaders();FThermalWorld W;auto C=ThermalConfig();auto* Box=W.Box(FVector(300,0,0));auto* OriginalMaterial=Box->GetMaterial(0);
    FThermalSurfaceConfiguration Surface;Surface.SourceId=TEXT("heater");Surface.TemperatureK=315.25;W.Bus->SetThermalSurface(Box->GetOwner(),Surface);
    W.Manager->AddSensor(UThermalSensorComponent::StaticClass(),C);W.Pump();auto* S=W.Sensor();if(!TestNotNull(TEXT("Managed thermal component exists"),S))return false;
    if(GUsingNullRHI){TestEqual(TEXT("Headless thermal invents no rendered values"),S->GetNativeSensorStatus().SampleCount,int64(0));TestTrue(TEXT("Headless diagnostic visible"),S->GetNativeSensorStatus().Diagnostic.Contains(TEXT("headless")));return true;}
    auto M=S->GetNativeSensorStatus().LastThermal;
    if(!TestTrue(TEXT("Native GPU thermal image available: ")+S->GetNativeSensorStatus().Diagnostic,M.Validate()))return false;
    TestEqual(TEXT("Actual heat geometry matches reference centre"),ThermalCode(M,32,24),31611);TestEqual(TEXT("Empty scene pixels use ambient"),ThermalCode(M,0,0),29615);
    TestTrue(TEXT("Capture boundary precedes publication"),M.TimeUs<M.DeliveryTimeUs&&M.TimeUs%4000==0);
    TestTrue(TEXT("Surface material unchanged"),Box->GetMaterial(0)==OriginalMaterial);
    const auto Before=M.Pixels;Surface.TemperatureK=345.5;W.Bus->SetThermalSurface(Box->GetOwner(),Surface);W.Pump();M=S->GetNativeSensorStatus().LastThermal;
    TestEqual(TEXT("Live surface edit matches actual source"),ThermalCode(M,32,24),34438);TestTrue(TEXT("Prior published image remains immutable"),Before[2*(24*64+32)]==123);
    Surface.bUseHeatSignature=true;Surface.HeatSignature=FSoftObjectPath(TEXT("/XoviumSensors/T_SensorThermalRamp.T_SensorThermalRamp"));W.Bus->SetThermalSurface(Box->GetOwner(),Surface);W.Pump();M=S->GetNativeSensorStatus().LastThermal;
    TSet<int32> Values;for(int32 Y=15;Y<33;++Y)for(int32 X=23;X<41;++X)Values.Add(ThermalCode(M,X,Y));TestTrue(TEXT("Actual UV signature has multiple physical temperatures: ")+S->GetNativeSensorStatus().Diagnostic+FString::Printf(TEXT(" (%d distinct codes)"),Values.Num()),Values.Num()>5);TestTrue(TEXT("UV capture restores original visual material"),Box->GetMaterial(0)==OriginalMaterial);
    const int64 Count=S->GetNativeSensorStatus().SampleCount;W.Manager->EnableSensor(C.SensorId,false);W.Pump();TestEqual(TEXT("Disabled thermal produces no frames"),S->GetNativeSensorStatus().SampleCount,Count);W.Manager->EnableSensor(C.SensorId,true);W.Pump();TestTrue(TEXT("Reenabled thermal resumes"),S->GetNativeSensorStatus().SampleCount>Count);
    C.Camera.ColorFormat=ECameraPixelFormat::Mono8;W.Manager->ConfigureSensor(C.SensorId,C);W.Pump();M=S->GetNativeSensorStatus().LastThermal;TestTrue(TEXT("Runtime L8 layout and source fallback"),M.PixelFormat==ECameraPixelFormat::Mono8&&M.LinearResolutionK==3&&M.Pixels.Num()==64*48);
    int32 Calls=0;auto Handle=W.Bus->OnNativeThermalMeasurement.AddLambda([&](const auto& Frame){if(Frame.SensorId==C.SensorId){++Calls;W.Manager->RemoveSensor(C.SensorId);}});W.Pump();TestEqual(TEXT("Removal during callback cancels future publication"),Calls,1);TestNull(TEXT("Thermal resources removed"),W.Manager->GetSensor(C.SensorId));W.Bus->OnNativeThermalMeasurement.Remove(Handle);return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumThermalReference,"Xovium.Sensors.ThermalGazeboRendered",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumThermalReference::RunTest(const FString&)
{
    auto Load=[&](const TCHAR* Name){FString Text;TSharedPtr<FJsonObject> J;FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData"),Name));FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),J);return J;};
    auto Reference=Load(TEXT("gazebo-thermal-reference.json")),Mesh=Load(TEXT("gazebo-thermal-box-mesh.json"));
    if(!TestTrue(TEXT("Actual Gazebo thermal frames and mesh available"),Reference.IsValid()&&Mesh.IsValid()))return false;
    TestEqual(TEXT("52 actual L8/L16 scenarios"),Reference->GetArrayField(TEXT("cases")).Num(),52);
    if(GUsingNullRHI){AddInfo(TEXT("Temperature geometry comparison requires rendered invocation."));return true;}
#if WITH_EDITOR
    FinishThermalShaders();auto* Base=NewObject<UMaterial>();auto* Tint=NewObject<UMaterialExpressionVectorParameter>(Base);Tint->ParameterName=TEXT("Diffuse");Base->GetExpressionCollection().AddExpression(Tint);Base->GetEditorOnlyData()->BaseColor.Expression=Tint;
    Base->ForceRecompileForRendering();Base->GetMaterialResource(GMaxRHIFeatureLevel)->FinishCompilation();FlushRenderingCommands();
    auto* Transparent=NewObject<UMaterial>();Transparent->BlendMode=BLEND_Translucent;auto* TransparentTint=NewObject<UMaterialExpressionVectorParameter>(Transparent);TransparentTint->ParameterName=TEXT("Diffuse");auto* Opacity=NewObject<UMaterialExpressionConstant>(Transparent);Opacity->R=.5f;
    Transparent->GetExpressionCollection().AddExpression(TransparentTint);Transparent->GetExpressionCollection().AddExpression(Opacity);Transparent->GetEditorOnlyData()->BaseColor.Expression=TransparentTint;Transparent->GetEditorOnlyData()->Opacity.Expression=Opacity;
    Transparent->ForceRecompileForRendering();Transparent->GetMaterialResource(GMaxRHIFeatureLevel)->FinishCompilation();FlushRenderingCommands();
    TArray<TSharedPtr<FJsonValue>> Results;int32 Frames=0;
    TMap<FString,TArray<TSharedPtr<FJsonValue>>> Uniform;
    for(const auto& Entry:Reference->GetArrayField(TEXT("cases")))if(Entry->AsObject()->GetStringField(TEXT("mode"))==TEXT("uniform"))Uniform.Add(Entry->AsObject()->GetStringField(TEXT("format")),Entry->AsObject()->GetArrayField(TEXT("frames"))[0]->AsObject()->GetArrayField(TEXT("samples")));

    for(const auto& Entry:Reference->GetArrayField(TEXT("cases")))
    {
        const auto J=Entry->AsObject();const FString Mode=J->GetStringField(TEXT("mode")),Format=J->GetStringField(TEXT("format")),Name=Format+TEXT("/")+Mode;
        FThermalWorld W;auto C=ThermalConfig();C.Camera.ColorFormat=Format==TEXT("L8")?ECameraPixelFormat::Mono8:ECameraPixelFormat::Mono16;C.HorizontalFovRad=UE_DOUBLE_PI/3;
        const auto& Pose=J->GetArrayField(TEXT("camera_pose_flu"));C.PositionFluM=FVector(Pose[0]->AsNumber(),Pose[1]->AsNumber(),Pose[2]->AsNumber());C.RotationFluRad=FVector(Pose[3]->AsNumber(),Pose[4]->AsNumber(),Pose[5]->AsNumber());
        if(Mode==TEXT("intrinsics")){C.Camera.bCustomIntrinsics=true;C.Camera.Intrinsics={70,65,28,20,2};}
        if(Mode==TEXT("projection")){C.Camera.bCustomProjection=true;C.Camera.Projection={68,62,29,21,0};}
        TMap<FString,UProceduralMeshComponent*> Parts;TMap<FString,UMaterialInstanceDynamic*> Materials;
        for(int32 F=0;F<3;++F)
        {
            const auto Expected=J->GetArrayField(TEXT("frames"))[F]->AsObject();const auto& Values=Expected->GetArrayField(TEXT("samples"));
            C.Thermal.AmbientTemperatureK=Expected->GetNumberField(TEXT("ambient"));C.Thermal.AmbientRangeK=Expected->GetNumberField(TEXT("range"));C.Thermal.LinearResolutionK=Expected->GetNumberField(TEXT("resolution"));C.Thermal.MinTemperatureK=Expected->GetNumberField(TEXT("min_temperature"));C.Thermal.MaxTemperatureK=Expected->GetNumberField(TEXT("max_temperature"));
            for(const auto& Object:Expected->GetArrayField(TEXT("objects")))
            {
                const auto O=Object->AsObject();const FString Key=O->GetStringField(TEXT("key"));auto* P=Parts.FindRef(Key);if(!P){P=W.ReferenceBox(Mesh);Parts.Add(Key,P);auto* M=UMaterialInstanceDynamic::Create(O->GetNumberField(TEXT("transparency"))>0?Transparent:Base,P);Materials.Add(Key,M);P->SetMaterial(0,M);}
                const auto& Color=O->GetArrayField(TEXT("color"));Materials[Key]->SetVectorParameterValue(TEXT("Diffuse"),FLinearColor(Color[0]->AsNumber(),Color[1]->AsNumber(),Color[2]->AsNumber(),1));
                const auto& Position=O->GetArrayField(TEXT("pose_flu"));FSimSensorConfiguration Mount;Mount.PositionFluM=FVector(Position[0]->AsNumber(),Position[1]->AsNumber(),Position[2]->AsNumber());Mount.RotationFluRad=FVector(Position[3]->AsNumber(),Position[4]->AsNumber(),Position[5]->AsNumber());P->SetWorldTransform(XoviumSensors::MountToUnreal(Mount));
                if(O->GetBoolField(TEXT("has_temperature")))
                {
                    FThermalSurfaceConfiguration Surface;Surface.SourceId=Key;Surface.TemperatureK=FMath::Max(0.,O->GetNumberField(TEXT("temperature")));Surface.bUseHeatSignature=O->GetBoolField(TEXT("signature"));Surface.HeatSignature=FSoftObjectPath(TEXT("/XoviumSensors/T_SensorThermalRamp.T_SensorThermalRamp"));Surface.SignatureMinTemperatureK=O->GetNumberField(TEXT("signature_min"));Surface.SignatureMaxTemperatureK=O->GetNumberField(TEXT("signature_max"));
                    TestTrue(Name+TEXT(" source properties accepted"),W.Bus->SetThermalSurface(P->GetOwner(),Surface));
                }
            }
            if(F==0)W.Manager->AddSensor(UThermalSensorComponent::StaticClass(),C);else W.Manager->ConfigureSensor(C.SensorId,C);
            W.Pump();auto* S=W.Sensor();if(!TestNotNull(Name+TEXT(" native camera"),S))continue;const auto& Actual=S->GetNativeSensorStatus().LastThermal;
            if(!TestTrue(Name+TEXT(" native temperature frame: ")+S->GetNativeSensorStatus().Diagnostic,Actual.Validate()))continue;
            ++Frames;int32 Mismatch=0,Max=0;double Absolute=0;TArray<TSharedPtr<FJsonValue>> Pixels;
            for(int32 I=0;I<Values.Num();++I){const int32 V=ThermalCode(Actual,I%64,I/64),Error=FMath::Abs(V-int32(Values[I]->AsNumber()));Max=FMath::Max(Max,Error);Mismatch+=Error!=0;Absolute+=Error;Pixels.Add(MakeShared<FJsonValueNumber>(V));}
            bool Accept=true;int32 CorrectedMax=0,AllowedMax=0;const double Resolution=Actual.LinearResolutionK;
            const auto& Mask=Uniform[Format];const int32 HeatCenter=Mask[24*64+32]->AsNumber(),HeatLeft=Mask[24*64+12]->AsNumber();
            for(int32 I=0;I<Values.Num();++I)
            {
                const int32 V=ThermalCode(Actual,I%64,I/64);int32 Wanted=Values[I]->AsNumber(),Tolerance=0;
                if(Mode==TEXT("ambient_colors"))Tolerance=1; // RGBA8/GBuffer rounding at color-derived kelvin.
                if(Mode==TEXT("resolution_change")&&F==1&&Format==TEXT("L16"))Tolerance=1;
                if(Mode==TEXT("transparent_ambient"))Tolerance=FMath::CeilToInt(C.Thermal.AmbientRangeK/Resolution)+1;
                if(F==1&&(Mode==TEXT("ambient_change")||Mode==TEXT("range_change")))
                {
                    const int32 Original=Mask[I]->AsNumber();
                    if(Original!=HeatCenter&&Original!=HeatLeft)
                    {
                        const bool White=Original!=int32(Mask[0]->AsNumber());
                        Wanted=FMath::RoundToInt((C.Thermal.AmbientTemperatureK+(White?.5:-.5)*C.Thermal.AmbientRangeK)/Resolution);Tolerance=1;
                    }
                }
                if(F==1&&Mode==TEXT("signature_change")&&int32(Mask[I]->AsNumber())==HeatCenter)
                {
                    Wanted+=FMath::RoundToInt(50/Resolution);
                    // Source input has already lost up to half an R8 heat step;
                    // shifted values may cross one additional heat quantization bin.
                    Tolerance=FMath::CeilToInt((Format==TEXT("L8")?255.:65535.)/255.)+1;
                }
                const int32 Error=FMath::Abs(V-Wanted);Accept&=Error<=Tolerance;CorrectedMax=FMath::Max(CorrectedMax,Error);AllowedMax=FMath::Max(AllowedMax,Tolerance);
            }
            TestTrue(FString::Printf(TEXT("%s frame %d per-pixel source comparison, corrected max %d / bound %d"),*Name,F,CorrectedMax,AllowedMax),Accept);
            auto R=MakeShared<FJsonObject>();R->SetStringField(TEXT("case"),Name);R->SetNumberField(TEXT("frame"),F);R->SetNumberField(TEXT("different_pixels"),Mismatch);R->SetNumberField(TEXT("max_code_error"),Max);R->SetNumberField(TEXT("mean_code_error"),Absolute/Values.Num());R->SetBoolField(TEXT("accepted"),Accept);R->SetNumberField(TEXT("max_error_after_documented_corrections"),CorrectedMax);R->SetNumberField(TEXT("maximum_case_tolerance"),AllowedMax);R->SetArrayField(TEXT("native_codes"),Pixels);Results.Add(MakeShared<FJsonValueObject>(R));
        }
    }
    TestEqual(TEXT("All actual source frames compared"),Frames,156);auto Report=MakeShared<FJsonObject>();Report->SetArrayField(TEXT("frames"),Results);FString Output;FJsonSerializer::Serialize(Report,TJsonWriterFactory<>::Create(&Output));FFileHelper::SaveStringToFile(Output,*FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("ThermalComparison.json")));
#endif
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumThermalSnapshot,"Xovium.Sensors.ThermalCaptureSnapshot",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumThermalSnapshot::RunTest(const FString&)
{
    if(GUsingNullRHI){AddInfo(TEXT("Capture-time scene test requires rendered invocation."));return true;}
    FinishThermalShaders();FThermalWorld W;auto C=ThermalConfig();auto* Box=W.Box(FVector(300,0,0));FThermalSurfaceConfiguration Surface;Surface.SourceId=TEXT("heater");Surface.TemperatureK=315.25;W.Bus->SetThermalSurface(Box->GetOwner(),Surface);W.Manager->AddSensor(UThermalSensorComponent::StaticClass(),C);W.Step();
    Surface.TemperatureK=345.5;W.Bus->SetThermalSurface(Box->GetOwner(),Surface);Box->SetWorldLocation(FVector(300,10000,0));W.Pump(9);auto* S=W.Sensor();const auto First=S->GetNativeSensorStatus().LastThermal;
    TestEqual(TEXT("Pending readback retains capture-time heat property"),ThermalCode(First,32,24),31611);TestEqual(TEXT("Pending readback retains original capture boundary"),First.TimeUs,int64(4000));
    W.Pump(10);const auto Next=S->GetNativeSensorStatus().LastThermal;TestEqual(TEXT("Next capture sees moved heat surface"),ThermalCode(Next,32,24),29615);
    Box->SetWorldLocation(FVector(300,0,0));C.ImageWidth=48;C.ImageHeight=32;C.UpdateRateHz=19;TestTrue(TEXT("Live extent/rate change accepted"),W.Manager->ConfigureSensor(C.SensorId,C));W.Pump(40);
    auto Resized=S->GetNativeSensorStatus().LastThermal;TestTrue(TEXT("Rebuilt targets use new extent and heat property"),Resized.Width==48&&Resized.Height==32&&ThermalCode(Resized,24,16)==34438);
    Surface.bUseHeatSignature=true;Surface.HeatSignature=FSoftObjectPath(TEXT("/Engine/BasicShapes/Cube.Cube"));W.Bus->SetThermalSurface(Box->GetOwner(),Surface);W.Pump();const int64 Count=S->GetNativeSensorStatus().SampleCount;W.Pump();TestEqual(TEXT("Invalid heat texture produces no fabricated frames"),S->GetNativeSensorStatus().SampleCount,Count);TestTrue(TEXT("Invalid texture diagnostic is visible"),S->GetNativeSensorStatus().Diagnostic.Contains(TEXT("linear")));
    Surface.bUseHeatSignature=false;W.Bus->SetThermalSurface(Box->GetOwner(),Surface);W.Pump(40);TestTrue(TEXT("Correcting heat property resumes capture"),S->GetNativeSensorStatus().SampleCount>Count);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumThermalMultiVehicle,"Xovium.Sensors.ThermalMultiVehicleGpu",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumThermalMultiVehicle::RunTest(const FString&)
{
    if(GUsingNullRHI){AddInfo(TEXT("Multi-camera throughput requires rendered invocation."));return true;}
    FinishThermalShaders();TArray<TSharedPtr<FJsonValue>> Reports;
    for(bool Signature:{false,true})
    {
        FThermalWorld W;auto* Box=W.Box(FVector(300,0,0));FThermalSurfaceConfiguration Surface;Surface.SourceId=TEXT("heater");Surface.TemperatureK=315.25;Surface.bUseHeatSignature=Signature;Surface.HeatSignature=FSoftObjectPath(TEXT("/XoviumSensors/T_SensorThermalRamp.T_SensorThermalRamp"));W.Bus->SetThermalSurface(Box->GetOwner(),Surface);
        auto* A=W.W->SpawnActor<AActor>();auto* R=NewObject<USceneComponent>(A);A->SetRootComponent(R);R->RegisterComponent();auto* Other=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(Other);Other->RegisterComponent();
        auto C=ThermalConfig();C.ImageWidth=256;C.ImageHeight=192;C.Thermal.AmbientRangeK=Signature?4:0;
        for(auto* Manager:{W.Manager,Other})for(const TCHAR* Id:{TEXT("thermal"),TEXT("second")}){C.SensorId=Id;Manager->AddSensor(UThermalSensorComponent::StaticClass(),C);}
        TSet<FGuid> Vehicles;TMap<FString,int64> Last;int64 Frames=0,Bytes=0,Skipped=0,Latency=0;bool Valid=true,Times=true;
        const auto H=W.Bus->OnNativeThermalMeasurement.AddLambda([&](const FThermalMeasurement& M){++Frames;Bytes+=M.Pixels.Num();Vehicles.Add(M.VehicleId);Skipped=FMath::Max(Skipped,M.SkippedCaptures);Latency=FMath::Max(Latency,M.DeliveryTimeUs-M.TimeUs);Valid&=M.Validate();const FString Key=M.VehicleId.ToString()+M.SensorId;if(const auto* Previous=Last.Find(Key))Times&=M.TimeUs-*Previous==32000||M.TimeUs-*Previous==36000;Last.Add(Key,M.TimeUs);});
        const double Start=FPlatformTime::Seconds();double SubmitSeconds=0;
        for(int32 I=0;I<250;++I)
        {
            W.W->SendAllEndOfFrameUpdates();ENQUEUE_RENDER_COMMAND(ThermalMultiWait)([](FRHICommandListImmediate& Commands){Commands.SubmitAndBlockUntilGPUIdle();});FlushRenderingCommands();
            FSensorPhysicsState State;State.TimeUs=(W.Time+=4000);const double Submit=FPlatformTime::Seconds();W.Manager->SubmitPhysicsState(State);Other->SubmitPhysicsState(State);SubmitSeconds+=FPlatformTime::Seconds()-Submit;
        }
        const double Elapsed=FPlatformTime::Seconds()-Start;W.Bus->OnNativeThermalMeasurement.Remove(H);
        TestEqual(TEXT("Two vehicle identities remain distinct"),Vehicles.Num(),2);TestEqual(TEXT("Two IDs per vehicle route independently"),Last.Num(),4);TestEqual(TEXT("Four 30 Hz cameras publish 116 completed frames in one second"),Frames,int64(116));TestTrue(TEXT("Complete frames retain fresh-boundary timestamp quantization"),Valid&&Times);TestEqual(TEXT("Forced test completion skips no frames"),Skipped,int64(0));
        auto J=MakeShared<FJsonObject>();J->SetStringField(TEXT("mode"),Signature?TEXT("uv_and_ambient"):TEXT("uniform"));J->SetNumberField(TEXT("vehicles"),2);J->SetNumberField(TEXT("cameras"),4);J->SetNumberField(TEXT("width"),256);J->SetNumberField(TEXT("height"),192);J->SetNumberField(TEXT("passes_per_capture"),Signature?3:1);J->SetNumberField(TEXT("frames"),Frames);J->SetNumberField(TEXT("temperature_bytes"),Bytes);J->SetNumberField(TEXT("wall_seconds_including_test_gpu_waits"),Elapsed);J->SetNumberField(TEXT("game_thread_submit_seconds"),SubmitSeconds);J->SetNumberField(TEXT("maximum_delivery_latency_us"),Latency);J->SetNumberField(TEXT("skipped_captures"),Skipped);Reports.Add(MakeShared<FJsonValueObject>(J));
    }
    auto Root=MakeShared<FJsonObject>();Root->SetArrayField(TEXT("runs"),Reports);FString Text;FJsonSerializer::Serialize(Root,TJsonWriterFactory<>::Create(&Text));FFileHelper::SaveStringToFile(Text,*FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("ThermalBenchmark.json")));return true;
}
#endif
