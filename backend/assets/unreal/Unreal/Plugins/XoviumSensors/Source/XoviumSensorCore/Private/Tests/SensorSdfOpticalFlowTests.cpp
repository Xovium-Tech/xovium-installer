#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "SensorSdfLibrary.h"
#include "SensorManagerComponent.h"
#include "SimSensorComponent.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"
#include "Serialization/JsonSerializer.h"
namespace
{
FString FlowExample()
{
    FString Xml;FFileHelper::LoadFileToString(Xml,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/sdf-optical-flow-example.sdf")));return Xml;
}
FString FlowIssues(const TArray<FSensorSdfDiagnostic>& Ds,bool ErrorsOnly=true)
{
    FString Text;for(const auto& D:Ds)if(!ErrorsOnly||D.Severity==ESensorSdfSeverity::Error)Text+=D.Path+TEXT(": ")+D.Message+TEXT("; ");return Text;
}
TSharedPtr<FJsonValue> FlowSourceValue(TSharedPtr<FJsonObject> Node,const FString& Path)
{
    TArray<FString> Parts;Path.ParseIntoArray(Parts,TEXT("/"),true);
    for(const auto& Part:Parts)
    {
        TSharedPtr<FJsonObject> Next;for(const auto& C:Node->GetArrayField(TEXT("children")))if(C->AsObject()->GetStringField(TEXT("name"))==Part){Next=C->AsObject();break;}
        if(!Next)return nullptr;Node=Next;
    }
    return Node->GetObjectField(TEXT("value"))->TryGetField(TEXT("value"));
}
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FSdfOpticalFlowSource,"Xovium.Sensors.SdfOpticalFlowSource",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FSdfOpticalFlowSource::RunTest(const FString&)
{
    FString Text;TSharedPtr<FJsonObject> Fixture;
    if(!TestTrue(TEXT("Actual SDFormat fixture"),FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/px4-optical-flow-sdf-reference.json")))&&FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),Fixture)))return false;
    int32 Compared=0;
    for(const auto& Entry:Fixture->GetArrayField(TEXT("cases")))
    {
        const auto Case=Entry->AsObject();const FString Name=Case->GetStringField(TEXT("name"));FSensorSdfImportOptions Options;FSimSensorConfiguration C;TArray<FSensorSdfDiagnostic> Issues;
        if(!TestTrue(Name+TEXT(" import: ")+FlowIssues(Issues),USensorSdfLibrary::ParseSensor(Case->GetStringField(TEXT("fragment")),Options,C,Issues))){AddError(FlowIssues(Issues));continue;}
        ++Compared;const auto Source=Case->GetArrayField(TEXT("sensors"))[0]->AsObject();const auto Typed=Source->GetObjectField(TEXT("typed_element"));
        TestEqual(Name+TEXT(" native flow kind"),C.Kind,ESimSensorKind::OpticalFlow);TestEqual(Name+TEXT(" source camera classification"),C.Sdf.SourceType,Source->GetStringField(TEXT("type")));
        TestEqual(Name+TEXT(" ID"),C.SensorId,Source->GetStringField(TEXT("name")));TestEqual(Name+TEXT(" capture rate"),C.UpdateRateHz,Source->GetNumberField(TEXT("update_rate")));
        TestEqual(Name+TEXT(" camera width"),C.ImageWidth,int32(FlowSourceValue(Typed,TEXT("camera/image/width"))->AsNumber()));TestEqual(Name+TEXT(" camera height"),C.ImageHeight,int32(FlowSourceValue(Typed,TEXT("camera/image/height"))->AsNumber()));
        TestEqual(Name+TEXT(" L8 source normalized alias"),FlowSourceValue(Typed,TEXT("camera/image/format"))->AsString(),FString(TEXT("L_INT8")));TestEqual(Name+TEXT(" native Mono8"),C.Camera.ColorFormat,ECameraPixelFormat::Mono8);
        TestEqual(Name+TEXT(" HFOV"),C.HorizontalFovRad,FlowSourceValue(Typed,TEXT("camera/horizontal_fov"))->AsNumber());TestEqual(Name+TEXT(" near"),C.MinRangeM,FlowSourceValue(Typed,TEXT("camera/clip/near"))->AsNumber());TestEqual(Name+TEXT(" far"),C.MaxRangeM,FlowSourceValue(Typed,TEXT("camera/clip/far"))->AsNumber());
        TestEqual(Name+TEXT(" noise mean"),C.Camera.NoiseMean,FlowSourceValue(Typed,TEXT("camera/noise/mean"))->AsNumber());TestEqual(Name+TEXT(" noise sigma"),C.Camera.NoiseStdDev,FlowSourceValue(Typed,TEXT("camera/noise/stddev"))->AsNumber());
        const auto Rate=FlowSourceValue(Typed,TEXT("plugin/outputRate"));const int32 DeclaredRate=Rate?FCString::Atoi(*Rate->AsString()):20; // Default audited from Classic header, not inferred from SDFormat.
        TestEqual(Name+TEXT(" plugin output rate"),C.OpticalFlow.OutputRateHz,DeclaredRate<=0?C.UpdateRateHz:double(DeclaredRate));TestEqual(Name+TEXT(" declared output metadata"),C.Sdf.Properties.FindRef(TEXT("optical_flow.outputRate")),FString::FromInt(DeclaredRate));
        const auto Gyro=FlowSourceValue(Typed,TEXT("plugin/hasGyro"));TestEqual(Name+TEXT(" gyro flag and audited default"),C.OpticalFlow.bGyroEnabled,!Gyro||Gyro->AsString()==TEXT("true"));
        TestEqual(Name+TEXT(" plugin category"),C.Sdf.Properties.FindRef(TEXT("plugin.classification")),FString(TEXT("community-px4-extension")));
        for(const auto* Key:{TEXT("robotNamespace"),TEXT("gyroTopic")})
        {const auto V=FlowSourceValue(Typed,FString(TEXT("plugin/"))+Key);if(V)TestEqual(Name+TEXT(" transport metadata ")+Key,C.Sdf.Properties.FindRef(FString(TEXT("optical_flow."))+Key),V->AsString());}
        const auto& P=Source->GetArrayField(TEXT("position"));const auto& Q=Source->GetArrayField(TEXT("quaternion_xyzw"));
        TestTrue(Name+TEXT(" mount metres"),C.PositionFluM.Equals(FVector(P[0]->AsNumber(),P[1]->AsNumber(),P[2]->AsNumber()),1.e-12));TestTrue(Name+TEXT(" mount orientation"),XoviumSensors::FluRotation(C.RotationFluRad).Equals(FQuat(Q[0]->AsNumber(),Q[1]->AsNumber(),Q[2]->AsNumber(),Q[3]->AsNumber()),1.e-12));
        TestTrue(Name+TEXT(" source differences explained"),FlowIssues(Issues,false).Contains(TEXT("simulation capture time")));
        if(C.OpticalFlow.bGyroEnabled)TestTrue(Name+TEXT(" ideal gyro difference explicit"),FlowIssues(Issues,false).Contains(TEXT("ideal shared physics")));
    }
    TestEqual(TEXT("All ten actual source DOM cases compared"),Compared,10);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FSdfOpticalFlowValidation,"Xovium.Sensors.SdfOpticalFlowValidation",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FSdfOpticalFlowValidation::RunTest(const FString&)
{
    const FString Xml=FlowExample();if(!TestFalse(TEXT("Shipped example exists"),Xml.IsEmpty()))return false;
    const TArray<TPair<FString,FString>> Mutations={
        {TEXT("<outputRate>20</outputRate>"),TEXT("<outputRate>20.5</outputRate>")},
        {TEXT("<outputRate>20</outputRate>"),TEXT("<outputRate>nan</outputRate>")},
        {TEXT("<outputRate>20</outputRate>"),TEXT("<outputRate>2147483648</outputRate>")},
        {TEXT("<outputRate>20</outputRate>"),TEXT("<outputRate>101</outputRate>")},
        {TEXT("<outputRate>20</outputRate>"),TEXT("<outputRate>20</outputRate><outputRate>30</outputRate>")},
        {TEXT("<hasGyro>true</hasGyro>"),TEXT("<hasGyro>maybe</hasGyro>")},
        {TEXT("<width>64</width>"),TEXT("<width>128</width>")},
        {TEXT("<format>L8</format>"),TEXT("<format>R8G8B8</format>")},
        {TEXT("type=\"camera\""),TEXT("type=\"depth_camera\"")},
        {TEXT("<type>gnomonical</type>"),TEXT("<type>equidistant</type>")},
        {TEXT("libgazebo_opticalflow_plugin.so"),TEXT("unrecognized.so")},
        {TEXT("name=\"image_flow\""),TEXT("name=\"\"")},
        {TEXT("</plugin>"),TEXT("<unknown>1</unknown></plugin>")},
        {TEXT("</plugin>"),TEXT("</plugin><plugin name=\"duplicate\" filename=\"libgazebo_opticalflow_plugin.so\"/>")}};
    FSensorSdfImportOptions O;TArray<FSensorSdfDiagnostic> D;FSimSensorConfiguration C;C.SensorId=TEXT("sentinel");C.Seed=123;
    for(const auto& M:Mutations)
    {
        TestFalse(TEXT("Invalid plugin import rejected: ")+M.Value,USensorSdfLibrary::ParseSensor(Xml.Replace(*M.Key,*M.Value),O,C,D));TestEqual(TEXT("Rejected import preserves output ID"),C.SensorId,FString(TEXT("sentinel")));TestEqual(TEXT("Rejected import preserves seed"),C.Seed,123);TestFalse(TEXT("Explicit error"),FlowIssues(D).IsEmpty());
    }
    const FString EveryStep=Xml.Replace(TEXT("<update_rate>100</update_rate>"),TEXT("<update_rate>0</update_rate>")).Replace(TEXT("<outputRate>20</outputRate>"),TEXT("<outputRate>0</outputRate>"));
    TestTrue(TEXT("Zero rates use provider boundary"),USensorSdfLibrary::ParseSensor(EveryStep,O,C,D));TestEqual(TEXT("Effective capture"),C.UpdateRateHz,250.);TestEqual(TEXT("Effective output"),C.OpticalFlow.OutputRateHz,250.);
    O.PhysicsRateHz=1000;TestFalse(TEXT("No implicit clamp above native capture limit"),USensorSdfLibrary::ParseSensor(EveryStep,O,C,D));
    O.PhysicsRateHz=250;O.ParentMount.PositionFluM=FVector(1,2,3);O.ParentMount.RotationFluRad=FVector(.2,-.3,.4);
    TestTrue(TEXT("Rigid parent flow mount resolves"),USensorSdfLibrary::ParseSensor(Xml,O,C,D));const FQuat Parent=XoviumSensors::FluRotation(O.ParentMount.RotationFluRad);
    TestTrue(TEXT("Parent offset composed"),C.PositionFluM.Equals(O.ParentMount.PositionFluM+Parent.RotateVector(FVector(.12,0,-.08)),1.e-12));TestTrue(TEXT("Parent rotation composed"),XoviumSensors::FluRotation(C.RotationFluRad).Equals(Parent*XoviumSensors::FluRotation(FVector(0,UE_DOUBLE_PI/2,0)),1.e-12));
    O.ParentMount.bRigidlyAttached=false;TestFalse(TEXT("Articulated flow parent rejected"),USensorSdfLibrary::ParseSensor(Xml,O,C,D));return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FSdfOpticalFlowManager,"Xovium.Sensors.SdfOpticalFlowManager",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FSdfOpticalFlowManager::RunTest(const FString&)
{
    auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
    UWorld* World=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);auto* Actor=World->SpawnActor<AActor>();auto* Root=NewObject<USceneComponent>(Actor);Actor->SetRootComponent(Root);Root->RegisterComponent();
    auto* Manager=NewObject<USensorManagerComponent>(Actor);Actor->AddInstanceComponent(Manager);Manager->RegisterComponent();
    const FString Xml=FlowExample();FSensorSdfImportOptions O;O.bEnabled=false;O.Seed=721;O.IdPrefix=TEXT("imported-");TArray<FString> Ids;TArray<FSensorSdfDiagnostic> D;
    TestFalse(TEXT("Bad batch leaves queue untouched"),Manager->ImportSdfSensors({Xml,TEXT("<bad/>")},O,false,Ids,D));TestFalse(TEXT("No partial creation queued"),Manager->HasPendingChanges());
    TestTrue(TEXT("Flow imported through shared manager"),Manager->ImportSdfSensors({Xml},O,false,Ids,D));TestEqual(TEXT("Deferred creation"),Manager->GetAllSensors().Num(),0);
    FSensorPhysicsState S;S.TimeUs=4000;Manager->SubmitPhysicsState(S);auto* Sensor=Manager->GetSensor(TEXT("imported-flow"));
    if(TestNotNull(TEXT("Imported flow component"),Sensor))
    {
        TestEqual(TEXT("Native rendering class selected"),Sensor->GetClass()->GetName(),FString(TEXT("OpticalFlowSensorComponent")));TestFalse(TEXT("Disabled import can be configured headlessly"),Sensor->Configuration.bEnabled);TestEqual(TEXT("Explicit seed"),Sensor->Configuration.Seed,721);
        const auto Before=Sensor->Configuration;Manager->SetProfileIdentity(TEXT("sdf-flow-")+FGuid::NewGuid().ToString(EGuidFormats::Digits),0);const FString Profile=Manager->GetProfilePath();
        TestTrue(TEXT("Imported flow profile saved"),Manager->SaveSensorConfiguration());TestTrue(TEXT("Profile reload queued"),Manager->LoadSensorConfiguration());S.TimeUs=8000;Manager->SubmitPhysicsState(S);Sensor=Manager->GetSensor(TEXT("imported-flow"));
        if(TestNotNull(TEXT("Profile restores flow"),Sensor))
        {
            TestEqual(TEXT("Profile class"),Sensor->GetClass()->GetName(),FString(TEXT("OpticalFlowSensorComponent")));TestEqual(TEXT("Profile flow rate"),Sensor->Configuration.OpticalFlow.OutputRateHz,Before.OpticalFlow.OutputRateHz);TestEqual(TEXT("Profile image noise"),Sensor->Configuration.Camera.NoiseStdDev,Before.Camera.NoiseStdDev);
            TestTrue(TEXT("Profile mount"),Sensor->Configuration.RotationFluRad.Equals(Before.RotationFluRad,1.e-12));TestEqual(TEXT("Profile preserves all plugin metadata"),Sensor->Configuration.Sdf.Properties.Num(),Before.Sdf.Properties.Num());for(const auto& Pair:Before.Sdf.Properties)TestEqual(TEXT("Profile property ")+Pair.Key,Sensor->Configuration.Sdf.Properties.FindRef(Pair.Key),Pair.Value);
        }
        IFileManager::Get().Delete(*Profile);
        TestFalse(TEXT("Invalid replacement rejected"),Manager->ImportSdfSensors({Xml.Replace(TEXT("<outputRate>20</outputRate>"),TEXT("<outputRate>101</outputRate>"))},O,true,Ids,D));TestEqual(TEXT("Active configuration preserved"),Manager->GetAllSensors().Num(),1);
        TestTrue(TEXT("Removal queued"),Manager->RemoveSensor(TEXT("imported-flow")));S.TimeUs=12000;Manager->SubmitPhysicsState(S);TestEqual(TEXT("Removed at boundary"),Manager->GetAllSensors().Num(),0);
    }
    World->DestroyWorld(false);return true;
}
#endif
