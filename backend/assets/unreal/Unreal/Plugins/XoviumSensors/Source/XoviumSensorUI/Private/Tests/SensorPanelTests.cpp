#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "SensorManagerWidget.h"
#include "TouchSensorComponent.h"
#include "Components/TextBlock.h"
#include "Components/VerticalBox.h"
#include "Blueprint/WidgetTree.h"
#include "SensorManagerComponent.h"
#include "SensorWorldSubsystem.h"
#include "StandardSensorComponents.h"
#include "ImuSensorComponent.h"
#include "DvlSensorComponent.h"
#include "ForceTorqueSensorComponent.h"
#include "Components/EditableTextBox.h"
#include "Components/Button.h"
#include "Components/ComboBoxString.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "UObject/UnrealType.h"
#include "Misc/Paths.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumFlowPanel,"Xovium.Sensors.PanelOpticalFlowConfiguration",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumFlowPanel::RunTest(const FString&)
{
    const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
    auto* W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);
    auto* A=W->SpawnActor<AActor>();auto* R=NewObject<USceneComponent>(A);A->SetRootComponent(R);R->RegisterComponent();auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();
    auto C=XoviumSensors::Defaults(ESimSensorKind::OpticalFlow);C.SensorId=TEXT("panel-flow");C.OpticalFlow.bExternalImages=true;M->AddSensor(USensorManagerComponent::ClassForKind(C.Kind),C);
    FSensorPhysicsState S;S.TimeUs=4000;M->SubmitPhysicsState(S);auto* Panel=NewObject<USensorManagerWidget>(W);Panel->SetManager(M);Panel->Initialize();auto Slate=Panel->TakeWidget();
    auto* P=FindFProperty<FMapProperty>(Panel->GetClass(),TEXT("Fields"));auto* Fields=P->ContainerPtrToValuePtr<TMap<FName,TObjectPtr<UEditableTextBox>>>(Panel);auto* Apply=Panel->FindFunction(TEXT("Apply"));
    auto* RowsProperty=FindFProperty<FMapProperty>(Panel->GetClass(),TEXT("Rows"));auto* Rows=RowsProperty->ContainerPtrToValuePtr<TMap<FName,TObjectPtr<UVerticalBox>>>(Panel);
    auto* Library=FindFProperty<FObjectProperty>(Panel->GetClass(),TEXT("AddKind"));auto* Choices=Cast<UComboBoxString>(Library->GetObjectPropertyValue_InContainer(Panel));
    TestTrue(TEXT("Optical flow is selectable in F4 library"),Choices&&Choices->FindOptionIndex(TEXT("optical_flow"))!=INDEX_NONE);
    if(!TestTrue(TEXT("Visible image and estimator controls"),Fields->Contains(TEXT("optical_flow"))&&(*Rows)[TEXT("optical_flow")]->IsVisible()&&(*Rows)[TEXT("camera")]->IsVisible()&&Apply)){Panel->ReleaseSlateResources(true);W->DestroyWorld(false);return false;}
    (*Fields)[TEXT("optical_flow")]->SetText(FText::FromString(TEXT(R"JSON({"outputRateHz":30,"features":35,"confidenceMultiplier":2,"bGyroEnabled":false,"bExternalImages":true})JSON")));
    (*Fields)[TEXT("camera")]->SetText(FText::FromString(TEXT(R"JSON({"colorFormat":"Mono8","noiseMean":0.001,"noiseStdDev":0.002})JSON")));
    Panel->ProcessEvent(Apply,nullptr);TestTrue(TEXT("Flow and camera settings queue together"),M->HasPendingChanges());S.TimeUs+=4000;M->SubmitPhysicsState(S);auto* Sensor=M->GetSensor(C.SensorId);
    TestTrue(TEXT("Flow and image parameters applied atomically"),Sensor&&Sensor->Configuration.OpticalFlow.OutputRateHz==30&&Sensor->Configuration.OpticalFlow.Features==35&&!Sensor->Configuration.OpticalFlow.bGyroEnabled&&Sensor->Configuration.Camera.NoiseStdDev==.002);
    for(const TCHAR* Bad:{TEXT(R"JSON({"features":3.5})JSON"),TEXT(R"JSON({"outputRateHz":101})JSON"),TEXT(R"JSON({"confidenceMultiplier":0})JSON"),TEXT(R"JSON({"bGyroEnabled":1})JSON"),TEXT(R"JSON({"feature":20})JSON"),TEXT(R"JSON({"features":20,"Features":30})JSON")})
    {(*Fields)[TEXT("optical_flow")]->SetText(FText::FromString(Bad));Panel->ProcessEvent(Apply,nullptr);TestFalse(TEXT("Invalid flow UI edit rejected before queueing"),M->HasPendingChanges());TestEqual(TEXT("Rejected edit preserves prior output rate"),Sensor->Configuration.OpticalFlow.OutputRateHz,30.0);}
    Panel->ReleaseSlateResources(true);W->DestroyWorld(false);return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumThermalPanel,"Xovium.Sensors.PanelThermalConfiguration",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumThermalPanel::RunTest(const FString&)
{
    const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
    auto* W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);
    auto* A=W->SpawnActor<AActor>();auto* Root=NewObject<USceneComponent>(A);A->SetRootComponent(Root);Root->RegisterComponent();
    auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();auto C=XoviumSensors::Defaults(ESimSensorKind::ThermalCamera);C.SensorId=TEXT("panel-thermal");
    M->AddSensor(USensorManagerComponent::ClassForKind(C.Kind),C);FSensorPhysicsState State;State.TimeUs=4000;M->SubmitPhysicsState(State);
    auto* Panel=NewObject<USensorManagerWidget>(W);Panel->SetManager(M);Panel->Initialize();auto Slate=Panel->TakeWidget();
    auto* Property=FindFProperty<FMapProperty>(Panel->GetClass(),TEXT("Fields"));auto* Fields=Property->ContainerPtrToValuePtr<TMap<FName,TObjectPtr<UEditableTextBox>>>(Panel);auto* Apply=Panel->FindFunction(TEXT("Apply"));
    if(!TestTrue(TEXT("Thermal and calibration controls present"),Fields->Contains(TEXT("thermal"))&&Fields->Contains(TEXT("camera"))&&Apply)){Panel->ReleaseSlateResources(true);W->DestroyWorld(false);return false;}
    (*Fields)[TEXT("thermal")]->SetText(FText::FromString(TEXT(R"JSON({"bUseWorldAmbient":false,"ambientTemperatureK":301.25,"ambientRangeK":4,"linearResolutionK":0.02,"noiseStdDevK":0.5,"biasK":1,"bGazeboHeatQuantization":false})JSON")));
    Panel->ProcessEvent(Apply,nullptr);TestTrue(TEXT("Thermal panel queues an atomic edit"),M->HasPendingChanges());State.TimeUs+=4000;M->SubmitPhysicsState(State);auto* Sensor=M->GetSensor(C.SensorId);
    TestTrue(TEXT("Physical Kelvin settings apply through manager"),Sensor&&Sensor->Configuration.Thermal.AmbientTemperatureK==301.25&&Sensor->Configuration.Thermal.NoiseStdDevK==.5&&!Sensor->Configuration.Thermal.bGazeboHeatQuantization);
    for(const TCHAR* Bad:{TEXT(R"JSON({"noiseStdDevK":-1})JSON"),TEXT(R"JSON({"linearResolutionK":0})JSON"),TEXT(R"JSON({"ambientTemperatureK":"hot"})JSON"),TEXT(R"JSON({"noiseStdDveK":1})JSON")})
    {(*Fields)[TEXT("thermal")]->SetText(FText::FromString(Bad));Panel->ProcessEvent(Apply,nullptr);TestFalse(TEXT("Invalid thermal UI rejects before queueing"),M->HasPendingChanges());TestEqual(TEXT("Rejected UI edit preserves prior temperature"),Sensor->Configuration.Thermal.AmbientTemperatureK,301.25);}
    Panel->ReleaseSlateResources(true);W->DestroyWorld(false);return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumSensorPanel, "Xovium.Sensors.PanelAltimeterConfiguration", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FXoviumSensorPanel::RunTest(const FString&)
{
    const auto Init = UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false)
        .CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
    auto* World = UWorld::CreateWorld(EWorldType::Game, false, NAME_None, nullptr, true, ERHIFeatureLevel::Num, &Init);
    auto* Actor = World->SpawnActor<AActor>(); auto* Root = NewObject<USceneComponent>(Actor); Actor->SetRootComponent(Root); Root->RegisterComponent();
    auto* M = NewObject<USensorManagerComponent>(Actor); Actor->AddInstanceComponent(M); M->RegisterComponent();
    auto C = XoviumSensors::Defaults(ESimSensorKind::Altimeter); C.SensorId = TEXT("panel-altimeter"); C.UpdateRateHz = 250;
    M->AddSensor(UAltimeterSensorComponent::StaticClass(), C); FSensorPhysicsState S; S.TimeUs = 4000; M->SubmitPhysicsState(S);
    auto* Panel = NewObject<USensorManagerWidget>(World); Panel->SetManager(M); Panel->Initialize();
    // Exercise actual UMG field parsing and Apply, including fields not edited by this test.
    auto SlateWidget = Panel->TakeWidget();
    auto* FieldsProperty = FindFProperty<FMapProperty>(Panel->GetClass(), TEXT("Fields"));
    auto* Fields = FieldsProperty->ContainerPtrToValuePtr<TMap<FName, TObjectPtr<UEditableTextBox>>>(Panel);
    auto* Apply = Panel->FindFunction(TEXT("Apply"));
    if (!TestTrue(TEXT("Panel built altimeter/noise controls"), Fields->Contains(TEXT("alt_reference")) && Fields->Contains(TEXT("noise_models")) && Apply))
    { Panel->ReleaseSlateResources(true); World->DestroyWorld(false); return false; }
    (*Fields)[TEXT("alt_reference")]->SetText(FText::FromString(TEXT("42")));
    (*Fields)[TEXT("noise_models")]->SetText(FText::FromString(TEXT(R"JSON({"vertical_position":{"type":"Gaussian","mean":2,"stdDev":0}})JSON")));
    Panel->ProcessEvent(Apply, nullptr);
    TestTrue(TEXT("UI queues valid partial noise config"), M->HasPendingChanges());
    S.TimeUs += 4000; M->SubmitPhysicsState(S);
    auto* Sensor = M->GetSensor(C.SensorId);
    TestEqual(TEXT("UI reference applied"), Sensor->Configuration.AltimeterReferenceM, 42.0);
    TestEqual(TEXT("UI noise applies to measurement"), Sensor->GetSensorStatus().LastAltimeter.VerticalPositionM, -40.0);
    for (const TCHAR* Bad : {
        TEXT(R"JSON({"vertical_position":{"stdDve":1}})JSON"),
        TEXT(R"JSON({"vertical_position":{"type":256}})JSON"),
        TEXT(R"JSON({"vertical_position":{"stdDev":"bad"}})JSON"),
        TEXT(R"JSON({"vertical_position":{"stdDev":-1}})JSON"),
        TEXT(R"JSON({"unknown":{"type":"Gaussian"}})JSON")})
    {
        (*Fields)[TEXT("noise_models")]->SetText(FText::FromString(Bad)); Panel->ProcessEvent(Apply, nullptr);
        TestFalse(TEXT("Invalid noise UI edit is rejected before any configuration change"), M->HasPendingChanges());
        TestEqual(TEXT("Invalid edit preserves measurement"), Sensor->GetSensorStatus().LastAltimeter.VerticalPositionM, -40.0);
    }
    Panel->ReleaseSlateResources(true); World->DestroyWorld(false);
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumRealGpsPanel, "Xovium.Sensors.PanelRealGpsConfiguration", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FXoviumRealGpsPanel::RunTest(const FString&)
{
    const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
    auto* World=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);
    auto* A=World->SpawnActor<AActor>();auto* Root=NewObject<USceneComponent>(A);A->SetRootComponent(Root);Root->RegisterComponent();
    auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();
    auto C=XoviumSensors::Defaults(ESimSensorKind::Gps);C.SensorId=TEXT("panel-gps");M->AddSensor(UGpsSensorComponent::StaticClass(),C);
    FSensorPhysicsState S;S.TimeUs=4000;M->SubmitPhysicsState(S);
    auto* Panel=NewObject<USensorManagerWidget>(World);Panel->SetManager(M);Panel->Initialize();auto Slate=Panel->TakeWidget();
    auto* P=FindFProperty<FMapProperty>(Panel->GetClass(),TEXT("Fields"));auto* Fields=P->ContainerPtrToValuePtr<TMap<FName,TObjectPtr<UEditableTextBox>>>(Panel);
    auto* Apply=Panel->FindFunction(TEXT("Apply"));
    Panel->ProcessEvent(Apply,nullptr);TestTrue(TEXT("Unedited receiver fields round trip"),M->HasPendingChanges());S.TimeUs+=4000;M->SubmitPhysicsState(S);
    (*Fields)[TEXT("gps_frame")]->SetText(FText::FromString(TEXT("wgs84")));
    (*Fields)[TEXT("real_gps")]->SetText(FText::FromString(TEXT(R"JSON({"bEnabled":true,"quality":"Denied","spoofOffsetEnuM":{"x":5,"y":7,"z":9},"zones":[]})JSON")));
    Panel->ProcessEvent(Apply,nullptr);TestTrue(TEXT("Receiver JSON accepted"),M->HasPendingChanges());S.TimeUs+=100000;M->SubmitPhysicsState(S);
    auto* Sensor=M->GetSensor(C.SensorId);TestTrue(TEXT("Receiver enabled through panel"),Sensor->Configuration.RealGps.bEnabled);
    TestEqual(TEXT("WGS84 selected"),Sensor->Configuration.GpsGeoreference,EGpsGeoreference::Wgs84);
    TestTrue(TEXT("Nested vector preserved"),Sensor->Configuration.RealGps.SpoofOffsetEnuM.Equals(FVector(5,7,9)));
    TestFalse(TEXT("Denial visible in reading"),Sensor->GetSensorStatus().LastGps.bValidFix);
    for (const TCHAR* Bad:{TEXT(R"JSON({"bEnabled":"true"})JSON"),TEXT(R"JSON({"bEnabled":true,"quality":256})JSON"),TEXT(R"JSON({"bEnabled":true,"qualtiy":"Poor"})JSON"),TEXT(R"JSON({"bEnabled":true,"elevationMaskDeg":91})JSON"),TEXT(R"JSON({"gpsUtcLeapSeconds":1.5})JSON"),TEXT(R"JSON({"spoofOffsetEnuM":{"x":"bad"}})JSON"),TEXT(R"JSON({"zones":[{"raduisM":100}]})JSON"),TEXT(R"JSON({"bEnabled":true,"almanacPath":"missing-test-file.yuma"})JSON")})
    {
        (*Fields)[TEXT("real_gps")]->SetText(FText::FromString(Bad));Panel->ProcessEvent(Apply,nullptr);
        TestFalse(TEXT("Malformed receiver UI configuration rejected atomically"),M->HasPendingChanges());
        TestEqual(TEXT("Prior receiver configuration remains active"),Sensor->Configuration.RealGps.Quality,ERealGpsQuality::Denied);
    }
    Panel->ReleaseSlateResources(true);World->DestroyWorld(false);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumImuPanel, "Xovium.Sensors.PanelImuOrientationAndRate", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FXoviumImuPanel::RunTest(const FString&)
{
    const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
    auto* World=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);
    auto* A=World->SpawnActor<AActor>();auto* R=NewObject<USceneComponent>(A);A->SetRootComponent(R);R->RegisterComponent();auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();M->SetPhysicsRateHz(1000);
    FSimSensorConfiguration C;C.SensorId=TEXT("panel-imu");M->AddSensor(UImuSensorComponent::StaticClass(),C);FSensorPhysicsState S;S.TimeUs=1000;M->SubmitPhysicsState(S);
    auto* Panel=NewObject<USensorManagerWidget>(World);Panel->SetManager(M);Panel->Initialize();auto Slate=Panel->TakeWidget();
    auto* P=FindFProperty<FMapProperty>(Panel->GetClass(),TEXT("Fields"));auto* Fields=P->ContainerPtrToValuePtr<TMap<FName,TObjectPtr<UEditableTextBox>>>(Panel);auto* Apply=Panel->FindFunction(TEXT("Apply"));
    (*Fields)[TEXT("rate")]->SetText(FText::FromString(TEXT("1000")));(*Fields)[TEXT("imu_orientation")]->SetText(FText::FromString(TEXT("Custom")));(*Fields)[TEXT("imu_reference_rpy")]->SetText(FText::FromString(TEXT("0.3,-0.4,0.5")));
    Panel->ProcessEvent(Apply,nullptr);TestTrue(TEXT("Panel high-rate custom reference accepted"),M->HasPendingChanges());S.TimeUs+=1000;M->SubmitPhysicsState(S);
    auto* Sensor=M->GetSensor(C.SensorId);TestEqual(TEXT("Panel 1 kHz rate"),Sensor->Configuration.UpdateRateHz,1000.0);TestEqual(TEXT("Custom reference mode"),Sensor->Configuration.ImuOrientationReference,EImuOrientationReference::Custom);
    TestTrue(TEXT("Custom reference RPY"),Sensor->Configuration.ImuCustomReferenceRpyNedRad.Equals(FVector(.3,-.4,.5)));TestTrue(TEXT("Live orientation valid"),Sensor->GetSensorStatus().LastMeasurement.bHasOrientation);
    (*Fields)[TEXT("imu_orientation")]->SetText(FText::FromString(TEXT("GRAV_UP")));Panel->ProcessEvent(Apply,nullptr);TestFalse(TEXT("Unsupported reference is not silently interpreted"),M->HasPendingChanges());
    (*Fields)[TEXT("imu_orientation")]->SetText(FText::FromString(TEXT("Disabled")));Panel->ProcessEvent(Apply,nullptr);S.TimeUs+=1000;M->SubmitPhysicsState(S);TestFalse(TEXT("Panel can disable orientation"),Sensor->GetSensorStatus().LastMeasurement.bHasOrientation);
    (*Fields)[TEXT("rate")]->SetText(FText::FromString(TEXT("1001")));Panel->ProcessEvent(Apply,nullptr);TestFalse(TEXT("Panel rejects unavailable physics rate"),M->HasPendingChanges());
    Panel->ReleaseSlateResources(true);World->DestroyWorld(false);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumAtmospherePanel,"Xovium.Sensors.PanelAtmosphereAndEnvironment",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumAtmospherePanel::RunTest(const FString&)
{
    const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
    auto* W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);
    auto* A=W->SpawnActor<AActor>();auto* R=NewObject<USceneComponent>(A);A->SetRootComponent(R);R->RegisterComponent();auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();
    auto C=XoviumSensors::Defaults(ESimSensorKind::Barometer);C.SensorId=TEXT("panel-pressure");C.UpdateRateHz=250;M->AddSensor(UBarometerSensorComponent::StaticClass(),C);FSensorPhysicsState S;S.TimeUs=4000;M->SubmitPhysicsState(S);
    auto* Panel=NewObject<USensorManagerWidget>(W);Panel->SetManager(M);Panel->Initialize();auto Slate=Panel->TakeWidget();
    auto* P=FindFProperty<FMapProperty>(Panel->GetClass(),TEXT("Fields"));auto* Fields=P->ContainerPtrToValuePtr<TMap<FName,TObjectPtr<UEditableTextBox>>>(Panel);
    auto Set=[&](const TCHAR* Key,const TCHAR* Value){(*Fields)[Key]->SetText(FText::FromString(Value));};
    Set(TEXT("atmosphere_altitude"),TEXT("world"));Set(TEXT("baro_reference"),TEXT("123"));Set(TEXT("noise_models"),TEXT(R"JSON({"pressure":{"type":"Gaussian","mean":7}})JSON"));
    Panel->ProcessEvent(Panel->FindFunction(TEXT("Apply")),nullptr);TestTrue(TEXT("Panel pressure settings queued"),M->HasPendingChanges());S.TimeUs+=4000;M->SubmitPhysicsState(S);
    auto* Sensor=M->GetSensor(C.SensorId);TestFalse(TEXT("World altitude selected"),Sensor->Configuration.bAtmosphereUseGeographicAltitude);TestEqual(TEXT("Pressure reference applied"),Sensor->Configuration.BarometerReferenceAltitudeM,123.0);
    TestTrue(TEXT("Panel pressure noise uses Pa"),FMath::Abs(Sensor->GetSensorStatus().LastBarometer.PressurePa-UBarometerSensorComponent::CalculateBarometer(123).PressurePa-7)<1.e-7);
    Set(TEXT("env_pressure"),TEXT("85000"));Set(TEXT("env_temperature"),TEXT("310"));Set(TEXT("env_wind"),TEXT("5,6,7"));Set(TEXT("env_magnetic"),TEXT("0.00001,0.00002,0.00003"));
    auto* Bus=W->GetSubsystem<USensorWorldSubsystem>();Panel->ProcessEvent(Panel->FindFunction(TEXT("ApplyEnvironment")),nullptr);TestTrue(TEXT("World environment UI queues change"),Bus->HasPendingEnvironment());S.TimeUs+=4000;M->SubmitPhysicsState(S);
    TestEqual(TEXT("World pressure from panel"),Bus->GetEnvironment().Atmosphere.SeaLevelPressurePa,85000.0);TestTrue(TEXT("World wind from panel"),Bus->GetEnvironment().WindNedMps.Equals(FVector(5,6,7)));
    auto Expected=S;Expected.Atmosphere=Bus->GetEnvironment().Atmosphere;TestTrue(TEXT("Live pressure reflects world UI"),FMath::Abs(Sensor->GetSensorStatus().LastBarometer.PressurePa-UBarometerSensorComponent::CalculateConfiguredBarometer(Expected,Sensor->Configuration).PressurePa-7)<1.e-7);
    Set(TEXT("env_pressure"),TEXT("-1"));Panel->ProcessEvent(Panel->FindFunction(TEXT("ApplyEnvironment")),nullptr);TestFalse(TEXT("Invalid world setting rejected before queue"),Bus->HasPendingEnvironment());TestEqual(TEXT("Bad edit retains prior world weather"),Bus->GetEnvironment().Atmosphere.SeaLevelPressurePa,85000.0);
    Set(TEXT("atmosphere_altitude"),TEXT("unknown"));Panel->ProcessEvent(Panel->FindFunction(TEXT("Apply")),nullptr);TestFalse(TEXT("Unknown altitude convention rejected"),M->HasPendingChanges());
    Set(TEXT("env_pressure"),TEXT("provider"));Set(TEXT("env_wind"),TEXT("provider"));Set(TEXT("env_magnetic"),TEXT("provider"));Panel->ProcessEvent(Panel->FindFunction(TEXT("ApplyEnvironment")),nullptr);S.TimeUs+=4000;M->SubmitPhysicsState(S);TestFalse(TEXT("Panel restores provider inputs"),Bus->GetEnvironment().bOverrideAtmosphere);
    Panel->ReleaseSlateResources(true);W->DestroyWorld(false);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumDvlPanel,"Xovium.Sensors.PanelDvlConfiguration",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumDvlPanel::RunTest(const FString&)
{
    const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
    auto* W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);auto* A=W->SpawnActor<AActor>();auto* R=NewObject<USceneComponent>(A);A->SetRootComponent(R);R->RegisterComponent();auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();
    auto C=XoviumSensors::Defaults(ESimSensorKind::Dvl);C.SensorId=TEXT("panel-dvl");C.UpdateRateHz=250;C.NoiseStdDev=0;M->AddSensor(UDvlSensorComponent::StaticClass(),C);FSensorPhysicsState S;S.TimeUs=4000;M->SubmitPhysicsState(S);
    auto* Panel=NewObject<USensorManagerWidget>(W);Panel->SetManager(M);Panel->Initialize();auto Slate=Panel->TakeWidget();auto* P=FindFProperty<FMapProperty>(Panel->GetClass(),TEXT("Fields"));auto* Fields=P->ContainerPtrToValuePtr<TMap<FName,TObjectPtr<UEditableTextBox>>>(Panel);
    auto Set=[&](const TCHAR* Key,const TCHAR* Value){(*Fields)[Key]->SetText(FText::FromString(Value));};auto* Apply=Panel->FindFunction(TEXT("Apply"));
    Panel->ProcessEvent(Apply,nullptr);TestTrue(TEXT("Full DVL JSON round trip in panel"),M->HasPendingChanges());S.TimeUs+=4000;M->SubmitPhysicsState(S);
    Set(TEXT("dvl"),TEXT(R"JSON({"deviceType":"PhasedArray","bottomMode":"Never","waterMode":"Always","referenceRpyFluRad":{"x":0,"y":0,"z":0},"waterBins":8})JSON"));
    Set(TEXT("env_water"),TEXT("1,2,3"));Panel->ProcessEvent(Panel->FindFunction(TEXT("ApplyWaterCurrent")),nullptr);Panel->ProcessEvent(Apply,nullptr);S.TimeUs+=4000;M->SubmitPhysicsState(S);
    auto* Sensor=M->GetSensor(C.SensorId);TestEqual(TEXT("DVL type set in panel"),Sensor->Configuration.Dvl.DeviceType,EDvlDeviceType::PhasedArray);TestEqual(TEXT("Water bins set in panel"),Sensor->Configuration.Dvl.WaterBins,8);
    const auto& E=Sensor->GetSensorStatus().LastDvl.Estimates;TestEqual(TEXT("Water mode selected"),E.Num(),1);if(E.Num())TestTrue(TEXT("Live DVL water velocity"),E[0].VelocityReferenceFrdMps.Equals(FVector(-1,-2,-3),1.e-10));
    for(const TCHAR* Bad:{TEXT(R"JSON({"waterBins":1})JSON"),TEXT(R"JSON({"waterBnis":8})JSON"),TEXT(R"JSON({"waterMode":42})JSON"),TEXT(R"JSON({"beams":[{"id":1}]})JSON"),TEXT(R"JSON({"beams":[{"apertureRad":"bad"}]})JSON")})
    {Set(TEXT("dvl"),Bad);Panel->ProcessEvent(Apply,nullptr);TestFalse(TEXT("Malformed DVL edits rejected before application"),M->HasPendingChanges());}
    Set(TEXT("env_water"),TEXT("unavailable"));Panel->ProcessEvent(Panel->FindFunction(TEXT("ApplyWaterCurrent")),nullptr);S.TimeUs+=4000;M->SubmitPhysicsState(S);TestFalse(TEXT("Missing current is visible as unavailable data"),Sensor->GetSensorStatus().LastDvl.Estimates[0].bDataAvailable);
    FSensorEnvironmentalDataset Dataset;Dataset.Reference.Coordinates=EEnvironmentalCoordinates::WorldEnu;Dataset.bStaticTime=true;
    const TCHAR* Names[]={TEXT("east"),TEXT("north"),TEXT("up")};
    for(int32 Axis=0;Axis<3;++Axis)
    {
        auto& Field=Dataset.Variables.AddDefaulted_GetRef();Field.Name=Names[Axis];Field.Units=TEXT("m/s");
        for(double X:{-100.,100.})for(double Y:{-100.,100.})for(double Z:{-100.,100.})
        {auto& Point=Field.Field.Points.AddDefaulted_GetRef();Point.Coordinates=FVector(X,Y,Z);Point.Value=Axis+1;}
    }
    auto* Bus=W->GetSubsystem<USensorWorldSubsystem>();Bus->SetEnvironmentalDataset(TEXT("panel-water"),Dataset);
    Set(TEXT("dvl"),TEXT(R"JSON({"waterSource":"EnvironmentalDataset","waterDataset":{"datasetId":"panel-water","variableX":"east","variableY":"north","variableZ":"up","bRespectDatasetMetadata":true}})JSON"));
    Panel->ProcessEvent(Apply,nullptr);TestTrue(TEXT("Panel queues table source configuration"),M->HasPendingChanges());S.TimeUs+=4000;M->SubmitPhysicsState(S);
    const auto& Table=Sensor->GetNativeSensorStatus().LastDvl.Estimates[0];TestTrue(TEXT("Panel table binding produces ENU-converted physical estimate"),Table.WaterSource==EDvlWaterSource::EnvironmentalDataset&&Table.WaterDataset.bBound&&Table.VelocityReferenceFrdMps.Equals(FVector(-2,-1,3),1.e-10));
    for(const TCHAR* Bad:{TEXT(R"JSON({"waterSource":256})JSON"),TEXT(R"JSON({"waterDataset":{"variableX":"absent"}})JSON"),TEXT(R"JSON({"waterDataset":{"csv":{"bStaticTime":1}}})JSON"),TEXT(R"JSON({"waterDataset":{"variableX":"east","VariableX":"other"}})JSON")})
    {Set(TEXT("dvl"),Bad);Panel->ProcessEvent(Apply,nullptr);TestFalse(TEXT("Panel rejects malformed nested table edits atomically"),M->HasPendingChanges());}
    Panel->SetManager(M);
    FString Diagnostics;Panel->WidgetTree->ForEachWidget([&](UWidget* Widget){if(auto* Text=Cast<UTextBlock>(Widget))Diagnostics+=Text->GetText().ToString();});
    TestTrue(TEXT("Live table revision and fallback diagnostics are visible"),Diagnostics.Contains(TEXT("Water dataset panel-water"))&&Diagnostics.Contains(TEXT("Zero-current axis/bin fallbacks")));

    Panel->ReleaseSlateResources(true);W->DestroyWorld(false);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumForcePanel,"Xovium.Sensors.PanelForceTorqueConfiguration",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumForcePanel::RunTest(const FString&)
{
    const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
    auto* W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);auto* A=W->SpawnActor<AActor>();auto* R=NewObject<USceneComponent>(A);A->SetRootComponent(R);R->RegisterComponent();auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();
    auto C=XoviumSensors::Defaults(ESimSensorKind::ForceTorque);C.SensorId=TEXT("panel-force");C.UpdateRateHz=250;M->AddSensor(UForceTorqueSensorComponent::StaticClass(),C);FSensorPhysicsState S;S.TimeUs=4000;M->SubmitPhysicsState(S);
    auto* Panel=NewObject<USensorManagerWidget>(W);Panel->SetManager(M);Panel->Initialize();auto Slate=Panel->TakeWidget();auto* P=FindFProperty<FMapProperty>(Panel->GetClass(),TEXT("Fields"));auto* Fields=P->ContainerPtrToValuePtr<TMap<FName,TObjectPtr<UEditableTextBox>>>(Panel);
    auto Set=[&](const TCHAR* Key,const TCHAR* Value){(*Fields)[Key]->SetText(FText::FromString(Value));};auto* Apply=Panel->FindFunction(TEXT("Apply"));
    Panel->ProcessEvent(Apply,nullptr);TestTrue(TEXT("Full wrench JSON round trip"),M->HasPendingChanges());S.TimeUs+=4000;M->SubmitPhysicsState(S);
    Set(TEXT("force_torque"),TEXT(R"JSON({"constraintName":"LoadCell","frame":"Parent","direction":"ParentToChild","bMountRelativeToJoint":false,"forceNoiseStdDevN":1.2,"torqueNoiseStdDevNm":0.2,"forceBiasReferenceFrdN":{"x":10,"y":0,"z":0}})JSON"));Panel->ProcessEvent(Apply,nullptr);S.TimeUs+=4000;M->SubmitPhysicsState(S);
    const auto* Sensor=M->GetSensor(C.SensorId);const auto& F=Sensor->Configuration.ForceTorque;TestEqual(TEXT("Frame set from panel"),F.Frame,EForceTorqueFrame::Parent);TestEqual(TEXT("Constraint selector set from panel"),F.ConstraintName,FString(TEXT("LoadCell")));TestTrue(TEXT("Units/bias/mount survive panel configuration"),F.ForceNoiseStdDevN==1.2&&F.TorqueNoiseStdDevNm==.2&&F.ForceBiasReferenceFrdN.X==10&&!F.bMountRelativeToJoint);
    for(const TCHAR* Bad:{TEXT(R"JSON({"frame":"wrong"})JSON"),TEXT(R"JSON({"frame":42})JSON"),TEXT(R"JSON({"forceNoiseStdDevN":-1})JSON"),TEXT(R"JSON({"forceNoiseStdDevN":"1"})JSON"),TEXT(R"JSON({"bMountRelativeToJoint":0})JSON"),TEXT(R"JSON({"forceBiasReferenceFrdN":{"x":"bad"}})JSON"),TEXT(R"JSON({"unknown":1})JSON")})
    {Set(TEXT("force_torque"),Bad);Panel->ProcessEvent(Apply,nullptr);TestFalse(TEXT("Invalid wrench UI edit rejected atomically"),M->HasPendingChanges());}
    TestFalse(TEXT("Unbound joint shows unavailable data"),Sensor->GetSensorStatus().LastForceTorque.bDataAvailable);TestFalse(TEXT("Unbound joint diagnostic visible"),Sensor->GetSensorStatus().Diagnostic.IsEmpty());Panel->ReleaseSlateResources(true);W->DestroyWorld(false);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumContactPanel,"Xovium.Sensors.PanelContactConfiguration",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumContactPanel::RunTest(const FString&)
{
    const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
    auto* W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);auto* A=W->SpawnActor<AActor>();auto* R=NewObject<USceneComponent>(A);A->SetRootComponent(R);R->RegisterComponent();auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();
    auto C=XoviumSensors::Defaults(ESimSensorKind::Contact);C.SensorId=TEXT("panel-contact");C.UpdateRateHz=250;M->AddSensor(UContactSensorComponent::StaticClass(),C);FSensorPhysicsState S;S.TimeUs=4000;M->SubmitPhysicsState(S);
    auto* Panel=NewObject<USensorManagerWidget>(W);Panel->SetManager(M);Panel->Initialize();auto Slate=Panel->TakeWidget();auto* P=FindFProperty<FMapProperty>(Panel->GetClass(),TEXT("Fields"));auto* Fields=P->ContainerPtrToValuePtr<TMap<FName,TObjectPtr<UEditableTextBox>>>(Panel);
    auto Set=[&](const TCHAR* Key,const TCHAR* Value){(*Fields)[Key]->SetText(FText::FromString(Value));};auto* Apply=Panel->FindFunction(TEXT("Apply"));
    Panel->ProcessEvent(Apply,nullptr);TestTrue(TEXT("Complete contact JSON round trip"),M->HasPendingChanges());S.TimeUs+=4000;M->SubmitPhysicsState(S);
    Set(TEXT("contact"),TEXT(R"JSON({"collisionNames":["foot-a","foot-b"],"otherComponentNames":["terrain"],"bPublishEmpty":false,"maxPoints":42,"forceNoiseStdDevN":0.2})JSON"));Set(TEXT("position"),TEXT("0.1,0.2,0.3"));Panel->ProcessEvent(Apply,nullptr);S.TimeUs+=4000;M->SubmitPhysicsState(S);const auto* Sensor=M->GetSensor(C.SensorId);const auto& Config=Sensor->Configuration.Contact;
    TestTrue(TEXT("Contact filters, noise and limits edited in panel"),Config.CollisionNames.Num()==2&&Config.OtherComponentNames[0]==TEXT("terrain")&&!Config.bPublishEmpty&&Config.MaxPoints==42&&Config.ForceNoiseStdDevN==.2);TestTrue(TEXT("Contact mount configurable in panel"),Sensor->Configuration.PositionFluM.Equals(FVector(.1,.2,.3),1.e-12));
    for(const TCHAR* Bad:{TEXT(R"JSON({"collisionNames":[1]})JSON"),TEXT(R"JSON({"collisionNames":"body"})JSON"),TEXT(R"JSON({"collisionNames":[""]})JSON"),TEXT(R"JSON({"maxPoints":0})JSON"),TEXT(R"JSON({"maxPoints":1.5})JSON"),TEXT(R"JSON({"forceNoiseStdDevN":-1})JSON"),TEXT(R"JSON({"bPublishEmpty":1})JSON"),TEXT(R"JSON({"unknown":1})JSON")})
    {Set(TEXT("contact"),Bad);Panel->ProcessEvent(Apply,nullptr);TestFalse(TEXT("Invalid contact UI edits rejected atomically"),M->HasPendingChanges());}
    TestFalse(TEXT("Unavailable collision remains explicit in headless panel"),Sensor->GetSensorStatus().LastContact.bDataAvailable);Panel->ReleaseSlateResources(true);W->DestroyWorld(false);return true;
}


IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumTactilePanel,"Xovium.Sensors.PanelOpticalTactileConfiguration",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumTactilePanel::RunTest(const FString&)
{
    const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
    auto* W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);auto* A=W->SpawnActor<AActor>();auto* R=NewObject<USceneComponent>(A);A->SetRootComponent(R);R->RegisterComponent();auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();
    auto C=XoviumSensors::Defaults(ESimSensorKind::OpticalTactile);C.SensorId=TEXT("panel-tactile");M->AddSensor(USensorManagerComponent::ClassForKind(C.Kind),C);FSensorPhysicsState S;S.TimeUs=4000;M->SubmitPhysicsState(S);
    auto* Panel=NewObject<USensorManagerWidget>(W);Panel->SetManager(M);Panel->Initialize();auto Slate=Panel->TakeWidget();auto* P=FindFProperty<FMapProperty>(Panel->GetClass(),TEXT("Fields"));auto* Fields=P->ContainerPtrToValuePtr<TMap<FName,TObjectPtr<UEditableTextBox>>>(Panel);
    auto Set=[&](const TCHAR* Key,const TCHAR* Value){(*Fields)[Key]->SetText(FText::FromString(Value));};auto* Apply=Panel->FindFunction(TEXT("Apply"));
    Panel->ProcessEvent(Apply,nullptr);TestTrue(TEXT("Full tactile JSON round trip"),M->HasPendingChanges());S.TimeUs+=4000;M->SubmitPhysicsState(S);
    Set(TEXT("optical_tactile"),TEXT(R"JSON({"sensorSizeM":{"x":0.1,"y":0.2,"z":0.3},"cameraOffsetM":0.04,"extendedSensingM":0.002,"pixelStride":3,"depthNoiseStdDevM":0.0002})JSON"));Set(TEXT("width"),TEXT("48"));Set(TEXT("position"),TEXT("0.1,0.2,0.3"));Panel->ProcessEvent(Apply,nullptr);S.TimeUs+=4000;M->SubmitPhysicsState(S);const auto* Sensor=M->GetSensor(C.SensorId);const auto& T=Sensor->Configuration.OpticalTactile;
    TestTrue(TEXT("Tactile geometry, noise, stride and image edited"),T.SensorSizeM==FVector(.1,.2,.3)&&T.PixelStride==3&&T.DepthNoiseStdDevM==.0002&&Sensor->Configuration.ImageWidth==48);TestTrue(TEXT("Tactile mount controls active"),Sensor->Configuration.PositionFluM==FVector(.1,.2,.3));
    for(const TCHAR* Bad:{TEXT(R"JSON({"pixelStride":0})JSON"),TEXT(R"JSON({"pixelStride":1.5})JSON"),TEXT(R"JSON({"sensorSizeM":{"x":-1}})JSON"),TEXT(R"JSON({"depthNoiseStdDevM":-1})JSON"),TEXT(R"JSON({"extendedSensingM":"bad"})JSON"),TEXT(R"JSON({"unknown":1})JSON")})
    {Set(TEXT("optical_tactile"),Bad);Panel->ProcessEvent(Apply,nullptr);TestFalse(TEXT("Invalid tactile UI edits rejected atomically"),M->HasPendingChanges());}
    Panel->ReleaseSlateResources(true);W->DestroyWorld(false);return true;
}


IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumCameraPanel,"Xovium.Sensors.PanelCameraConfiguration",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumCameraPanel::RunTest(const FString&)
{
    for(const auto Kind:{ESimSensorKind::Camera,ESimSensorKind::DepthCamera})
    {
        const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
        auto* W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);auto* A=W->SpawnActor<AActor>();auto* R=NewObject<USceneComponent>(A);A->SetRootComponent(R);R->RegisterComponent();auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();
        auto C=XoviumSensors::Defaults(Kind);C.SensorId=TEXT("panel-camera");C.ImageWidth=32;C.ImageHeight=24;M->AddSensor(USensorManagerComponent::ClassForKind(Kind),C);FSensorPhysicsState S;S.TimeUs=4000;M->SubmitPhysicsState(S);
        auto* Panel=NewObject<USensorManagerWidget>(W);Panel->SetManager(M);Panel->Initialize();auto Slate=Panel->TakeWidget();auto* P=FindFProperty<FMapProperty>(Panel->GetClass(),TEXT("Fields"));auto* Fields=P->ContainerPtrToValuePtr<TMap<FName,TObjectPtr<UEditableTextBox>>>(Panel);
        auto Set=[&](const TCHAR* Key,const TCHAR* Value){(*Fields)[Key]->SetText(FText::FromString(Value));};auto* Apply=Panel->FindFunction(TEXT("Apply"));
        Panel->ProcessEvent(Apply,nullptr);TestTrue(TEXT("Full camera JSON round trip"),M->HasPendingChanges());S.TimeUs+=4000;M->SubmitPhysicsState(S);
        Set(TEXT("camera"),TEXT(R"JSON({"colorFormat":"BayerRggb8","bCustomIntrinsics":true,"intrinsics":{"fx":40,"fy":35,"cx":13,"cy":10,"skew":2},"noiseMean":0.02,"noiseStdDev":0.1,"opticalFrameId":"lens_optical","bHideOwner":false})JSON"));Set(TEXT("seed"),TEXT("123"));Set(TEXT("width"),TEXT("48"));Panel->ProcessEvent(Apply,nullptr);S.TimeUs+=4000;M->SubmitPhysicsState(S);
        const auto* Sensor=M->GetSensor(C.SensorId);const auto& K=Sensor->Configuration.Camera;
        TestTrue(TEXT("Camera format, calibration, noise and optical frame edited"),K.ColorFormat==ECameraPixelFormat::BayerRggb8&&K.bCustomIntrinsics&&K.Intrinsics.Fx==40&&K.Intrinsics.Skew==2&&K.NoiseMean==.02&&K.NoiseStdDev==.1&&K.OpticalFrameId==TEXT("lens_optical")&&!K.bHideOwner);
        TestTrue(TEXT("Camera seed and dimensions editable"),Sensor->Configuration.Seed==123&&Sensor->Configuration.ImageWidth==48);
        Set(TEXT("camera"),Kind==ESimSensorKind::Camera?TEXT(R"JSON({"distortion":{"bApplyToImage":true,"k1":-0.2,"k2":0.01,"k3":0.001,"p1":0.003,"p2":-0.004,"center":{"x":0.35,"y":0.6}}})JSON"):
            TEXT(R"JSON({"distortion":{"bApplyToImage":false,"k1":-0.2,"center":{"x":0.35,"y":0.6}}})JSON"));
        Panel->ProcessEvent(Apply,nullptr);TestTrue(TEXT("Distortion UI edit queues"),M->HasPendingChanges());S.TimeUs+=4000;M->SubmitPhysicsState(S);
        TestTrue(TEXT("Distortion coefficients, center and application mode edited"),K.Distortion.K1==-.2&&K.Distortion.Center==FVector2D(.35,.6)&&K.Distortion.bApplyToImage==(Kind==ESimSensorKind::Camera));
        for(const TCHAR* Bad:{TEXT(R"JSON({"distortion":{"k1":"bad"}})JSON"),TEXT(R"JSON({"distortion":{"center":{"x":1.1,"y":0.5}}})JSON"),TEXT(R"JSON({"distortion":{"unknown":1}})JSON"),TEXT(R"JSON({"distortion":{"bApplyToImage":1}})JSON")})
        {Set(TEXT("camera"),Bad);Panel->ProcessEvent(Apply,nullptr);TestFalse(TEXT("Invalid nested distortion edit is atomic"),M->HasPendingChanges());TestEqual(TEXT("Rejected UI edit preserves distortion"),K.Distortion.K1,-.2);}
        Set(TEXT("camera"),TEXT(R"JSON({"visibilityMask":2147483648})JSON"));Panel->ProcessEvent(Apply,nullptr);S.TimeUs+=4000;M->SubmitPhysicsState(S);
        TestEqual(TEXT("Camera mask accepts high uint32 bit"),K.VisibilityMask,int64(2147483648LL));
        for(const TCHAR* Bad:{TEXT(R"JSON({"visibilityMask":-1})JSON"),TEXT(R"JSON({"visibilityMask":4294967296})JSON"),TEXT(R"JSON({"visibilityMask":1.5})JSON"),TEXT(R"JSON({"visibilityMask":"2"})JSON"),TEXT(R"JSON({"visibilityMask":1,"visibilityMask":2})JSON"),TEXT(R"JSON({"visibilityMask":1,"VisibilityMask":2})JSON"),TEXT(R"JSON({"visibilityMask":9007199254740992})JSON")})
        {Set(TEXT("camera"),Bad);Panel->ProcessEvent(Apply,nullptr);TestFalse(TEXT("Invalid camera mask is atomic"),M->HasPendingChanges());TestEqual(TEXT("Mask preserved after rejection"),K.VisibilityMask,int64(2147483648LL));}
        for(const TCHAR* Bad:{TEXT(R"JSON({"noiseStdDev":-1})JSON"),TEXT(R"JSON({"colorFormat":"invalid"})JSON"),TEXT(R"JSON({"colorFormat":"Depth32f"})JSON"),TEXT(R"JSON({"bCustomIntrinsics":true,"intrinsics":{"fx":0}})JSON"),TEXT(R"JSON({"bCustomProjection":true,"projection":{"skew":1}})JSON"),TEXT(R"JSON({"bHideOwner":1})JSON"),TEXT(R"JSON({"unknown":1})JSON")})
        {Set(TEXT("camera"),Bad);Panel->ProcessEvent(Apply,nullptr);TestFalse(TEXT("Invalid camera UI edits rejected atomically"),M->HasPendingChanges());}
        TestEqual(TEXT("Rejected edits preserve calibration"),Sensor->Configuration.Camera.Intrinsics.Fx,40.);
        Panel->ReleaseSlateResources(true);W->DestroyWorld(false);
    }
    return true;
}


IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumRgbdPanel,"Xovium.Sensors.PanelRgbdConfiguration",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumRgbdPanel::RunTest(const FString&)
{
    const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);auto* W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);auto* A=W->SpawnActor<AActor>();auto* R=NewObject<USceneComponent>(A);A->SetRootComponent(R);R->RegisterComponent();auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();auto C=XoviumSensors::Defaults(ESimSensorKind::RgbdCamera);C.SensorId=TEXT("panel-rgbd");C.ImageWidth=32;C.ImageHeight=24;M->AddSensor(USensorManagerComponent::ClassForKind(C.Kind),C);FSensorPhysicsState S;S.TimeUs=4000;M->SubmitPhysicsState(S);
    auto* Panel=NewObject<USensorManagerWidget>(W);Panel->SetManager(M);Panel->Initialize();auto Slate=Panel->TakeWidget();auto* P=FindFProperty<FMapProperty>(Panel->GetClass(),TEXT("Fields"));auto* Fields=P->ContainerPtrToValuePtr<TMap<FName,TObjectPtr<UEditableTextBox>>>(Panel);auto Set=[&](const TCHAR* Key,const TCHAR* Value){(*Fields)[Key]->SetText(FText::FromString(Value));};auto* Apply=Panel->FindFunction(TEXT("Apply"));Panel->ProcessEvent(Apply,nullptr);TestTrue(TEXT("Complete RGBD camera JSON round trip"),M->HasPendingChanges());S.TimeUs+=4000;M->SubmitPhysicsState(S);
    Set(TEXT("camera"),TEXT(R"JSON({"bPublishPointCloud":false,"bOverrideDepthNear":true,"depthNearM":0.2,"bOverrideDepthFar":true,"depthFarM":4,"rangeBackgroundSrgb":{"x":0.1,"y":0.2,"z":0.3},"noiseStdDev":0.02})JSON"));Set(TEXT("seed"),TEXT("34"));Set(TEXT("rate"),TEXT("19"));Set(TEXT("position"),TEXT("0.1,0.2,0.3"));Panel->ProcessEvent(Apply,nullptr);S.TimeUs+=4000;M->SubmitPhysicsState(S);const auto* Sensor=M->GetSensor(C.SensorId);const auto& K=Sensor->Configuration.Camera;TestTrue(TEXT("RGBD cloud output, independent depth clips and background editable"),!K.bPublishPointCloud&&K.bOverrideDepthNear&&K.DepthNearM==.2&&K.bOverrideDepthFar&&K.DepthFarM==4&&K.RangeBackgroundSrgb==FVector(.1,.2,.3)&&K.NoiseStdDev==.02);TestTrue(TEXT("RGBD rate, seed and mount controls active"),Sensor->Configuration.Seed==34&&Sensor->Configuration.UpdateRateHz==19&&Sensor->Configuration.PositionFluM==FVector(.1,.2,.3));
    for(const TCHAR* Bad:{TEXT(R"JSON({"colorFormat":"Mono8"})JSON"),TEXT(R"JSON({"depthNearM":5,"depthFarM":1})JSON"),TEXT(R"JSON({"bPublishPointCloud":1})JSON"),TEXT(R"JSON({"rangeBackgroundSrgb":{"x":2}})JSON"),TEXT(R"JSON({"unknown":1})JSON")}){Set(TEXT("camera"),Bad);Panel->ProcessEvent(Apply,nullptr);TestFalse(TEXT("Invalid RGBD UI edits rejected atomically"),M->HasPendingChanges());}
    Panel->ReleaseSlateResources(true);W->DestroyWorld(false);return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumSegmentationPanel,"Xovium.Sensors.PanelSegmentationConfiguration",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumSegmentationPanel::RunTest(const FString&)
{
    const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);auto* W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);auto* A=W->SpawnActor<AActor>();auto* R=NewObject<USceneComponent>(A);A->SetRootComponent(R);R->RegisterComponent();auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();auto C=XoviumSensors::Defaults(ESimSensorKind::SegmentationCamera);C.SensorId=TEXT("panel-segmentation");C.ImageWidth=32;C.ImageHeight=24;M->AddSensor(USensorManagerComponent::ClassForKind(C.Kind),C);FSensorPhysicsState S;S.TimeUs=4000;M->SubmitPhysicsState(S);
    auto* Panel=NewObject<USensorManagerWidget>(W);Panel->SetManager(M);Panel->Initialize();auto Slate=Panel->TakeWidget();auto* P=FindFProperty<FMapProperty>(Panel->GetClass(),TEXT("Fields"));auto* Fields=P->ContainerPtrToValuePtr<TMap<FName,TObjectPtr<UEditableTextBox>>>(Panel);auto Set=[&](const TCHAR* Key,const TCHAR* Value){(*Fields)[Key]->SetText(FText::FromString(Value));};auto* Apply=Panel->FindFunction(TEXT("Apply"));Panel->ProcessEvent(Apply,nullptr);TestTrue(TEXT("Segmentation full JSON round trip"),M->HasPendingChanges());S.TimeUs+=4000;M->SubmitPhysicsState(S);
    Set(TEXT("segmentation"),TEXT(R"JSON({"mode":"Panoptic","backgroundLabel":23,"backgroundColorSrgb":{"x":0.1,"y":0.2,"z":0.3},"bPublishColoredMap":false})JSON"));Set(TEXT("rate"),TEXT("19"));Set(TEXT("width"),TEXT("48"));Set(TEXT("position"),TEXT("0.1,0.2,0.3"));Panel->ProcessEvent(Apply,nullptr);S.TimeUs+=4000;M->SubmitPhysicsState(S);const auto& Config=M->GetSensor(C.SensorId)->Configuration;TestTrue(TEXT("Segmentation mode, colors, rate, extent and mount editable"),Config.Segmentation.Mode==ESensorSegmentationMode::Panoptic&&Config.Segmentation.BackgroundLabel==23&&Config.Segmentation.BackgroundColorSrgb==FVector(.1,.2,.3)&&!Config.Segmentation.bPublishColoredMap&&Config.UpdateRateHz==19&&Config.ImageWidth==48&&Config.PositionFluM==FVector(.1,.2,.3));
    for(const TCHAR* Bad:{TEXT(R"JSON({"mode":"Unknown"})JSON"),TEXT(R"JSON({"backgroundLabel":256})JSON"),TEXT(R"JSON({"bPublishColoredMap":1})JSON"),TEXT(R"JSON({"unknown":1})JSON")}){Set(TEXT("segmentation"),Bad);Panel->ProcessEvent(Apply,nullptr);TestFalse(TEXT("Invalid segmentation UI edit is atomic"),M->HasPendingChanges());}
    Panel->ReleaseSlateResources(true);W->DestroyWorld(false);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumBoundingBoxPanel,"Xovium.Sensors.PanelBoundingBoxConfiguration",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumBoundingBoxPanel::RunTest(const FString&)
{
    const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);auto* W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);auto* A=W->SpawnActor<AActor>();auto* R=NewObject<USceneComponent>(A);A->SetRootComponent(R);R->RegisterComponent();auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();auto C=XoviumSensors::Defaults(ESimSensorKind::BoundingBoxCamera);C.SensorId=TEXT("panel-bounding_box");C.ImageWidth=32;C.ImageHeight=24;M->AddSensor(USensorManagerComponent::ClassForKind(C.Kind),C);FSensorPhysicsState S;S.TimeUs=4000;M->SubmitPhysicsState(S);
    auto* Panel=NewObject<USensorManagerWidget>(W);Panel->SetManager(M);Panel->Initialize();auto Slate=Panel->TakeWidget();auto* P=FindFProperty<FMapProperty>(Panel->GetClass(),TEXT("Fields"));auto* Fields=P->ContainerPtrToValuePtr<TMap<FName,TObjectPtr<UEditableTextBox>>>(Panel);auto Set=[&](const TCHAR* Key,const TCHAR* Value){(*Fields)[Key]->SetText(FText::FromString(Value));};auto* Apply=Panel->FindFunction(TEXT("Apply"));Panel->ProcessEvent(Apply,nullptr);TestTrue(TEXT("BoundingBox full JSON round trip"),M->HasPendingChanges());S.TimeUs+=4000;M->SubmitPhysicsState(S);
    Set(TEXT("bounding_box"),TEXT(R"JSON({"mode":"Full2D","classes":[0,1,42],"minimumVisiblePixels":3,"bPublishImage":false,"bDrawBoxes":false})JSON"));Set(TEXT("rate"),TEXT("19"));Set(TEXT("width"),TEXT("48"));Set(TEXT("position"),TEXT("0.1,0.2,0.3"));Panel->ProcessEvent(Apply,nullptr);S.TimeUs+=4000;M->SubmitPhysicsState(S);const auto& Config=M->GetSensor(C.SensorId)->Configuration;TestTrue(TEXT("BoundingBox mode, colors, rate, extent and mount editable"),Config.BoundingBox.Mode==ESensorBoundingBoxMode::Full2D&&Config.BoundingBox.Classes==TArray<int32>({0,1,42})&&Config.BoundingBox.MinimumVisiblePixels==3&&!Config.BoundingBox.bPublishImage&&Config.UpdateRateHz==19&&Config.ImageWidth==48&&Config.PositionFluM==FVector(.1,.2,.3));
    for(const TCHAR* Bad:{TEXT(R"JSON({"mode":"Unknown"})JSON"),TEXT(R"JSON({"classes":[255]})JSON"),TEXT(R"JSON({"classes":[1.5]})JSON"),TEXT(R"JSON({"classes":["1"]})JSON"),TEXT(R"JSON({"classes":[1,1]})JSON"),TEXT(R"JSON({"bPublishImage":1})JSON"),TEXT(R"JSON({"unknown":1})JSON")}){Set(TEXT("bounding_box"),Bad);Panel->ProcessEvent(Apply,nullptr);TestFalse(TEXT("Invalid bounding_box UI edit is atomic"),M->HasPendingChanges());}
    Panel->ReleaseSlateResources(true);W->DestroyWorld(false);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumWideAnglePanel,"Xovium.Sensors.PanelWideAngleConfiguration",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumWideAnglePanel::RunTest(const FString&)
{
    const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
    auto* W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);
    auto* A=W->SpawnActor<AActor>();auto* Root=NewObject<USceneComponent>(A);A->SetRootComponent(Root);Root->RegisterComponent();
    auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();auto C=XoviumSensors::Defaults(ESimSensorKind::WideAngleCamera);C.SensorId=TEXT("panel-wide_angle");
    M->AddSensor(USensorManagerComponent::ClassForKind(C.Kind),C);FSensorPhysicsState State;State.TimeUs=4000;M->SubmitPhysicsState(State);
    auto* Panel=NewObject<USensorManagerWidget>(W);Panel->SetManager(M);Panel->Initialize();auto Slate=Panel->TakeWidget();
    auto* Property=FindFProperty<FMapProperty>(Panel->GetClass(),TEXT("Fields"));auto* Fields=Property->ContainerPtrToValuePtr<TMap<FName,TObjectPtr<UEditableTextBox>>>(Panel);auto* Apply=Panel->FindFunction(TEXT("Apply"));
    if(!TestTrue(TEXT("WideAngle and calibration controls present"),Fields->Contains(TEXT("wide_angle"))&&Fields->Contains(TEXT("camera"))&&Apply)){Panel->ReleaseSlateResources(true);W->DestroyWorld(false);return false;}
    (*Fields)[TEXT("wide_angle")]->SetText(FText::FromString(TEXT(R"JSON({"model":"Equidistant","environmentSize":64,"cutoffAngleRad":1.1,"bScaleToHorizontalFov":false})JSON")));
    Panel->ProcessEvent(Apply,nullptr);TestTrue(TEXT("WideAngle panel queues an atomic edit"),M->HasPendingChanges());State.TimeUs+=4000;M->SubmitPhysicsState(State);auto* Sensor=M->GetSensor(C.SensorId);
    TestTrue(TEXT("Lens settings apply through manager"),Sensor&&Sensor->Configuration.WideAngle.Model==EWideAngleLens::Equidistant&&Sensor->Configuration.WideAngle.EnvironmentSize==64&&!Sensor->Configuration.WideAngle.bScaleToHorizontalFov);
    for(const TCHAR* Bad:{TEXT(R"JSON({"model":"Unknown"})JSON"),TEXT(R"JSON({"environmentSize":31})JSON"),TEXT(R"JSON({"cutoffAngleRad":"wide"})JSON"),TEXT(R"JSON({"unknown":1})JSON")})
    {(*Fields)[TEXT("wide_angle")]->SetText(FText::FromString(Bad));Panel->ProcessEvent(Apply,nullptr);TestFalse(TEXT("Invalid wide_angle UI rejects before queueing"),M->HasPendingChanges());TestEqual(TEXT("Rejected UI edit preserves prior lens"),Sensor->Configuration.WideAngle.EnvironmentSize,64);}
    Panel->ReleaseSlateResources(true);W->DestroyWorld(false);return true;
}


IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumTriggerPanel,"Xovium.Sensors.TriggeredPanel",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumTriggerPanel::RunTest(const FString&)
{
    const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
    auto* W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);auto* A=W->SpawnActor<AActor>();auto* Root=NewObject<USceneComponent>(A);A->SetRootComponent(Root);Root->RegisterComponent();
    auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();auto C=XoviumSensors::Defaults(ESimSensorKind::Camera);C.SensorId=TEXT("panel-trigger");C.ImageWidth=32;C.ImageHeight=24;C.Camera.bTriggered=true;
    M->AddSensor(M->ClassForKind(C.Kind),C);FSensorPhysicsState State;State.TimeUs=4000;M->SubmitPhysicsState(State);
    auto* Panel=NewObject<USensorManagerWidget>(W);Panel->SetManager(M);Panel->Initialize();auto Slate=Panel->TakeWidget();auto* Property=FindFProperty<FMapProperty>(Panel->GetClass(),TEXT("Fields"));auto* Fields=Property->ContainerPtrToValuePtr<TMap<FName,TObjectPtr<UEditableTextBox>>>(Panel);
    auto* Trigger=Panel->FindFunction(TEXT("TriggerSelected"));auto* Group=Panel->FindFunction(TEXT("TriggerGroup"));TestTrue(TEXT("Trigger controls and group action"),Fields->Contains(TEXT("trigger_time"))&&Trigger&&Group);
    for(const TCHAR* Bad:{TEXT(""),TEXT("-1"),TEXT("1.5"),TEXT("12x"),TEXT("9223372036854775808")})
    {(*Fields)[TEXT("trigger_time")]->SetText(FText::FromString(Bad));Panel->ProcessEvent(Trigger,nullptr);TestFalse(TEXT("Invalid capture timestamp rejected atomically"),M->HasPendingChanges());}
    (*Fields)[TEXT("trigger_time")]->SetText(FText::FromString(TEXT("100001")));Panel->ProcessEvent(Trigger,nullptr);TestTrue(TEXT("Scheduled UI trigger queued"),M->HasPendingChanges());State.TimeUs=8000;M->SubmitPhysicsState(State);auto* Sensor=M->GetSensor(C.SensorId);TestEqual(TEXT("Scheduled request visible"),Sensor->GetTriggerStatus().PendingRequests,int64(1));
    (*Fields)[TEXT("trigger_time")]->SetText(FText::FromString(TEXT("next")));Panel->ProcessEvent(Group,nullptr);State.TimeUs=12000;M->SubmitPhysicsState(State);TestEqual(TEXT("Group button dispatches through manager"),Sensor->GetTriggerStatus().Dispatched,int64(1));
    auto* Apply=Panel->FindFunction(TEXT("Apply"));(*Fields)[TEXT("camera")]->SetText(FText::FromString(TEXT(R"JSON({"bTriggered":1})JSON")));Panel->ProcessEvent(Apply,nullptr);TestFalse(TEXT("Non-Boolean trigger mode rejected"),M->HasPendingChanges());
    Panel->ReleaseSlateResources(true);W->DestroyWorld(false);return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumLogicalPanel,"Xovium.Sensors.LogicalCameraPanel",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumLogicalPanel::RunTest(const FString&)
{
    const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
    auto* W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);auto* A=W->SpawnActor<AActor>();auto* Root=NewObject<USceneComponent>(A);A->SetRootComponent(Root);Root->RegisterComponent();auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();auto C=XoviumSensors::Defaults(ESimSensorKind::LogicalCamera);C.SensorId=TEXT("panel-logical");M->AddSensor(M->ClassForKind(C.Kind),C);FSensorPhysicsState State;State.TimeUs=4000;M->SubmitPhysicsState(State);
    auto* Panel=NewObject<USensorManagerWidget>(W);Panel->SetManager(M);Panel->Initialize();auto Slate=Panel->TakeWidget();auto* Property=FindFProperty<FMapProperty>(Panel->GetClass(),TEXT("Fields"));auto* Fields=Property->ContainerPtrToValuePtr<TMap<FName,TObjectPtr<UEditableTextBox>>>(Panel);auto* Apply=Panel->FindFunction(TEXT("Apply"));TestTrue(TEXT("Logical controls present"),Fields->Contains(TEXT("logical_camera"))&&Apply);
    (*Fields)[TEXT("logical_camera")]->SetText(FText::FromString(TEXT(R"JSON({"aspectRatio":2.5,"bIncludeOwner":false,"frameId":"logical-frame"})JSON")));(*Fields)[TEXT("min_range")]->SetText(FText::FromString(TEXT("0")));(*Fields)[TEXT("max_range")]->SetText(FText::FromString(TEXT("25")));(*Fields)[TEXT("fov")]->SetText(FText::FromString(TEXT("1.7")));Panel->ProcessEvent(Apply,nullptr);TestTrue(TEXT("Logical panel queues validated change"),M->HasPendingChanges());State.TimeUs+=4000;M->SubmitPhysicsState(State);auto* Sensor=M->GetSensor(C.SensorId);
    TestTrue(TEXT("All logical settings applied"),Sensor->Configuration.LogicalCamera.AspectRatio==2.5&&!Sensor->Configuration.LogicalCamera.bIncludeOwner&&Sensor->Configuration.LogicalCamera.FrameId==TEXT("logical-frame")&&Sensor->Configuration.MinRangeM==0&&Sensor->Configuration.MaxRangeM==25&&Sensor->Configuration.HorizontalFovRad==1.7);
    for(const TCHAR* Bad:{TEXT(R"JSON({"aspectRatio":0})JSON"),TEXT(R"JSON({"aspectRatio":"wide"})JSON"),TEXT(R"JSON({"bIncludeOwner":1})JSON"),TEXT(R"JSON({"unknown":1})JSON")}){(*Fields)[TEXT("logical_camera")]->SetText(FText::FromString(Bad));Panel->ProcessEvent(Apply,nullptr);TestFalse(TEXT("Invalid logical edit rejected atomically"),M->HasPendingChanges());TestEqual(TEXT("Previous aspect retained"),Sensor->Configuration.LogicalCamera.AspectRatio,2.5);}
    Panel->ReleaseSlateResources(true);W->DestroyWorld(false);return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FCpuLidarPanel,"Xovium.Sensors.CpuLidarPanel",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FCpuLidarPanel::RunTest(const FString&)
{
    const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(true).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
    auto* W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);auto* A=W->SpawnActor<AActor>();auto* Root=NewObject<USceneComponent>(A);A->SetRootComponent(Root);Root->RegisterComponent();auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();auto C=XoviumSensors::Defaults(ESimSensorKind::Lidar);C.SensorId=TEXT("panel-lidar");C.HorizontalSamples=1;C.HorizontalMinRad=C.HorizontalMaxRad=0;C.UpdateRateHz=250;M->AddSensor(M->ClassForKind(C.Kind),C);FSensorPhysicsState State;State.TimeUs=4000;M->SubmitPhysicsState(State);
    auto* Panel=NewObject<USensorManagerWidget>(W);Panel->SetManager(M);Panel->Initialize();auto Slate=Panel->TakeWidget();auto* Property=FindFProperty<FMapProperty>(Panel->GetClass(),TEXT("Fields"));auto* Fields=Property->ContainerPtrToValuePtr<TMap<FName,TObjectPtr<UEditableTextBox>>>(Panel);auto* Apply=Panel->FindFunction(TEXT("Apply"));TestTrue(TEXT("LiDAR controls present"),Fields->Contains(TEXT("lidar"))&&Apply);
    (*Fields)[TEXT("lidar")]->SetText(FText::FromString(TEXT(R"JSON({"frameId":"panel-frame","bPublishPointCloud":false,"bTraceComplex":false,"bIgnoreOwner":false,"collisionChannel":"ECC_Camera"})JSON")));
    (*Fields)[TEXT("noise_models")]->SetText(FText::FromString(TEXT(R"JSON({"range":{"type":"Gaussian","mean":0.01,"stdDev":0.02}})JSON")));
    Panel->ProcessEvent(Apply,nullptr);TestTrue(TEXT("Complete LiDAR panel edit queued"),M->HasPendingChanges());State.TimeUs+=4000;M->SubmitPhysicsState(State);auto* Sensor=M->GetSensor(C.SensorId);
    TestTrue(TEXT("LiDAR options and noise applied"),Sensor->Configuration.Lidar.FrameId==TEXT("panel-frame")&&!Sensor->Configuration.Lidar.bPublishPointCloud&&!Sensor->Configuration.Lidar.bTraceComplex&&!Sensor->Configuration.Lidar.bIgnoreOwner&&Sensor->Configuration.Lidar.CollisionChannel==ECC_Camera&&Sensor->Configuration.NoiseModels[TEXT("range")].StdDev==.02);
    for(const TCHAR* Bad:{TEXT(R"JSON({"collisionChannel":"invalid"})JSON"),TEXT(R"JSON({"collisionChannel":256})JSON"),TEXT(R"JSON({"collisionChannel":"ECC_MAX"})JSON"),TEXT(R"JSON({"frameId":1})JSON"),TEXT(R"JSON({"bIgnoreOwner":1})JSON"),TEXT(R"JSON({"unknown":1})JSON")}){(*Fields)[TEXT("lidar")]->SetText(FText::FromString(Bad));Panel->ProcessEvent(Apply,nullptr);TestFalse(TEXT("Invalid LiDAR UI edit rejected atomically"),M->HasPendingChanges());TestEqual(TEXT("Prior frame retained"),Sensor->Configuration.Lidar.FrameId,FString(TEXT("panel-frame")));}
    (*Fields)[TEXT("lidar")]->SetText(FText::FromString(TEXT("{}")));(*Fields)[TEXT("noise_models")]->SetText(FText::FromString(TEXT(R"JSON({"range":{"type":"GaussianQuantized","stdDev":0.02}})JSON")));Panel->ProcessEvent(Apply,nullptr);TestFalse(TEXT("Unsupported quantization rejected from panel"),M->HasPendingChanges());
    Panel->ReleaseSlateResources(true);W->DestroyWorld(false);return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FGpuLidarPanel,"Xovium.Sensors.GpuLidarPanel",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FGpuLidarPanel::RunTest(const FString&)
{
    const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
    auto* W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);
    auto* A=W->SpawnActor<AActor>();auto* Root=NewObject<USceneComponent>(A);A->SetRootComponent(Root);Root->RegisterComponent();
    auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();
    auto C=XoviumSensors::Defaults(ESimSensorKind::GpuLidar);C.SensorId=TEXT("panel-gpu-lidar");C.bEnabled=false;
    M->AddSensor(M->ClassForKind(C.Kind),C);FSensorPhysicsState State;State.TimeUs=4000;M->SubmitPhysicsState(State);
    auto* Panel=NewObject<USensorManagerWidget>(W);Panel->SetManager(M);Panel->Initialize();auto Slate=Panel->TakeWidget();
    auto* Property=FindFProperty<FMapProperty>(Panel->GetClass(),TEXT("Fields"));auto* Fields=Property->ContainerPtrToValuePtr<TMap<FName,TObjectPtr<UEditableTextBox>>>(Panel);
    auto* Apply=Panel->FindFunction(TEXT("Apply"));TestTrue(TEXT("GPU controls present"),Fields->Contains(TEXT("gpu_lidar"))&&Apply);
    auto Set=[&](const TCHAR* Key,const TCHAR* Value){(*Fields)[Key]->SetText(FText::FromString(Value));};
    Set(TEXT("gpu_lidar"),TEXT(R"JSON({"faceSize":256,"visibilityMask":7})JSON"));
    Set(TEXT("lidar"),TEXT(R"JSON({"frameId":"gpu-panel","bPublishPointCloud":false,"bIgnoreOwner":false})JSON"));
    Set(TEXT("noise_models"),TEXT(R"JSON({"range":{"type":"Gaussian","stdDev":0.02}})JSON"));
    Set(TEXT("rate"),TEXT("30"));Set(TEXT("position"),TEXT("0.1,0.2,0.3"));Set(TEXT("hsamples"),TEXT("31"));Set(TEXT("seed"),TEXT("73"));
    Panel->ProcessEvent(Apply,nullptr);TestTrue(TEXT("GPU edits queued"),M->HasPendingChanges());State.TimeUs+=4000;M->SubmitPhysicsState(State);
    auto* Sensor=M->GetSensor(C.SensorId);const auto& Active=Sensor->Configuration;
    TestTrue(TEXT("GPU rendering, scan, noise, rate and mount settings apply"),Active.GpuLidar.FaceSize==256&&Active.GpuLidar.VisibilityMask==7&&Active.Lidar.FrameId==TEXT("gpu-panel")&&!Active.Lidar.bPublishPointCloud&&!Active.Lidar.bIgnoreOwner&&Active.NoiseModels[TEXT("range")].StdDev==.02&&Active.UpdateRateHz==30&&Active.PositionFluM==FVector(.1,.2,.3)&&Active.HorizontalSamples==31&&Active.Seed==73);
    for(const TCHAR* Bad:{TEXT(R"JSON({"faceSize":129})JSON"),TEXT(R"JSON({"visibilityMask":-1})JSON"),TEXT(R"JSON({"visibilityMask":4294967296})JSON"),TEXT(R"JSON({"faceSize":"256"})JSON"),TEXT(R"JSON({"unknown":1})JSON"),TEXT(R"JSON({"faceSize":128,"FaceSize":256})JSON")})
    {
        Set(TEXT("gpu_lidar"),Bad);Panel->ProcessEvent(Apply,nullptr);TestFalse(TEXT("Invalid GPU edit rejects atomically"),M->HasPendingChanges());TestEqual(TEXT("Rejected GPU edit preserves active face size"),Active.GpuLidar.FaceSize,256);
    }
    Set(TEXT("gpu_lidar"),TEXT("{}"));Set(TEXT("rate"),TEXT("61"));Panel->ProcessEvent(Apply,nullptr);TestFalse(TEXT("GPU rate limit enforced by panel"),M->HasPendingChanges());
    Panel->ReleaseSlateResources(true);W->DestroyWorld(false);return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAudioPanel,"Xovium.Sensors.LogicalAudioPanel",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FAudioPanel::RunTest(const FString&)
{
    const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
    auto* W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);auto* A=W->SpawnActor<AActor>();auto* Root=NewObject<USceneComponent>(A);A->SetRootComponent(Root);Root->RegisterComponent();auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();
    auto C=XoviumSensors::Defaults(ESimSensorKind::LogicalAudio);C.SensorId=TEXT("panel-audio");C.UpdateRateHz=250;M->AddSensor(M->ClassForKind(C.Kind),C);FSensorPhysicsState State;State.TimeUs=4000;M->SubmitPhysicsState(State);
    auto* Panel=NewObject<USensorManagerWidget>(W);Panel->SetManager(M);Panel->Initialize();auto Slate=Panel->TakeWidget();auto* Property=FindFProperty<FMapProperty>(Panel->GetClass(),TEXT("Fields"));auto* Fields=Property->ContainerPtrToValuePtr<TMap<FName,TObjectPtr<UEditableTextBox>>>(Panel);auto* Apply=Panel->FindFunction(TEXT("Apply"));auto* Play=Panel->FindFunction(TEXT("PlayAudio"));auto* Stop=Panel->FindFunction(TEXT("StopAudio"));
    TestTrue(TEXT("Logical audio controls present"),Fields->Contains(TEXT("logical_audio"))&&Apply&&Play&&Stop);
    auto* PlayButton=Cast<UButton>(FindFProperty<FObjectProperty>(Panel->GetClass(),TEXT("AudioPlayButton"))->GetObjectPropertyValue_InContainer(Panel));
    auto* StopButton=Cast<UButton>(FindFProperty<FObjectProperty>(Panel->GetClass(),TEXT("AudioStopButton"))->GetObjectPropertyValue_InContainer(Panel));
    TestTrue(TEXT("Detector exposes playback controls disabled until emission is applied"),PlayButton&&StopButton&&PlayButton->GetVisibility()==ESlateVisibility::Visible&&!PlayButton->GetIsEnabled()&&!StopButton->GetIsEnabled());
    (*Fields)[TEXT("logical_audio")]->SetText(FText::FromString(TEXT(R"JSON({"bDetect":true,"volumeThreshold":0.2,"bEmit":true,"bPlayOnStart":false,"emissionVolume":0.6,"innerRadiusM":0.5,"falloffDistanceM":8,"playDurationSeconds":2,"frameId":"panel-frame"})JSON")));
    Panel->ProcessEvent(Apply,nullptr);TestTrue(TEXT("Audio panel queues configuration"),M->HasPendingChanges());State.TimeUs+=4000;M->SubmitPhysicsState(State);auto* Sensor=M->GetSensor(C.SensorId);const auto& Active=Sensor->Configuration.LogicalAudio;
    TestTrue(TEXT("All audio settings apply"),Active.bDetect&&Active.bEmit&&!Active.bPlayOnStart&&Active.VolumeThreshold==.2&&Active.EmissionVolume==.6&&Active.InnerRadiusM==.5&&Active.FalloffDistanceM==8&&Active.PlayDurationSeconds==2&&Active.FrameId==TEXT("panel-frame"));
    Panel->SetManager(M); // Same refresh path as the 10 Hz timer, without reselecting.
    TestTrue(TEXT("Applied emission enables visible controls without reselection"),PlayButton->GetVisibility()==ESlateVisibility::Visible&&PlayButton->GetIsEnabled()&&StopButton->GetIsEnabled());
    PlayButton->OnClicked.Broadcast();State.TimeUs+=4000;M->SubmitPhysicsState(State);TestTrue(TEXT("Play button starts source"),Sensor->GetNativeSensorStatus().LastLogicalAudio.bSourcePlaying);
    StopButton->OnClicked.Broadcast();State.TimeUs+=4000;M->SubmitPhysicsState(State);TestFalse(TEXT("Stop button stops source"),Sensor->GetNativeSensorStatus().LastLogicalAudio.bSourcePlaying);
    for(const TCHAR* Bad:{TEXT(R"({"playDurationSeconds":1.5})"),TEXT(R"({"bEmit":1})"),TEXT(R"({"emissionVolume":2})"),TEXT(R"({"unknown":1})"),TEXT(R"({"bDetect":true,"BDetect":false})")})
    {(*Fields)[TEXT("logical_audio")]->SetText(FText::FromString(Bad));Panel->ProcessEvent(Apply,nullptr);TestFalse(TEXT("Invalid audio UI edit rejected atomically"),M->HasPendingChanges());TestEqual(TEXT("Prior duration retained"),Active.PlayDurationSeconds,int64(2));}
    (*Fields)[TEXT("logical_audio")]->SetText(FText::FromString(TEXT(R"({"bEmit":false})")));Panel->ProcessEvent(Apply,nullptr);State.TimeUs+=4000;M->SubmitPhysicsState(State);Panel->SetManager(M);
    TestTrue(TEXT("Removing emission disables playback without reselection"),PlayButton->GetVisibility()==ESlateVisibility::Visible&&!PlayButton->GetIsEnabled()&&!StopButton->GetIsEnabled());
    Panel->ReleaseSlateResources(true);W->DestroyWorld(false);return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FEnvironmentalPanel,"Xovium.Sensors.EnvironmentalPanel",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FEnvironmentalPanel::RunTest(const FString&)
{
    const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
    auto* W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);auto* A=W->SpawnActor<AActor>();auto* Root=NewObject<USceneComponent>(A);A->SetRootComponent(Root);Root->RegisterComponent();auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();
    auto C=XoviumSensors::Defaults(ESimSensorKind::Environmental);C.SensorId=TEXT("panel-environment");M->AddSensor(M->ClassForKind(C.Kind),C);FSensorPhysicsState State;State.TimeUs=4000;M->SubmitPhysicsState(State);
    auto* Panel=NewObject<USensorManagerWidget>(W);Panel->SetManager(M);Panel->Initialize();auto Slate=Panel->TakeWidget();auto* Property=FindFProperty<FMapProperty>(Panel->GetClass(),TEXT("Fields"));auto* Fields=Property->ContainerPtrToValuePtr<TMap<FName,TObjectPtr<UEditableTextBox>>>(Panel);auto* Apply=Panel->FindFunction(TEXT("Apply"));
    auto* Library=Cast<UComboBoxString>(FindFProperty<FObjectProperty>(Panel->GetClass(),TEXT("AddKind"))->GetObjectPropertyValue_InContainer(Panel));
    TestTrue(TEXT("Environment in runtime sensor library"),Library&&Library->FindOptionIndex(TEXT("environmental_sensor"))!=INDEX_NONE);
    TestTrue(TEXT("Environmental controls available"),Fields->Contains(TEXT("environmental"))&&Apply);
    (*Fields)[TEXT("environmental")]->SetText(FText::FromString(TEXT(R"JSON({"output":"Vector3","variableX":"wind_north","variableY":"wind_east","variableZ":"wind_down","vectorBasis":"WorldNed","transform":"SubtractVelocityLocal","frameId":"panel-airflow"})JSON")));
    (*Fields)[TEXT("rate")]->SetText(FText::FromString(TEXT("25")));(*Fields)[TEXT("position")]->SetText(FText::FromString(TEXT("1,2,3")));
    Panel->ProcessEvent(Apply,nullptr);TestTrue(TEXT("Panel queues complete environmental configuration"),M->HasPendingChanges());State.TimeUs+=4000;State.VelocityNedMps=FVector(2,3,4);M->SubmitPhysicsState(State);
    auto* Sensor=M->GetSensor(C.SensorId);if(!TestNotNull(TEXT("Panel sensor"),Sensor)){Panel->ReleaseSlateResources(true);W->DestroyWorld(false);return false;}
    const auto& Config=Sensor->Configuration;const auto& Measurement=Sensor->GetNativeSensorStatus().LastEnvironmental;
    TestTrue(TEXT("Rate/mount and vector controls applied"),Config.UpdateRateHz==25&&Config.PositionFluM==FVector(1,2,3)&&Config.Environmental.Output==EEnvironmentalOutput::Vector3&&Config.Environmental.Transform==EEnvironmentalTransform::SubtractVelocityLocal&&Config.Environmental.FrameId==TEXT("panel-airflow"));
    TestTrue(TEXT("Live field reading uses configured units and mounted velocity"),Measurement.Units==TEXT("m/s")&&Measurement.VectorValue.Equals(FVector(1.9998,-2.0002,-4),1.e-10));
    for(const TCHAR* Bad:{TEXT(R"({"output":1})"),TEXT(R"({"transform":"Unknown"})"),TEXT(R"({"variableX":"temperature"})"),TEXT(R"({"output":"Scalar","Output":"Vector3"})"),TEXT(R"({"unknown":1})")})
    {(*Fields)[TEXT("environmental")]->SetText(FText::FromString(Bad));Panel->ProcessEvent(Apply,nullptr);TestFalse(TEXT("Invalid environmental UI edit is atomic"),M->HasPendingChanges());TestEqual(TEXT("Prior output retained"),Config.Environmental.Output,EEnvironmentalOutput::Vector3);}
    (*Fields)[TEXT("environmental")]->SetText(FText::FromString(TEXT(R"JSON({"fileFormat":"Csv","datasetAsset":"","datasetFile":"Plugins/XoviumSensors/TestData/environmental-example.csv","csv":{"bStaticTime":true,"coordinates":"WorldNed"}})JSON")));
    Panel->ProcessEvent(Apply,nullptr);TestTrue(TEXT("Panel queues CSV file and options"),M->HasPendingChanges());State.TimeUs+=40000;M->SubmitPhysicsState(State);
    TestTrue(TEXT("Panel CSV configuration publishes real field data"),Config.Environmental.FileFormat==EEnvironmentalFileFormat::Csv&&Config.Environmental.Csv.bStaticTime&&Measurement.Units.IsEmpty()&&Measurement.VectorValue.Equals(FVector(1.9998,-2.0002,-4),1.e-10));
    (*Fields)[TEXT("environmental")]->SetText(FText::FromString(TEXT(R"JSON({"csv":{"xColumn":"missing"}})JSON")));Panel->ProcessEvent(Apply,nullptr);TestFalse(TEXT("Panel rejects missing CSV columns before replacement"),M->HasPendingChanges());TestEqual(TEXT("Prior CSV options retained"),Config.Environmental.Csv.XColumn,FString(TEXT("x")));
    Panel->SetManager(M);Panel->ReleaseSlateResources(true);W->DestroyWorld(false);return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTouchPanel,"Xovium.Sensors.TouchPanel",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FTouchPanel::RunTest(const FString&)
{
    const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
    auto* W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);auto* A=W->SpawnActor<AActor>();auto* Root=NewObject<USceneComponent>(A);A->SetRootComponent(Root);Root->RegisterComponent();auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();
    auto C=XoviumSensors::Defaults(ESimSensorKind::Touch);C.SensorId=TEXT("panel-touch");M->AddSensor(M->ClassForKind(C.Kind),C);FSensorPhysicsState State;State.TimeUs=4000;M->SubmitPhysicsState(State);
    auto* Panel=NewObject<USensorManagerWidget>(W);Panel->SetManager(M);Panel->Initialize();auto Slate=Panel->TakeWidget();auto* Property=FindFProperty<FMapProperty>(Panel->GetClass(),TEXT("Fields"));auto* Fields=Property->ContainerPtrToValuePtr<TMap<FName,TObjectPtr<UEditableTextBox>>>(Panel);auto* Apply=Panel->FindFunction(TEXT("Apply"));
    auto* Library=Cast<UComboBoxString>(FindFProperty<FObjectProperty>(Panel->GetClass(),TEXT("AddKind"))->GetObjectPropertyValue_InContainer(Panel));
    TestTrue(TEXT("Touch available in sensor library"),Library&&Library->FindOptionIndex(TEXT("touch"))!=INDEX_NONE);
    auto* Arm=Cast<UButton>(FindFProperty<FObjectProperty>(Panel->GetClass(),TEXT("TouchArmButton"))->GetObjectPropertyValue_InContainer(Panel));
    auto* Disarm=Cast<UButton>(FindFProperty<FObjectProperty>(Panel->GetClass(),TEXT("TouchDisarmButton"))->GetObjectPropertyValue_InContainer(Panel));
    TestTrue(TEXT("Touch controls exposed"),Fields->Contains(TEXT("touch"))&&Fields->Contains(TEXT("contact"))&&Apply&&Arm&&Disarm&&Arm->GetVisibility()==ESlateVisibility::Visible);
    (*Fields)[TEXT("touch")]->SetText(FText::FromString(TEXT(R"({"targetSubstring":"TargetSurface","durationSeconds":0.015,"bInitiallyArmed":false})")));
    (*Fields)[TEXT("rate")]->SetText(FText::FromString(TEXT("30")));Panel->ProcessEvent(Apply,nullptr);TestTrue(TEXT("Touch configuration queued"),M->HasPendingChanges());State.TimeUs+=4000;M->SubmitPhysicsState(State);
    auto* Sensor=CastChecked<UTouchSensorComponent>(M->GetSensor(C.SensorId));TestEqual(TEXT("Panel duration applied"),Sensor->Configuration.Touch.DurationSeconds,.015);TestEqual(TEXT("Rate controls status"),Sensor->Configuration.UpdateRateHz,30.);
    Arm->OnClicked.Broadcast();TestFalse(TEXT("Arm waits for boundary"),Sensor->GetTouchState().bArmed);State.TimeUs+=4000;M->SubmitPhysicsState(State);TestTrue(TEXT("Arm action active"),Sensor->GetTouchState().bArmed);
    Disarm->OnClicked.Broadcast();State.TimeUs+=4000;M->SubmitPhysicsState(State);TestFalse(TEXT("Disarm action active"),Sensor->GetTouchState().bArmed);
    for(const TCHAR* Bad:{TEXT(R"({"durationSeconds":-1})"),TEXT(R"({"targetSubstring":""})"),TEXT(R"({"bInitiallyArmed":1})"),TEXT(R"({"durationSeconds":1,"DurationSeconds":2})"),TEXT(R"({"unknown":true})")})
    {(*Fields)[TEXT("touch")]->SetText(FText::FromString(Bad));Panel->ProcessEvent(Apply,nullptr);TestFalse(TEXT("Invalid touch panel change rejected atomically"),M->HasPendingChanges());TestEqual(TEXT("Existing duration retained"),Sensor->Configuration.Touch.DurationSeconds,.015);}
    Panel->SetManager(M);auto* Diagnostics=Cast<UTextBlock>(FindFProperty<FObjectProperty>(Panel->GetClass(),TEXT("Diagnostics"))->GetObjectPropertyValue_InContainer(Panel));
    TestTrue(TEXT("Live unavailable diagnostics"),Diagnostics&&Diagnostics->GetText().ToString().Contains(TEXT("data unavailable")));
    TArray<UWidget*> Widgets;Panel->WidgetTree->GetAllWidgets(Widgets);bool Label=false;for(auto* Widget:Widgets)if(auto* Text=Cast<UTextBlock>(Widget))Label|=Text->GetText().ToString().Contains(TEXT("Simulation only"));TestTrue(TEXT("Panel identifies simulation-only status"),Label);
    Panel->ReleaseSlateResources(true);W->DestroyWorld(false);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FSdfPanel,"Xovium.Sensors.SdfPanelImport",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FSdfPanel::RunTest(const FString&)
{
    const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
    auto* W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);auto* A=W->SpawnActor<AActor>();auto* Root=NewObject<USceneComponent>(A);A->SetRootComponent(Root);Root->RegisterComponent();auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();
    auto* Panel=NewObject<USensorManagerWidget>(W);Panel->SetManager(M);Panel->Initialize();auto Slate=Panel->TakeWidget();auto* Property=FindFProperty<FMapProperty>(Panel->GetClass(),TEXT("Fields"));auto* Fields=Property->ContainerPtrToValuePtr<TMap<FName,TObjectPtr<UEditableTextBox>>>(Panel);auto* Import=Panel->FindFunction(TEXT("ImportSdf"));
    if(!TestTrue(TEXT("SDF controls in empty panel"),Fields->Contains(TEXT("sdf_file"))&&Fields->Contains(TEXT("sdf_context"))&&Import)){Panel->ReleaseSlateResources(true);W->DestroyWorld(false);return false;}
    (*Fields)[TEXT("sdf_file")]->SetText(FText::FromString(FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/sdf-imu-example.sdf"))));
    (*Fields)[TEXT("sdf_context")]->SetText(FText::FromString(TEXT(R"({"idPrefix":"panel-","parentMount":{"positionFluM":{"x":1,"y":2,"z":3}}})")));
    Panel->ProcessEvent(Import,nullptr);TestTrue(TEXT("F4 import queues a sensor"),M->HasPendingChanges());FSensorPhysicsState S;S.TimeUs=4000;M->SubmitPhysicsState(S);
    auto* Sensor=M->GetSensor(TEXT("panel-sdf_imu"));if(TestNotNull(TEXT("F4 stable ID prefix applied"),Sensor))
    {TestTrue(TEXT("F4 explicit mount context composed"),Sensor->Configuration.PositionFluM.Equals(FVector(1.1,2,3.05),1.e-12));TestEqual(TEXT("Imported F4 sensor samples"),Sensor->GetSensorStatus().SampleCount,int64(1));}
    Panel->SetManager(M); // Exercise the ordinary 10 Hz refresh/selection path.
    Panel->ProcessEvent(Import,nullptr);TestFalse(TEXT("Duplicate import cannot alter active set"),M->HasPendingChanges());
    auto* Notice=Cast<UTextBlock>(FindFProperty<FObjectProperty>(Panel->GetClass(),TEXT("Notice"))->GetObjectPropertyValue_InContainer(Panel));TestTrue(TEXT("Duplicate diagnostic visible"),Notice&&Notice->GetText().ToString().Contains(TEXT("Duplicate sensor ID")));
    for(const TCHAR* Bad:{TEXT(R"({"seed":1,"seed":2})"),TEXT(R"({"unknown":1})"),TEXT(R"({"seed":1.5})"),TEXT(R"({"bEnabled":"true"})"),TEXT(R"({"relativeFrames":{"mount":{"bRigidlyAttached":false}}})")})
    {(*Fields)[TEXT("sdf_context")]->SetText(FText::FromString(Bad));Panel->ProcessEvent(Import,nullptr);TestFalse(TEXT("Invalid mount context cannot queue changes"),M->HasPendingChanges());}
    TestEqual(TEXT("Active sensor preserved after rejection"),M->GetAllSensors().Num(),1);
    (*Fields)[TEXT("sdf_context")]->SetText(FText::FromString(TEXT(R"({"idPrefix":"panel-"})")));
    (*Fields)[TEXT("sdf_file")]->SetText(FText::FromString(FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/sdf-logical-audio-example.sdf"))));
    Panel->ProcessEvent(Import,nullptr);TestTrue(TEXT("F4 plugin import queues complete batch"),M->HasPendingChanges());
    TestTrue(TEXT("Panel reports both components"),Notice->GetText().ToString().Contains(TEXT("2 sensor(s)")));S.TimeUs+=4000;M->SubmitPhysicsState(S);
    TestEqual(TEXT("Existing sensor plus source and microphone"),M->GetAllSensors().Num(),3);auto* Mic=M->GetSensor(TEXT("panel-mic_0"));
    if(TestNotNull(TEXT("F4 imported microphone"),Mic))TestEqual(TEXT("F4 imported source detected"),Mic->GetSensorStatus().LastLogicalAudio.Detections.Num(),1);
    Panel->ReleaseSlateResources(true);W->DestroyWorld(false);return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumRecordingPanel,"Xovium.Sensors.Recording.Panel",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumRecordingPanel::RunTest(const FString&)
{
    const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
    auto* W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);auto* A=W->SpawnActor<AActor>();auto* Root=NewObject<USceneComponent>(A);A->SetRootComponent(Root);Root->RegisterComponent();auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();
    auto* Bus=W->GetSubsystem<USensorWorldSubsystem>();auto* Panel=NewObject<USensorManagerWidget>(W);Panel->SetManager(M);Panel->Initialize();auto Slate=Panel->TakeWidget();
    auto* P=FindFProperty<FMapProperty>(Panel->GetClass(),TEXT("Fields"));auto* Fields=P->ContainerPtrToValuePtr<TMap<FName,TObjectPtr<UEditableTextBox>>>(Panel);
    auto* Start=Panel->FindFunction(TEXT("StartRecording"));auto* Stop=Panel->FindFunction(TEXT("StopRecording"));
    TestTrue(TEXT("Recording controls exist without any sensors"),Fields->Contains(TEXT("recording"))&&Start&&Stop);
    for(const TCHAR* Bad:{TEXT(R"JSON({"maxQueuedMiB":0})JSON"),TEXT(R"JSON({"maxRecordMiB":1.5})JSON"),TEXT(R"JSON({"sensorIds":"imu"})JSON"),TEXT(R"JSON({"maxFileMibTypo":1})JSON"),TEXT(R"JSON({"sessionName":"a","sessionName":"b"})JSON"),TEXT(R"JSON({"vehicleIds":[{"a":0,"b":0,"c":0,"d":0}]})JSON")})
    {(*Fields)[TEXT("recording")]->SetText(FText::FromString(Bad));Panel->ProcessEvent(Start,nullptr);TestEqual(TEXT("Invalid UI options do not start a recording"),Bus->GetRecordingStatus().State,ESensorRecordingState::Idle);}
    (*Fields)[TEXT("recording")]->SetText(FText::FromString(TEXT(R"JSON({"sessionName":"panel-test","bRecordPhysics":true,"vehicleIds":[]})JSON")));Panel->ProcessEvent(Start,nullptr);TestEqual(TEXT("Valid settings start world recorder"),Bus->GetRecordingStatus().State,ESensorRecordingState::Recording);
    const FString Path=Bus->GetRecordingStatus().Path;Panel->ProcessEvent(Start,nullptr);TestEqual(TEXT("Repeated start preserves session"),Bus->GetRecordingStatus().Path,Path);
    auto C=XoviumSensors::Defaults(ESimSensorKind::Imu);C.SensorId=TEXT("panel-imu");M->AddSensor(UImuSensorComponent::StaticClass(),C);FSensorPhysicsState State;State.TimeUs=4000;M->SubmitPhysicsState(State);
    Panel->ProcessEvent(Panel->FindFunction(TEXT("Close")),nullptr);TestEqual(TEXT("Closing panel does not stop recorder"),Bus->GetRecordingStatus().State,ESensorRecordingState::Recording);
    Panel->ProcessEvent(Stop,nullptr);TestEqual(TEXT("Panel Stop drains complete file"),Bus->GetRecordingStatus().State,ESensorRecordingState::Complete);TestEqual(TEXT("Physics + creation + sample retained"),Bus->GetRecordingStatus().WrittenRecords,int64(3));
    auto* StatusProperty=FindFProperty<FObjectPropertyBase>(Panel->GetClass(),TEXT("RecordingStatus"));auto* Status=Cast<UTextBlock>(StatusProperty->GetObjectPropertyValue_InContainer(Panel));TestTrue(TEXT("Panel displays completed path and state"),Status&&Status->GetText().ToString().Contains(Path)&&Status->GetText().ToString().Contains(TEXT("Complete")));
    Panel->ReleaseSlateResources(true);W->DestroyWorld(false);return true;
}
#endif
