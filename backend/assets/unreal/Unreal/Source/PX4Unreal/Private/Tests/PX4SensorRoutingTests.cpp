#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "PX4SensorRouterComponent.h"
#include "PX4Plane.h"
#include "SensorManagerComponent.h"
#include "SensorWorldSubsystem.h"
#include "SensorManagerWidget.h"
#include "ImuSensorComponent.h"
#include "StandardSensorComponents.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"
#include "Components/EditableTextBox.h"
#include "Components/TextBlock.h"
#include "UObject/UnrealType.h"
#include <limits>
namespace
{
using Input=ue_px4::SensorInput;
struct FRouteWorld
{
    UWorld* W;USensorManagerComponent* M;UPX4SensorRouterComponent* R;int64 Time=0;
    FRouteWorld()
    {
        const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
        W=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);M=Manager();R=NewObject<UPX4SensorRouterComponent>(M->GetOwner());M->GetOwner()->AddInstanceComponent(R);R->RegisterComponent();R->InitializeRouting(M);
    }
    ~FRouteWorld(){W->DestroyWorld(false);}
    USensorManagerComponent* Manager(){auto* A=W->SpawnActor<AActor>();auto* Root=NewObject<USceneComponent>(A);A->SetRootComponent(Root);Root->RegisterComponent();auto* Result=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(Result);Result->RegisterComponent();return Result;}
    void Add(ESimSensorKind K,const FString& Id,double Rate=250){auto C=XoviumSensors::Defaults(K);C.SensorId=Id;C.UpdateRateHz=Rate;C.NoiseStdDev=0;C.AccelNoiseStdDev=0;C.GyroNoiseStdDev=0;C.PositionNoiseM=0;C.VelocityNoiseMps=0;if(K==ESimSensorKind::Lidar){C.HorizontalSamples=3;C.VerticalSamples=1;C.HorizontalMinRad=-.2;C.HorizontalMaxRad=.2;C.RotationFluRad=FVector(0,UE_DOUBLE_PI/2,0);}M->AddSensor(USensorManagerComponent::ClassForKind(K),C);}
    void Submit(int64 T){Time=T;FSensorPhysicsState S;S.TimeUs=T;S.PositionNedM=FVector(0,0,-2);S.VelocityNedMps=FVector(12,3,1);M->SubmitPhysicsState(S);}
    ue_px4::ManagedSensorFrame Step(){Submit(Time+4000);ue_px4::ManagedSensorFrame F;R->BuildFrame(Time,F);R->MarkFrameSent(Time);return F;}
};
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRoutingSixChannels,"Xovium.Sensors.Px4Routing.SixChannels",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FRoutingSixChannels::RunTest(const FString&)
{
    FRouteWorld W;for(auto K:{ESimSensorKind::Imu,ESimSensorKind::Gps,ESimSensorKind::Magnetometer,ESimSensorKind::Barometer,ESimSensorKind::Airspeed,ESimSensorKind::Lidar})W.Add(K,XoviumSensors::KindName(K),K==ESimSensorKind::Gps?50:250);
    auto Default=W.Step();TestTrue(TEXT("Default exchange remains bridge owned"),Default.imu==Input::Bridge&&Default.gps==Input::Bridge&&!Default.has_distance);
    FPX4SensorRoutingConfiguration C;C.bEnabled=true;C.ImuId=TEXT("imu");C.GpsId=TEXT("gps");C.MagnetometerId=TEXT("magnetometer");C.BarometerId=TEXT("barometer");C.AirspeedId=TEXT("airspeed");C.DistanceId=TEXT("lidar");C.DistanceDeviceId=7;
    if(!TestTrue(*W.R->LastError,W.R->ConfigureRouting(C)))return false;
    TestFalse(TEXT("Routing applies at a boundary"),W.R->Configuration.bEnabled);auto F=W.Step();TestTrue(TEXT("Six native typed outputs routed"),F.imu==Input::Measurement&&F.gps==Input::Measurement&&F.magnetometer==Input::Measurement&&F.barometer==Input::Measurement&&F.airspeed==Input::Measurement&&F.has_distance);
    TestTrue(TEXT("Combined packet satisfies receiver contract"),ue_px4::valid(F,W.Time));TestTrue(TEXT("IMU uses measured gravity"),FMath::Abs(F.specific_force_body_mps2.z+9.80665)<1.e-9);TestEqual(TEXT("Distance uses requested device"),F.distance.id,uint8(7));TestEqual(TEXT("Downward FLU mount has PX4 downward orientation"),F.distance.orientation,uint8(25));TestTrue(TEXT("Collision miss remains explicit infinity"),std::isinf(F.distance.distance_m));
    auto Next=W.Step();TestEqual(TEXT("50 Hz GPS does not pretend freshness at 250 Hz"),Next.gps,Input::NoUpdate);TestEqual(TEXT("GPS status explains waiting"),W.R->GetRoutingStatus()[1].State,EPX4SensorRouteState::Waiting);
    TestFalse(TEXT("Repeated boundary rejected"),W.R->BuildFrame(W.Time,F));TestEqual(TEXT("Rejection leaves existing output unchanged"),F.gps,Input::Measurement);
    auto Bad=C;Bad.ImuId=TEXT("barometer");TestFalse(TEXT("Wrong-kind transaction rejected"),W.R->ConfigureRouting(Bad));TestEqual(TEXT("Active selection retained"),W.R->Configuration.ImuId,C.ImuId);
    Bad=C;Bad.DistanceRayIndex=99;TestFalse(TEXT("Out-of-scan index rejected"),W.R->ConfigureRouting(Bad));
    Bad=C;Bad.DistanceRayIndex=0;TestTrue(TEXT("New ray queued"),W.R->ConfigureRouting(Bad));F=W.Step();TestFalse(TEXT("Does not relabel a cached centre ray"),F.has_distance);F=W.Step();TestTrue(TEXT("Fresh selected ray routed"),F.has_distance);TestEqual(TEXT("Off-axis beam gets custom orientation"),F.distance.orientation,uint8(100));return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRoutingLifecycle,"Xovium.Sensors.Px4Routing.Lifecycle",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FRoutingLifecycle::RunTest(const FString&)
{
    FRouteWorld W;W.Add(ESimSensorKind::Imu,TEXT("shared"));W.Step();auto* Other=W.Manager();auto C=XoviumSensors::Defaults(ESimSensorKind::Imu);C.SensorId=TEXT("shared");C.AccelBiasFrd=FVector(99,0,0);Other->AddSensor(UImuSensorComponent::StaticClass(),C);
    auto Mounted=W.M->GetSensor(TEXT("shared"))->Configuration;Mounted.RotationFluRad=FVector(0,0,UE_DOUBLE_PI/2);Mounted.AccelBiasFrd=FVector(1,0,0);Mounted.GyroBiasFrd=FVector(0,1,0);W.M->ConfigureSensor(TEXT("shared"),Mounted);
    FPX4SensorRoutingConfiguration Routes;Routes.bEnabled=true;Routes.ImuId=TEXT("shared");TestTrue(TEXT("Configure own vehicle"),W.R->ConfigureRouting(Routes));W.Submit(8000);FSensorPhysicsState State;State.TimeUs=8000;Other->SubmitPhysicsState(State);ue_px4::ManagedSensorFrame F;W.R->BuildFrame(8000,F);W.R->MarkFrameSent(8000);
    TestTrue(TEXT("FRD mounted accelerometer rotated into body"),FMath::Abs(F.specific_force_body_mps2.x)<1.e-9&&FMath::Abs(F.specific_force_body_mps2.y+1)<1.e-9);TestTrue(TEXT("Gyro mounting applied independently"),FMath::Abs(F.angular_velocity_body_radps.x-1)<1.e-9);TestTrue(TEXT("Other vehicle cannot overwrite shared ID"),FMath::Abs(F.specific_force_body_mps2.x-99)>90);
    W.M->EnableSensor(TEXT("shared"),false);F=W.Step();TestEqual(TEXT("Disabled selection falls back visibly"),F.imu,Input::Bridge);TestEqual(TEXT("Fallback diagnostic state"),W.R->GetRoutingStatus()[0].State,EPX4SensorRouteState::Fallback);
    Routes.Unavailable=EPX4UnavailableSensor::Suppress;W.R->ConfigureRouting(Routes);F=W.Step();TestEqual(TEXT("Explicit suppression keeps clock but clears IMU freshness"),F.imu,Input::NoUpdate);
    W.M->EnableSensor(TEXT("shared"),true);F=W.Step();TestEqual(TEXT("Re-enabled sensor resumes"),F.imu,Input::Measurement);W.M->ResetSensor(TEXT("shared"));F=W.Step();TestEqual(TEXT("Reset yields a fresh source"),F.imu,Input::Measurement);
    auto* Bus=W.W->GetSubsystem<USensorWorldSubsystem>();const auto Removal=Bus->OnNativeImuMeasurement.AddLambda([&](const FImuMeasurement& M){if(M.VehicleId==W.M->VehicleId)W.M->RemoveSensor(M.SensorId);});F=W.Step();Bus->OnNativeImuMeasurement.Remove(Removal);TestEqual(TEXT("Removal during publication cancels flight forwarding"),F.imu,Input::NoUpdate);
    Routes.bEnabled=false;TestTrue(TEXT("Can disable routing after selected sensor disappears"),W.R->ConfigureRouting(Routes));F=W.Step();TestEqual(TEXT("Disabled routing restores original bridge"),F.imu,Input::Bridge);
    W.M->AddSensor(UImuSensorComponent::StaticClass(),Mounted);W.Step();Routes.bEnabled=true;W.R->ConfigureRouting(Routes);F=W.Step();TestEqual(TEXT("Recreated same ID binds to new component"),F.imu,Input::Measurement);
    W.R->DestroyComponent();Other->SubmitPhysicsState(FSensorPhysicsState());return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRoutingStale,"Xovium.Sensors.Px4Routing.StaleAndReceiver",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FRoutingStale::RunTest(const FString&)
{
    FRouteWorld W;W.Add(ESimSensorKind::Imu,TEXT("imu"));W.Add(ESimSensorKind::Gps,TEXT("gps"));W.Step();FPX4SensorRoutingConfiguration C;C.bEnabled=true;C.ImuId=TEXT("imu");C.GpsId=TEXT("gps");C.MaxAgePeriods=1;C.MaxDelaySeconds=0;W.R->ConfigureRouting(C);W.Step();
    auto* Bus=W.W->GetSubsystem<USensorWorldSubsystem>();auto M=W.M->GetSensor(TEXT("imu"))->GetNativeSensorStatus().LastMeasurement;M.TimeUs=1;Bus->Publish(W.M,M);
    // Advance the manager's boundary without another sample, then replace cache
    // with an old/future publication to test the transport boundary validation.
    W.Submit(12000);M.TimeUs=1;Bus->Publish(W.M,M);ue_px4::ManagedSensorFrame F;W.R->BuildFrame(12000,F);TestEqual(TEXT("Stale cache falls back"),F.imu,Input::Bridge);
    W.Submit(16000);M.TimeUs=20000;Bus->Publish(W.M,M);W.R->BuildFrame(16000,F);TestEqual(TEXT("Future cache rejected"),F.imu,Input::Bridge);
    W.Submit(20000);M.TimeUs=20000;M.SpecificForceFrdMps2=FVector(1000,0,0);Bus->Publish(W.M,M);W.R->BuildFrame(20000,F);TestEqual(TEXT("PX4 FIFO overflow is visible fallback"),F.imu,Input::Bridge);TestTrue(TEXT("Diagnostic explains FIFO limit"),W.R->GetRoutingStatus()[0].Diagnostic.Contains(TEXT("FIFO")));
    W.Submit(24000);auto G=W.M->GetSensor(TEXT("gps"))->GetNativeSensorStatus().LastGps;G.TimeUs=24000;G.bReceiverModel=true;G.bValidFix=false;G.FixType=1;G.SatellitesUsed=2;G.HorizontalAccuracyM=123;G.VerticalAccuracyM=456;Bus->Publish(W.M,G);W.R->BuildFrame(24000,F);TestEqual(TEXT("Real GPS denial remains measured data"),F.gps,Input::Measurement);TestEqual(TEXT("No-fix is forwarded"),F.gps_sample.fix_type,uint8(1));TestEqual(TEXT("Receiver satellite count retained"),F.gps_sample.satellites,uint8(2));TestEqual(TEXT("Receiver accuracy retained"),F.gps_sample.horizontal_accuracy_m,123.);
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRoutingProfiles,"Xovium.Sensors.Px4Routing.Profiles",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FRoutingProfiles::RunTest(const FString&)
{
    FRouteWorld W;W.M->SetProfileIdentity(TEXT("routing-test-")+FGuid::NewGuid().ToString(EGuidFormats::Digits),0);W.Add(ESimSensorKind::Imu,TEXT("imu"));W.Step();
    TestTrue(TEXT("JSON applies selected ID"),W.R->ConfigureRoutingJson(TEXT(R"JSON({"bEnabled":true,"imuId":"imu","unavailable":"Suppress"})JSON")));W.Step();TestTrue(TEXT("Save full per-model routing profile"),W.R->SaveRoutingProfile());
    TestTrue(TEXT("Disable routing"),W.R->ConfigureRoutingJson(TEXT(R"JSON({"bEnabled":false})JSON")));W.Step();TestTrue(TEXT("Load profile transaction"),W.R->LoadRoutingProfile());W.Step();TestTrue(TEXT("Profile restored enabled route"),W.R->Configuration.bEnabled&&W.R->Configuration.ImuId==TEXT("imu")&&W.R->Configuration.Unavailable==EPX4UnavailableSensor::Suppress);
    for(const TCHAR* Bad:{TEXT(R"JSON({"imuId":"missing"})JSON"),TEXT(R"JSON({"bEnabled":true,"benabled":false})JSON"),TEXT(R"JSON({"maxAgePeriods":0})JSON"),TEXT(R"JSON({"unavailable":"bad"})JSON"),TEXT(R"JSON({"distanceDeviceId":256})JSON"),TEXT(R"JSON({"maxDelaySeconds":"0"})JSON"),TEXT(R"JSON({"unknown":1})JSON")})TestFalse(TEXT("Invalid partial JSON is atomic"),W.R->ConfigureRoutingJson(Bad));
    FString Old;FFileHelper::LoadFileToString(Old,*W.R->GetRoutingProfilePath());FFileHelper::SaveStringToFile(TEXT("{\"bEnabled\":true,\"imuId\":\"missing\"}"),*W.R->GetRoutingProfilePath());TestFalse(TEXT("Invalid file preserves current routes"),W.R->LoadRoutingProfile());W.Step();TestEqual(TEXT("Previous route survives invalid load"),W.R->Configuration.ImuId,FString(TEXT("imu")));FFileHelper::SaveStringToFile(Old,*W.R->GetRoutingProfilePath());
    FRouteWorld Startup;Startup.M->SetProfileIdentity(TEXT("routing-startup-test"),0);Startup.Add(ESimSensorKind::Imu,TEXT("imu"));TestTrue(TEXT("Startup queues profile before model components exist"),Startup.R->QueueStartupProfile(W.R->GetRoutingProfilePath()));auto F=Startup.Step();TestEqual(TEXT("Startup binds after creation at first boundary"),F.imu,Input::Measurement);
    IFileManager::Get().Delete(*W.R->GetRoutingProfilePath());return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRoutingRates,"Xovium.Sensors.Px4Routing.HighRateAndPause",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FRoutingRates::RunTest(const FString&)
{
    FRouteWorld W;W.M->SetPhysicsRateHz(1000);W.Add(ESimSensorKind::Imu,TEXT("imu"),1000);W.Submit(1000);
    FPX4SensorRoutingConfiguration C;C.bEnabled=true;C.ImuId=TEXT("imu");W.R->ConfigureRouting(C);
    int64 PublishedTime=0;auto* Bus=W.W->GetSubsystem<USensorWorldSubsystem>();
    const auto Handle=Bus->OnNativeImuMeasurement.AddLambda([&](const FImuMeasurement& M){PublishedTime=M.TimeUs;});
    int32 Frames=0;for(int64 T=2000;T<=1000000;T+=1000)
    {
        W.Submit(T);if(T%4000)continue;ue_px4::ManagedSensorFrame F;
        TestTrue(TEXT("Transport consumes a completed 4 ms boundary"),W.R->BuildFrame(T,F));
        TestEqual(TEXT("High-rate route supplies newest sample"),W.R->GetRoutingStatus()[0].SampleTimeUs,PublishedTime);
        TestEqual(TEXT("No duplicated or synthetic sample"),PublishedTime,T);TestEqual(TEXT("High-rate route mode"),F.imu,Input::Measurement);
        W.R->MarkFrameSent(T);W.R->MarkFrameSent(T);++Frames;
    }
    TestEqual(TEXT("1 kHz sensor remains 1 kHz"),W.M->GetSensor(TEXT("imu"))->GetNativeSensorStatus().SampleCount,int64(1000));
    TestEqual(TEXT("Exactly 250 flight exchanges per second"),Frames,250);TestEqual(TEXT("Acknowledgement is idempotent"),W.R->GetRoutingStatus()[0].SentSamples,int64(250));
    ue_px4::ManagedSensorFrame F;W.Submit(W.Time);TestFalse(TEXT("Paused simulation cannot advance flight clock"),W.R->BuildFrame(W.Time,F));
    auto Config=W.M->GetSensor(TEXT("imu"))->Configuration;Config.UpdateRateHz=30;W.M->ConfigureSensor(TEXT("imu"),Config);
    int32 Fresh=0,Waiting=0;for(int64 T=1001000;T<=2000000;T+=1000){W.Submit(T);if(T%4000)continue;W.R->BuildFrame(T,F);W.R->MarkFrameSent(T);Fresh+=F.imu==Input::Measurement;Waiting+=F.imu==Input::NoUpdate;}
    TestTrue(TEXT("Live non-divisor rate change has 30 fresh values per second"),Fresh>=29&&Fresh<=31);TestEqual(TEXT("All other flight boundaries clear freshness"),Fresh+Waiting,250);
    Bus->OnNativeImuMeasurement.Remove(Handle);return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRoutingPanel,"Xovium.Sensors.Px4Routing.Panel",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FRoutingPanel::RunTest(const FString&)
{
    TGuardValue<bool> AllowScripts(GAllowActorScriptExecutionInEditor,true);
    FRouteWorld W;auto* Vehicle=W.W->SpawnActor<APX4Plane>();auto* M=Vehicle->GetSensorManager();auto* R=Vehicle->GetSensorRouter();R->InitializeRouting(M);
    M->SetProfileIdentity(TEXT("routing-panel-")+FGuid::NewGuid().ToString(EGuidFormats::Digits),0);auto C=XoviumSensors::Defaults(ESimSensorKind::Imu);C.SensorId=TEXT("panel-imu");M->AddSensor(UImuSensorComponent::StaticClass(),C);
    FSensorPhysicsState State;State.TimeUs=4000;M->SubmitPhysicsState(State);
    auto* Panel=NewObject<USensorManagerWidget>(W.W);Panel->SetManager(M);
    FindFProperty<FObjectProperty>(Vehicle->GetClass(),TEXT("SensorPanel"))->SetObjectPropertyValue_InContainer(Vehicle,Panel);
    FScriptDelegate Action;Action.BindUFunction(Vehicle,TEXT("HandleFlightRouting"));Panel->OnFlightRoutingAction.Add(Action);
    Panel->Initialize();auto Slate=Panel->TakeWidget();
    auto* Fields=FindFProperty<FMapProperty>(Panel->GetClass(),TEXT("Fields"))->ContainerPtrToValuePtr<TMap<FName,TObjectPtr<UEditableTextBox>>>(Panel);
    auto* Apply=Panel->FindFunction(TEXT("ApplyFlightRouting"));auto* Save=Panel->FindFunction(TEXT("SaveFlightRouting"));auto* Load=Panel->FindFunction(TEXT("LoadFlightRouting"));
    if(!TestTrue(TEXT("F4 routing controls constructed"),Fields->Contains(TEXT("flight_routing"))&&Apply&&Save&&Load)){Panel->ReleaseSlateResources(true);return false;}
    auto Set=[&](const TCHAR* Json){(*Fields)[TEXT("flight_routing")]->SetText(FText::FromString(Json));};
    auto Step=[&](){State.TimeUs+=4000;M->SubmitPhysicsState(State);ue_px4::ManagedSensorFrame F;R->BuildFrame(State.TimeUs,F);R->MarkFrameSent(State.TimeUs);return F;};
    Set(TEXT(R"JSON({"bEnabled":true,"imuId":"panel-imu","unavailable":"Suppress"})JSON"));Panel->ProcessEvent(Apply,nullptr);TestFalse(TEXT("UI queues until flight boundary"),R->Configuration.bEnabled);TestEqual(TEXT("UI applies to host flight router"),Step().imu,Input::Measurement);
    Panel->ProcessEvent(Save,nullptr);TestTrue(TEXT("UI saves model profile"),IFileManager::Get().FileExists(*R->GetRoutingProfilePath()));
    Set(TEXT(R"JSON({"imuId":"missing"})JSON"));Panel->ProcessEvent(Apply,nullptr);Step();TestEqual(TEXT("Bad UI edit preserves selection"),R->Configuration.ImuId,FString(TEXT("panel-imu")));
    auto* Status=Cast<UTextBlock>(FindFProperty<FObjectProperty>(Panel->GetClass(),TEXT("FlightRoutingStatus"))->GetObjectPropertyValue_InContainer(Panel));TestTrue(TEXT("Bad selection error visible"),Status&&Status->GetText().ToString().Contains(TEXT("missing")));
    Set(TEXT(R"JSON({"bEnabled":false})JSON"));Panel->ProcessEvent(Apply,nullptr);TestEqual(TEXT("UI disables routing"),Step().imu,Input::Bridge);Panel->ProcessEvent(Load,nullptr);TestEqual(TEXT("UI restores complete profile"),Step().imu,Input::Measurement);
    IFileManager::Get().Delete(*R->GetRoutingProfilePath());Panel->ReleaseSlateResources(true);return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRoutingGpsModel,"Xovium.Sensors.Px4Routing.GpsModelAndAccuracy",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FRoutingGpsModel::RunTest(const FString&)
{
    FRouteWorld W;const auto File=FPaths::Combine(FPaths::ProjectSavedDir(),FGuid::NewGuid().ToString(EGuidFormats::Digits)+TEXT("-gps-model.json"));
    const FString Json=TEXT(R"JSON({"frame":"FLU","units":"m","links":[{"name":"base_link","pose":[0,0,0,0,0,0]}],"joints":[],"sensors":[
      {"id":"receiver","name":"Receiver","type":"gps","parent":"base_link","pose":[0,0,0,0,0,0],"rate_hz":250,"enabled":true,"parameters":{"real_gps":{"bEnabled":true,"quality":"Denied"}}},
      {"id":"bad","name":"Bad","type":"gps","parent":"base_link","pose":[0,0,0,0,0,0],"rate_hz":250,"enabled":true,"parameters":{"real_gps":{"bEnabled":true,"quality":"Unsupported"}}}
    ]})JSON");
    FFileHelper::SaveStringToFile(Json,*File);TestTrue(TEXT("Model loads valid receiver entry"),W.M->LoadModel(File));W.Step();auto* S=W.M->GetSensor(TEXT("receiver"));
    if(TestNotNull(TEXT("Receiver created from export"),S))TestTrue(TEXT("Receiver settings preserved"),S->Configuration.RealGps.bEnabled&&S->Configuration.RealGps.Quality==ERealGpsQuality::Denied);
    TestNull(TEXT("Invalid receiver entry not created"),W.M->GetSensor(TEXT("bad")));TestFalse(TEXT("Invalid receiver settings report diagnostics"),W.M->ImportDiagnostics.IsEmpty());
    FPX4SensorRoutingConfiguration C;C.bEnabled=true;C.GpsId=TEXT("receiver");W.R->ConfigureRouting(C);auto F=W.Step();TestTrue(TEXT("Source receiver loss is forwarded without fallback"),F.gps==Input::Measurement&&F.gps_sample.fix_type<=1);
    W.Add(ESimSensorKind::Gps,TEXT("generic"));W.Step();auto G=W.M->GetSensor(TEXT("generic"))->Configuration;G.PositionNoiseM=2;W.M->ConfigureSensor(G.SensorId,G);C.GpsId=G.SensorId;W.R->ConfigureRouting(C);F=W.Step();TestTrue(TEXT("Metre noise gives horizontal RMS"),FMath::Abs(F.gps_sample.horizontal_accuracy_m-FMath::Sqrt(8.))<1.e-9);TestEqual(TEXT("Metre vertical sigma retained"),F.gps_sample.vertical_accuracy_m,2.);
    FSensorNoiseConfiguration N;N.Type=ESensorNoiseType::Gaussian;N.StdDev=.00001;G.NoiseModels.Add(TEXT("position.horizontal"),N);W.M->ConfigureSensor(G.SensorId,G);F=W.Step();TestTrue(TEXT("Degree-based NavSat sigma converted to metres"),F.gps_sample.horizontal_accuracy_m>1&&F.gps_sample.horizontal_accuracy_m<1.6);
    IFileManager::Get().Delete(*File);return true;
}
namespace
{
FSimSensorConfiguration RouteFlowConfig()
{auto C=XoviumSensors::Defaults(ESimSensorKind::OpticalFlow);C.SensorId=TEXT("flow");C.OpticalFlow.bExternalImages=true;C.RotationFluRad=FVector(0,UE_DOUBLE_PI/2,0);return C;}
FOpticalFlowMeasurement RouteFlowSample(USensorManagerComponent* Manager,int64 Time)
{
    FOpticalFlowMeasurement M;M.VehicleId=Manager->VehicleId;M.SensorId=TEXT("flow");M.TimeUs=M.Capture.TimeUs=Time;M.IntegrationStartTimeUs=Time-50000;
    M.AngularFlowImageRad=FVector2D(.01,.02);M.IntegratedGyroSensorFrdRad=FVector(.001,.002,.003);M.bGyroAvailable=M.Capture.bGyroAvailable=true;M.Quality=203;M.Frames=M.ValidFrames=5;M.TrackedFeatures=20;M.AcceptedFeatures=16;
    M.Capture.SensorFrdToBody=XoviumSensors::FluRotationToFrd(XoviumSensors::RpyRotation(Manager->GetSensor(M.SensorId)->Configuration.RotationFluRad));return M;
}
void InjectFlow(USensorManagerComponent* Manager,const FOpticalFlowMeasurement& M)
{
    // Isolate the router's subscriber contract. Native rendered/tracker and
    // Blueprint publication tests cover the real producer separately. This
    // fixture marks publication state before sending explicit bus inputs.
    auto* S=Manager->GetSensor(TEXT("flow"));auto* Status=FindFProperty<FStructProperty>(S->GetClass(),TEXT("Status"))->ContainerPtrToValuePtr<FSimSensorStatus>(S);++Status->SampleCount;
    Manager->GetWorld()->GetSubsystem<USensorWorldSubsystem>()->Publish(Manager,M);
}
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRoutingFlowAxes,"Xovium.Sensors.Px4Routing.OpticalFlowAxes",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FRoutingFlowAxes::RunTest(const FString&)
{
    FRouteWorld W;auto C=RouteFlowConfig();W.M->AddSensor(USensorManagerComponent::ClassForKind(C.Kind),C);W.Step();
    FPX4SensorRoutingConfiguration R;R.bEnabled=true;R.OpticalFlowId=C.SensorId;R.MaxAgePeriods=1;R.MaxDelaySeconds=0;
    TestTrue(TEXT("Downward flow route accepted"),W.R->ConfigureRouting(R));W.Submit(100000);auto M=RouteFlowSample(W.M,60000);InjectFlow(W.M,M);ue_px4::ManagedSensorFrame F;W.R->BuildFrame(W.Time,F);W.R->MarkFrameSent(W.Time);
    TestTrue(TEXT("Flow uses output-period freshness, not camera period"),F.has_optical_flow);TestEqual(TEXT("All seven status channels present"),W.R->GetRoutingStatus().Num(),7);
    TestTrue(TEXT("Downward image axes equal PX4 body angular axes"),FMath::Abs(F.optical_flow.integrated_x_rad-.01)<1.e-12&&FMath::Abs(F.optical_flow.integrated_y_rad-.02)<1.e-12);
    TestTrue(TEXT("Sensor FRD gyro rotated into body"),FMath::Abs(F.optical_flow.integrated_gyro_body_rad.x+.003)<1.e-12&&FMath::Abs(F.optical_flow.integrated_gyro_body_rad.y-.002)<1.e-12&&FMath::Abs(F.optical_flow.integrated_gyro_body_rad.z-.001)<1.e-12);
    TestEqual(TEXT("Capture timestamp retained despite delivery delay"),F.optical_flow.time_us,uint64(60000));TestEqual(TEXT("Actual integration span retained"),F.optical_flow.integration_time_us,uint32(50000));TestEqual(TEXT("Quality retained"),F.optical_flow.quality,uint8(203));TestTrue(TEXT("Receiver contract valid"),ue_px4::valid(F,W.Time));
    TestFalse(TEXT("Flow not repeated at next flight boundary"),W.Step().has_optical_flow);TestEqual(TEXT("Normal output wait"),W.R->GetRoutingStatus()[6].State,EPX4SensorRouteState::Waiting);
    W.Submit(156000);W.R->BuildFrame(W.Time,F);TestFalse(TEXT("Stale flow suppressed"),F.has_optical_flow);TestEqual(TEXT("No fabricated bridge flow fallback"),W.R->GetRoutingStatus()[6].State,EPX4SensorRouteState::Suppressed);
    // Rotate the image plane 90 degrees about its optical axis while the
    // boresight stays down. Expected mapping is (-imageY, imageX).
    C.RotationFluRad.X=UE_DOUBLE_PI/2;W.M->ConfigureSensor(C.SensorId,C);W.Submit(160000);M=RouteFlowSample(W.M,W.Time);InjectFlow(W.M,M);W.R->BuildFrame(W.Time,F);
    TestTrue(TEXT("Rolled image plane keeps down boresight"),F.has_optical_flow);TestTrue(TEXT("Roll changes body angular flow axes"),FMath::Abs(F.optical_flow.integrated_x_rad+.02)<1.e-12&&FMath::Abs(F.optical_flow.integrated_y_rad-.01)<1.e-12);
    const double Expected[3][2]={{1,0},{0,1},{0,0}};
    for(int32 Axis=0;Axis<3;++Axis)
    {
        W.Submit(W.Time+4000);M=RouteFlowSample(W.M,W.Time);const FVector Body=Axis==0?FVector::XAxisVector:Axis==1?FVector::YAxisVector:FVector::ZAxisVector;const auto Sensor=M.Capture.SensorFrdToBody.UnrotateVector(Body);
        M.AngularFlowImageRad=FVector2D(-Sensor.Z,Sensor.Y)*.01;M.IntegratedGyroSensorFrdRad=Sensor*.01;InjectFlow(W.M,M);W.R->BuildFrame(W.Time,F);
        TestTrue(TEXT("Pure body rotation produces matching angular flow"),F.has_optical_flow&&FMath::Abs(F.optical_flow.integrated_x_rad-.01*Expected[Axis][0])<1.e-12&&FMath::Abs(F.optical_flow.integrated_y_rad-.01*Expected[Axis][1])<1.e-12);
    }
    W.Submit(W.Time+4000);M=RouteFlowSample(W.M,W.Time);M.bGyroAvailable=M.Capture.bGyroAvailable=false;M.Quality=0;M.ValidFrames=0;M.AngularFlowImageRad=FVector2D::ZeroVector;InjectFlow(W.M,M);W.R->BuildFrame(W.Time,F);
    TestTrue(TEXT("Quality-zero is a real diagnostic and gyro remains unavailable"),F.has_optical_flow&&!F.optical_flow.has_gyro&&F.optical_flow.quality==0&&F.optical_flow.integration_time_us==50000);
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRoutingFlowLifecycle,"Xovium.Sensors.Px4Routing.OpticalFlowLifecycle",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FRoutingFlowLifecycle::RunTest(const FString&)
{
    FRouteWorld W;auto C=RouteFlowConfig();W.M->AddSensor(USensorManagerComponent::ClassForKind(C.Kind),C);W.Step();auto* Other=W.Manager();Other->AddSensor(USensorManagerComponent::ClassForKind(C.Kind),C);FSensorPhysicsState OtherState;OtherState.TimeUs=4000;Other->SubmitPhysicsState(OtherState);
    FPX4SensorRoutingConfiguration R;R.bEnabled=true;R.OpticalFlowId=C.SensorId;TestTrue(TEXT("Optical route configured"),W.R->ConfigureRouting(R));W.Submit(100000);auto M=RouteFlowSample(W.M,W.Time);InjectFlow(W.M,M);
    auto Wrong=RouteFlowSample(Other,100000);Wrong.AngularFlowImageRad=FVector2D(9,9);InjectFlow(Other,Wrong);ue_px4::ManagedSensorFrame F;W.R->BuildFrame(W.Time,F);
    TestTrue(TEXT("Same model ID on another vehicle cannot replace flow"),F.has_optical_flow&&FMath::Abs(F.optical_flow.integrated_x_rad-.01)<1.e-12);
    W.M->SetProfileIdentity(TEXT("flow-route-")+FGuid::NewGuid().ToString(EGuidFormats::Digits),0);TestTrue(TEXT("Flow selection saves"),W.R->SaveRoutingProfile());R.bEnabled=false;W.R->ConfigureRouting(R);TestFalse(TEXT("Disable route emits no flow"),W.Step().has_optical_flow);TestTrue(TEXT("Flow route reload queues"),W.R->LoadRoutingProfile());W.Step();TestEqual(TEXT("Flow ID restored from profile"),W.R->Configuration.OpticalFlowId,C.SensorId);IFileManager::Get().Delete(*W.R->GetRoutingProfilePath());
    W.M->EnableSensor(C.SensorId,false);TestFalse(TEXT("Disabled sensor cannot forward old flow"),W.Step().has_optical_flow);W.M->EnableSensor(C.SensorId,true);W.Submit(W.Time+4000);M=RouteFlowSample(W.M,W.Time);InjectFlow(W.M,M);W.R->BuildFrame(W.Time,F);TestTrue(TEXT("Fresh flow resumes after enable"),F.has_optical_flow);
    for(int32 Variant=0;Variant<4;++Variant)
    {
        W.Submit(W.Time+4000);M=RouteFlowSample(W.M,W.Time);
        if(Variant==0)M.Capture.SensorFrdToBody=FQuat::Identity;
        if(Variant==1)M.Quality=256;
        if(Variant==2)M.TimeUs=M.Capture.TimeUs=W.Time+1;
        if(Variant==3)M.IntegrationStartTimeUs=M.TimeUs;
        InjectFlow(W.M,M);W.R->BuildFrame(W.Time,F);TestFalse(TEXT("Malformed or future flow suppressed"),F.has_optical_flow);TestEqual(TEXT("Malformed source produces visible reason"),W.R->GetRoutingStatus()[6].State,EPX4SensorRouteState::Suppressed);
    }
    C.RotationFluRad=FVector::ZeroVector;W.M->ConfigureSensor(C.SensorId,C);W.Step();R.bEnabled=true;TestFalse(TEXT("Forward camera rejected by PX4 binding"),W.R->ConfigureRouting(R));TestTrue(TEXT("Mount diagnostic explains restriction"),W.R->LastError.Contains(TEXT("boresight")));
    C.RotationFluRad=FVector(0,UE_DOUBLE_PI/2,0);W.M->ConfigureSensor(C.SensorId,C);W.Step();TestTrue(TEXT("Downward mount can be selected again"),W.R->ConfigureRouting(R));W.Submit(W.Time+4000);
    auto* Bus=W.W->GetSubsystem<USensorWorldSubsystem>();const auto Removal=Bus->OnNativeOpticalFlowMeasurement.AddLambda([&](const FOpticalFlowMeasurement& Value){if(Value.VehicleId==W.M->VehicleId)W.M->RemoveSensor(Value.SensorId);});M=RouteFlowSample(W.M,W.Time);InjectFlow(W.M,M);Bus->OnNativeOpticalFlowMeasurement.Remove(Removal);W.R->BuildFrame(W.Time,F);TestFalse(TEXT("Removal during publication cancels forwarding"),F.has_optical_flow);
    W.Step();TestNull(TEXT("Removal completed"),W.M->GetSensor(C.SensorId));W.M->AddSensor(USensorManagerComponent::ClassForKind(C.Kind),C);W.Submit(W.Time+4000);M=RouteFlowSample(W.M,W.Time);InjectFlow(W.M,M);W.R->BuildFrame(W.Time,F);TestTrue(TEXT("Recreated flow ID binds to new component"),F.has_optical_flow);
    W.R->DestroyComponent();Wrong.TimeUs=Wrong.Capture.TimeUs+=4000;InjectFlow(Other,Wrong);return true;
}
#endif
