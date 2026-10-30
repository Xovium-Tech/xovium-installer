#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "ImuSensorComponent.h"
#include "SensorManagerComponent.h"
#include "SensorWorldSubsystem.h"
#include "SensorDefinition.h"
#include "StandardSensorComponents.h"
#include "Components/BoxComponent.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"

namespace
{
struct FSensorTestWorld
{
    UWorld* World;
    FSensorTestWorld(bool Physics = false)
    {
        const auto Init = UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(Physics)
            .CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
        World = UWorld::CreateWorld(EWorldType::Game, false, NAME_None, nullptr, true, ERHIFeatureLevel::Num, &Init);
    }
    ~FSensorTestWorld() { World->DestroyWorld(false); }
    USensorManagerComponent* Manager()
    {
        auto* Actor = World->SpawnActor<AActor>();
        auto* Root = NewObject<USceneComponent>(Actor); Actor->SetRootComponent(Root); Root->RegisterComponent();
        auto* Manager = NewObject<USensorManagerComponent>(Actor); Actor->AddInstanceComponent(Manager); Manager->RegisterComponent();
        return Manager;
    }
};
FSensorPhysicsState State(int64 Time)
{
    FSensorPhysicsState Result; Result.TimeUs = Time; return Result;
}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumImuMath, "Xovium.Sensors.ImuPhysics", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FXoviumImuMath::RunTest(const FString&)
{
    auto S = State(4000); FSimSensorConfiguration C;
    auto Read = [&]() { return UImuSensorComponent::CalculateImuMeasurement(S, C); };
    TestTrue(TEXT("Stationary gravity is -g on FRD z"), Read().SpecificForceFrdMps2.Equals(FVector(0, 0, -9.80665), 1.e-9));
    S.AccelerationNedMps2 = S.GravityNedMps2;
    TestTrue(TEXT("Free fall has zero specific force"), Read().SpecificForceFrdMps2.IsNearlyZero(1.e-9));
    S.AccelerationNedMps2 = FVector(2, 3, 4);
    TestTrue(TEXT("Linear acceleration subtracts gravity"), Read().SpecificForceFrdMps2.Equals(FVector(2, 3, -5.80665), 1.e-9));
    S.GravityNedMps2 = FVector::ZeroVector; S.AccelerationNedMps2 = FVector(1, 0, 0);
    C.RotationFluRad = FVector(0, 0, UE_DOUBLE_PI / 2);
    TestTrue(TEXT("FLU yaw maps to sensor FRD"), Read().SpecificForceFrdMps2.Equals(FVector(0, 1, 0), 1.e-9));
    C.RotationFluRad = FVector::ZeroVector; C.PositionFluM = FVector(2, 0, 0);
    S.AccelerationNedMps2 = FVector::ZeroVector; S.AngularVelocityNedRadps = FVector(0, 0, 3);
    S.AngularAccelerationNedRadps2 = FVector(0, 0, 4);
    TestTrue(TEXT("Offset includes centripetal and tangential acceleration"), Read().SpecificForceFrdMps2.Equals(FVector(-18, 8, 0), 1.e-9));
    TestTrue(TEXT("Gyro uses sensor orientation"), Read().AngularVelocityFrdRadps.Equals(FVector(0, 0, 3), 1.e-9));
    S.CenterOfMassNedM = FVector(1, 0, 0);
    TestTrue(TEXT("Lever arm is relative to COM"), Read().SpecificForceFrdMps2.Equals(FVector(-9, 4, 0), 1.e-9));
    const auto Mount = XoviumSensors::MountToUnreal(C);
    TestTrue(TEXT("Metres become centimetres"), Mount.GetLocation().Equals(FVector(200, 0, 0)));
    C.PositionFluM = FVector(1, 2, 3);
    TestTrue(TEXT("FLU polar reflection"), XoviumSensors::MountToUnreal(C).GetLocation().Equals(FVector(100, -200, 300)));
    C.SensorId = TEXT("id"); FString Error; C.UpdateRateHz = 1001;
    TestFalse(TEXT("Reject rates above the implementation limit"), C.Validate(Error));
    C.UpdateRateHz = .01; TestTrue(TEXT("Accept lowest rate"), C.Validate(Error));
    C.AccelNoiseStdDev = -1; TestFalse(TEXT("Reject negative noise"), C.Validate(Error));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumLifecycle, "Xovium.Sensors.LifecycleAndBus", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FXoviumLifecycle::RunTest(const FString&)
{
    FSensorTestWorld W; auto* M = W.Manager(); auto* Other = W.Manager();
    FSimSensorConfiguration C; C.SensorId = TEXT("shared-model-id"); C.PositionFluM = FVector(.2, .3, .4);
    const auto Id = M->AddSensor(UImuSensorComponent::StaticClass(), C);
    Other->AddSensor(UImuSensorComponent::StaticClass(), C);
    TestNull(TEXT("Creation queued"), M->GetSensor(Id));
    M->SubmitPhysicsState(State(4000)); Other->SubmitPhysicsState(State(4000));
    auto* Sensor = M->GetSensor(Id);
    if (!TestNotNull(TEXT("Created on boundary"), Sensor)) return false;
    TestEqual(TEXT("Exactly one fresh sample"), Sensor->GetSensorStatus().SampleCount, int64(1));
    TestEqual(TEXT("Correct attachment"), Sensor->GetAttachParent(), M->GetOwner()->GetRootComponent());
    TestTrue(TEXT("Mount applied"), Sensor->GetRelativeLocation().Equals(FVector(20, -30, 40)));
    TestTrue(TEXT("Independent vehicle identities"), M->VehicleId != Other->VehicleId);
    TestEqual(TEXT("Persistent ID retained"), Sensor->GetSensorStatus().LastMeasurement.SensorId, Id);
    M->SubmitPhysicsState(State(4000));
    TestEqual(TEXT("Repeated state is not resampled"), Sensor->GetSensorStatus().SampleCount, int64(1));
    M->EnableSensor(Id, false); M->SubmitPhysicsState(State(8000));
    TestEqual(TEXT("Disabled samples stop"), Sensor->GetSensorStatus().SampleCount, int64(1));
    M->EnableSensor(Id, true); M->SubmitPhysicsState(State(12000));
    TestEqual(TEXT("Re-enabled samples resume"), Sensor->GetSensorStatus().SampleCount, int64(2));
    C.UpdateRateHz = 500; TestFalse(TEXT("Invalid change rejected"), M->ConfigureSensor(Id, C));
    TestEqual(TEXT("Rejected config leaves rate"), Sensor->Configuration.UpdateRateHz, 250.0);
    int32 Publications = 0;
    auto* Bus = W.World->GetSubsystem<USensorWorldSubsystem>();
    const auto Handle = Bus->OnNativeImuMeasurement.AddLambda([&](const FImuMeasurement& Measurement) {
        if (Measurement.VehicleId == M->VehicleId) { ++Publications; M->RemoveSensor(Measurement.SensorId); }
    });
    M->SubmitPhysicsState(State(16000)); M->SubmitPhysicsState(State(20000));
    TestEqual(TEXT("Removal inside subscriber is safe"), Publications, 1);
    TestNull(TEXT("Removed sensor destroyed"), M->GetSensor(Id));
    TestFalse(TEXT("Late publish blocked"), Sensor->PublishImuMeasurement(FImuMeasurement()));
    Other->SubmitPhysicsState(State(8000));
    TestEqual(TEXT("Other vehicle continues"), Other->GetSensor(Id)->GetSensorStatus().SampleCount, int64(2));
    Bus->OnNativeImuMeasurement.Remove(Handle);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumSchedule, "Xovium.Sensors.SchedulerAndNoise", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FXoviumSchedule::RunTest(const FString&)
{
    FSensorTestWorld W;
    for (const double Rate : {250.0, 100.0, 30.0})
    {
        auto* M = W.Manager(); FSimSensorConfiguration C; C.SensorId = TEXT("deterministic"); C.UpdateRateHz = Rate; C.AccelNoiseStdDev = .03; C.GyroNoiseStdDev = .01;
        auto* Other = W.Manager();
        M->AddSensor(UImuSensorComponent::StaticClass(), C); Other->AddSensor(UImuSensorComponent::StaticClass(), C);
        for (int64 T = 4000; T <= 1000000; T += 4000)
        { M->SubmitPhysicsState(State(T)); Other->SubmitPhysicsState(State(T)); }
        auto* S = M->GetSensor(C.SensorId); auto* S2 = Other->GetSensor(C.SensorId);
        TestEqual(TEXT("One second sample count"), S->GetSensorStatus().SampleCount, static_cast<int64>(Rate));
        TestTrue(TEXT("Same seed and history yield same readings"), S->GetSensorStatus().LastMeasurement.SpecificForceFrdMps2.Equals(S2->GetSensorStatus().LastMeasurement.SpecificForceFrdMps2, 0));
        const auto Last = S->GetSensorStatus().SampleCount;
        M->SubmitPhysicsState(State(1000000));
        TestEqual(TEXT("Paused state does not sample"), S->GetSensorStatus().SampleCount, Last);
        C.UpdateRateHz = 250; M->ConfigureSensor(C.SensorId, C); M->SubmitPhysicsState(State(1004000));
        TestEqual(TEXT("Rate change takes effect next boundary"), S->GetSensorStatus().SampleCount, Last + 1);
        M->ResetSensor(C.SensorId); Other->ResetSensor(C.SensorId);
        Other->ConfigureSensor(C.SensorId, C);
        M->SubmitPhysicsState(State(1008000)); Other->SubmitPhysicsState(State(1008000));
        TestEqual(TEXT("Reset restarts counter"), S->GetSensorStatus().SampleCount, int64(1));
        TestTrue(TEXT("Reset restarts seeded sequence"), S->GetSensorStatus().LastMeasurement.SpecificForceFrdMps2.Equals(S2->GetSensorStatus().LastMeasurement.SpecificForceFrdMps2, 0));
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumProfiles, "Xovium.Sensors.ProfilesAndModelImport", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FXoviumProfiles::RunTest(const FString&)
{
    FSensorTestWorld W; auto* M = W.Manager();
    M->SetProfileIdentity(TEXT("automation-") + FGuid::NewGuid().ToString(), 0);
    const FString ModelPath = FPaths::Combine(FPaths::ProjectSavedDir(), TEXT("sensor-test-model.json"));
    const FString Document = TEXT(R"JSON({"frame":"FLU","units":"m","links":[{"name":"base_link","pose":[0,0,0,0,0,0]},{"name":"mount","pose":[1,0,0,0,0,0]},{"name":"rotor","pose":[0,0,0,0,0,0]}],"joints":[{"parent":"base_link","child":"mount","type":"fixed"},{"parent":"base_link","child":"rotor","type":"revolute"}],"sensors":[{"id":"imu","name":"Mounted IMU","type":"imu","parent":"mount","pose":[0,2,0,0,0,0],"rate_hz":100,"enabled":true,"parameters":{"accel_noise":0.02,"gyro_noise":0.001}},{"id":"bad","name":"Articulated IMU","type":"imu","parent":"rotor","pose":[0,0,0,0,0,0],"rate_hz":250,"enabled":true,"parameters":{}}]})JSON");
    FFileHelper::SaveStringToFile(Document, *ModelPath);
    TestTrue(TEXT("Portable model loaded"), M->LoadModel(ModelPath)); M->SubmitPhysicsState(State(4000));
    auto* S = M->GetSensor(TEXT("imu"));
    if (!TestNotNull(TEXT("Imported IMU exists"), S)) return false;
    TestTrue(TEXT("Link and sensor poses composed"), S->Configuration.PositionFluM.Equals(FVector(1, 2, 0)));
    TestNull(TEXT("Articulated sensor rejected"), M->GetSensor(TEXT("bad")));
    TestEqual(TEXT("Import diagnostic retained"), M->ImportDiagnostics.Num(), 1);
    TestTrue(TEXT("Profile saved"), M->SaveSensorConfiguration());
    auto Config = S->Configuration; Config.AccelBiasFrd = FVector(1, 2, 3); M->ConfigureSensor(TEXT("imu"), Config); M->SubmitPhysicsState(State(8000));
    TestTrue(TEXT("Valid profile loads"), M->LoadSensorConfiguration()); M->SubmitPhysicsState(State(12000));
    TestTrue(TEXT("Profile replaced complete config"), M->GetSensor(TEXT("imu"))->Configuration.AccelBiasFrd.IsZero());
    FFileHelper::SaveStringToFile(TEXT("{\"version\":99}"), *M->GetProfilePath());
    TestFalse(TEXT("Invalid profile rejected"), M->LoadSensorConfiguration());
    TestNotNull(TEXT("Invalid load preserves sensors"), M->GetSensor(TEXT("imu")));
    IFileManager::Get().Delete(*M->GetProfilePath()); IFileManager::Get().Delete(*ModelPath);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumDestruction, "Xovium.Sensors.ComponentDestruction", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FXoviumDestruction::RunTest(const FString&)
{
    FSensorTestWorld W; auto* M = W.Manager(); FSimSensorConfiguration C; C.SensorId = TEXT("reused");
    M->AddSensor(UImuSensorComponent::StaticClass(), C); M->SubmitPhysicsState(State(4000));
    M->GetSensor(C.SensorId)->DestroyComponent(); M->SubmitPhysicsState(State(8000));
    TestEqual(TEXT("Direct destruction releases ID"), M->AddSensor(UImuSensorComponent::StaticClass(), C), C.SensorId);
    M->SubmitPhysicsState(State(12000)); auto* S = M->GetSensor(C.SensorId);
    if (!TestNotNull(TEXT("Recreated component"), S)) return false;
    TestEqual(TEXT("Recreated component publishes"), S->GetSensorStatus().SampleCount, int64(1));
    auto* Bus = W.World->GetSubsystem<USensorWorldSubsystem>();
    const auto Handle = Bus->OnNativeImuMeasurement.AddLambda([&](const FImuMeasurement&) { M->DestroyComponent(); });
    M->SubmitPhysicsState(State(16000));
    TestTrue(TEXT("Destroying manager releases its sensors"), S->IsBeingDestroyed());
    TestFalse(TEXT("Destroyed sensor cannot publish"), S->PublishImuMeasurement(FImuMeasurement()));
    Bus->OnNativeImuMeasurement.Remove(Handle);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumBlueprint, "Xovium.Sensors.BlueprintTemplate", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FXoviumBlueprint::RunTest(const FString&)
{
    auto* Definition = LoadObject<USensorDefinition>(nullptr, TEXT("/XoviumSensors/DA_GenericIMU.DA_GenericIMU"));
    if (!TestNotNull(TEXT("Shipped generic definition"), Definition)) return false;
    TestTrue(TEXT("Definition uses Blueprint class"), Definition->SensorClass && Definition->SensorClass->HasAnyClassFlags(CLASS_CompiledFromBlueprint));
    FSensorTestWorld W; auto* M = W.Manager(); const auto Id = M->AddFromDefinition(Definition);
    M->SubmitPhysicsState(State(4000));
    auto* S = M->GetSensor(Id);
    if (!TestNotNull(TEXT("Blueprint instance created"), S)) return false;
    TestEqual(TEXT("Blueprint inherited native sampling works"), S->GetSensorStatus().SampleCount, int64(1));
    M->RemoveSensor(Id); M->SubmitPhysicsState(State(8000)); TestNull(TEXT("Blueprint instance removed"), M->GetSensor(Id));
    return true;
}


IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumStandardMath, "Xovium.Sensors.StandardSensorPhysics", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FXoviumStandardMath::RunTest(const FString&)
{
    auto S = State(4000); S.OriginAltitudeM = 0;
    auto C = XoviumSensors::Defaults(ESimSensorKind::Gps); C.PositionNoiseM = C.VelocityNoiseMps = 0;
    auto G = UGpsSensorComponent::CalculateGps(S, C);
    TestEqual(TEXT("GPS shares origin latitude"), G.LatitudeDeg, S.OriginLatitudeDeg);
    TestEqual(TEXT("GPS shares origin altitude"), G.AltitudeM, 0.0);
    S.PositionNedM = FVector(6378137 * UE_DOUBLE_PI / 180, 0, -123);
    G = UGpsSensorComponent::CalculateGps(S, C);
    TestTrue(TEXT("North displacement becomes latitude"), FMath::IsNearlyEqual(G.LatitudeDeg, S.OriginLatitudeDeg + 1, 1.e-9));
    TestEqual(TEXT("Up displacement increases altitude"), G.AltitudeM, 123.0);
    S = State(4000); S.OriginAltitudeM = 0; C.PositionFluM = FVector(2, 0, 0); S.AngularVelocityNedRadps = FVector(0, 0, 3);
    TestTrue(TEXT("GPS antenna lever arm velocity"), UGpsSensorComponent::CalculateGps(S, C).VelocityNedMps.Equals(FVector(0, 6, 0), 1.e-9));
    auto B = UBarometerSensorComponent::CalculateBarometer(0);
    TestEqual(TEXT("Sea level pressure is Pa"), B.PressurePa, 101325.0);
    TestEqual(TEXT("Sea level temperature is K"), B.TemperatureK, 288.15);
    B = UBarometerSensorComponent::CalculateBarometer(1000);
    TestTrue(TEXT("ISA pressure at 1 km"), FMath::Abs(B.PressurePa - 89874.5) < 2);
    TestTrue(TEXT("Pressure altitude inverse"), FMath::Abs(B.PressureAltitudeM - 1000) < 1.e-7);
    B = UBarometerSensorComponent::CalculateBarometer(15000);
    TestTrue(TEXT("Gazebo geopotential pressure inverse (troposphere extrapolation)"), FMath::Abs(B.PressureAltitudeM - 15000) < 1.e-7);
    C = XoviumSensors::Defaults(ESimSensorKind::Magnetometer); S.MagneticFieldNedTesla = FVector(1.e-5,0,0); C.RotationFluRad.Z = UE_DOUBLE_PI / 2;
    TestTrue(TEXT("Magnetometer uses mount orientation in tesla"), UMagnetometerSensorComponent::CalculateMagnetometer(S,C).FieldFrdTesla.Equals(FVector(0,1.e-5,0),1.e-12));
    C = XoviumSensors::Defaults(ESimSensorKind::Airspeed); S.VelocityNedMps = FVector(20,0,0); S.WindNedMps = FVector(5,0,0);
    const auto A = UAirspeedSensorComponent::CalculateAirspeed(S,C);
    TestEqual(TEXT("Pitot measures air-relative forward velocity"), A.TrueAirspeedMps, 15.0);
    TestTrue(TEXT("Pitot differential pressure"), FMath::Abs(A.DifferentialPressurePa - .5 * 1.225 * 225) < .01);
    S.WindNedMps = FVector(30,0,0);
    TestEqual(TEXT("Gazebo preserves signed reverse flow"), UAirspeedSensorComponent::CalculateAirspeed(S,C).TrueAirspeedMps, -10.0);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumAllTypes, "Xovium.Sensors.AllTypesImportAndProfiles", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FXoviumAllTypes::RunTest(const FString&)
{
    FSensorTestWorld W; auto* M = W.Manager(); M->SetProfileIdentity(TEXT("all-types-") + FGuid::NewGuid().ToString(),0);
    FString Json=TEXT("{\"frame\":\"FLU\",\"units\":\"m\",\"links\":[{\"name\":\"base_link\",\"pose\":[0,0,0,0,0,0]}],\"sensors\":[");
    for (uint8 I=0; I<=static_cast<uint8>(ESimSensorKind::Contact); ++I)
    {
        const auto Kind=static_cast<ESimSensorKind>(I); const auto Name=XoviumSensors::KindName(Kind);
        if (I) Json+=TEXT(",");
        Json+=FString::Printf(TEXT("{\"id\":\"%s\",\"name\":\"%s\",\"type\":\"%s\",\"parent\":\"base_link\",\"pose\":[0,0,0,0,0,0],\"rate_hz\":10,\"enabled\":true,\"parameters\":{}}"),*Name,*Name,*Name);
    }
    Json+=TEXT("]}");
    const auto Path=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("all-types-model.json")); FFileHelper::SaveStringToFile(Json,*Path);
    TestTrue(TEXT("All model types accepted"),M->LoadModel(Path)); M->SubmitPhysicsState(State(4000));
    TestEqual(TEXT("Nine sensor instances"),M->GetAllSensors().Num(),9);
    TestEqual(TEXT("No skipped types"),M->ImportDiagnostics.Num(),0);
    for (const auto& Name : {TEXT("imu"),TEXT("gps"),TEXT("barometer"),TEXT("magnetometer"),TEXT("airspeed"),TEXT("lidar")})
    { auto* Sensor=M->GetSensor(Name); if (TestNotNull(Name,Sensor)) TestEqual(TEXT("Typed measurement sampled"),Sensor->GetSensorStatus().SampleCount,int64(1)); }
    TestTrue(TEXT("All types profile saved"),M->SaveSensorConfiguration());
    TestTrue(TEXT("All types profile loaded"),M->LoadSensorConfiguration()); M->SubmitPhysicsState(State(8000));
    TestEqual(TEXT("Complete profile restored"),M->GetAllSensors().Num(),9);
    auto* Baro=M->GetSensor(TEXT("barometer")); auto C=Baro->Configuration; C.Bias=20; C.NoiseStdDev=0;
    TestTrue(TEXT("Configure barometer"),M->ConfigureSensor(TEXT("barometer"),C)); M->SubmitPhysicsState(State(108000));
    TestTrue(TEXT("Pressure bias applied"),FMath::Abs(Baro->GetSensorStatus().LastBarometer.PressurePa-UBarometerSensorComponent::CalculateBarometer(489.4).PressurePa-20)<1.e-7);
    C.NoiseStdDev=-1; TestFalse(TEXT("Reject negative barometer noise"),M->ConfigureSensor(TEXT("barometer"),C));
    for (auto* Sensor:M->GetAllSensors()) M->RemoveSensor(Sensor->Configuration.SensorId);
    M->SubmitPhysicsState(State(112000)); TestEqual(TEXT("All types remove cleanly"),M->GetAllSensors().Num(),0);
    IFileManager::Get().Delete(*Path); IFileManager::Get().Delete(*M->GetProfilePath()); return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumWorldQueries, "Xovium.Sensors.LidarAndContact", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FXoviumWorldQueries::RunTest(const FString&)
{
    FSensorTestWorld W(true); auto* M=W.Manager();
    auto Box=[&](AActor* Owner,const TCHAR* Name,FVector Location,FVector Extent) {
        auto* C=NewObject<UBoxComponent>(Owner,FName(Name)); Owner->AddInstanceComponent(C);
        C->InitBoxExtent(Extent); C->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics); C->SetCollisionObjectType(ECC_WorldStatic); C->SetCollisionResponseToAllChannels(ECR_Block);
        C->RegisterComponent(); C->SetWorldLocation(Location); return C;
    };
    auto* Obstacle=W.World->SpawnActor<AActor>(); Box(Obstacle,TEXT("Wall"),FVector(500,0,0),FVector(50,100,100));
    auto* Probe=Box(M->GetOwner(),TEXT("Probe"),FVector(445,0,0),FVector(5,5,5));
    auto C=XoviumSensors::Defaults(ESimSensorKind::Lidar); C.SensorId=TEXT("laser"); C.HorizontalSamples=1; C.HorizontalMinRad=C.HorizontalMaxRad=0; C.UpdateRateHz=250;
    M->AddSensor(ULidarSensorComponent::StaticClass(),C);
    auto Contact=XoviumSensors::Defaults(ESimSensorKind::Contact); Contact.SensorId=TEXT("bumper"); Contact.CollisionName=TEXT("Probe"); Contact.UpdateRateHz=250;
    M->AddSensor(UContactSensorComponent::StaticClass(),Contact); M->SubmitPhysicsState(State(4000));
    const auto Scan=M->GetSensor(TEXT("laser"))->GetSensorStatus().LastLidar;
    TestEqual(TEXT("One ray"),Scan.RangesM.Num(),1);
    if (Scan.RangesM.Num()) { TestTrue(TEXT("Wall hit"),Scan.Hits[0]); TestTrue(TEXT("Range is metres"),FMath::Abs(Scan.RangesM[0]-4.5)<.01); }
    TestFalse(TEXT("Unstepped static geometry is not a measured physics contact"),M->GetSensor(TEXT("bumper"))->GetSensorStatus().LastContact.bDataAvailable);
    Probe->SetWorldLocation(FVector(0,0,0)); M->SubmitPhysicsState(State(8000));
    TestFalse(TEXT("Separated contact clears"),M->GetSensor(TEXT("bumper"))->GetSensorStatus().LastContact.bInContact);
    C.HorizontalSamples=16384; C.VerticalSamples=2; FString Error; TestFalse(TEXT("Excessive scan budget rejected"),C.Validate(Error));
    return true;
}
#endif
