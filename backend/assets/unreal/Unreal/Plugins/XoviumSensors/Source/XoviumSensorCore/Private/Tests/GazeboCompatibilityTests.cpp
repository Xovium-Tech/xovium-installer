#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/JsonSerializer.h"
#include "SensorNoise.h"
#include "SensorManagerComponent.h"
#include "SensorWorldSubsystem.h"
#include "StandardSensorComponents.h"
#include "ImuSensorComponent.h"
#include "SensorDefinition.h"
#include "Engine/Blueprint.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "HAL/FileManager.h"

namespace
{
TSharedPtr<FJsonObject> GazeboFixture()
{
    FString Text; TSharedPtr<FJsonObject> Json;
    if (!FFileHelper::LoadFileToString(Text, *FPaths::Combine(FPaths::ProjectPluginsDir(), TEXT("XoviumSensors/TestData/gazebo-jetty-numeric.json")))) return nullptr;
    if (!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text), Json)) return nullptr;
    return Json;
}
struct FWorldFixture
{
    UWorld* World;
    USensorManagerComponent* Manager;
    FWorldFixture()
    {
        const auto Init = UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false)
            .CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
        World = UWorld::CreateWorld(EWorldType::Game, false, NAME_None, nullptr, true, ERHIFeatureLevel::Num, &Init);
        auto* Actor = World->SpawnActor<AActor>(); auto* Root = NewObject<USceneComponent>(Actor);
        Actor->SetRootComponent(Root); Root->RegisterComponent();
        Manager = NewObject<USensorManagerComponent>(Actor); Actor->AddInstanceComponent(Manager); Manager->RegisterComponent();
    }
    ~FWorldFixture() { World->DestroyWorld(false); }
};
struct FStats
{
    double Mean = 0, Variance = 0, Lag1 = 0;
    FStats(const TArray<double>& Values)
    {
        for (double V : Values) Mean += V;
        Mean /= Values.Num();
        for (double V : Values) Variance += FMath::Square(V - Mean);
        Variance /= Values.Num();
        for (int32 I = 1; I < Values.Num(); ++I) Lag1 += (Values[I] - Mean) * (Values[I-1] - Mean);
        Lag1 /= (Values.Num()-1) * Variance;
    }
};
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumGazeboNoise, "Xovium.Sensors.GazeboNoiseComparison", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FXoviumGazeboNoise::RunTest(const FString&)
{
    const auto Fixture = GazeboFixture();
    if (!TestTrue(TEXT("Pinned executable Gazebo fixture exists"), Fixture.IsValid())) return false;
    TestEqual(TEXT("Fixture uses selected library"), Fixture->GetStringField(TEXT("gz_sensors_version")), FString(TEXT("10.1.1")));
    for (const auto& Row : Fixture->GetArrayField(TEXT("quantized")))
    {
        const auto& V = Row->AsArray(); FSensorNoiseConfiguration C; C.Type = ESensorNoiseType::Gaussian; C.Precision = V[1]->AsNumber();
        FSensorNoiseModel M; M.Reset(C, 1);
        TestTrue(TEXT("Gazebo quantization including negative half ties / precision threshold"), FMath::Abs(M.Apply(V[0]->AsNumber()) - V[2]->AsNumber()) < 1.e-12);
    }
    const auto Statistics = Fixture->GetObjectField(TEXT("statistics"));
    const int32 Count = Fixture->GetIntegerField(TEXT("statistics_count"));
    for (int32 Kind = 0; Kind < 3; ++Kind)
    {
        FSensorNoiseConfiguration C; C.Type = ESensorNoiseType::Gaussian;
        if (Kind == 0) { C.Mean = .4; C.StdDev = .3; }
        if (Kind == 1) { C.BiasMean = 2; C.BiasStdDev = .2; }
        if (Kind == 2) { C.DynamicBiasStdDev = .2; C.DynamicBiasCorrelationTime = .25; }
        FSensorNoiseModel M; M.Reset(C, 1729); FRandomStream Seeds(1729); TArray<double> Values; Values.Reserve(Count);
        for (int32 I = 0; I < Count + 1000; ++I)
        {
            if (Kind == 1) M.Reset(C, static_cast<int32>(Seeds.GetUnsignedInt()));
            const double V = M.Apply(0, .01); if (I >= 1000) Values.Add(V);
        }
        const FStats Actual(Values);
        const TCHAR* Name = Kind == 0 ? TEXT("white") : Kind == 1 ? TEXT("startup_bias") : TEXT("correlated");
        const auto Expected = Statistics->GetObjectField(Name);
        TestTrue(FString(Name) + TEXT(" mean agrees with Gazebo distribution"), FMath::Abs(Actual.Mean - Expected->GetNumberField(TEXT("mean"))) < (Kind == 0 ? .005 : Kind == 1 ? .03 : .01));
        TestTrue(FString(Name) + TEXT(" variance agrees with Gazebo distribution"), FMath::Abs(Actual.Variance - Expected->GetNumberField(TEXT("variance"))) < (Kind == 0 ? .002 : Kind == 1 ? .08 : .0006));
        TestTrue(FString(Name) + TEXT(" correlation agrees with Gazebo distribution"), FMath::Abs(Actual.Lag1 - Expected->GetNumberField(TEXT("lag1"))) < .01);
        AddInfo(FString::Printf(TEXT("%s: mean=%.8g variance=%.8g lag1=%.8g"), Name, Actual.Mean, Actual.Variance, Actual.Lag1));
    }
    FSensorNoiseConfiguration C; C.Type = ESensorNoiseType::Gaussian; C.BiasMean = .5;
    C.DynamicBiasStdDev = .1; C.DynamicBiasCorrelationTime = 1;
    FSensorNoiseModel A, B; A.Reset(C, 42); B.Reset(C, 42);
    const double InitialBias = A.GetBias();
    TestEqual(TEXT("Zero dt does not advance Gazebo dynamic bias"), A.Apply(0, 0), InitialBias);
    FString Error;
    for (int32 I = 0; I < 100; ++I)
    {
        if (I == 40) { C.Mean = 1; TestTrue(TEXT("Configure while preserving state"), A.Configure(C, Error)); }
        const double AV = A.Apply(0, .01), BV = B.Apply(0, .01);
        TestTrue(TEXT("Configuration preserves stream and bias continuity"), FMath::Abs(AV - BV - (I >= 40 ? 1 : 0)) < 1.e-12);
    }
    C.StdDev = -1; TestFalse(TEXT("Negative deviation rejected"), A.Configure(C, Error));
    C.StdDev = 0; A.Reset(C, 42); B.Reset(C, 42);
    for (int32 I = 0; I < 100; ++I) TestEqual(TEXT("Same seed/history is reproducible"), A.Apply(0, .01), B.Apply(0, .01));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumGazeboAltimeter, "Xovium.Sensors.GazeboAltimeterComparison", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FXoviumGazeboAltimeter::RunTest(const FString&)
{
    const auto Fixture = GazeboFixture(); if (!TestTrue(TEXT("Gazebo fixture"), Fixture.IsValid())) return false;
    for (const auto& Row : Fixture->GetArrayField(TEXT("altimeter")))
    {
        FWorldFixture W; const auto& V = Row->AsArray(); auto C = XoviumSensors::Defaults(ESimSensorKind::Altimeter);
        C.SensorId = TEXT("altimeter"); C.bAltimeterUseInitialReference = false; C.AltimeterReferenceM = V[2]->AsNumber();
        FSensorNoiseConfiguration Position, Velocity; Position.Type = Velocity.Type = ESensorNoiseType::Gaussian;
        Position.Mean = V[3]->AsNumber(); Velocity.Mean = V[4]->AsNumber();
        C.NoiseModels.Add(TEXT("vertical_position"), Position); C.NoiseModels.Add(TEXT("vertical_velocity"), Velocity);
        const auto Id = W.Manager->AddSensor(UAltimeterSensorComponent::StaticClass(), C);
        FSensorPhysicsState S; S.TimeUs = 4000; S.PositionNedM.Z = S.CenterOfMassNedM.Z = -V[0]->AsNumber(); S.VelocityNedMps.Z = -V[1]->AsNumber();
        W.Manager->SubmitPhysicsState(S); auto* Sensor = W.Manager->GetSensor(Id);
        if (!TestNotNull(TEXT("Altimeter created via manager"), Sensor)) return false;
        const auto M = Sensor->GetSensorStatus().LastAltimeter;
        TestTrue(TEXT("Relative height matches actual Gazebo sensor"), FMath::Abs(M.VerticalPositionM - V[5]->AsNumber()) < 1.e-9);
        TestTrue(TEXT("Vertical velocity matches actual Gazebo sensor"), FMath::Abs(M.VerticalVelocityMps - V[6]->AsNumber()) < 1.e-9);
        TestEqual(TEXT("Reference matches Gazebo"), M.VerticalReferenceM, V[2]->AsNumber());
        TestEqual(TEXT("Timestamp is actual physics boundary"), M.TimeUs, S.TimeUs);
    }
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumAltimeterLifecycle, "Xovium.Sensors.AltimeterLifecycleAndProfiles", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FXoviumAltimeterLifecycle::RunTest(const FString&)
{
    FWorldFixture W; auto* M = W.Manager;
    auto C = XoviumSensors::Defaults(ESimSensorKind::Altimeter);
    C.SensorId = TEXT("altimeter-model-id"); C.bEnabled = false; C.UpdateRateHz = 250; C.PositionFluM.Z = 1;
    M->AddSensor(UAltimeterSensorComponent::StaticClass(), C);
    FSensorPhysicsState S; S.TimeUs = 4000; S.PositionNedM.Z = S.CenterOfMassNedM.Z = -100;
    M->SubmitPhysicsState(S); auto* Sensor = M->GetSensor(C.SensorId);
    if (!TestNotNull(TEXT("Disabled sensor created"), Sensor)) return false;
    TestEqual(TEXT("Disabled sensor publishes nothing"), Sensor->GetSensorStatus().SampleCount, int64(0));
    M->EnableSensor(C.SensorId, true); S.TimeUs += 4000; S.PositionNedM.Z = S.CenterOfMassNedM.Z = -105; S.VelocityNedMps.Z = -2;
    M->SubmitPhysicsState(S);
    auto Read = [&]() { return Sensor->GetSensorStatus().LastAltimeter; };
    TestEqual(TEXT("Initial reference captured while disabled"), Read().VerticalReferenceM, 101.0);
    TestEqual(TEXT("Relative height positive up"), Read().VerticalPositionM, 5.0);
    TestEqual(TEXT("Climb speed positive up"), Read().VerticalVelocityMps, 2.0);
    TestEqual(TEXT("Stable ID"), Read().SensorId, C.SensorId);
    TestEqual(TEXT("Routed vehicle identity"), Read().VehicleId, M->VehicleId);
    C = Sensor->Configuration; C.PositionFluM.Z = 2;
    TestTrue(TEXT("Moving mount configured"), M->ConfigureSensor(C.SensorId, C)); S.TimeUs += 4000; M->SubmitPhysicsState(S);
    TestEqual(TEXT("Moving mount preserves reference"), Read().VerticalPositionM, 6.0);
    C.bAltimeterUseInitialReference = false; C.AltimeterReferenceM = 50;
    FSensorNoiseConfiguration N; N.Type = ESensorNoiseType::GaussianQuantized; N.Mean = .25; N.Precision = .1;
    C.NoiseModels.Add(TEXT("vertical_position"), N);
    TestTrue(TEXT("Explicit reference and noise configured"), M->ConfigureSensor(C.SensorId, C)); S.TimeUs += 4000; M->SubmitPhysicsState(S);
    TestTrue(TEXT("Noise applied to relative height"), FMath::Abs(Read().VerticalPositionM - 57.3) < 1.e-9);
    auto Invalid = C; Invalid.NoiseModels.Add(TEXT("unknown.channel"), N);
    TestFalse(TEXT("Unsupported noise channel rejected atomically"), M->ConfigureSensor(C.SensorId, Invalid));
    Invalid = C; Invalid.NoiseModels[TEXT("vertical_position")].StdDev = -1;
    TestFalse(TEXT("Invalid nested noise rejected atomically"), M->ConfigureSensor(C.SensorId, Invalid));
    TestEqual(TEXT("Rejected config retains reference"), Sensor->Configuration.AltimeterReferenceM, 50.0);
    M->SetProfileIdentity(TEXT("gazebo-altimeter-") + FGuid::NewGuid().ToString(), 0);
    TestTrue(TEXT("Profile includes noise map"), M->SaveSensorConfiguration());
    TestTrue(TEXT("Complete profile loads"), M->LoadSensorConfiguration()); S.TimeUs += 4000; M->SubmitPhysicsState(S);
    Sensor = M->GetSensor(C.SensorId);
    if (!TestNotNull(TEXT("Restored sensor"), Sensor)) return false;
    TestEqual(TEXT("Profile preserves scalar reference"), Sensor->Configuration.AltimeterReferenceM, 50.0);
    const auto* Restored = Sensor->Configuration.NoiseModels.Find(TEXT("vertical_position"));
    if (TestNotNull(TEXT("Profile preserves channel noise"), Restored)) TestEqual(TEXT("Profile precision"), Restored->Precision, .1);
    IFileManager::Get().Delete(*M->GetProfilePath());
    C.NoiseModels.Reset(); C.bAltimeterUseInitialReference = true; M->ConfigureSensor(C.SensorId, C); M->ResetSensor(C.SensorId);
    S.TimeUs += 4000; M->SubmitPhysicsState(S);
    TestEqual(TEXT("Reset establishes new auto reference"), Read().VerticalReferenceM, 107.0);
    TestEqual(TEXT("Reset relative height is zero"), Read().VerticalPositionM, 0.0);
    // Mounted vertical velocity includes angular motion and COM lever arm.
    C.PositionFluM = FVector(2, 0, 0); S.PositionNedM = S.CenterOfMassNedM = FVector::ZeroVector;
    S.VelocityNedMps = FVector::ZeroVector; S.AngularVelocityNedRadps = FVector(0, 3, 0);
    TestEqual(TEXT("Mounted rotation vertical velocity"), UAltimeterSensorComponent::CalculateAltimeter(S, C, 0).VerticalVelocityMps, 6.0);
    S.BodyFrdToNed = FQuat(FVector::YAxisVector, UE_DOUBLE_PI / 2);
    TestTrue(TEXT("Body attitude rotates altitude lever arm"), FMath::Abs(UAltimeterSensorComponent::CalculateAltimeter(S, C, 0).VerticalPositionM - 2) < 1.e-9);
    auto* Bus = W.World->GetSubsystem<USensorWorldSubsystem>(); int32 Calls = 0;
    const auto Handle = Bus->OnNativeAltimeterMeasurement.AddLambda([&](const FAltimeterMeasurement& Value) { ++Calls; M->RemoveSensor(Value.SensorId); });
    S.TimeUs += 4000; M->SubmitPhysicsState(S); S.TimeUs += 4000; M->SubmitPhysicsState(S);
    TestEqual(TEXT("Removal in altimeter callback cancels subsequent samples"), Calls, 1);
    TestNull(TEXT("Altimeter removed"), M->GetSensor(C.SensorId)); Bus->OnNativeAltimeterMeasurement.Remove(Handle);
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumBlueprintCatalog, "Xovium.Sensors.BlueprintCatalog", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FXoviumBlueprintCatalog::RunTest(const FString&)
{
    FString Text;
    if (!TestTrue(TEXT("Asset authoring manifest exists"), FFileHelper::LoadFileToString(Text, *FPaths::Combine(FPaths::ProjectDir(), TEXT("../tools/sensor_templates.json"))))) return false;
    TArray<TSharedPtr<FJsonValue>> Entries;
    if (!TestTrue(TEXT("Manifest parses"), FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text), Entries))) return false;
    FWorldFixture W; TArray<FString> Ids;
    for (const auto& Entry : Entries)
    {
        const FString Name = Entry->AsObject()->GetStringField(TEXT("definition"));
        auto* D = LoadObject<USensorDefinition>(nullptr, *FString::Printf(TEXT("/XoviumSensors/%s.%s"), *Name, *Name));
        if (!TestNotNull(Name + TEXT(" data asset"), D)) continue;
        if (!TestTrue(Name + TEXT(" compiled Blueprint class"), D->SensorClass && D->SensorClass->HasAnyClassFlags(CLASS_CompiledFromBlueprint))) continue;
        auto* Blueprint = Cast<UBlueprint>(D->SensorClass->ClassGeneratedBy);
        if (TestNotNull(Name + TEXT(" Blueprint"), Blueprint)) TestTrue(Name + TEXT(" compiled without errors"), Blueprint->Status != BS_Error);
        const FString Id = W.Manager->AddFromDefinition(D);
        TestFalse(Name + TEXT(" creates through shared manager"), Id.IsEmpty()); Ids.Add(Id);
    }
    FSensorPhysicsState S; S.TimeUs = 4000; W.Manager->SubmitPhysicsState(S);
    TestEqual(TEXT("Every catalog template instantiates"), W.Manager->GetAllSensors().Num(), Entries.Num());
    for (const auto& Id : Ids)
    {
        auto* Sensor = W.Manager->GetSensor(Id); if (!TestNotNull(TEXT("Blueprint sensor exists"), Sensor)) continue;
        if (Sensor->Configuration.Kind != ESimSensorKind::OpticalFlow && Sensor->Configuration.Kind != ESimSensorKind::Camera && Sensor->Configuration.Kind != ESimSensorKind::DepthCamera && Sensor->Configuration.Kind != ESimSensorKind::RgbdCamera && Sensor->Configuration.Kind != ESimSensorKind::SegmentationCamera && Sensor->Configuration.Kind != ESimSensorKind::BoundingBoxCamera && Sensor->Configuration.Kind != ESimSensorKind::ThermalCamera && Sensor->Configuration.Kind != ESimSensorKind::WideAngleCamera && Sensor->Configuration.Kind != ESimSensorKind::Contact && Sensor->Configuration.Kind != ESimSensorKind::OpticalTactile && Sensor->Configuration.Kind != ESimSensorKind::GpuLidar)
            TestEqual(TEXT("Blueprint inherits working native sampling"), Sensor->GetSensorStatus().SampleCount, int64(1));
        if(Sensor->Configuration.Kind==ESimSensorKind::OpticalFlow||Sensor->Configuration.Kind==ESimSensorKind::OpticalTactile||Sensor->Configuration.Kind==ESimSensorKind::RgbdCamera||Sensor->Configuration.Kind==ESimSensorKind::SegmentationCamera||Sensor->Configuration.Kind==ESimSensorKind::BoundingBoxCamera||Sensor->Configuration.Kind==ESimSensorKind::ThermalCamera||Sensor->Configuration.Kind==ESimSensorKind::WideAngleCamera||Sensor->Configuration.Kind==ESimSensorKind::GpuLidar)TestEqual(TEXT("Async Blueprint waits for real GPU data"),Sensor->GetSensorStatus().SampleCount,int64(0));
        W.Manager->RemoveSensor(Id);
    }
    S.TimeUs = 8000; W.Manager->SubmitPhysicsState(S);
    TestEqual(TEXT("Every template removes safely"), W.Manager->GetAllSensors().Num(), 0);
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumNavSatComparison,"Xovium.Sensors.GazeboNavSatComparison",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumNavSatComparison::RunTest(const FString&)
{
    const auto F=GazeboFixture();if(!TestTrue(TEXT("Gazebo fixture"),F.IsValid()))return false;
    for(const auto& Row:F->GetArrayField(TEXT("navsat")))
    {
        const auto& V=Row->AsArray();FWorldFixture W;auto C=XoviumSensors::Defaults(ESimSensorKind::Gps);C.SensorId=TEXT("navsat");C.PositionNoiseM=C.VelocityNoiseMps=0;
        const FName Names[]={TEXT("position.horizontal"),TEXT("position.vertical"),TEXT("velocity.horizontal"),TEXT("velocity.vertical")};
        for(int32 I=0;I<4;++I){FSensorNoiseConfiguration N;N.Type=ESensorNoiseType::Gaussian;N.Mean=V[I+6]->AsNumber();C.NoiseModels.Add(Names[I],N);}
        TestFalse(TEXT("NavSat accepted"),W.Manager->AddSensor(UGpsSensorComponent::StaticClass(),C).IsEmpty());
        FSensorPhysicsState S;S.TimeUs=4000;S.OriginLatitudeDeg=V[0]->AsNumber();S.OriginLongitudeDeg=V[1]->AsNumber();S.OriginAltitudeM=V[2]->AsNumber();
        S.VelocityNedMps=XoviumSensors::NedToEnu(FVector(V[3]->AsNumber(),V[4]->AsNumber(),V[5]->AsNumber()));W.Manager->SubmitPhysicsState(S);
        auto* Sensor=W.Manager->GetSensor(C.SensorId);if(!TestNotNull(TEXT("NavSat instance"),Sensor))return false;
        const auto M=Sensor->GetSensorStatus().LastGps;
        TestTrue(TEXT("Gazebo horizontal position noise acts on latitude degrees"),FMath::Abs(M.LatitudeDeg-V[10]->AsNumber())<1.e-10);
        TestTrue(TEXT("Gazebo longitude noise and wrapping"),FMath::Abs(M.LongitudeDeg-V[11]->AsNumber())<1.e-10);
        TestTrue(TEXT("Gazebo vertical position noise metres"),FMath::Abs(M.AltitudeM-V[12]->AsNumber())<1.e-9);
        TestTrue(TEXT("Gazebo velocity ENU to NED including vertical sign"),XoviumSensors::NedToEnu(M.VelocityNedMps).Equals(FVector(V[13]->AsNumber(),V[14]->AsNumber(),V[15]->AsNumber()),1.e-12));
        C.RealGps.bEnabled=true;TestFalse(TEXT("Receiver and native NavSat error models cannot be accidentally stacked"),W.Manager->ConfigureSensor(C.SensorId,C));
    }
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumMagnetometerComparison,"Xovium.Sensors.GazeboMagnetometerComparison",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumMagnetometerComparison::RunTest(const FString&)
{
    const auto F=GazeboFixture();if(!TestTrue(TEXT("Gazebo fixture"),F.IsValid()))return false;
    for(const auto& Row:F->GetArrayField(TEXT("magnetometer")))
    {
        const auto& V=Row->AsArray();FWorldFixture W;auto C=XoviumSensors::Defaults(ESimSensorKind::Magnetometer);C.SensorId=TEXT("mag");C.UpdateRateHz=250;C.NoiseStdDev=0;
        C.RotationFluRad=FVector(V[6]->AsNumber(),V[7]->AsNumber(),V[8]->AsNumber());
        const FName Names[]={TEXT("x"),TEXT("y"),TEXT("z")};
        for(int32 I=0;I<3;++I){FSensorNoiseConfiguration N;N.Type=ESensorNoiseType::Gaussian;N.Mean=V[I+9]->AsNumber();C.NoiseModels.Add(Names[I],N);}
        W.Manager->AddSensor(UMagnetometerSensorComponent::StaticClass(),C);
        FSensorPhysicsState S;S.TimeUs=4000;S.MagneticFieldNedTesla=FVector(V[0]->AsNumber(),V[1]->AsNumber(),V[2]->AsNumber());
        S.BodyFrdToNed=XoviumSensors::FluRotation(FVector(V[3]->AsNumber(),V[4]->AsNumber(),V[5]->AsNumber()));W.Manager->SubmitPhysicsState(S);
        auto* Sensor=W.Manager->GetSensor(C.SensorId);if(!TestNotNull(TEXT("Magnetometer instance"),Sensor))return false;
        const auto Expected=FVector(V[12]->AsNumber(),V[13]->AsNumber(),V[14]->AsNumber());
        TestTrue(TEXT("Gazebo body/mount orientation and per-axis noise (<1e-12 tesla)"),Sensor->GetSensorStatus().LastMagnetometer.FieldFrdTesla.Equals(Expected,1.e-12));
        S.TimeUs+=4000;S.MagneticFieldNedTesla*=2;W.Manager->SubmitPhysicsState(S);
        TestTrue(TEXT("Shared environment field change reaches measurement"),Sensor->GetSensorStatus().LastMagnetometer.FieldFrdTesla.Equals(2*Expected-FVector(V[9]->AsNumber(),V[10]->AsNumber(),V[11]->AsNumber()),1.e-12));
    }
    return true;
}
#endif
