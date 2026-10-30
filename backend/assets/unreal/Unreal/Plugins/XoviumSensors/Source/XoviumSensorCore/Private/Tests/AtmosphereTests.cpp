#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/JsonSerializer.h"
#include "StandardSensorComponents.h"
#include "SensorManagerComponent.h"
#include "SensorWorldSubsystem.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "HAL/FileManager.h"

namespace
{
struct FAtmosphereWorld
{
    UWorld* World;
    FAtmosphereWorld()
    {
        const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
        World=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);
    }
    USensorManagerComponent* Manager()
    {
        auto* A=World->SpawnActor<AActor>();auto* R=NewObject<USceneComponent>(A);A->SetRootComponent(R);R->RegisterComponent();
        auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();return M;
    }
    ~FAtmosphereWorld(){World->DestroyWorld(false);}
};
FVector Vector(const TSharedPtr<FJsonObject>& J,const TCHAR* Name)
{const auto& A=J->GetArrayField(Name);return FVector(A[0]->AsNumber(),A[1]->AsNumber(),A[2]->AsNumber());}
TSharedPtr<FJsonObject> Fixture()
{
    FString Text;TSharedPtr<FJsonObject> F;
    if(FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/gazebo-atmosphere-reference.json"))))FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),F);
    return F;
}
FSensorNoiseConfiguration Noise(double Mean,double StdDev=0,double Precision=0)
{
    FSensorNoiseConfiguration N;N.Type=ESensorNoiseType::Gaussian;N.Mean=Mean;N.StdDev=StdDev;N.Precision=Precision;N.DynamicBiasStdDev=5;N.DynamicBiasCorrelationTime=.1;return N;
}
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumAtmosphereComparison,"Xovium.Sensors.GazeboAtmosphereComparison",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumAtmosphereComparison::RunTest(const FString&)
{
    const auto F=Fixture();if(!TestTrue(TEXT("Actual Gazebo atmosphere fixture"),F.IsValid()))return false;
    TestEqual(TEXT("Pinned release"),F->GetStringField(TEXT("gz_sensors_version")),FString(TEXT("10.1.1")));
    for(const auto& Item:F->GetArrayField(TEXT("pressure")))
    {
        const auto R=Item->AsObject();FAtmosphereWorld W;auto* M=W.Manager();auto C=XoviumSensors::Defaults(ESimSensorKind::Barometer);C.SensorId=TEXT("pressure");C.UpdateRateHz=250;
        C.bAtmosphereUseGeographicAltitude=false;C.BarometerReferenceAltitudeM=R->GetNumberField(TEXT("reference"));const double StdDev=R->GetNumberField(TEXT("stddev"));
        C.NoiseModels.Add(TEXT("pressure"),Noise(R->GetNumberField(TEXT("mean")),StdDev,R->GetNumberField(TEXT("precision"))));
        M->AddSensor(UBarometerSensorComponent::StaticClass(),C);FSensorPhysicsState S;S.TimeUs=4000;S.PositionNedM.Z=-R->GetNumberField(TEXT("height"));M->SubmitPhysicsState(S);
        auto* Sensor=M->GetSensor(C.SensorId);if(!TestNotNull(TEXT("Pressure component"),Sensor))return false;
        const auto B=Sensor->GetSensorStatus().LastBarometer;
        if(StdDev==0)TestTrue(TEXT("Actual Gazebo pressure within 1e-7 Pa"),FMath::Abs(B.PressurePa-R->GetNumberField(TEXT("pressure")))<1.e-7);
        TestEqual(TEXT("Correct SI white-noise variance"),B.PressureVariancePa2,StdDev*StdDev);
        TestEqual(TEXT("Explicit Jetty variance compatibility field"),B.GazeboReportedVariance,R->GetNumberField(TEXT("variance")));
        TestEqual(TEXT("Pressure stamp matches physics boundary"),B.TimeUs,R->GetIntegerField(TEXT("stamp_ns"))/int64(1000));
        TestEqual(TEXT("Jetty ignores DOM reference; API reference is separately compared"),R->GetNumberField(TEXT("loaded_reference")),0.0);
    }
    {
        FSensorPhysicsState S;S.PositionNedM.Z=-998;S.BodyFrdToNed=XoviumSensors::RpyRotation(FVector(0,UE_DOUBLE_PI/2,0));
        auto C=XoviumSensors::Defaults(ESimSensorKind::Barometer);C.PositionFluM=FVector(2,0,0);C.bAtmosphereUseGeographicAltitude=false;
        const auto Mounted=UBarometerSensorComponent::CalculateConfiguredBarometer(S,C);
        TestTrue(TEXT("Pressure altitude includes rotated mounting offset"),FMath::Abs(Mounted.PressurePa-F->GetArrayField(TEXT("pressure"))[3]->AsObject()->GetNumberField(TEXT("pressure")))<1.e-7);
    }
    for(const auto& Item:F->GetArrayField(TEXT("airspeed")))
    {
        const auto R=Item->AsObject();FAtmosphereWorld W;auto* M=W.Manager();auto C=XoviumSensors::Defaults(ESimSensorKind::Airspeed);C.SensorId=TEXT("airspeed");C.UpdateRateHz=250;
        C.bAtmosphereUseGeographicAltitude=false;C.PositionFluM=Vector(R,TEXT("mount"));C.RotationFluRad=Vector(R,TEXT("mount_rpy"));C.NoiseModels.Add(TEXT("pressure"),Noise(R->GetNumberField(TEXT("mean")),0,R->GetNumberField(TEXT("precision"))));
        FSensorPhysicsState S;S.TimeUs=4000;S.VelocityNedMps=Vector(R,TEXT("velocity"));S.WindNedMps=Vector(R,TEXT("wind"));S.AngularVelocityNedRadps=Vector(R,TEXT("rates"));S.PositionNedM=Vector(R,TEXT("position"));S.CenterOfMassNedM=Vector(R,TEXT("com"));S.BodyFrdToNed=XoviumSensors::RpyRotation(Vector(R,TEXT("body_rpy")));
        M->AddSensor(UAirspeedSensorComponent::StaticClass(),C);M->SubmitPhysicsState(S);auto* Sensor=M->GetSensor(C.SensorId);if(!TestNotNull(TEXT("Airspeed component"),Sensor))return false;
        const auto A=Sensor->GetSensorStatus().LastAirspeed;
        TestTrue(TEXT("Gazebo signed differential pressure: float precision <0.0001 Pa"),FMath::Abs(A.DifferentialPressurePa-R->GetNumberField(TEXT("pressure")))<1.e-4);
        TestTrue(TEXT("Gazebo temperature within 0.0001 K"),FMath::Abs(A.TemperatureK-R->GetNumberField(TEXT("temperature")))<1.e-4);
        TestEqual(TEXT("Airspeed boundary timestamp"),A.TimeUs,R->GetIntegerField(TEXT("stamp_ns"))/int64(1000));
        TestTrue(TEXT("Density stays positive"),A.AirDensityKgM3>0);
        if(R->GetNumberField(TEXT("precision"))==0)
        {
            auto Custom=A;Custom.DifferentialPressurePa=50;
            const auto Noisy=Cast<UAirspeedSensorComponent>(Sensor)->ApplyAirspeedNoise(Custom);
            TestTrue(TEXT("Blueprint noise node preserves custom input pressure"),FMath::Abs(Noisy.DifferentialPressurePa-50-100*R->GetNumberField(TEXT("mean")))<.0001);
        }
    }
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumAtmosphereNoise,"Xovium.Sensors.AtmosphereNoiseAndContinuity",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumAtmosphereNoise::RunTest(const FString&)
{
    const auto F=Fixture();if(!F)return false;
    for(const auto Kind:{ESimSensorKind::Barometer,ESimSensorKind::Airspeed})
    {
        const bool Baro=Kind==ESimSensorKind::Barometer;FAtmosphereWorld W;auto* M=W.Manager();auto* Twin=W.Manager();auto C=XoviumSensors::Defaults(Kind);C.SensorId=TEXT("same-model-id");C.UpdateRateHz=250;C.bAtmosphereUseGeographicAltitude=false;
        C.NoiseModels.Add(TEXT("pressure"),Noise(Baro?3:.03,Baro?4:.04));
        const TSubclassOf<USimSensorComponent> Class=Baro?UBarometerSensorComponent::StaticClass():UAirspeedSensorComponent::StaticClass();
        M->AddSensor(Class,C);Twin->AddSensor(Class,C);
        auto Reading=[&](USensorManagerComponent* Manager){const auto St=Manager->GetSensor(C.SensorId)->GetSensorStatus();return Baro?St.LastBarometer.PressurePa-101325:St.LastAirspeed.DifferentialPressurePa;};
        double Sum=0,SumSquares=0,First=0;FSensorPhysicsState S;
        for(int32 I=1;I<=6000;++I)
        {
            S.TimeUs=I*4000;M->SubmitPhysicsState(S);Twin->SubmitPhysicsState(S);const double V=Reading(M);if(I==1)First=V;
            TestEqual(TEXT("Identical seeds and histories reproduce across vehicle identities"),V,Reading(Twin));Sum+=V;SumSquares+=V*V;
        }
        const double Mean=Sum/6000,Variance=SumSquares/6000-Mean*Mean;
        const auto Ref=F->GetObjectField(TEXT("noise"))->GetObjectField(Baro?TEXT("pressure"):TEXT("airspeed"));
        TestTrue(TEXT("Pressure noise mean 3 Pa +/-0.3"),FMath::Abs(Mean-3)<.3);
        TestTrue(TEXT("Pressure noise variance 16 Pa2 +/-1.2 (native no-dt drift behavior)"),FMath::Abs(Variance-16)<1.2);
        TestTrue(TEXT("Actual Gazebo distribution mean"),FMath::Abs(Mean-Ref->GetNumberField(TEXT("mean")))<.4);
        TestTrue(TEXT("Actual Gazebo distribution variance"),FMath::Abs(Variance-Ref->GetNumberField(TEXT("variance")))<1.5);
        C.NoiseModels[TEXT("pressure")].Mean*=2;M->ConfigureSensor(C.SensorId,C);S.TimeUs+=4000;M->SubmitPhysicsState(S);Twin->SubmitPhysicsState(S);
        TestTrue(TEXT("Noise config preserves RNG continuity; only mean changes"),FMath::Abs(Reading(M)-Reading(Twin)-3)<.0001);
        C.NoiseModels[TEXT("pressure")].Mean/=2;M->ConfigureSensor(C.SensorId,C);M->ResetSensor(C.SensorId);S.TimeUs+=4000;M->SubmitPhysicsState(S);
        TestEqual(TEXT("Explicit reset replays initial noise"),Reading(M),First);
        M->SetProfileIdentity(Baro?TEXT("pressure-profile-test"):TEXT("airspeed-profile-test"),0);
        C.BarometerReferenceAltitudeM=123;C.bAtmosphereUseGeographicAltitude=true;M->ConfigureSensor(C.SensorId,C);S.TimeUs+=4000;M->SubmitPhysicsState(S);
        TestTrue(TEXT("Atmosphere sensor profile save"),M->SaveSensorConfiguration());TestTrue(TEXT("Atmosphere sensor profile load"),M->LoadSensorConfiguration());S.TimeUs+=4000;M->SubmitPhysicsState(S);
        const auto Loaded=M->GetSensor(C.SensorId)->Configuration;TestTrue(TEXT("Geographic altitude round trip"),Loaded.bAtmosphereUseGeographicAltitude);TestEqual(TEXT("Reference round trip"),Loaded.BarometerReferenceAltitudeM,123.0);TestEqual(TEXT("Noise units preserved in profile"),Loaded.NoiseModels[TEXT("pressure")].StdDev,C.NoiseModels[TEXT("pressure")].StdDev);
        IFileManager::Get().Delete(*M->GetProfilePath());
    }
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumWorldEnvironment,"Xovium.Sensors.SharedEnvironmentTransactions",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumWorldEnvironment::RunTest(const FString&)
{
    FAtmosphereWorld W;auto* A=W.Manager();auto* B=W.Manager();auto* Bus=W.World->GetSubsystem<USensorWorldSubsystem>();
    for(auto* M:{A,B})for(const auto Kind:{ESimSensorKind::Barometer,ESimSensorKind::Airspeed,ESimSensorKind::Magnetometer})
    {
        auto C=XoviumSensors::Defaults(Kind);C.SensorId=XoviumSensors::KindName(Kind);C.UpdateRateHz=250;C.NoiseStdDev=0;C.bAtmosphereUseGeographicAltitude=false;
        M->AddSensor(Kind==ESimSensorKind::Barometer?UBarometerSensorComponent::StaticClass():Kind==ESimSensorKind::Airspeed?UAirspeedSensorComponent::StaticClass():UMagnetometerSensorComponent::StaticClass(),C);
    }
    FSensorEnvironmentOverride E;E.bOverrideAtmosphere=true;E.Atmosphere.SeaLevelPressurePa=90000;E.Atmosphere.SeaLevelTemperatureK=300;E.bOverrideWind=true;E.WindNedMps=FVector(30,2,1);E.bOverrideMagneticField=true;E.MagneticFieldNedTesla=FVector(1.e-5,2.e-5,3.e-5);
    bool Changed=false;auto Handle=Bus->OnNativeBarometerMeasurement.AddLambda([&](const FBarometerMeasurement&){if(!Changed){Changed=true;TestTrue(TEXT("Queue environment during publication"),Bus->SetEnvironment(E));}});
    FSensorPhysicsState S;S.TimeUs=4000;S.VelocityNedMps=FVector(20,0,0);A->SubmitPhysicsState(S);B->SubmitPhysicsState(S);
    TestTrue(TEXT("No change within same timestamp across vehicles"),Bus->HasPendingEnvironment());
    TestEqual(TEXT("Other vehicle still sees old pressure"),B->GetSensor(TEXT("barometer"))->GetSensorStatus().LastBarometer.PressurePa,101325.0);
    TestTrue(TEXT("Later sensor in first pass retains old wind"),A->GetSensor(TEXT("airspeed"))->GetSensorStatus().LastAirspeed.TrueAirspeedMps>0);
    A->SubmitPhysicsState(S);TestTrue(TEXT("Paused state cannot commit environment"),Bus->HasPendingEnvironment());
    S.TimeUs+=4000;B->SubmitPhysicsState(S);A->SubmitPhysicsState(S);
    TestFalse(TEXT("Next boundary commits once"),Bus->HasPendingEnvironment());
    for(auto* M:{A,B})
    {
        const auto Baro=M->GetSensor(TEXT("barometer"))->GetSensorStatus().LastBarometer;const auto Air=M->GetSensor(TEXT("airspeed"))->GetSensorStatus().LastAirspeed;
        TestEqual(TEXT("Weather pressure changes shared sensor measurement"),Baro.PressurePa,90000.0);TestEqual(TEXT("Weather temperature changes pressure sensor"),Baro.TemperatureK,300.0);
        TestTrue(TEXT("Wind creates reverse airflow on both vehicles"),Air.TrueAirspeedMps<0&&Air.DifferentialPressurePa<0);TestEqual(TEXT("Airspeed weather temperature"),Air.TemperatureK,300.0);
        TestTrue(TEXT("Shared magnetic field changes measurement"),M->GetSensor(TEXT("magnetometer"))->GetSensorStatus().LastMagnetometer.FieldFrdTesla.Equals(E.MagneticFieldNedTesla));
    }
    auto Bad=E;Bad.Atmosphere.SeaLevelTemperatureK=-1;TestFalse(TEXT("Reject invalid environment atomically"),Bus->SetEnvironment(Bad));TestFalse(TEXT("Rejected environment not queued"),Bus->HasPendingEnvironment());
    TestEqual(TEXT("Active weather preserved"),Bus->GetEnvironment().Atmosphere.SeaLevelTemperatureK,300.0);
    Bus->OnNativeBarometerMeasurement.Remove(Handle);Bus->SetEnvironment(FSensorEnvironmentOverride());S.TimeUs+=4000;A->SubmitPhysicsState(S);
    TestEqual(TEXT("Restore provider atmosphere"),A->GetSensor(TEXT("barometer"))->GetSensorStatus().LastBarometer.PressurePa,101325.0);
    const auto Before=A->GetSensor(TEXT("barometer"))->GetSensorStatus().SampleCount;S.PositionNedM.Z=-50000;S.TimeUs+=4000;A->SubmitPhysicsState(S);
    TestEqual(TEXT("Invalid formula domain does not publish invented pressure"),A->GetSensor(TEXT("barometer"))->GetSensorStatus().SampleCount,Before);
    TestFalse(TEXT("Invalid formula domain visible in diagnostic"),A->GetSensor(TEXT("barometer"))->GetSensorStatus().Diagnostic.IsEmpty());
    S.PositionNedM.Z=0;S.TimeUs+=4000;A->SubmitPhysicsState(S);TestEqual(TEXT("Return to valid altitude recovers sampling"),A->GetSensor(TEXT("barometer"))->GetSensorStatus().SampleCount,Before+1);
    return true;
}
#endif
