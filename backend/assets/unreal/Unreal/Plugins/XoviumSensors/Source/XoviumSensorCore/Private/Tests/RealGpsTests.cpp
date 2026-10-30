#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Misc/Crc.h"
#include "Serialization/JsonSerializer.h"
#include "JsonObjectConverter.h"
#include "SensorManagerComponent.h"
#include "StandardSensorComponents.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "HAL/FileManager.h"
#include "real_gps/core/Receiver.hh"

namespace
{
FString DataPath(const TCHAR* Name) { return FPaths::ConvertRelativePathToFull(FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData"),Name)); }
TSharedPtr<FJsonObject> Fixture()
{
    FString Text; TSharedPtr<FJsonObject> Json;
    if (!FFileHelper::LoadFileToString(Text,*DataPath(TEXT("real-gps-reference.json")))) return nullptr;
    if (!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),Json)) return nullptr;
    return Json;
}
struct FReceiverWorld
{
    UWorld* World; USensorManagerComponent* Manager;
    FReceiverWorld()
    {
        const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
        World=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);
        auto* A=World->SpawnActor<AActor>(); auto* R=NewObject<USceneComponent>(A); A->SetRootComponent(R); R->RegisterComponent();
        Manager=NewObject<USensorManagerComponent>(A); A->AddInstanceComponent(Manager); Manager->RegisterComponent();
    }
    ~FReceiverWorld() { World->DestroyWorld(false); }
};
FSimSensorConfiguration Config()
{
    auto C=XoviumSensors::Defaults(ESimSensorKind::Gps); C.SensorId=TEXT("receiver"); C.UpdateRateHz=250; C.RealGps.bEnabled=true;
    return C;
}
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumWgs84Comparison,"Xovium.Sensors.GazeboWgs84Comparison",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumWgs84Comparison::RunTest(const FString&)
{
    const auto F=Fixture(); if (!TestTrue(TEXT("Actual pinned reference fixture"),F.IsValid())) return false;
    for (const auto& Row:F->GetArrayField(TEXT("geographic")))
    {
        const auto R=Row->AsObject(); const auto& I=R->GetArrayField(TEXT("input")); FSensorPhysicsState S;
        S.OriginLatitudeDeg=I[0]->AsNumber();S.OriginLongitudeDeg=I[1]->AsNumber();S.OriginAltitudeM=I[2]->AsNumber();
        S.PositionNedM=FVector(I[3]->AsNumber(),I[4]->AsNumber(),I[5]->AsNumber());
        S.CenterOfMassNedM=S.PositionNedM;S.VelocityNedMps=FVector(I[6]->AsNumber(),I[7]->AsNumber(),I[8]->AsNumber());
        auto C=Config(); C.GpsGeoreference=EGpsGeoreference::Wgs84;const auto M=UGpsSensorComponent::CalculateGps(S,C);
        const auto& Geo=R->GetArrayField(TEXT("lla"));const auto& V=R->GetArrayField(TEXT("velocity_enu"));
        TestTrue(TEXT("WGS84 latitude matches Gazebo Math (<1e-7 degrees)"),FMath::Abs(M.LatitudeDeg-Geo[0]->AsNumber())<1.e-7);
        // At a pole longitude is undefined; both conventions are acceptable there.
        if (FMath::Abs(M.LatitudeDeg)<89.999999) TestTrue(TEXT("WGS84 longitude matches Gazebo Math"),FMath::Abs(FMath::FindDeltaAngleDegrees(M.LongitudeDeg,Geo[1]->AsNumber()))<1.e-7);
        TestTrue(TEXT("WGS84 height matches Gazebo Math (<1 mm)"),FMath::Abs(M.AltitudeM-Geo[2]->AsNumber())<.001);
        TestTrue(TEXT("Velocity follows receiver ENU axes (<1 um/s)"),XoviumSensors::NedToEnu(M.VelocityNedMps).Equals(FVector(V[0]->AsNumber(),V[1]->AsNumber(),V[2]->AsNumber()),1.e-6));
    }
    FSensorPhysicsState S; S.OriginLatitudeDeg=90; FGpsMeasurement Out; FString Error;
    TestFalse(TEXT("Flat projection rejects polar origins visibly"),XoviumSensors::GeographicState(S,FVector::ZeroVector,FVector::ZeroVector,EGpsGeoreference::BridgeLocal,Out,Error));
    auto C=Config(); C.GpsGeoreference=EGpsGeoreference::Wgs84; C.PositionFluM=FVector(2,0,0);S.OriginLatitudeDeg=0;S.OriginLongitudeDeg=0;S.AngularVelocityNedRadps=FVector(0,0,3);
    const auto M=UGpsSensorComponent::CalculateGps(S,C);
    TestTrue(TEXT("Mounted antenna receives rotational lever-arm velocity"),M.VelocityNedMps.Equals(FVector(0,6,0),1.e-5));
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumRealGpsComparison,"Xovium.Sensors.RealGpsSourceComparison",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumRealGpsComparison::RunTest(const FString&)
{
    const auto F=Fixture(); if (!TestTrue(TEXT("Actual receiver fixture"),F.IsValid())) return false;
    for (int32 Scenario=0;Scenario<8;++Scenario)
    {
        FReceiverWorld W; auto C=Config();
        if (Scenario<5) C.RealGps.Quality=static_cast<ERealGpsQuality>(Scenario);
        if (Scenario==5) C.RealGps.ElevationMaskDeg=90;
        if (Scenario==6) { FRealGpsZone Z;Z.LatitudeDeg=47.397742;Z.LongitudeDeg=8.545594;Z.Quality=ERealGpsQuality::Denied;C.RealGps.Zones.Add(Z); }
        if (Scenario==7) C.RealGps.AlmanacPath=DataPath(TEXT("real-gps-synthetic.yuma"));
        TestFalse(TEXT("Receiver accepted"),W.Manager->AddSensor(UGpsSensorComponent::StaticClass(),C).IsEmpty());
        for (const auto& Row:F->GetArrayField(TEXT("receiver")))
        {
            const auto R=Row->AsObject();if (R->GetIntegerField(TEXT("scenario"))!=Scenario)continue;
            FSensorPhysicsState S;S.TimeUs=FMath::RoundToInt64(R->GetNumberField(TEXT("time"))*1.e6);S.VelocityNedMps=FVector(10,20,3);
            W.Manager->SubmitPhysicsState(S); auto* Sensor=W.Manager->GetSensor(C.SensorId);
            if (!TestNotNull(TEXT("Prepared receiver instance"),Sensor)) return false;
            const auto M=Sensor->GetSensorStatus().LastGps;
            TestEqual(TEXT("Physics-boundary timestamp"),M.TimeUs,S.TimeUs);
            TestTrue(TEXT("Real GPS mode reported"),M.bReceiverModel);
            TestEqual(TEXT("Same fix status"),M.bValidFix,R->GetBoolField(TEXT("valid")));
            TestEqual(TEXT("Same spoof status"),M.bSpoofing,R->GetBoolField(TEXT("spoofing")));
            TestEqual(TEXT("Same fix type"),M.FixType,R->GetIntegerField(TEXT("fix")));
            TestEqual(TEXT("Same visible constellation"),M.SatellitesVisible,R->GetIntegerField(TEXT("visible")));
            TestEqual(TEXT("Same used constellation"),M.SatellitesUsed,R->GetIntegerField(TEXT("used")));
            for (const auto& Pair:TArray<TPair<const TCHAR*,double>>{{TEXT("hdop"),M.Hdop},{TEXT("vdop"),M.Vdop},{TEXT("eph"),M.HorizontalAccuracyM},{TEXT("epv"),M.VerticalAccuracyM},{TEXT("speed_accuracy"),M.SpeedAccuracyMps}})
                TestTrue(FString(TEXT("Source comparison "))+Pair.Key,FMath::Abs(Pair.Value-R->GetNumberField(Pair.Key))<1.e-8);
        }
    }
    // Reused measurement code runs against Unreal's libc++ rather than reference libstdc++.
    // Compare distributions, not implementation-specific normal_distribution draws.
    namespace rg=real_gps::core;const int32 Count=F->GetIntegerField(TEXT("statistics_count"));double Sum[6]{},Square[6]{},NextSum[6]{},NextSquare[6]{},Cross[6]{};
    const auto Truth=rg::GeodeticToEcef(47.397742,8.545594,489.4);
    for (int32 I=0;I<Count;++I)
    {
        rg::Config C;C.seed=I+1;rg::Receiver R(C);const auto M=R.Sample(0,47.397742,8.545594,489.4,{20,10,-3});
        const auto P=rg::GeodeticToEcef(M.latitudeDeg,M.longitudeDeg,M.altitudeM);
        const auto D=rg::EcefVectorToEnu({P.x-Truth.x,P.y-Truth.y,P.z-Truth.z},47.397742,8.545594);
        const double V[]={D.x,D.y,D.z,M.velocityEnuMps.x-20,M.velocityEnuMps.y-10,M.velocityEnuMps.z+3};
        const auto M2=R.Sample(.2,47.397742,8.545594,489.4,{20,10,-3});const auto P2=rg::GeodeticToEcef(M2.latitudeDeg,M2.longitudeDeg,M2.altitudeM);
        const auto D2=rg::EcefVectorToEnu({P2.x-Truth.x,P2.y-Truth.y,P2.z-Truth.z},47.397742,8.545594);
        const double V2[]={D2.x,D2.y,D2.z,M2.velocityEnuMps.x-20,M2.velocityEnuMps.y-10,M2.velocityEnuMps.z+3};
        for(int32 J=0;J<6;++J){Sum[J]+=V[J];Square[J]+=V[J]*V[J];NextSum[J]+=V2[J];NextSquare[J]+=V2[J]*V2[J];Cross[J]+=V[J]*V2[J];}
    }
    const auto& Stats=F->GetArrayField(TEXT("statistics"));
    for(int32 J=0;J<6;++J)
    {
        const double Mean=Sum[J]/Count,Variance=Square[J]/Count-Mean*Mean;
        const double ExpectedMean=Stats[J]->AsArray()[0]->AsNumber(),ExpectedVariance=Stats[J]->AsArray()[1]->AsNumber();
        TestTrue(TEXT("Receiver mean agrees across standard-library RNG implementations"),FMath::Abs(Mean-ExpectedMean)<.08*FMath::Sqrt(ExpectedVariance));
        TestTrue(TEXT("Receiver variance agrees within 8%"),FMath::Abs(Variance-ExpectedVariance)<.08*ExpectedVariance);
        const double NextMean=NextSum[J]/Count,NextVariance=NextSquare[J]/Count-NextMean*NextMean;
        const double Correlation=(Cross[J]/Count-Mean*NextMean)/FMath::Sqrt(Variance*NextVariance);
        TestTrue(TEXT("Temporal correlation matches upstream across independent seeds"),FMath::Abs(Correlation-Stats[J]->AsArray()[2]->AsNumber())<.01);
    }
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumRealGpsLifecycle,"Xovium.Sensors.RealGpsLifecycle",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumRealGpsLifecycle::RunTest(const FString&)
{
    FReceiverWorld A,B;auto C=Config();A.Manager->SetProfileIdentity(TEXT("real-gps-test"),0);
    A.Manager->AddSensor(UGpsSensorComponent::StaticClass(),C);B.Manager->AddSensor(UGpsSensorComponent::StaticClass(),C);
    FSensorPhysicsState S;S.TimeUs=4000;A.Manager->SubmitPhysicsState(S);B.Manager->SubmitPhysicsState(S);
    auto* Sensor=A.Manager->GetSensor(C.SensorId);auto* Twin=B.Manager->GetSensor(C.SensorId);
    if(!TestNotNull(TEXT("Receiver"),Sensor)||!TestNotNull(TEXT("Twin"),Twin))return false;
    const auto First=Sensor->GetSensorStatus().LastGps;
    TestTrue(TEXT("Different vehicle routes"),First.VehicleId!=Twin->GetSensorStatus().LastGps.VehicleId);
    TestEqual(TEXT("Same IDs/seeds reproduce measurements across vehicles"),First.LatitudeDeg,Twin->GetSensorStatus().LastGps.LatitudeDeg);
    C.SensorName=TEXT("renamed");C.PositionNoiseM=100;C.VelocityNoiseMps=100;C.Seed=999;
    TestTrue(TEXT("Runtime config accepted"),A.Manager->ConfigureSensor(C.SensorId,C));
    S.TimeUs+=4000;A.Manager->SubmitPhysicsState(S);B.Manager->SubmitPhysicsState(S);
    TestEqual(TEXT("Rename, inactive scalar noise and seed edit preserve receiver RNG until reset"),Sensor->GetSensorStatus().LastGps.LatitudeDeg,Twin->GetSensorStatus().LastGps.LatitudeDeg);
    auto Bad=C;Bad.RealGps.AlmanacPath=TEXT("missing-test-almanac.yuma");Bad.UpdateRateHz=1;
    TestFalse(TEXT("Missing almanac rejected before queuing"),A.Manager->ConfigureSensor(C.SensorId,Bad));
    TestFalse(TEXT("Failed preparation leaves no mutation"),A.Manager->HasPendingChanges());TestEqual(TEXT("Rate remains unchanged"),Sensor->Configuration.UpdateRateHz,250.0);
    Bad=C;Bad.RealGps.NoiseCorrelationSeconds=0;TestFalse(TEXT("Invalid correlation rejected"),A.Manager->ConfigureSensor(C.SensorId,Bad));
    TestTrue(TEXT("Profile saves receiver, frame and class"),A.Manager->SaveSensorConfiguration());
    TestTrue(TEXT("Profile prepares before replacing"),A.Manager->LoadSensorConfiguration());S.TimeUs+=4000;A.Manager->SubmitPhysicsState(S);Sensor=A.Manager->GetSensor(C.SensorId);
    TestTrue(TEXT("Profile receiver enabled"),Sensor->Configuration.RealGps.bEnabled);TestEqual(TEXT("Profile seed"),Sensor->Configuration.Seed,999);
    const auto Fixed=Sensor->GetSensorStatus().LastGps;C.RealGps.Quality=ERealGpsQuality::Denied;A.Manager->ConfigureSensor(C.SensorId,C);
    S.TimeUs+=4000;A.Manager->SubmitPhysicsState(S);const auto Denied=Sensor->GetSensorStatus().LastGps;
    TestFalse(TEXT("Denial emits explicit no-fix"),Denied.bValidFix);TestEqual(TEXT("Denial retains last position"),Denied.LatitudeDeg,Fixed.LatitudeDeg);
    C.RealGps.Quality=ERealGpsQuality::Normal;A.Manager->ConfigureSensor(C.SensorId,C);S.TimeUs+=4000;A.Manager->SubmitPhysicsState(S);
    TestTrue(TEXT("Fix recovers after denial"),Sensor->GetSensorStatus().LastGps.bValidFix);
    A.Manager->EnableSensor(C.SensorId,false);const auto Count=Sensor->GetSensorStatus().SampleCount;S.TimeUs+=4000;A.Manager->SubmitPhysicsState(S);
    TestEqual(TEXT("Disable stops sampling"),Sensor->GetSensorStatus().SampleCount,Count);
    A.Manager->EnableSensor(C.SensorId,true);A.Manager->ResetSensor(C.SensorId);S.TimeUs+=4000;A.Manager->SubmitPhysicsState(S);
    TestEqual(TEXT("Reset then re-enable publishes new history"),Sensor->GetSensorStatus().SampleCount,int64(1));
    real_gps::core::Config Native;Native.seed=static_cast<uint32>(C.Seed)^FCrc::StrCrc32(*C.SensorId);
    real_gps::core::Receiver Fresh(Native);const auto ExpectedReset=Fresh.Sample(S.TimeUs*1.e-6,S.OriginLatitudeDeg,S.OriginLongitudeDeg,S.OriginAltitudeM,{});
    TestEqual(TEXT("Explicit reset uses edited seed and clears prior correlated history"),Sensor->GetSensorStatus().LastGps.LatitudeDeg,ExpectedReset.latitudeDeg);
    // File bytes are loaded at validation, so deleting it before the step is safe.
    const auto Temp=FPaths::ConvertRelativePathToFull(FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorProfiles/real-gps-temporary.yuma")));
    FString File;FFileHelper::LoadFileToString(File,*DataPath(TEXT("real-gps-synthetic.yuma")));FFileHelper::SaveStringToFile(File,*Temp);
    C.RealGps.AlmanacPath=Temp;TestTrue(TEXT("Valid almanac prepared"),A.Manager->ConfigureSensor(C.SensorId,C));IFileManager::Get().Delete(*Temp);
    S.TimeUs+=4000;A.Manager->SubmitPhysicsState(S);TestTrue(TEXT("Prepared snapshot survives file removal"),Sensor->GetSensorStatus().LastGps.bValidFix);
    TestTrue(TEXT("File profile can save reference"),A.Manager->SaveSensorConfiguration());TestFalse(TEXT("Missing profile resource rejects whole replacement"),A.Manager->LoadSensorConfiguration());
    TestEqual(TEXT("Rejected profile preserves active instance"),A.Manager->GetSensor(C.SensorId),Sensor);
    A.Manager->RemoveSensor(C.SensorId);S.TimeUs+=4000;A.Manager->SubmitPhysicsState(S);TestNull(TEXT("Receiver resources removed"),A.Manager->GetSensor(C.SensorId));
    IFileManager::Get().Delete(*A.Manager->GetProfilePath());return true;
}
#endif
