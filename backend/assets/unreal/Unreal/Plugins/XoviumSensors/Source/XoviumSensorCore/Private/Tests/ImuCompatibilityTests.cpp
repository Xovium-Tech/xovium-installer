#if WITH_DEV_AUTOMATION_TESTS
#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/JsonSerializer.h"
#include "ImuSensorComponent.h"
#include "SensorManagerComponent.h"
#include "SensorWorldSubsystem.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "HAL/FileManager.h"
#include "HAL/PlatformTime.h"

namespace
{
struct FImuWorld
{
    UWorld* World;
    FImuWorld()
    {
        const auto Init=UWorld::InitializationValues().AllowAudioPlayback(false).CreatePhysicsScene(false).CreateNavigation(false).CreateAISystem(false).ShouldSimulatePhysics(false).CreateFXSystem(false);
        World=UWorld::CreateWorld(EWorldType::Game,false,NAME_None,nullptr,true,ERHIFeatureLevel::Num,&Init);
    }
    USensorManagerComponent* Manager()
    {
        auto* A=World->SpawnActor<AActor>();auto* R=NewObject<USceneComponent>(A);A->SetRootComponent(R);R->RegisterComponent();
        auto* M=NewObject<USensorManagerComponent>(A);A->AddInstanceComponent(M);M->RegisterComponent();return M;
    }
    ~FImuWorld(){World->DestroyWorld(false);}
};
FVector Vector(const TSharedPtr<FJsonObject>& J,const TCHAR* Name)
{const auto& A=J->GetArrayField(Name);return FVector(A[0]->AsNumber(),A[1]->AsNumber(),A[2]->AsNumber());}
FQuat Quaternion(const TSharedPtr<FJsonObject>& J,const TCHAR* Name)
{const auto& A=J->GetArrayField(Name);return FQuat(A[0]->AsNumber(),A[1]->AsNumber(),A[2]->AsNumber(),A[3]->AsNumber());}
bool SameRotation(const FQuat& A,const FQuat& B){return FMath::Abs(A|B)>1-1.e-12;}
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumGazeboImu,"Xovium.Sensors.GazeboImuComparison",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumGazeboImu::RunTest(const FString&)
{
    FString Text;TSharedPtr<FJsonObject> F;
    if(!TestTrue(TEXT("Gazebo IMU fixture"),FFileHelper::LoadFileToString(Text,*FPaths::Combine(FPaths::ProjectPluginsDir(),TEXT("XoviumSensors/TestData/gazebo-imu-reference.json")))&&FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text),F)))return false;
    TestEqual(TEXT("Version pinned"),F->GetStringField(TEXT("gz_sensors_version")),FString(TEXT("10.1.1")));
    for(const auto& Row:F->GetArrayField(TEXT("scenarios")))
    {
        const auto R=Row->AsObject();FImuWorld W;auto* M=W.Manager();FSimSensorConfiguration C;C.SensorId=TEXT("imu-compare");C.bEnabled=false;
        C.ImuOrientationReference=static_cast<EImuOrientationReference>(R->GetIntegerField(TEXT("reference")));
        C.PositionFluM=Vector(R,TEXT("mount"));C.RotationFluRad=Vector(R,TEXT("mount_rpy"));C.ImuCustomReferenceRpyNedRad=Vector(R,TEXT("custom_rpy"));
        C.bImuOrientationEnabled=R->GetBoolField(TEXT("has_orientation"));
        const bool Covariance=R->GetIntegerField(TEXT("case"))==7;
        if(Covariance)
        {
            const FName Channels[]={TEXT("linear_acceleration.x"),TEXT("linear_acceleration.y"),TEXT("linear_acceleration.z"),TEXT("angular_velocity.x"),TEXT("angular_velocity.y"),TEXT("angular_velocity.z")};
            const double StdDev[]={.02,.03,.04,.001,.002,.003};
            for(int32 I=0;I<6;++I){FSensorNoiseConfiguration N;N.Type=ESensorNoiseType::Gaussian;N.StdDev=StdDev[I];C.NoiseModels.Add(Channels[I],N);}
        }
        M->AddSensor(UImuSensorComponent::StaticClass(),C);FSensorPhysicsState S;S.TimeUs=4000;S.BodyFrdToNed=XoviumSensors::RpyRotation(Vector(R,TEXT("initial_rpy")));M->SubmitPhysicsState(S);
        S.TimeUs+=4000;S.BodyFrdToNed=XoviumSensors::RpyRotation(Vector(R,TEXT("body_rpy")));S.CenterOfMassNedM=Vector(R,TEXT("com"));
        S.AccelerationNedMps2=Vector(R,TEXT("acceleration"));S.AngularVelocityNedRadps=Vector(R,TEXT("rates"));S.AngularAccelerationNedRadps2=Vector(R,TEXT("alpha"));
        M->EnableSensor(C.SensorId,true);M->SubmitPhysicsState(S);auto* Sensor=Cast<UImuSensorComponent>(M->GetSensor(C.SensorId));if(!TestNotNull(TEXT("IMU instance"),Sensor))return false;
        const auto Result=Sensor->GetSensorStatus().LastMeasurement;
        TestEqual(TEXT("Actual physics timestamp"),Result.TimeUs,S.TimeUs);
        TestEqual(TEXT("Orientation availability matches Gazebo message"),Result.bHasOrientation,C.bImuOrientationEnabled);
        TestTrue(TEXT("Gazebo reference frame"),SameRotation(Sensor->GetOrientationReferenceToNed(),Quaternion(R,TEXT("orientation_reference"))));
        if(Result.bHasOrientation)TestTrue(TEXT("Gazebo sensor orientation"),SameRotation(Result.OrientationFrdToReference,Quaternion(R,TEXT("orientation"))));
        if(!Covariance)
        {
            TestTrue(TEXT("Gazebo specific force with gravity and lever arm, <1e-9 m/s2"),Result.SpecificForceFrdMps2.Equals(Vector(R,TEXT("specific_force")),1.e-9));
            TestTrue(TEXT("Gazebo mounted angular velocity, <1e-9 rad/s"),Result.AngularVelocityFrdRadps.Equals(Vector(R,TEXT("angular_velocity")),1.e-9));
        }
        // Gazebo serializes float covariance; Unreal keeps double SI precision.
        TestTrue(TEXT("Gazebo acceleration variance (float wire precision)"),Result.AccelerationVariance.Equals(Vector(R,TEXT("accel_variance")),1.e-9));
        TestTrue(TEXT("Gazebo gyro variance (float wire precision)"),Result.AngularVelocityVariance.Equals(Vector(R,TEXT("gyro_variance")),1.e-11));
    }
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumImuReferenceLifecycle,"Xovium.Sensors.ImuReferenceLifecycle",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumImuReferenceLifecycle::RunTest(const FString&)
{
    FImuWorld W;auto* M=W.Manager();M->SetProfileIdentity(TEXT("imu-reference-test"),0);FSimSensorConfiguration C;C.SensorId=TEXT("imu");C.bEnabled=false;C.ImuOrientationReference=EImuOrientationReference::Initial;
    M->AddSensor(UImuSensorComponent::StaticClass(),C);FSensorPhysicsState S;S.TimeUs=4000;S.BodyFrdToNed=XoviumSensors::RpyRotation(FVector(.2,.3,.4));M->SubmitPhysicsState(S);
    auto* Sensor=Cast<UImuSensorComponent>(M->GetSensor(C.SensorId));const auto Initial=S.BodyFrdToNed;
    S.BodyFrdToNed=XoviumSensors::RpyRotation(FVector(.4,.5,.6));M->EnableSensor(C.SensorId,true);S.TimeUs+=4000;M->SubmitPhysicsState(S);
    TestTrue(TEXT("Disabled sensor captures reference at creation"),SameRotation(Sensor->GetSensorStatus().LastMeasurement.OrientationFrdToReference,Initial.Inverse()*S.BodyFrdToNed));
    C=Sensor->Configuration;C.RotationFluRad=FVector(.2,-.1,.3);M->ConfigureSensor(C.SensorId,C);S.TimeUs+=4000;M->SubmitPhysicsState(S);
    TestTrue(TEXT("Mount changes retain reference"),SameRotation(Sensor->GetOrientationReferenceToNed(),Initial));
    M->ResetSensor(C.SensorId);S.TimeUs+=4000;M->SubmitPhysicsState(S);TestTrue(TEXT("Reset recaptures mounted orientation"),SameRotation(Sensor->GetSensorStatus().LastMeasurement.OrientationFrdToReference,FQuat::Identity));
    C.ImuOrientationReference=EImuOrientationReference::Custom;C.ImuCustomReferenceRpyNedRad=FVector(.5,.6,.7);C.bImuOrientationEnabled=false;
    TestTrue(TEXT("Orientation disable accepted"),M->ConfigureSensor(C.SensorId,C));S.TimeUs+=4000;M->SubmitPhysicsState(S);TestFalse(TEXT("Disabled orientation not reported as valid"),Sensor->GetSensorStatus().LastMeasurement.bHasOrientation);
    TestTrue(TEXT("Full orientation profile saved"),M->SaveSensorConfiguration());TestTrue(TEXT("Full orientation profile loaded"),M->LoadSensorConfiguration());S.TimeUs+=4000;M->SubmitPhysicsState(S);
    Sensor=Cast<UImuSensorComponent>(M->GetSensor(C.SensorId));TestTrue(TEXT("Custom reference profile roundtrip"),Sensor->Configuration.ImuCustomReferenceRpyNedRad.Equals(C.ImuCustomReferenceRpyNedRad));
    C.bImuOrientationEnabled=true;M->ConfigureSensor(C.SensorId,C);S.TimeUs+=4000;M->SubmitPhysicsState(S);
    TestTrue(TEXT("Runtime custom reference applies"),SameRotation(Sensor->GetSensorStatus().LastMeasurement.OrientationFrdToReference,XoviumSensors::RpyRotation(C.ImuCustomReferenceRpyNedRad).Inverse()*XoviumSensors::MountAttitude(S,C)));
    C.ImuOrientationReference=static_cast<EImuOrientationReference>(255);TestFalse(TEXT("Unknown orientation rejected"),M->ConfigureSensor(C.SensorId,C));TestFalse(TEXT("Rejected orientation is atomic"),M->HasPendingChanges());
    IFileManager::Get().Delete(*M->GetProfilePath());return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumHighRateSensors,"Xovium.Sensors.HighFrequencyScheduling",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumHighRateSensors::RunTest(const FString&)
{
    FImuWorld W;auto* Default=W.Manager();FSimSensorConfiguration C;C.SensorId=TEXT("imu");C.UpdateRateHz=500;
    TestTrue(TEXT("Default 250 Hz provider rejects oversampling"),Default->AddSensor(UImuSensorComponent::StaticClass(),C).IsEmpty());
    for(const int32 PhysicsHz:{500,1000})
    {
        auto* A=W.Manager();auto* B=W.Manager();TestTrue(TEXT("Declare actual physics cadence"),A->SetPhysicsRateHz(PhysicsHz));B->SetPhysicsRateHz(PhysicsHz);
        for(const double Rate:{30.,100.,250.,500.,1000.})
        {
            if(Rate>PhysicsHz)continue;C.SensorId=FString::Printf(TEXT("imu-%g"),Rate);C.UpdateRateHz=Rate;C.AccelNoiseStdDev=.02;C.GyroNoiseStdDev=.001;
            A->AddSensor(UImuSensorComponent::StaticClass(),C);B->AddSensor(UImuSensorComponent::StaticClass(),C);
        }
        const int64 Step=1000000/PhysicsHz;
        for(int64 T=Step;T<=1000000;T+=Step)
        {
            FSensorPhysicsState S;S.TimeUs=T;S.AccelerationNedMps2=FVector(T*1.e-6,-2,3);A->SubmitPhysicsState(S);B->SubmitPhysicsState(S);
            for(auto* Sensor:A->GetAllSensors())
            {
                const auto L=Sensor->GetSensorStatus().LastMeasurement;const auto R=B->GetSensor(Sensor->Configuration.SensorId)->GetSensorStatus().LastMeasurement;
                TestEqual(TEXT("Identical fresh history timestamps"),L.TimeUs,R.TimeUs);TestTrue(TEXT("High-rate seeded outputs reproduce"),L.SpecificForceFrdMps2==R.SpecificForceFrdMps2);
            }
        }
        for(auto* Sensor:A->GetAllSensors())TestEqual(TEXT("Requested rate from fresh boundaries"),Sensor->GetSensorStatus().SampleCount,int64(Sensor->Configuration.UpdateRateHz));
        const auto Id=FString::Printf(TEXT("imu-%d"),PhysicsHz);auto* Sensor=A->GetSensor(Id);const auto Count=Sensor->GetSensorStatus().SampleCount;
        FSensorPhysicsState S;S.TimeUs=1000000;A->SubmitPhysicsState(S);TestEqual(TEXT("Pause/repeat adds no synthetic sample"),Sensor->GetSensorStatus().SampleCount,Count);
        TestFalse(TEXT("Cannot silently change active provider cadence"),A->SetPhysicsRateHz(250));
        C=Sensor->Configuration;C.UpdateRateHz=100;TestTrue(TEXT("Runtime rate change"),A->ConfigureSensor(Id,C));S.TimeUs+=Step;A->SubmitPhysicsState(S);
        TestEqual(TEXT("Resume samples current boundary"),Sensor->GetSensorStatus().LastMeasurement.TimeUs,S.TimeUs);TestEqual(TEXT("Exactly one resumed sample"),Sensor->GetSensorStatus().SampleCount,Count+1);
        C.UpdateRateHz=PhysicsHz+1;TestFalse(TEXT("Provider ceiling enforced on change"),A->ConfigureSensor(Id,C));
    }
    return true;
}
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FXoviumImuBatchBenchmark,"Xovium.Sensors.ImuBatchBenchmark",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FXoviumImuBatchBenchmark::RunTest(const FString&)
{
    FImuWorld W;TArray<USensorManagerComponent*> Vehicles;constexpr int32 VehicleCount=4,SensorsPerVehicle=8,Steps=5000;
    for(int32 V=0;V<VehicleCount;++V)
    {
        auto* M=W.Manager();M->SetPhysicsRateHz(1000);Vehicles.Add(M);
        for(int32 I=0;I<SensorsPerVehicle;++I)
        {
            FSimSensorConfiguration C;C.SensorId=FString::Printf(TEXT("shared-model-imu-%d"),I);C.UpdateRateHz=1000;C.AccelNoiseStdDev=.02;C.GyroNoiseStdDev=.001;
            C.PositionFluM=FVector(.1*I,.05*I,-.02*I);M->AddSensor(UImuSensorComponent::StaticClass(),C);
        }
    }
    int64 Received=0;TSet<FGuid> Routes;auto* Bus=W.World->GetSubsystem<USensorWorldSubsystem>();
    const auto Handle=Bus->OnNativeImuMeasurement.AddLambda([&](const FImuMeasurement& M){++Received;Routes.Add(M.VehicleId);});
    FSensorPhysicsState S;S.AccelerationNedMps2=FVector(1,2,3);S.AngularVelocityNedRadps=FVector(.2,.3,.4);S.AngularAccelerationNedRadps2=FVector(.1,.2,.3);
    const double Start=FPlatformTime::Seconds();
    for(int32 I=1;I<=Steps;++I){S.TimeUs=I*1000;for(auto* M:Vehicles)M->SubmitPhysicsState(S);}
    const double Elapsed=FPlatformTime::Seconds()-Start;Bus->OnNativeImuMeasurement.Remove(Handle);
    TestEqual(TEXT("Every fresh sample delivered"),Received,int64(VehicleCount*SensorsPerVehicle*Steps));TestEqual(TEXT("Four separate vehicle routes with common model IDs"),Routes.Num(),VehicleCount);
    for(auto* M:Vehicles)for(auto* Sensor:M->GetAllSensors())TestEqual(TEXT("Every batched sensor retains exact rate"),Sensor->GetSensorStatus().SampleCount,int64(Steps));
    auto Result=MakeShared<FJsonObject>();Result->SetNumberField(TEXT("vehicles"),VehicleCount);Result->SetNumberField(TEXT("sensors_per_vehicle"),SensorsPerVehicle);Result->SetNumberField(TEXT("rate_hz"),1000);Result->SetNumberField(TEXT("samples"),Received);Result->SetNumberField(TEXT("elapsed_seconds"),Elapsed);Result->SetNumberField(TEXT("microseconds_per_sample"),Elapsed*1.e6/Received);Result->SetStringField(TEXT("scope"),TEXT("Native IMU math, independent Gaussian noise, manager scheduling and typed subscription; prescribed physics states, excludes Chaos/rendering."));
    FString Json;FJsonSerializer::Serialize(Result,TJsonWriterFactory<>::Create(&Json));const auto Dir=FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("SensorBenchmarks"));IFileManager::Get().MakeDirectory(*Dir,true);
    TestTrue(TEXT("Benchmark artifact saved"),FFileHelper::SaveStringToFile(Json,*FPaths::Combine(Dir,TEXT("imu-batch.json"))));
    AddInfo(FString::Printf(TEXT("IMU batch: %lld samples, %.6f s, %.3f us/sample (4 vehicles, 8 IMUs each, 1000 Hz)"),static_cast<long long>(Received),Elapsed,Elapsed*1.e6/Received));
    return true;
}
#endif
