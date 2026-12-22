#include "PX4SensorRouterComponent.h"
#include "SensorManagerComponent.h"
#include "SensorWorldSubsystem.h"
#include "SensorJson.h"
#include "SimSensorComponent.h"
#include "JsonObjectConverter.h"
#include "Serialization/JsonSerializer.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "HAL/FileManager.h"
#include <common/mavlink.h>
#include <cmath>

namespace
{
using Input=ue_px4::SensorInput;
struct FCachedRouteSample
{
    TWeakObjectPtr<USimSensorComponent> Sensor;
    ESimSensorKind Kind=ESimSensorKind::Imu;
    int64 TimeUs=0,SampleCount=0;
    int32 DistanceRayIndex=-1;
    ue_px4::ManagedSensorFrame Data;
    FString Error;
};
struct FRouteDescriptor {const TCHAR* Name;FString FPX4SensorRoutingConfiguration::*Id;ESimSensorKind Kind;};
const FRouteDescriptor Routes[]={
    {TEXT("IMU"),&FPX4SensorRoutingConfiguration::ImuId,ESimSensorKind::Imu},
    {TEXT("GNSS"),&FPX4SensorRoutingConfiguration::GpsId,ESimSensorKind::Gps},
    {TEXT("Magnetometer"),&FPX4SensorRoutingConfiguration::MagnetometerId,ESimSensorKind::Magnetometer},
    {TEXT("Barometer"),&FPX4SensorRoutingConfiguration::BarometerId,ESimSensorKind::Barometer},
    {TEXT("Airspeed"),&FPX4SensorRoutingConfiguration::AirspeedId,ESimSensorKind::Airspeed},
    {TEXT("Distance"),&FPX4SensorRoutingConfiguration::DistanceId,ESimSensorKind::Lidar},
    {TEXT("OpticalFlow"),&FPX4SensorRoutingConfiguration::OpticalFlowId,ESimSensorKind::OpticalFlow}};
constexpr int32 RouteCount=UE_ARRAY_COUNT(Routes);
bool ReadProfile(const FString& Path,FString& Text,FString& Error)
{
    const int64 Size=IFileManager::Get().FileSize(*Path);
    if(Size<0||Size>65536||!FFileHelper::LoadFileToString(Text,*Path))
    {Error=TEXT("Cannot read PX4 routing profile (maximum 64 KiB): ")+Path;return false;}
    return true;
}
bool KindMatches(ESimSensorKind A,ESimSensorKind B){return A==B||(B==ESimSensorKind::Lidar&&(A==ESimSensorKind::GpuLidar||A==ESimSensorKind::RayLidar));}
ue_px4::Vec3 Native(const FVector& V){return {V.X,V.Y,V.Z};}
FQuat Mount(const FSimSensorConfiguration& C){return XoviumSensors::FluRotationToFrd(XoviumSensors::RpyRotation(C.RotationFluRad));}
bool DownwardFlow(const FQuat& Q){return !Q.ContainsNaN()&&Q.IsNormalized()&&Q.RotateVector(FVector::XAxisVector).Equals(FVector::ZAxisVector,1.e-6);}
void SelectMode(int32 Channel,Input Mode,ue_px4::ManagedSensorFrame& F)
{switch(Channel){case 0:F.imu=Mode;break;case 1:F.gps=Mode;break;case 2:F.magnetometer=Mode;break;case 3:F.barometer=Mode;break;case 4:F.airspeed=Mode;break;case 5:F.has_distance=false;break;case 6:F.has_optical_flow=false;break;}}
}
struct FPX4RoutingState
{
    TMap<FString,FCachedRouteSample> Samples;
    FPX4SensorRoutingConfiguration Pending;
    bool bPending=false,bTrace=false;
    int64 BoundaryUs=-1;
    int64 UsedTime[RouteCount];
    TWeakObjectPtr<USimSensorComponent> UsedSensor[RouteCount];
    FPX4RoutingState(){for(auto& Time:UsedTime)Time=-1;}
};
namespace
{
FCachedRouteSample* Capture(FPX4RoutingState& R,USensorManagerComponent* Manager,const FGuid& Vehicle,const FString& Id,int64 Time,ESimSensorKind Kind)
{
    if(!IsValid(Manager)||Vehicle!=Manager->VehicleId)return nullptr;
    auto* Sensor=Manager->GetSensor(Id);if(!Manager->CanPublish(Sensor)||!Sensor->Configuration.bEnabled||!KindMatches(Sensor->Configuration.Kind,Kind))return nullptr;
    auto& S=R.Samples.FindOrAdd(Id);S=FCachedRouteSample();S.Sensor=Sensor;S.Kind=Sensor->Configuration.Kind;S.TimeUs=Time;S.SampleCount=Sensor->GetNativeSensorStatus().SampleCount;return &S;
}
}
bool FPX4SensorRoutingConfiguration::Validate(FString& Error) const
{
    Error.Reset();
    for(const auto& R:Routes)if((this->*R.Id).Len()>256){Error=TEXT("PX4 routing IDs allow at most 256 characters.");return false;}
    if(DistanceRayIndex< -1||DistanceRayIndex>=16384||DistanceDeviceId<0||DistanceDeviceId>255||MaxAgePeriods<1||MaxAgePeriods>100||!FMath::IsFinite(MaxDelaySeconds)||MaxDelaySeconds<0||MaxDelaySeconds>10
        ||static_cast<uint8>(Unavailable)>static_cast<uint8>(EPX4UnavailableSensor::Suppress))Error=TEXT("Invalid PX4 routing limits: ray -1..16383, device 0..255, age 1..100 periods and delay 0..10 seconds.");
    return Error.IsEmpty();
}
UPX4SensorRouterComponent::UPX4SensorRouterComponent():Runtime(MakeShared<FPX4RoutingState>()){PrimaryComponentTick.bCanEverTick=false;}
UPX4SensorRouterComponent::~UPX4SensorRouterComponent()=default;
bool UPX4SensorRouterComponent::InitializeRouting(USensorManagerComponent* M)
{
    if(!IsValid(M)||M->GetOwner()!=GetOwner()||M->GetWorld()!=GetWorld()){LastError=TEXT("PX4 routing requires the same vehicle's sensor manager.");return false;}
    Unbind();Runtime->bTrace=FParse::Param(FCommandLine::Get(),TEXT("XoviumPx4RoutingTrace"));Manager=M;Bus=GetWorld()->GetSubsystem<USensorWorldSubsystem>();if(!Bus){LastError=TEXT("Sensor bus unavailable.");return false;}
    Bus->OnNativeImuMeasurement.AddUObject(this,&UPX4SensorRouterComponent::CaptureImu);
    Bus->OnNativeGpsMeasurement.AddUObject(this,&UPX4SensorRouterComponent::CaptureGps);
    Bus->OnNativeMagnetometerMeasurement.AddUObject(this,&UPX4SensorRouterComponent::CaptureMagnetometer);
    Bus->OnNativeBarometerMeasurement.AddUObject(this,&UPX4SensorRouterComponent::CaptureBarometer);
    Bus->OnNativeAirspeedMeasurement.AddUObject(this,&UPX4SensorRouterComponent::CaptureAirspeed);
    Bus->OnNativeLidarMeasurement.AddUObject(this,&UPX4SensorRouterComponent::CaptureDistance);
    Bus->OnNativeOpticalFlowMeasurement.AddUObject(this,&UPX4SensorRouterComponent::CaptureOpticalFlow);
    LastError.Reset();return true;
}
void UPX4SensorRouterComponent::Unbind()
{
    if(IsValid(Bus)){Bus->OnNativeImuMeasurement.RemoveAll(this);Bus->OnNativeGpsMeasurement.RemoveAll(this);Bus->OnNativeMagnetometerMeasurement.RemoveAll(this);Bus->OnNativeBarometerMeasurement.RemoveAll(this);Bus->OnNativeAirspeedMeasurement.RemoveAll(this);Bus->OnNativeLidarMeasurement.RemoveAll(this);Bus->OnNativeOpticalFlowMeasurement.RemoveAll(this);}
    Bus=nullptr;Manager=nullptr;Runtime=MakeShared<FPX4RoutingState>();RouteStatus.Reset();LastSentBoundaryUs=0;
}
void UPX4SensorRouterComponent::EndPlay(const EEndPlayReason::Type Reason){Unbind();Super::EndPlay(Reason);}
void UPX4SensorRouterComponent::OnComponentDestroyed(bool Hierarchy){Unbind();Super::OnComponentDestroyed(Hierarchy);}
bool UPX4SensorRouterComponent::ValidateBindings(const FPX4SensorRoutingConfiguration& C,FString& Error) const
{
    if(!C.Validate(Error))return false;
    if(!IsValid(Manager)){Error=TEXT("PX4 router has no vehicle manager.");return false;}
    if(!C.bEnabled)return true;
    for(const auto& R:Routes)
    {
        const auto& Id=C.*R.Id;if(Id.IsEmpty())continue;auto* S=Manager->GetSensor(Id);
        if(!S||!Manager->CanPublish(S)||!KindMatches(S->Configuration.Kind,R.Kind)){Error=FString::Printf(TEXT("%s requires an existing matching sensor on this vehicle: %s"),R.Name,*Id);return false;}
        if(R.Kind==ESimSensorKind::Lidar)
        {
            const auto& L=S->Configuration;
            if(L.MinRangeM<.01||L.MaxRangeM>655.34||FMath::RoundToInt(L.MaxRangeM*100)<=FMath::RoundToInt(L.MinRangeM*100)||C.DistanceRayIndex>=L.HorizontalSamples*L.VerticalSamples)
            {Error=TEXT("PX4 distance routing requires a valid scan cell and a range representable in centimetres (0.01..655.34 m).");return false;}
        }
        if(R.Kind==ESimSensorKind::OpticalFlow&&!DownwardFlow(Mount(S->Configuration)))
        {Error=TEXT("PX4 optical flow requires the camera boresight along body +Z (down). Set a downward mount; arbitrary tilted flow remains available on the simulation bus.");return false;}
    }
    return true;
}
bool UPX4SensorRouterComponent::ConfigureRouting(const FPX4SensorRoutingConfiguration& C)
{
    if(!ValidateBindings(C,LastError))return false;Runtime->Pending=C;Runtime->bPending=true;return true;
}
bool UPX4SensorRouterComponent::ParseJson(const FString& Text,FPX4SensorRoutingConfiguration& Out,FString& Error) const
{
    TSharedPtr<FJsonObject> J,Canonical;
    if(Text.Len()>65536||!XoviumSensors::ParseUniqueJsonObject(Text,J)||!XoviumSensors::CanonicalSensorStructJson(J,FPX4SensorRoutingConfiguration::StaticStruct(),Canonical)||!FJsonObjectConverter::JsonObjectToUStruct(Canonical.ToSharedRef(),&Out,0,0))
    {Error=TEXT("Invalid PX4 routing JSON: check property names, types and duplicate keys.");return false;}
    return Out.Validate(Error);
}
bool UPX4SensorRouterComponent::ConfigureRoutingJson(const FString& Text)
{auto C=Runtime->bPending?Runtime->Pending:Configuration;return ParseJson(Text,C,LastError)&&ConfigureRouting(C);}
FString UPX4SensorRouterComponent::GetRoutingJson() const
{FString Text;const auto& C=Runtime->bPending?Runtime->Pending:Configuration;FJsonObjectConverter::UStructToJsonObjectString(C,Text);return Text;}
FString UPX4SensorRouterComponent::GetRoutingProfilePath() const
{return Manager?FPaths::Combine(FPaths::ProjectSavedDir(),TEXT("PX4SensorRoutes"),FPaths::GetCleanFilename(Manager->GetProfilePath())):FString();}
bool UPX4SensorRouterComponent::SaveRoutingProfile()
{
    const auto& C=Runtime->bPending?Runtime->Pending:Configuration;if(!ValidateBindings(C,LastError))return false;
    const FString Path=GetRoutingProfilePath(),Temp=Path+TEXT(".")+FGuid::NewGuid().ToString(EGuidFormats::Digits)+TEXT(".tmp");
    if(!IFileManager::Get().MakeDirectory(*FPaths::GetPath(Path),true)||!FFileHelper::SaveStringToFile(GetRoutingJson(),*Temp,FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM)||!IFileManager::Get().Move(*Path,*Temp,true,true))
    {IFileManager::Get().Delete(*Temp);LastError=TEXT("Cannot save PX4 routing profile: ")+Path;return false;}
    LastError.Reset();return true;
}
bool UPX4SensorRouterComponent::LoadRoutingProfile()
{FString Text;if(!ReadProfile(GetRoutingProfilePath(),Text,LastError))return false;FPX4SensorRoutingConfiguration C;return ParseJson(Text,C,LastError)&&ConfigureRouting(C);}
bool UPX4SensorRouterComponent::QueueStartupProfile(const FString& Path)
{
    FString Text;FPX4SensorRoutingConfiguration C;
    if(!ReadProfile(Path,Text,LastError))return false;
    if(!ParseJson(Text,C,LastError))return false;Runtime->Pending=C;Runtime->bPending=true;return true;
}
void UPX4SensorRouterComponent::CaptureImu(const FImuMeasurement& M)
{
    if(auto* S=Capture(*Runtime,Manager,M.VehicleId,M.SensorId,M.TimeUs,ESimSensorKind::Imu))
    {const auto Q=Mount(S->Sensor->Configuration);S->Data.imu=Input::Measurement;S->Data.specific_force_body_mps2=Native(Q.RotateVector(M.SpecificForceFrdMps2));S->Data.angular_velocity_body_radps=Native(Q.RotateVector(M.AngularVelocityFrdRadps));if(!ue_px4::valid_imu(S->Data.specific_force_body_mps2,S->Data.angular_velocity_body_radps))S->Error=TEXT("IMU exceeds the PX4 primary FIFO's 16 g / 2000 degree/s conversion range.");}
}
void UPX4SensorRouterComponent::CaptureGps(const FGpsMeasurement& M)
{
    if(auto* S=Capture(*Runtime,Manager,M.VehicleId,M.SensorId,M.TimeUs,ESimSensorKind::Gps))
    {
        auto& G=S->Data.gps_sample;G.time_us=M.TimeUs;G.latitude_deg=M.LatitudeDeg;G.longitude_deg=M.LongitudeDeg;G.altitude_m=M.AltitudeM;G.velocity_ned_mps=Native(M.VelocityNedMps);
        if(M.FixType<0||M.FixType>8||M.SatellitesUsed<0||M.SatellitesUsed>255){S->Error=TEXT("GNSS fix/satellite metadata is outside MAVLink limits.");return;}
        G.fix_type=M.bValidFix?uint8(M.FixType):uint8(FMath::Min(M.FixType,1));G.satellites=M.bReceiverModel?uint8(M.SatellitesUsed):255;
        const auto& C=S->Sensor->Configuration;
        auto Sigma=[&](FName Name){const auto* N=C.NoiseModels.Find(Name);return N?(N->Type==ESensorNoiseType::None?0:N->StdDev):C.PositionNoiseM;};
        double HorizontalSigma=Sigma(TEXT("position.horizontal"))*FMath::Sqrt(2.);
        if(!M.bReceiverModel&&C.NoiseModels.Contains(TEXT("position.horizontal")))
        {
            // Gazebo's horizontal NavSat noise channel is applied to degrees.
            // Convert its two independent axis variances to horizontal RMS metres.
            constexpr double A=6378137.,E2=6.6943799901413165e-3;
            const double Lat=FMath::DegreesToRadians(M.LatitudeDeg),D=1-E2*FMath::Square(FMath::Sin(Lat));
            const double N=A/FMath::Sqrt(D),Meridian=A*(1-E2)/FMath::Pow(D,1.5);
            HorizontalSigma=FMath::DegreesToRadians(Sigma(TEXT("position.horizontal")))*FMath::Sqrt(FMath::Square(Meridian)+FMath::Square(N*FMath::Cos(Lat)));
        }
        G.horizontal_accuracy_m=M.bReceiverModel?M.HorizontalAccuracyM:HorizontalSigma;G.vertical_accuracy_m=M.bReceiverModel?M.VerticalAccuracyM:Sigma(TEXT("position.vertical"));
        S->Data.gps=Input::Measurement;if(!ue_px4::valid_gps(G,M.TimeUs))S->Error=TEXT("GNSS values cannot be represented by MAVLink HIL_GPS.");
    }
}
void UPX4SensorRouterComponent::CaptureMagnetometer(const FMagnetometerMeasurement& M)
{if(auto* S=Capture(*Runtime,Manager,M.VehicleId,M.SensorId,M.TimeUs,ESimSensorKind::Magnetometer)){S->Data.magnetometer=Input::Measurement;S->Data.magnetic_field_body_tesla=Native(Mount(S->Sensor->Configuration).RotateVector(M.FieldFrdTesla));if(!ue_px4::transport_vector(S->Data.magnetic_field_body_tesla*10000))S->Error=TEXT("Magnetic measurement is outside transport limits.");}}
void UPX4SensorRouterComponent::CaptureBarometer(const FBarometerMeasurement& M)
{if(auto* S=Capture(*Runtime,Manager,M.VehicleId,M.SensorId,M.TimeUs,ESimSensorKind::Barometer)){auto& F=S->Data;F.barometer=Input::Measurement;F.pressure_pa=M.PressurePa;F.temperature_k=M.TemperatureK;F.pressure_altitude_m=M.PressureAltitudeM;if(!M.bValid||!ue_px4::valid(F,M.TimeUs))S->Error=TEXT("Invalid barometer transport measurement.");}}
void UPX4SensorRouterComponent::CaptureAirspeed(const FAirspeedMeasurement& M)
{if(auto* S=Capture(*Runtime,Manager,M.VehicleId,M.SensorId,M.TimeUs,ESimSensorKind::Airspeed)){S->Data.airspeed=Input::Measurement;S->Data.differential_pressure_pa=M.DifferentialPressurePa;if(!M.bValid||!ue_px4::valid(S->Data,M.TimeUs))S->Error=TEXT("Invalid airspeed differential pressure.");}}
void UPX4SensorRouterComponent::CaptureDistance(const FLidarMeasurement& M)
{
    auto* S=Capture(*Runtime,Manager,M.VehicleId,M.SensorId,M.TimeUs,ESimSensorKind::Lidar);if(!S)return;
    const auto& C=S->Sensor->Configuration;S->DistanceRayIndex=Configuration.DistanceRayIndex;
    const int32 Index=S->DistanceRayIndex<0?((M.VerticalSamples-1)/2)*M.HorizontalSamples+(M.HorizontalSamples-1)/2:S->DistanceRayIndex;
    if(!M.bHasScanMetadata||!M.RangesM.IsValidIndex(Index)||M.HorizontalSamples<1){S->Error=TEXT("PX4 distance requires scan metadata and an available selected cell.");return;}
    auto& D=S->Data.distance;D.time_us=M.TimeUs;D.min_m=M.MinRangeM;D.max_m=M.MaxRangeM;D.distance_m=M.RangesM[Index];
    const auto* Noise=C.NoiseModels.Find(TEXT("range"));const double Sigma=Noise?(Noise->Type==ESensorNoiseType::None?0:Noise->StdDev):C.NoiseStdDev;D.variance_m2=Sigma*Sigma;
    D.horizontal_fov=M.HorizontalStepRad;D.vertical_fov=M.VerticalStepRad;
    const double Yaw=M.HorizontalMinRad+(Index%M.HorizontalSamples)*M.HorizontalStepRad,Pitch=M.VerticalMinRad+(Index/M.HorizontalSamples)*M.VerticalStepRad;
    const auto Q=(Mount(C)*XoviumSensors::FluRotationToFrd(XoviumSensors::RpyRotation(FVector(0,-Pitch,Yaw)))).GetNormalized();D.sensor_to_body={Q.W,Q.X,Q.Y,Q.Z};
    const auto Direction=Q.RotateVector(FVector::ForwardVector);D.orientation=MAV_SENSOR_ROTATION_CUSTOM;
    const FVector Axes[]={FVector(1,0,0),FVector(-1,0,0),FVector(0,1,0),FVector(0,-1,0),FVector(0,0,1),FVector(0,0,-1)};
    const uint8 Codes[]={MAV_SENSOR_ROTATION_NONE,MAV_SENSOR_ROTATION_PITCH_180,MAV_SENSOR_ROTATION_YAW_90,MAV_SENSOR_ROTATION_YAW_270,MAV_SENSOR_ROTATION_PITCH_270,MAV_SENSOR_ROTATION_PITCH_90};
    for(int32 I=0;I<6;++I)if(Direction.Equals(Axes[I],1.e-6))D.orientation=Codes[I];
    D.quality=FMath::IsFinite(D.distance_m)?100:1;S->Data.has_distance=true;if(!ue_px4::valid_distance(D,M.TimeUs))S->Error=TEXT("Distance sample exceeds centimetre limits or has invalid calibration.");
}
void UPX4SensorRouterComponent::CaptureOpticalFlow(const FOpticalFlowMeasurement& M)
{
    auto* S=Capture(*Runtime,Manager,M.VehicleId,M.SensorId,M.TimeUs,ESimSensorKind::OpticalFlow);if(!S)return;
    if(!M.Validate()||M.TimeUs-M.IntegrationStartTimeUs>MAX_uint32)
    {S->Error=TEXT("Invalid optical-flow measurement or integration interval outside MAVLink uint32 microseconds.");return;}
    const auto Q=M.Capture.SensorFrdToBody;
    if(!DownwardFlow(Q)){S->Error=TEXT("PX4 optical-flow capture must look down along body +Z.");return;}
    // Camera FRD: forward +X, image right +Y, image down +Z. A RH
    // sensor rotation induces image motion (-omega_Z,+omega_Y), so
    // (0, image_Y, -image_X) is the observable angular-flow vector.
    const auto Flow=Q.RotateVector(FVector(0,M.AngularFlowImageRad.Y,-M.AngularFlowImageRad.X));
    auto& F=S->Data.optical_flow;F.time_us=M.TimeUs;F.integration_time_us=uint32(M.TimeUs-M.IntegrationStartTimeUs);
    F.integrated_x_rad=Flow.X;F.integrated_y_rad=Flow.Y;F.has_gyro=M.bGyroAvailable;
    F.integrated_gyro_body_rad=Native(Q.RotateVector(M.IntegratedGyroSensorFrdRad));F.quality=uint8(M.Quality);
    S->Data.has_optical_flow=true;if(!ue_px4::valid_optical_flow(F,M.TimeUs))S->Error=TEXT("Optical-flow values exceed MAVLink float limits.");
}
bool UPX4SensorRouterComponent::BuildFrame(int64 Boundary,ue_px4::ManagedSensorFrame& Out)
{
    if(!Manager||Boundary<=Runtime->BoundaryUs||Boundary!=Manager->GetLastPhysicsTimeUs()){LastError=TEXT("Routing needs one fresh completed physics boundary.");return false;}
    Runtime->BoundaryUs=Boundary;
    if(Runtime->bPending)
    {
        if(ValidateBindings(Runtime->Pending,LastError))
        {for(int32 I=0;I<RouteCount;++I)if(Configuration.*Routes[I].Id!=Runtime->Pending.*Routes[I].Id){Runtime->UsedTime[I]=-1;Runtime->UsedSensor[I].Reset();}Configuration=Runtime->Pending;}
        Runtime->bPending=false;
    }
    for(auto I=Runtime->Samples.CreateIterator();I;++I)if(!I.Value().Sensor.IsValid()||Manager->GetSensor(I.Key())!=I.Value().Sensor.Get()||!Manager->CanPublish(I.Value().Sensor.Get()))I.RemoveCurrent();
    ue_px4::ManagedSensorFrame Frame;RouteStatus.SetNum(RouteCount);
    for(int32 I=0;I<RouteCount;++I)
    {
        const auto Count=RouteStatus[I].SentSamples;auto& Status=RouteStatus[I];Status=FPX4SensorRouteStatus();Status.SentSamples=Count;Status.Channel=Routes[I].Name;Status.SensorId=Configuration.*Routes[I].Id;
        if(!Configuration.bEnabled||Status.SensorId.IsEmpty()){Status.Diagnostic=I>=5?TEXT("No managed source selected; this channel has no bridge default."):TEXT("Existing bridge flight sensor.");continue;}
        auto* Sensor=Manager->GetSensor(Status.SensorId);auto* Sample=Runtime->Samples.Find(Status.SensorId);FString Unavailable;
        if(!Sensor||!Manager->CanPublish(Sensor)||!KindMatches(Sensor->Configuration.Kind,Routes[I].Kind))Unavailable=TEXT("Selected sensor is absent or has the wrong kind.");
        else if(!Sensor->Configuration.bEnabled)Unavailable=TEXT("Selected sensor is disabled.");
        else if(I==6&&!DownwardFlow(Mount(Sensor->Configuration)))Unavailable=TEXT("PX4 optical flow requires a downward camera mount.");
        else if(!Sample||Sample->Sensor.Get()!=Sensor||Sensor->GetNativeSensorStatus().SampleCount==0)Unavailable=TEXT("Waiting for the selected sensor's first publication.");
        else
        {
            Status.SampleTimeUs=Sample->TimeUs;Status.AgeSeconds=(Boundary-Sample->TimeUs)/1.e6;
            if(!Sample->Error.IsEmpty())Unavailable=Sample->Error;
            else if(Sample->TimeUs<=0||Sample->TimeUs>Boundary||Status.AgeSeconds>Configuration.MaxAgePeriods/(I==6?Sensor->Configuration.OpticalFlow.OutputRateHz:Sensor->Configuration.UpdateRateHz)+Configuration.MaxDelaySeconds)Unavailable=TEXT("Selected sensor sample is stale or has an invalid timestamp.");
            else if(I==5&&(Sample->DistanceRayIndex!=Configuration.DistanceRayIndex||Sample->Data.distance.min_m!=Sensor->Configuration.MinRangeM||Sample->Data.distance.max_m!=Sensor->Configuration.MaxRangeM))Unavailable=TEXT("Waiting for a scan using the selected cell/calibration.");
        }
        if(!Unavailable.IsEmpty())
        {
            const bool Fallback=I<5&&Configuration.Unavailable==EPX4UnavailableSensor::BridgeFallback;SelectMode(I,Fallback?Input::Bridge:Input::NoUpdate,Frame);Status.State=Fallback?EPX4SensorRouteState::Fallback:EPX4SensorRouteState::Suppressed;Status.Diagnostic=Unavailable;continue;
        }
        if(Runtime->UsedSensor[I].Get()==Sensor&&Runtime->UsedTime[I]>=Sample->TimeUs)
        {SelectMode(I,Input::NoUpdate,Frame);Status.State=EPX4SensorRouteState::Waiting;Status.Diagnostic=TEXT("No new sample; freshness flag remains clear.");continue;}
        Runtime->UsedTime[I]=Sample->TimeUs;Runtime->UsedSensor[I]=Sensor;Status.State=EPX4SensorRouteState::Managed;const auto& V=Sample->Data;
        switch(I)
        {
        case 0:Frame.imu=Input::Measurement;Frame.specific_force_body_mps2=V.specific_force_body_mps2;Frame.angular_velocity_body_radps=V.angular_velocity_body_radps;break;
        case 1:Frame.gps=Input::Measurement;Frame.gps_sample=V.gps_sample;break;
        case 2:Frame.magnetometer=Input::Measurement;Frame.magnetic_field_body_tesla=V.magnetic_field_body_tesla;break;
        case 3:Frame.barometer=Input::Measurement;Frame.pressure_pa=V.pressure_pa;Frame.temperature_k=V.temperature_k;Frame.pressure_altitude_m=V.pressure_altitude_m;break;
        case 4:Frame.airspeed=Input::Measurement;Frame.differential_pressure_pa=V.differential_pressure_pa;break;
        case 5:Frame.has_distance=true;Frame.distance=V.distance;Frame.distance.id=uint8(Configuration.DistanceDeviceId);break;
        case 6:Frame.has_optical_flow=true;Frame.optical_flow=V.optical_flow;Status.Diagnostic=TEXT("Body-axis flow: PX4 SENS_FLOW_ROT must be 0; range is supplied separately.");break;
        }
    }
    // Explicit opt-in integration trace: values taken from the typed bus, before
    // protocol conversion. Normal simulation does not log individual samples.
    if(Runtime->bTrace)
    {
        const auto T=static_cast<long long>(Boundary);
        if(Frame.imu==Input::Measurement){const auto A=Frame.specific_force_body_mps2,G=Frame.angular_velocity_body_radps;UE_LOG(LogTemp,Display,TEXT("XOVIUM_PX4_INPUT imu boundary=%lld sample=%lld values=%.17g,%.17g,%.17g,%.17g,%.17g,%.17g"),T,static_cast<long long>(RouteStatus[0].SampleTimeUs),A.x,A.y,A.z,G.x,G.y,G.z);}
        if(Frame.magnetometer==Input::Measurement){const auto V=Frame.magnetic_field_body_tesla;UE_LOG(LogTemp,Display,TEXT("XOVIUM_PX4_INPUT mag boundary=%lld sample=%lld values=%.17g,%.17g,%.17g"),T,static_cast<long long>(RouteStatus[2].SampleTimeUs),V.x,V.y,V.z);}
        if(Frame.barometer==Input::Measurement)UE_LOG(LogTemp,Display,TEXT("XOVIUM_PX4_INPUT baro boundary=%lld sample=%lld values=%.17g,%.17g,%.17g"),T,static_cast<long long>(RouteStatus[3].SampleTimeUs),Frame.pressure_pa,Frame.temperature_k,Frame.pressure_altitude_m);
        if(Frame.airspeed==Input::Measurement)UE_LOG(LogTemp,Display,TEXT("XOVIUM_PX4_INPUT airspeed boundary=%lld sample=%lld values=%.17g"),T,static_cast<long long>(RouteStatus[4].SampleTimeUs),Frame.differential_pressure_pa);
        if(Frame.gps==Input::Measurement){const auto& G=Frame.gps_sample;UE_LOG(LogTemp,Display,TEXT("XOVIUM_PX4_INPUT gps boundary=%lld sample=%lld values=%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%u,%u"),T,static_cast<long long>(G.time_us),G.latitude_deg,G.longitude_deg,G.altitude_m,G.velocity_ned_mps.x,G.velocity_ned_mps.y,G.velocity_ned_mps.z,G.horizontal_accuracy_m,G.vertical_accuracy_m,unsigned(G.fix_type),unsigned(G.satellites));}
        if(Frame.has_distance){const auto& D=Frame.distance;UE_LOG(LogTemp,Display,TEXT("XOVIUM_PX4_INPUT distance boundary=%lld sample=%lld values=%.17g,%.17g,%.17g,%u,%u"),T,static_cast<long long>(D.time_us),D.min_m,D.max_m,D.distance_m,unsigned(D.id),unsigned(D.orientation));}
        if(Frame.has_optical_flow){const auto& F=Frame.optical_flow;const auto G=F.integrated_gyro_body_rad;UE_LOG(LogTemp,Display,TEXT("XOVIUM_PX4_INPUT optical_flow boundary=%lld sample=%lld values=%u,%.17g,%.17g,%.17g,%.17g,%.17g,%u,%u"),T,static_cast<long long>(F.time_us),unsigned(F.integration_time_us),F.integrated_x_rad,F.integrated_y_rad,G.x,G.y,G.z,unsigned(F.has_gyro),unsigned(F.quality));}
    }
    Out=Frame;return true;
}
void UPX4SensorRouterComponent::MarkFrameSent(int64 Boundary)
{if(Boundary!=Runtime->BoundaryUs||Boundary<=LastSentBoundaryUs)return;LastSentBoundaryUs=Boundary;for(auto& S:RouteStatus)if(S.State==EPX4SensorRouteState::Managed)++S.SentSamples;}
FString UPX4SensorRouterComponent::DescribeRouting() const
{
    FString Text=TEXT("PX4 flight exchange: 250 Hz. Unselected sensors remain simulation only.");
    if(Runtime->bPending)Text+=TEXT("\nRouting changes await the next flight boundary.");
    for(const auto& S:RouteStatus)Text+=FString::Printf(TEXT("\n%s: %s [%s], sample %lld us, age %.3f s, sent %lld. %s"),*S.Channel,*StaticEnum<EPX4SensorRouteState>()->GetNameStringByValue(int64(S.State)),*S.SensorId,static_cast<long long>(S.SampleTimeUs),S.AgeSeconds,static_cast<long long>(S.SentSamples),*S.Diagnostic);
    if(!LastError.IsEmpty())Text+=TEXT("\nRouting error: ")+LastError;return Text;
}
