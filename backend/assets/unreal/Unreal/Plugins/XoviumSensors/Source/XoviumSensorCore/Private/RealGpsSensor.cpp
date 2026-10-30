#include "StandardSensorComponents.h"
#include "Misc/Crc.h"
#include "Misc/Paths.h"
#include "real_gps/core/Receiver.hh"
#include <stdexcept>

namespace rg = real_gps::core;
namespace
{
rg::Vec3 Native(const FVector& V) { return {V.X,V.Y,V.Z}; }
FVector Unreal(const rg::Vec3& V) { return FVector(V.x,V.y,V.z); }
rg::Config NativeConfig(const FSimSensorConfiguration& C)
{
    const auto& S = C.RealGps; rg::Config R;
    R.quality = static_cast<rg::Quality>(S.Quality); R.epochUnixSeconds = S.EpochUnixSeconds;
    R.gpsUtcLeapSeconds = S.GpsUtcLeapSeconds;
    // Relative almanacs belong to the project, independent of process working directory.
    if (!S.AlmanacPath.IsEmpty()) R.almanacPath = TCHAR_TO_UTF8(*FPaths::ConvertRelativePathToFull(FPaths::ProjectDir(), S.AlmanacPath));
    R.elevationMaskDeg = S.ElevationMaskDeg; R.updateRateHz = C.UpdateRateHz;
    R.seed = static_cast<uint32>(C.Seed) ^ FCrc::StrCrc32(*C.SensorId);
    R.noiseCorrelationSeconds = S.NoiseCorrelationSeconds; R.spoofStartSeconds = S.SpoofStartSeconds;
    R.spoofRampSeconds = S.SpoofRampSeconds; R.spoofOffsetEnuM = Native(S.SpoofOffsetEnuM);
    R.maxAlmanacAgeDays = S.MaxAlmanacAgeDays;
    for (const auto& Z : S.Zones) R.zones.push_back({Z.LatitudeDeg,Z.LongitudeDeg,Z.RadiusM,Z.MinAltitudeM,Z.MaxAltitudeM,static_cast<rg::Quality>(Z.Quality),Z.ElevationMaskDeg});
    return R;
}
}

struct FRealGpsPreparedResources : FSensorPreparedResources
{
    rg::Receiver Model;
    explicit FRealGpsPreparedResources(const FSimSensorConfiguration& C) : Model(NativeConfig(C)) {}
};

bool FRealGpsConfiguration::Validate(FString& Error) const
{
    if (static_cast<uint8>(Quality) > static_cast<uint8>(ERealGpsQuality::Denied)
        || !FMath::IsFinite(EpochUnixSeconds) || EpochUnixSeconds < rg::kGpsEpochUnixSeconds || EpochUnixSeconds > 1.e11
        || GpsUtcLeapSeconds < 0 || GpsUtcLeapSeconds > 100
        || !FMath::IsFinite(ElevationMaskDeg) || ElevationMaskDeg < 0 || ElevationMaskDeg > 90
        || !FMath::IsFinite(NoiseCorrelationSeconds) || NoiseCorrelationSeconds <= 0
        || !FMath::IsFinite(SpoofStartSeconds) || SpoofStartSeconds < 0
        || !FMath::IsFinite(SpoofRampSeconds) || SpoofRampSeconds <= 0
        || SpoofOffsetEnuM.ContainsNaN() || !FMath::IsFinite(MaxAlmanacAgeDays))
        Error = TEXT("Invalid Real GPS receiver settings: check epoch, quality, mask, and positive correlation/ramp times.");
    for (const auto& Z : Zones)
        if (!FMath::IsFinite(Z.LatitudeDeg) || FMath::Abs(Z.LatitudeDeg) > 90 || !FMath::IsFinite(Z.LongitudeDeg) || FMath::Abs(Z.LongitudeDeg) > 180
            || !FMath::IsFinite(Z.RadiusM) || Z.RadiusM <= 0 || !FMath::IsFinite(Z.MinAltitudeM) || Z.MinAltitudeM < -100000
            || !FMath::IsFinite(Z.MaxAltitudeM) || Z.MaxAltitudeM < Z.MinAltitudeM
            || static_cast<uint8>(Z.Quality) > static_cast<uint8>(ERealGpsQuality::Denied)
            || !FMath::IsFinite(Z.ElevationMaskDeg) || Z.ElevationMaskDeg < -1 || Z.ElevationMaskDeg > 90)
        { Error = TEXT("Invalid Real GPS degradation zone: check coordinates, radius, altitude interval, quality, and mask."); break; }
    return Error.IsEmpty();
}

FVector XoviumSensors::NedToEnu(const FVector& V) { return FVector(V.Y,V.X,-V.Z); }
FVector XoviumSensors::GazeboLocalToNed(const FVector& V,double Heading)
{
    const double C=FMath::Cos(Heading),S=FMath::Sin(Heading);
    return NedToEnu(FVector(C*V.X-S*V.Y,S*V.X+C*V.Y,V.Z));
}
FVector XoviumSensors::NedToGazeboLocal(const FVector& V,double Heading)
{
    const auto Enu=NedToEnu(V);const double C=FMath::Cos(Heading),S=FMath::Sin(Heading);
    return FVector(C*Enu.X+S*Enu.Y,-S*Enu.X+C*Enu.Y,Enu.Z);
}
FQuat XoviumSensors::GazeboRotationToNed(const FQuat& Q,double Heading)
{
    const double Half=FMath::Sqrt(.5);
    return FQuat(Half,Half,0,0)*FQuat(FVector::ZAxisVector,Heading)*Q*FQuat(FVector::XAxisVector,UE_DOUBLE_PI);
}
bool XoviumSensors::PositionNedToEcef(const FSensorPhysicsState& State,const FVector& P,FVector& Out,FString& Error)
{
    if(!State.IsValid()||P.ContainsNaN()){Error=TEXT("Invalid geographic input state.");return false;}
    const auto Origin=rg::GeodeticToEcef(State.OriginLatitudeDeg,State.OriginLongitudeDeg,State.OriginAltitudeM);
    const auto Offset=rg::EnuVectorToEcef(Native(NedToEnu(P)),State.OriginLatitudeDeg,State.OriginLongitudeDeg);
    const FVector Result(Origin.x+Offset.x,Origin.y+Offset.y,Origin.z+Offset.z);
    if(Result.ContainsNaN()){Error=TEXT("Geographic position exceeds finite ECEF coordinates.");return false;}
    Out=Result;Error.Reset();return true;
}
bool XoviumSensors::GeographicState(const FSensorPhysicsState& S, const FVector& P, const FVector& V, EGpsGeoreference Frame, FGpsMeasurement& M, FString& Error)
{
    if (!S.IsValid() || P.ContainsNaN() || V.ContainsNaN()) { Error = TEXT("Invalid geographic input state."); return false; }
    if (Frame == EGpsGeoreference::BridgeLocal)
    {
        // Preserve the installed PX4 and DynamicTerrain local projection.
        if (FMath::Abs(S.OriginLatitudeDeg) > 85) { Error = TEXT("Bridge-local projection supports latitude +/-85 degrees; use WGS84 for polar origins."); return false; }
        constexpr double Radius = 6378137;
        M.LatitudeDeg = S.OriginLatitudeDeg + FMath::RadiansToDegrees(P.X / Radius);
        M.LongitudeDeg = FMath::Fmod(S.OriginLongitudeDeg + FMath::RadiansToDegrees(P.Y / (Radius * FMath::Cos(FMath::DegreesToRadians(S.OriginLatitudeDeg)))) + 540, 360) - 180;
        M.AltitudeM = S.OriginAltitudeM - P.Z; M.VelocityNedMps = V;
        if (FMath::Abs(M.LatitudeDeg) > 90) { Error = TEXT("Position exceeds bridge-local projection; use WGS84."); return false; }
        return true;
    }
    if (Frame != EGpsGeoreference::Wgs84) { Error = TEXT("Unknown geographic frame."); return false; }
    try
    {
        const auto Geo = rg::OffsetGeodetic({S.OriginLatitudeDeg,S.OriginLongitudeDeg,S.OriginAltitudeM}, Native(NedToEnu(P)));
        const auto EcefV = rg::EnuVectorToEcef(Native(NedToEnu(V)), S.OriginLatitudeDeg,S.OriginLongitudeDeg);
        M.LatitudeDeg = Geo.latitudeDeg; M.LongitudeDeg = Geo.longitudeDeg; M.AltitudeM = Geo.altitudeM;
        M.VelocityNedMps = NedToEnu(Unreal(rg::EcefVectorToEnu(EcefV,Geo.latitudeDeg,Geo.longitudeDeg)));
        return true;
    }
    catch (const std::exception& E) { Error = UTF8_TO_TCHAR(E.what()); return false; }
}

FGpsMeasurement UGpsSensorComponent::CalculateGps(const FSensorPhysicsState& S, const FSimSensorConfiguration& C)
{
    FGpsMeasurement M; FString Error;
    if (!XoviumSensors::GeographicState(S,XoviumSensors::MountPosition(S,C),XoviumSensors::MountVelocity(S,C),C.GpsGeoreference,M,Error))
    { M.bValidFix = false; M.FixType = 1; }
    // Native Gazebo NavSat publishes velocity in the world ENU basis. The Real
    // GPS extension instead follows the receiver's geographic ENU basis.
    if (!C.RealGps.bEnabled) M.VelocityNedMps = XoviumSensors::MountVelocity(S,C);
    return M;
}
bool UGpsSensorComponent::PrepareConfiguration(const FSimSensorConfiguration& C, TSharedPtr<FSensorPreparedResources>& Resources, FString& Error) const
{
    if (!C.RealGps.bEnabled) return true;
    try { Resources = MakeShared<FRealGpsPreparedResources>(C); return true; }
    catch (const std::exception& E) { Error = TEXT("Real GPS: ") + FString(UTF8_TO_TCHAR(E.what())); return false; }
}
void UGpsSensorComponent::ApplyPreparedResources(TSharedPtr<FSensorPreparedResources> Resources)
{
    if (!Resources) return;
    auto Candidate = StaticCastSharedPtr<FRealGpsPreparedResources>(Resources);
    if (Receiver) Receiver->Model.AdoptConfiguration(MoveTemp(Candidate->Model));
    else Receiver = Candidate;
    if (bReceiverResetPending) { Receiver->Model.Reset(); bReceiverResetPending = false; }
}
void UGpsSensorComponent::SensorReset()
{
    if (Receiver) Receiver->Model.Reset();
    bReceiverResetPending = !Configuration.RealGps.bEnabled;
}
void UGpsSensorComponent::ReleaseResources() { Receiver.Reset(); }
void UGpsSensorComponent::OnSampleSensor_Implementation(const FSensorPhysicsState& S)
{
    FGpsMeasurement M; FString Error;
    auto P = XoviumSensors::MountPosition(S,Configuration);
    if (!Configuration.RealGps.bEnabled) for (int32 I=0; I<3; ++I)
        if (!Configuration.NoiseModels.Contains(I==2?TEXT("position.vertical"):TEXT("position.horizontal"))) P[I] += GaussianNoise(Configuration.PositionNoiseM);
    if (!XoviumSensors::GeographicState(S,P,XoviumSensors::MountVelocity(S,Configuration),Configuration.GpsGeoreference,M,Error)) { SetDiagnostic(Error); return; }
    if (!Configuration.RealGps.bEnabled)
    {
        // Gazebo applies horizontal position noise directly to degrees. This
        // preserves its actual implementation, distinct from legacy metre noise.
        if (Configuration.NoiseModels.Contains(TEXT("position.horizontal")))
        {
            M.LatitudeDeg = ApplyConfiguredNoise(TEXT("position.horizontal"),M.LatitudeDeg);
            M.LongitudeDeg = ApplyConfiguredNoise(TEXT("position.horizontal"),M.LongitudeDeg);
        }
        M.LongitudeDeg = FMath::Fmod(FMath::Fmod(M.LongitudeDeg+180,360)+360,360)-180;
        if (Configuration.NoiseModels.Contains(TEXT("position.vertical"))) M.AltitudeM = ApplyConfiguredNoise(TEXT("position.vertical"),M.AltitudeM);
        auto Enu = XoviumSensors::NedToEnu(XoviumSensors::MountVelocity(S,Configuration));
        Enu.X = ApplyConfiguredNoise(TEXT("velocity.horizontal"),Enu.X,0,Configuration.VelocityNoiseMps);
        Enu.Y = ApplyConfiguredNoise(TEXT("velocity.horizontal"),Enu.Y,0,Configuration.VelocityNoiseMps);
        Enu.Z = ApplyConfiguredNoise(TEXT("velocity.vertical"),Enu.Z,0,Configuration.VelocityNoiseMps);
        M.VelocityNedMps = XoviumSensors::NedToEnu(Enu);
    }
    else
    {
        if (!Receiver) { SetDiagnostic(TEXT("Real GPS receiver was not prepared.")); return; }
        try
        {
            const double Time = S.TimeUs * 1.e-6;
            const auto R = Receiver->Model.Sample(Time,M.LatitudeDeg,M.LongitudeDeg,M.AltitudeM,Native(XoviumSensors::NedToEnu(M.VelocityNedMps)));
            M.LatitudeDeg = R.latitudeDeg; M.LongitudeDeg = R.longitudeDeg; M.AltitudeM = R.altitudeM;
            M.VelocityNedMps = XoviumSensors::NedToEnu(Unreal(R.velocityEnuMps));
            M.bReceiverModel = true; M.bValidFix = R.valid; M.bSpoofing = R.spoofing;
            M.FixType = R.fixType; M.SatellitesVisible = R.satellitesVisible; M.SatellitesUsed = R.satellitesUsed;
            M.HorizontalAccuracyM = R.ephM; M.VerticalAccuracyM = R.epvM; M.SpeedAccuracyMps = R.speedAccuracyMps;
            M.Hdop = R.hdop; M.Vdop = R.vdop; M.Quality = static_cast<ERealGpsQuality>(R.quality);
            M.AlmanacSource = UTF8_TO_TCHAR(Receiver->Model.Source().c_str()); M.AlmanacAgeSeconds = Receiver->Model.AlmanacAgeSeconds(Time);
        }
        catch (const std::exception& E) { SetDiagnostic(TEXT("Real GPS: ") + FString(UTF8_TO_TCHAR(E.what()))); return; }
    }
    PublishGpsMeasurement(M);
}
