#include "StandardSensorComponents.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Components/PrimitiveComponent.h"
#include "Engine/OverlapResult.h"

namespace
{
// gz-sensors 10.1.1 AirPressureSensor (RotorS-derived), Apache-2.0; see NOTICE.
constexpr double GasConstant = 8314.32 / 28.9644, Gravity = 9.80665;
constexpr double EarthRadius = 6356766, LapseRate = .0065;
double AltitudeFromPressure(double Pressure)
{
    const double Height = 288.15 / LapseRate * (1 - FMath::Pow(Pressure / 101325, GasConstant * LapseRate / Gravity));
    return EarthRadius * Height / (EarthRadius - Height);
}
double AtmosphericAltitude(const FSensorPhysicsState& S, const FSimSensorConfiguration& C)
{
    return (C.bAtmosphereUseGeographicAltitude ? S.OriginAltitudeM : 0) - XoviumSensors::MountPosition(S,C).Z;
}
FBarometerMeasurement PressureAt(double Altitude, const FSensorAtmosphere& A)
{
    FBarometerMeasurement M; FString Error;
    if (!A.Validate(Error) || !FMath::IsFinite(Altitude) || Altitude <= -EarthRadius) { M.bValid=false; return M; }
    const double Height = EarthRadius * Altitude / (EarthRadius + Altitude);
    M.TemperatureK = A.SeaLevelTemperatureK - LapseRate * Height;
    if (M.TemperatureK <= 0) { M.bValid=false; return M; }
    M.PressurePa = A.SeaLevelPressurePa * FMath::Exp(-Gravity / (GasConstant * LapseRate) * FMath::Loge(A.SeaLevelTemperatureK / M.TemperatureK));
    M.PressureAltitudeM = AltitudeFromPressure(M.PressurePa);
    M.bValid = FMath::IsFinite(M.PressurePa) && M.PressurePa > 0 && FMath::IsFinite(M.PressureAltitudeM);
    return M;
}
float PitotHpa(const FAirspeedMeasurement& M)
{
    // Preserve Gazebo's float evaluation and signed axial flow, including reverse flow.
    const int32 Sign=(M.RelativeAirVelocityFrdMps.X>0)-(M.RelativeAirVelocityFrdMps.X<0);
    return Sign * .005f * static_cast<float>(M.AirDensityKgM3)
        * M.RelativeAirVelocityFrdMps.X * M.RelativeAirVelocityFrdMps.X;
}
double SignedSpeed(double PressurePa, double Density)
{ return FMath::Sign(PressurePa) * FMath::Sqrt(2 * FMath::Abs(PressurePa) / Density); }
}
FBarometerMeasurement UBarometerSensorComponent::CalculateBarometer(double Altitude)
{ return PressureAt(Altitude,FSensorAtmosphere()); }
FBarometerMeasurement UBarometerSensorComponent::CalculateConfiguredBarometer(const FSensorPhysicsState& S, const FSimSensorConfiguration& C)
{ return PressureAt(AtmosphericAltitude(S,C)+C.BarometerReferenceAltitudeM,S.Atmosphere); }
void UBarometerSensorComponent::OnSampleSensor_Implementation(const FSensorPhysicsState& S)
{
    auto M = CalculateConfiguredBarometer(S,Configuration);
    if (!M.bValid) { SetDiagnostic(TEXT("Barometer altitude/temperature is outside the troposphere formula's finite positive domain.")); return; }
    PublishBarometerMeasurement(ApplyBarometerNoise(M));
}
FBarometerMeasurement UBarometerSensorComponent::ApplyBarometerNoise(FBarometerMeasurement M)
{
    if (!M.bValid) return M;
    // Native Gazebo air pressure passes no dt to noise: configured drift stays static.
    M.PressurePa = ApplyConfiguredNoise(TEXT("pressure"),M.PressurePa,0,Configuration.NoiseStdDev) + Configuration.Bias;
    const auto* N=Configuration.NoiseModels.Find(TEXT("pressure"));
    const double StdDev=N ? (N->Type==ESensorNoiseType::None ? 0 : N->StdDev) : Configuration.NoiseStdDev;
    M.PressureVariancePa2=StdDev*StdDev; M.GazeboReportedVariance=FMath::Sqrt(StdDev);
    M.PressureAltitudeM = AltitudeFromPressure(M.PressurePa);
    M.bValid = FMath::IsFinite(M.PressurePa) && M.PressurePa>0 && FMath::IsFinite(M.PressureAltitudeM); return M;
}
FMagnetometerMeasurement UMagnetometerSensorComponent::CalculateMagnetometer(const FSensorPhysicsState& S, const FSimSensorConfiguration& C)
{
    FMagnetometerMeasurement M; M.FieldFrdTesla = XoviumSensors::MountAttitude(S, C).UnrotateVector(S.MagneticFieldNedTesla) + C.MagneticBiasTesla; return M;
}
void UMagnetometerSensorComponent::OnSampleSensor_Implementation(const FSensorPhysicsState& S)
{
    auto M = CalculateMagnetometer(S, Configuration);
    static const FName Channels[] = {TEXT("x"),TEXT("y"),TEXT("z")};
    // Gazebo's magnetometer passes no dt to scalar noise; bias drift stays static.
    for (int32 I = 0; I < 3; ++I) M.FieldFrdTesla[I] = ApplyConfiguredNoise(Channels[I], M.FieldFrdTesla[I], 0, Configuration.NoiseStdDev);
    PublishMagnetometerMeasurement(M);
}
FAirspeedMeasurement UAirspeedSensorComponent::CalculateAirspeed(const FSensorPhysicsState& S, const FSimSensorConfiguration& C)
{
    FAirspeedMeasurement M; FString Error;
    if (!S.Atmosphere.Validate(Error)) { M.bValid=false; return M; }
    M.RelativeAirVelocityFrdMps=XoviumSensors::MountAttitude(S,C).UnrotateVector(XoviumSensors::MountVelocity(S,C)-S.WindNedMps);
    const float Height=static_cast<float>(AtmosphericAltitude(S,C));
    const float SeaTemperature=static_cast<float>(S.Atmosphere.SeaLevelTemperatureK);
    const float Temperature=SeaTemperature-.0065f*Height;
    if (!FMath::IsFinite(Temperature) || Temperature<=0) { M.bValid=false; return M; }
    // Exact Gazebo default constants and float path. Weather scaling is a Xovium extension.
    const float WeatherScale=static_cast<float>((S.Atmosphere.SeaLevelPressurePa/101325)*(288.15/S.Atmosphere.SeaLevelTemperatureK));
    const float Density=1.225f*WeatherScale/FMath::Pow(SeaTemperature/Temperature,4.256f);
    M.TemperatureK=Temperature; M.AirDensityKgM3=Density;
    M.DifferentialPressurePa=PitotHpa(M)*100.0f;
    M.TrueAirspeedMps=M.RelativeAirVelocityFrdMps.X;
    M.IndicatedAirspeedMps=SignedSpeed(M.DifferentialPressurePa,1.225);
    M.bValid=FMath::IsFinite(Density) && Density>0 && FMath::IsFinite(M.DifferentialPressurePa) && !M.RelativeAirVelocityFrdMps.ContainsNaN();
    return M;
}
void UAirspeedSensorComponent::OnSampleSensor_Implementation(const FSensorPhysicsState& S)
{
    auto M=CalculateAirspeed(S,Configuration);
    if (!M.bValid) { SetDiagnostic(TEXT("Airspeed altitude/temperature is outside the troposphere formula's finite positive domain.")); return; }
    PublishAirspeedMeasurement(ApplyAirspeedNoise(M));
}
FAirspeedMeasurement UAirspeedSensorComponent::ApplyAirspeedNoise(FAirspeedMeasurement M)
{
    if (!M.bValid) return M;
    if (Configuration.NoiseModels.Contains(TEXT("pressure")))
    {
        // Despite AIR_SPEED_NOISE_PASCALS naming, Jetty applies SDF noise to hPa then casts to float.
        const float NoisyHpa=ApplyConfiguredNoise(TEXT("pressure"),M.DifferentialPressurePa*.01,0,0);
        M.DifferentialPressurePa=NoisyHpa*100.0f;
    }
    else M.DifferentialPressurePa+=GaussianNoise(Configuration.NoiseStdDev); // existing .xovmodel units remain Pa
    M.DifferentialPressurePa+=Configuration.Bias;
    M.IndicatedAirspeedMps=SignedSpeed(M.DifferentialPressurePa,1.225);
    M.TrueAirspeedMps=SignedSpeed(M.DifferentialPressurePa,M.AirDensityKgM3);
    M.bValid=FMath::IsFinite(M.DifferentialPressurePa)&&FMath::IsFinite(M.TrueAirspeedMps)&&FMath::IsFinite(M.IndicatedAirspeedMps);
    return M;
}

FAltimeterMeasurement UAltimeterSensorComponent::CalculateAltimeter(const FSensorPhysicsState& S, const FSimSensorConfiguration& C, double Reference)
{
    FAltimeterMeasurement M;
    M.VerticalPositionM = -XoviumSensors::MountPosition(S, C).Z - Reference;
    M.VerticalVelocityMps = -XoviumSensors::MountVelocity(S, C).Z;
    M.VerticalReferenceM = Reference;
    return M;
}
void UAltimeterSensorComponent::PreparePhysicsState(const FSensorPhysicsState& S)
{
    // Capture at creation/reset boundary even when disabled, independent of rate.
    if (!bReferenceInitialized) { InitialReferenceM = -XoviumSensors::MountPosition(S, Configuration).Z; bReferenceInitialized = true; }
}
void UAltimeterSensorComponent::OnSampleSensor_Implementation(const FSensorPhysicsState& S)
{
    const double Reference = Configuration.bAltimeterUseInitialReference ? InitialReferenceM : Configuration.AltimeterReferenceM;
    auto M = CalculateAltimeter(S, Configuration, Reference);
    // AltimeterSensor in gz-sensors 10.1.1 passes no dt: its bias is static.
    M.VerticalPositionM = ApplyConfiguredNoise(TEXT("vertical_position"), M.VerticalPositionM, 0, Configuration.AltimeterPositionNoiseM);
    M.VerticalVelocityMps = ApplyConfiguredNoise(TEXT("vertical_velocity"), M.VerticalVelocityMps, 0, Configuration.AltimeterVelocityNoiseMps);
    PublishAltimeterMeasurement(M);
}
