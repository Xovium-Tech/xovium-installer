#include "ImuSensorComponent.h"

FImuMeasurement UImuSensorComponent::CalculateImuMeasurement(const FSensorPhysicsState& S, const FSimSensorConfiguration& C)
{
    const FQuat SensorToWorld = XoviumSensors::MountAttitude(S,C);
    const FVector R = S.PositionNedM + S.BodyFrdToNed.RotateVector(XoviumSensors::FluToFrd(C.PositionFluM)) - S.CenterOfMassNedM;
    const FVector A = S.AccelerationNedMps2 + FVector::CrossProduct(S.AngularAccelerationNedRadps2, R)
        + FVector::CrossProduct(S.AngularVelocityNedRadps, FVector::CrossProduct(S.AngularVelocityNedRadps, R));
    FImuMeasurement M;
    M.TimeUs = S.TimeUs;
    M.SpecificForceFrdMps2 = SensorToWorld.UnrotateVector(A - S.GravityNedMps2);
    M.AngularVelocityFrdRadps = SensorToWorld.UnrotateVector(S.AngularVelocityNedRadps);
    M.OrientationReference = C.ImuOrientationReference;
    // The static helper has no startup history; use the configured instance node
    // for Initial mode. An unavailable orientation is explicitly marked absent.
    M.bHasOrientation = C.bImuOrientationEnabled && C.ImuOrientationReference != EImuOrientationReference::Initial;
    if (M.bHasOrientation) M.OrientationFrdToReference = XoviumSensors::ImuReferenceToNed(C,FQuat::Identity).Inverse()*SensorToWorld;
    static const FName Accel[] = {TEXT("linear_acceleration.x"),TEXT("linear_acceleration.y"),TEXT("linear_acceleration.z")};
    static const FName Gyro[] = {TEXT("angular_velocity.x"),TEXT("angular_velocity.y"),TEXT("angular_velocity.z")};
    const auto Variance = [&](FName Channel, double Legacy) {
        const auto* Noise = C.NoiseModels.Find(Channel);
        return FMath::Square(Noise ? (Noise->Type==ESensorNoiseType::None ? 0.0 : Noise->StdDev) : Legacy);
    };
    for (int32 I=0; I<3; ++I) { M.AccelerationVariance[I]=Variance(Accel[I],C.AccelNoiseStdDev); M.AngularVelocityVariance[I]=Variance(Gyro[I],C.GyroNoiseStdDev); }
    return M;
}
void UImuSensorComponent::PreparePhysicsState(const FSensorPhysicsState& S)
{
    if (!bReferenceInitialized) { InitialSensorToNed=XoviumSensors::MountAttitude(S,Configuration); bReferenceInitialized=true; }
}
FQuat UImuSensorComponent::GetOrientationReferenceToNed() const
{ return XoviumSensors::ImuReferenceToNed(Configuration,InitialSensorToNed); }
FImuMeasurement UImuSensorComponent::CalculateConfiguredImuMeasurement(const FSensorPhysicsState& S) const
{
    auto M=CalculateImuMeasurement(S,Configuration);
    M.bHasOrientation=Configuration.bImuOrientationEnabled && (bReferenceInitialized || Configuration.ImuOrientationReference!=EImuOrientationReference::Initial);
    if (M.bHasOrientation) M.OrientationFrdToReference=GetOrientationReferenceToNed().Inverse()*XoviumSensors::MountAttitude(S,Configuration);
    return M;
}
FImuMeasurement UImuSensorComponent::ApplyBias(FImuMeasurement M, FVector A, FVector G)
{
    M.SpecificForceFrdMps2 += A;
    M.AngularVelocityFrdRadps += G;
    return M;
}
FImuMeasurement UImuSensorComponent::ApplyGaussianNoise(FImuMeasurement M)
{
    static const FName Accel[] = {TEXT("linear_acceleration.x"), TEXT("linear_acceleration.y"), TEXT("linear_acceleration.z")};
    static const FName Gyro[] = {TEXT("angular_velocity.x"), TEXT("angular_velocity.y"), TEXT("angular_velocity.z")};
    for (int32 I = 0; I < 3; ++I)
    {
        M.SpecificForceFrdMps2[I] = ApplyConfiguredNoise(Accel[I], M.SpecificForceFrdMps2[I], SamplingDeltaSeconds, Configuration.AccelNoiseStdDev);
        M.AngularVelocityFrdRadps[I] = ApplyConfiguredNoise(Gyro[I], M.AngularVelocityFrdRadps[I], SamplingDeltaSeconds, Configuration.GyroNoiseStdDev);
    }
    return M;
}
void UImuSensorComponent::OnSampleSensor_Implementation(const FSensorPhysicsState& State)
{
    PublishImuMeasurement(ApplyGaussianNoise(ApplyBias(CalculateConfiguredImuMeasurement(State), Configuration.AccelBiasFrd, Configuration.GyroBiasFrd)));
}
