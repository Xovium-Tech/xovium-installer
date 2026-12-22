#include "SensorTypes.h"
#include "SensorCameraDistortion.h"

bool FSimSensorConfiguration::Validate(FString& Error) const
{
    Error.Reset();
    if(!Sdf.Validate(Error))return false;
    if (SensorId.IsEmpty() || SensorId.Len() > 256 || SensorName.IsEmpty() || SensorName.Len() > 256)
        Error = TEXT("Sensor ID and name must contain 1–256 characters.");
    else if (!FMath::IsFinite(UpdateRateHz) || UpdateRateHz < .01 || UpdateRateHz > 1000)
        Error = TEXT("Sensor rate must be between 0.01 and 1000 Hz and must not exceed the active physics rate.");
    else if (PositionFluM.ContainsNaN() || RotationFluRad.ContainsNaN() || AccelBiasFrd.ContainsNaN() || GyroBiasFrd.ContainsNaN())
        Error = TEXT("Mount and bias vectors must be finite.");
    else if (!FMath::IsFinite(AccelNoiseStdDev) || !FMath::IsFinite(GyroNoiseStdDev) || AccelNoiseStdDev < 0 || GyroNoiseStdDev < 0)
        Error = TEXT("Noise standard deviations must be finite and nonnegative.");
    else if (static_cast<uint8>(Kind) > static_cast<uint8>(ESimSensorKind::RayLidar)) Error = TEXT("Unknown sensor type.");
    else if (!FMath::IsFinite(NoiseStdDev) || NoiseStdDev < 0 || !FMath::IsFinite(Bias)
        || !FMath::IsFinite(PositionNoiseM) || PositionNoiseM < 0 || !FMath::IsFinite(VelocityNoiseMps) || VelocityNoiseMps < 0 || MagneticBiasTesla.ContainsNaN())
        Error = TEXT("Noise must be finite and nonnegative; biases must be finite.");
    if (Error.IsEmpty() && (Kind == ESimSensorKind::OpticalFlow || Kind == ESimSensorKind::Camera || Kind == ESimSensorKind::DepthCamera || Kind == ESimSensorKind::RgbdCamera || Kind == ESimSensorKind::SegmentationCamera || Kind == ESimSensorKind::ThermalCamera || Kind == ESimSensorKind::WideAngleCamera || Kind == ESimSensorKind::BoundingBoxCamera || Kind == ESimSensorKind::OpticalTactile || (Kind == ESimSensorKind::Lidar || Kind == ESimSensorKind::GpuLidar || Kind == ESimSensorKind::RayLidar)))
    {
        if (!FMath::IsFinite(MinRangeM) || !FMath::IsFinite(MaxRangeM) || MinRangeM < 0 || MaxRangeM <= MinRangeM || MaxRangeM > 1000000)
            Error = TEXT("Range requires 0 <= minimum < maximum <= 1,000,000 metres.");
        else if ((Kind == ESimSensorKind::Lidar || Kind == ESimSensorKind::GpuLidar || Kind == ESimSensorKind::RayLidar))
        {
            const int64 Rays = static_cast<int64>(HorizontalSamples) * VerticalSamples;
            if (HorizontalSamples < 1 || VerticalSamples < 1 || Rays > 16384 || Rays * UpdateRateHz > 500000)
                Error = TEXT("LiDAR allows 1–16,384 rays per scan and at most 500,000 rays per simulation second.");
            else if (!FMath::IsFinite(HorizontalMinRad) || !FMath::IsFinite(HorizontalMaxRad) || !FMath::IsFinite(VerticalMinRad) || !FMath::IsFinite(VerticalMaxRad)
                || HorizontalMinRad > HorizontalMaxRad || VerticalMinRad > VerticalMaxRad || FMath::Abs(HorizontalMinRad) > 2 * UE_DOUBLE_PI
                || FMath::Abs(HorizontalMaxRad) > 2 * UE_DOUBLE_PI || FMath::Abs(VerticalMinRad) > UE_DOUBLE_PI / 2 || FMath::Abs(VerticalMaxRad) > UE_DOUBLE_PI / 2)
                Error = TEXT("LiDAR angle intervals must be ordered; elevation is within +/- pi/2 radians.");
        }
        else if (ImageWidth < 1 || ImageHeight < 1 || ImageWidth > 4096 || ImageHeight > 4096 || static_cast<int64>(ImageWidth) * ImageHeight > 8388608
            || UpdateRateHz > (Kind==ESimSensorKind::OpticalFlow?250:60) || MinRangeM <= 0 || !FMath::IsFinite(HorizontalFovRad) || HorizontalFovRad < .01 || HorizontalFovRad >= (Kind==ESimSensorKind::WideAngleCamera?2:1)*UE_DOUBLE_PI)
            Error = Kind==ESimSensorKind::OpticalFlow?TEXT("Optical flow requires valid image dimensions, capture rate <=250 Hz, positive near clip and FOV in [0.01,pi) radians."):TEXT("Cameras allow up to 4096 pixels per side, 8 megapixels, 60 Hz, positive near clip, and FOV below pi (2*pi for wide-angle).");
    }
    if (Error.IsEmpty() && (!FMath::IsFinite(AltimeterReferenceM) || !FMath::IsFinite(AltimeterPositionNoiseM)
        || !FMath::IsFinite(AltimeterVelocityNoiseMps) || AltimeterPositionNoiseM < 0 || AltimeterVelocityNoiseMps < 0))
        Error = TEXT("Altimeter reference must be finite and deviations finite/nonnegative.");
    if (Error.IsEmpty() && Kind == ESimSensorKind::Gps)
    {
        if (static_cast<uint8>(GpsGeoreference) > static_cast<uint8>(EGpsGeoreference::Wgs84)) Error = TEXT("Unknown GPS georeference.");
        else RealGps.Validate(Error);
        if (Error.IsEmpty() && RealGps.bEnabled && !NoiseModels.IsEmpty()) Error = TEXT("Real GPS uses its receiver error model; disable it to use NavSat SDF noise overrides.");
    }
    if (Error.IsEmpty() && Kind == ESimSensorKind::Imu && (static_cast<uint8>(ImuOrientationReference) > static_cast<uint8>(EImuOrientationReference::Custom) || ImuCustomReferenceRpyNedRad.ContainsNaN()))
        Error = TEXT("IMU orientation reference and custom RPY must be valid/finite.");
    if (Error.IsEmpty() && !FMath::IsFinite(BarometerReferenceAltitudeM)) Error = TEXT("Barometer reference altitude must be finite.");
    if (Error.IsEmpty() && (Kind==ESimSensorKind::Lidar||Kind==ESimSensorKind::GpuLidar||Kind==ESimSensorKind::RayLidar)) Lidar.Validate(Error);
    if (Error.IsEmpty() && Kind==ESimSensorKind::Dvl) Dvl.Validate(UpdateRateHz,Error);
    if (Error.IsEmpty() && Kind==ESimSensorKind::ForceTorque) ForceTorque.Validate(Error);
    if (Error.IsEmpty() && (Kind==ESimSensorKind::Contact||Kind==ESimSensorKind::Touch)) Contact.Validate(Error);
    if(Error.IsEmpty()&&Kind==ESimSensorKind::Touch)
    {
        Touch.Validate(Error);
        if(Error.IsEmpty()&&(NoiseStdDev!=0||Bias!=0||!NoiseModels.IsEmpty()||Contact.PositionNoiseStdDevM!=0||Contact.ForceNoiseStdDevN!=0||Contact.DepthNoiseStdDevM!=0))
            Error=TEXT("Touch uses noiseless contact presence and duration; measurement noise and bias are unsupported.");
    }
    if (Error.IsEmpty() && Kind==ESimSensorKind::OpticalTactile)
    {
        OpticalTactile.Validate(Error);
        if(Error.IsEmpty()&&(Camera.NoiseMean!=0||Camera.NoiseStdDev!=0))Error=TEXT("Optical tactile uses its DepthNoiseStdDevM setting; camera image noise is not a separate tactile noise stage.");
        if(Error.IsEmpty()&&(ImageWidth<3||ImageHeight<3||int64(ImageWidth)*ImageHeight>1048576))
            Error=TEXT("Optical tactile images need at least 3x3 pixels and at most 1 megapixel.");
    }
    if(Error.IsEmpty()&&Kind==ESimSensorKind::LogicalCamera)
    {
        LogicalCamera.Validate(MinRangeM,MaxRangeM,HorizontalFovRad,Error);
        if(Error.IsEmpty()&&(NoiseStdDev!=0||Bias!=0||!NoiseModels.IsEmpty()))Error=TEXT("Gazebo logical cameras report geometric model origins without measurement noise or bias.");
    }
    if(Error.IsEmpty()&&Camera.bTriggered&&!(Kind==ESimSensorKind::Camera||Kind==ESimSensorKind::DepthCamera||Kind==ESimSensorKind::RgbdCamera||Kind==ESimSensorKind::SegmentationCamera||Kind==ESimSensorKind::BoundingBoxCamera||Kind==ESimSensorKind::ThermalCamera||Kind==ESimSensorKind::WideAngleCamera))Error=TEXT("Triggered capture is supported by RGB, depth, RGBD, segmentation, bounding-box, thermal and wide-angle cameras.");
    if(Error.IsEmpty()&&(Kind==ESimSensorKind::Camera||Kind==ESimSensorKind::DepthCamera||Kind==ESimSensorKind::RgbdCamera||Kind==ESimSensorKind::SegmentationCamera||Kind==ESimSensorKind::ThermalCamera||Kind==ESimSensorKind::WideAngleCamera||Kind==ESimSensorKind::BoundingBoxCamera||Kind==ESimSensorKind::OpticalTactile))Camera.Validate(Error);
    if(Error.IsEmpty()&&Camera.Distortion.bApplyToImage&&Kind!=ESimSensorKind::Camera)Error=TEXT("Brown image distortion is supported by standalone color cameras only (Gazebo Ogre reference). Other camera families can retain coefficients as calibration metadata with ApplyToImage disabled.");
    if(Error.IsEmpty()&&Camera.Distortion.bApplyToImage)XoviumSensors::ValidateCameraDistortion(Camera.Distortion,ImageWidth,ImageHeight,HorizontalFovRad,Error);
    if(Error.IsEmpty()&&Kind==ESimSensorKind::RgbdCamera&&Camera.ColorFormat!=ECameraPixelFormat::Rgb8)Error=TEXT("RGBD uses aligned RGB8 output; other color encodings are supported by standalone RGB cameras.");
    if(Error.IsEmpty()&&Kind!=ESimSensorKind::RgbdCamera&&(Camera.bOverrideDepthNear||Camera.bOverrideDepthFar))Error=TEXT("Separate depth clipping applies only to RGBD cameras.");
    if(Error.IsEmpty()&&Kind==ESimSensorKind::SegmentationCamera)
    {
        Segmentation.Validate(Error);
        if(Error.IsEmpty()&&(Camera.NoiseMean!=0||Camera.NoiseStdDev!=0||Camera.ColorFormat!=ECameraPixelFormat::Rgb8||Camera.bPublishPointCloud))Error=TEXT("Segmentation uses exact RGB8 IDs, without image noise or point clouds.");
    }
    if(Error.IsEmpty()&&Kind==ESimSensorKind::BoundingBoxCamera)
    {
        BoundingBox.Validate(Error);
        if(Error.IsEmpty()&&(Camera.NoiseMean!=0||Camera.NoiseStdDev!=0||NoiseStdDev!=0||Bias!=0||Camera.ColorFormat!=ECameraPixelFormat::Rgb8||Camera.bPublishPointCloud))Error=TEXT("Gazebo bounding-box cameras use RGB8 without image noise or point clouds.");
    }
    if(Error.IsEmpty()&&Kind==ESimSensorKind::ThermalCamera)
    {
        Thermal.Validate(Camera.ColorFormat,Error);
        if(Error.IsEmpty()&&(Camera.NoiseMean!=0||Camera.NoiseStdDev!=0||NoiseStdDev!=0||Bias!=0||Camera.bPublishPointCloud))Error=TEXT("Thermal uses explicit Kelvin noise/bias and mono temperature codes, without ordinary camera noise or point clouds.");
    }
    if(Error.IsEmpty()&&Kind==ESimSensorKind::WideAngleCamera)
    {
        WideAngle.Validate(HorizontalFovRad,Error);
        if(Error.IsEmpty()&&(uint8(Camera.ColorFormat)>uint8(ECameraPixelFormat::Mono16)||Camera.bPublishPointCloud||NoiseStdDev!=0||Bias!=0))Error=TEXT("Wide-angle output supports RGB8, Mono8 or Mono16 and camera image noise, without point clouds.");
    }
    if (Error.IsEmpty() && Kind == ESimSensorKind::RayLidar)
    {
        RayLidar.Validate(Error);
        if (Error.IsEmpty() && (MinRangeM < .001 || MaxRangeM > 10000 || UpdateRateHz > 60))
            Error = TEXT("Ray LiDAR requires 0.001–10,000 m range and at most 60 Hz.");
    }
    if(Error.IsEmpty()&&Kind==ESimSensorKind::GpuLidar)
    {
        GpuLidar.Validate(Error);
        if(Error.IsEmpty()&&(MinRangeM<=0||UpdateRateHz>60))Error=TEXT("GPU LiDAR requires a positive near distance and a rate at most 60 Hz.");
    }
    if(Error.IsEmpty()&&Kind==ESimSensorKind::LogicalAudio)
    {
        LogicalAudio.Validate(Error);
        if(Error.IsEmpty()&&(NoiseStdDev!=0||Bias!=0||!NoiseModels.IsEmpty()))Error=TEXT("Gazebo logical audio has no measurement noise or bias; configure source levels and detection thresholds.");
    }
    if(Error.IsEmpty()&&Kind==ESimSensorKind::Environmental)
    {
        Environmental.Validate(Error);
        for(const auto& Entry:NoiseModels)
            if((Environmental.Output==EEnvironmentalOutput::Scalar)!=(Entry.Key==TEXT("scalar")))
                Error=TEXT("Environmental noise channels must match the active scalar/vector output.");
    }
    if(Error.IsEmpty()&&Kind==ESimSensorKind::OpticalFlow)
    {
        OpticalFlow.Validate(Error);if(Error.IsEmpty())Camera.Validate(Error);
        if(Error.IsEmpty()&&(ImageWidth<32||ImageHeight<32||ImageWidth>512||ImageHeight>512||ImageWidth%4||ImageHeight%4||UpdateRateHz*ImageWidth*ImageHeight>16777216))Error=TEXT("Optical flow requires 32..512 pixels per side in multiples of four, at most 16 megapixels per simulation second.");
        if(Error.IsEmpty()&&(OpticalFlow.OutputRateHz>UpdateRateHz||Camera.ColorFormat!=ECameraPixelFormat::Mono8||Camera.bPublishPointCloud||Camera.bTriggered||Camera.EffectiveIntrinsics(ImageWidth,ImageHeight,HorizontalFovRad).Skew!=0||NoiseStdDev!=0||Bias!=0))Error=TEXT("Optical flow requires output rate <= image rate, Mono8, zero skew and camera image noise; triggered capture, point clouds and scalar noise/bias are unsupported.");
    }
    const auto Channels = XoviumSensors::NoiseChannels(Kind);
    for (const auto& Entry : NoiseModels)
    {
        if (!Error.IsEmpty()) break;
        if (!Channels.Contains(Entry.Key)) Error = TEXT("Unsupported noise channel: ") + Entry.Key.ToString();
        else Entry.Value.Validate(Error);
        if (Error.IsEmpty() && (Kind==ESimSensorKind::Lidar||Kind==ESimSensorKind::GpuLidar||Kind==ESimSensorKind::RayLidar) && (Entry.Value.Type==ESensorNoiseType::GaussianQuantized || Entry.Value.Precision!=0))
            Error=TEXT("LiDAR supports Gaussian range noise without quantization; precision and GaussianQuantized are unsupported.");
    }
    return Error.IsEmpty();
}

bool FSensorPhysicsState::IsValid() const
{
    FString Error;
    return Atmosphere.Validate(Error) && FMath::IsFinite(PhysicsStepSeconds) && PhysicsStepSeconds >= 0 && PhysicsStepSeconds <= 1 && TimeUs >= 0 && !PositionNedM.ContainsNaN() && !CenterOfMassNedM.ContainsNaN()
        && !BodyFrdToNed.ContainsNaN() && BodyFrdToNed.IsNormalized()
        && !VelocityNedMps.ContainsNaN() && !AccelerationNedMps2.ContainsNaN()
        && !AngularVelocityNedRadps.ContainsNaN() && !AngularAccelerationNedRadps2.ContainsNaN()
        && !GravityNedMps2.ContainsNaN() && !WindNedMps.ContainsNaN() && !MagneticFieldNedTesla.ContainsNaN()
        && FMath::IsFinite(OriginLatitudeDeg) && FMath::Abs(OriginLatitudeDeg) <= 90
        && FMath::IsFinite(OriginLongitudeDeg) && FMath::Abs(OriginLongitudeDeg) <= 180 && FMath::IsFinite(OriginAltitudeM);
}

FQuat XoviumSensors::RpyRotation(const FVector& R)
{
    return FQuat(FVector::ZAxisVector, R.Z) * FQuat(FVector::YAxisVector, R.Y) * FQuat(FVector::XAxisVector, R.X);
}
FVector XoviumSensors::QuaternionRpy(const FQuat& Q)
{
    // Half-angle sums preserve the coupled yaw/roll rotation at pitch +/-pi/2.
    // Independent matrix atan2 expressions lose that coupling near gimbal lock.
    const double Sum=FMath::Atan2(Q.X+Q.Z,Q.W-Q.Y);
    const double Difference=FMath::Atan2(Q.Z-Q.X,Q.W+Q.Y);
    const double Plus=FMath::Sqrt(FMath::Square(Q.W+Q.Y)+FMath::Square(Q.Z-Q.X));
    const double Minus=FMath::Sqrt(FMath::Square(Q.W-Q.Y)+FMath::Square(Q.X+Q.Z));
    return FVector(Sum-Difference,2*FMath::Atan2(Plus,Minus)-UE_DOUBLE_PI/2,Sum+Difference);
}
FQuat XoviumSensors::FluRotation(const FVector& R) { return RpyRotation(R); }
FQuat XoviumSensors::ImuReferenceToNed(const FSimSensorConfiguration& C, const FQuat& Initial)
{
    switch (C.ImuOrientationReference)
    {
        case EImuOrientationReference::Enu: return RpyRotation(FVector(UE_DOUBLE_PI,0,UE_DOUBLE_PI/2)).Inverse();
        case EImuOrientationReference::Nwu: return RpyRotation(FVector(-UE_DOUBLE_PI,0,0));
        case EImuOrientationReference::Initial: return Initial;
        case EImuOrientationReference::Custom: return RpyRotation(C.ImuCustomReferenceRpyNedRad);
        default: return FQuat::Identity;
    }
}
FVector XoviumSensors::FluToFrd(const FVector& V) { return FVector(V.X, -V.Y, -V.Z); }
FTransform XoviumSensors::MountToUnreal(const FSimSensorConfiguration& C)
{
    const FQuat Q = FluRotation(C.RotationFluRad);
    // FLU -> Unreal is the polar reflection (x,-y,z); axial/quaternion signs differ.
    return FTransform(FQuat(-Q.X, Q.Y, -Q.Z, Q.W), FVector(C.PositionFluM.X, -C.PositionFluM.Y, C.PositionFluM.Z) * 100);
}

FString XoviumSensors::KindName(ESimSensorKind Kind)
{
    static const TCHAR* Names[] = {TEXT("imu"), TEXT("gps"), TEXT("barometer"), TEXT("magnetometer"), TEXT("airspeed"), TEXT("camera"), TEXT("depth_camera"), TEXT("lidar"), TEXT("contact"), TEXT("altimeter"), TEXT("dvl"), TEXT("force_torque"), TEXT("optical_tactile"),TEXT("rgbd_camera"),TEXT("segmentation_camera"),TEXT("boundingbox_camera"),TEXT("thermal_camera"),TEXT("wide_angle_camera"),TEXT("logical_camera"),TEXT("gpu_lidar"),TEXT("logical_audio"),TEXT("environmental_sensor"),TEXT("touch"),TEXT("optical_flow"),TEXT("rt_lidar")};
    return static_cast<uint8>(Kind) < UE_ARRAY_COUNT(Names) ? Names[static_cast<uint8>(Kind)] : TEXT("unknown");
}
bool XoviumSensors::ParseKind(const FString& Name, ESimSensorKind& Kind)
{
    for (uint8 I = 0; I <= static_cast<uint8>(ESimSensorKind::RayLidar); ++I)
        if (KindName(static_cast<ESimSensorKind>(I)) == Name) { Kind = static_cast<ESimSensorKind>(I); return true; }
    return false;
}
FSimSensorConfiguration XoviumSensors::Defaults(ESimSensorKind Kind)
{
    FSimSensorConfiguration C; C.Kind = Kind; C.SensorName = KindName(Kind);
    switch (Kind)
    {
        case ESimSensorKind::OpticalFlow:C.UpdateRateHz=100;C.ImageWidth=C.ImageHeight=64;C.HorizontalFovRad=.25;C.Camera.ColorFormat=ECameraPixelFormat::Mono8;break;
        case ESimSensorKind::Touch:C.UpdateRateHz=10;break;
        case ESimSensorKind::Environmental:C.UpdateRateHz=10;C.Environmental.DatasetAsset=TEXT("/XoviumSensors/DA_ExampleEnvironment.DA_ExampleEnvironment");break;
        case ESimSensorKind::Imu: C.UpdateRateHz = 250; C.AccelNoiseStdDev = .02; C.GyroNoiseStdDev = .001; break;
        case ESimSensorKind::Gps: C.UpdateRateHz = 10; break;
        case ESimSensorKind::Barometer: C.UpdateRateHz = 50; C.NoiseStdDev = 1; break;
        case ESimSensorKind::Magnetometer: C.UpdateRateHz = 100; C.NoiseStdDev = 5.e-8; break;
        case ESimSensorKind::Airspeed: C.UpdateRateHz = 50; C.NoiseStdDev = .1; break;
        case ESimSensorKind::Camera: C.ImageWidth = 1280; C.ImageHeight = 720; C.MinRangeM = .05; C.MaxRangeM = 1000; C.UpdateRateHz = 30; break;
        case ESimSensorKind::DepthCamera: C.UpdateRateHz = 30; break;
        case ESimSensorKind::LogicalCamera:case ESimSensorKind::LogicalAudio:C.UpdateRateHz=10;break;
        case ESimSensorKind::WideAngleCamera:C.UpdateRateHz=30;C.HorizontalFovRad=2.6;break;
        case ESimSensorKind::ThermalCamera: C.UpdateRateHz=30; C.Camera.ColorFormat=ECameraPixelFormat::Mono16; break;
        case ESimSensorKind::SegmentationCamera: case ESimSensorKind::BoundingBoxCamera: C.UpdateRateHz=30; break;
        case ESimSensorKind::RgbdCamera: C.UpdateRateHz=30; C.Camera.bPublishPointCloud=true; break;
        case ESimSensorKind::RayLidar:
            C.UpdateRateHz=10; C.VerticalSamples=16; C.MaxRangeM=250.;
            C.VerticalMinRad=FMath::DegreesToRadians(-75.);
            C.VerticalMaxRad=FMath::DegreesToRadians(-30.);
            C.HorizontalMaxRad=UE_DOUBLE_PI-2*UE_DOUBLE_PI/C.HorizontalSamples;
            break;
        case ESimSensorKind::Lidar: case ESimSensorKind::GpuLidar: C.UpdateRateHz = 20; break;
        case ESimSensorKind::Contact: C.UpdateRateHz = 100; break;
        case ESimSensorKind::Altimeter: C.UpdateRateHz = 50; break;
        case ESimSensorKind::Dvl: C.UpdateRateHz = 30; C.NoiseStdDev=.001; break;
        case ESimSensorKind::ForceTorque: C.UpdateRateHz=100; break;
        case ESimSensorKind::OpticalTactile: C.UpdateRateHz=30; C.ImageWidth=C.ImageHeight=64; C.MinRangeM=.001; C.MaxRangeM=.1; break;
    }
    return C;
}
FVector XoviumSensors::MountPosition(const FSensorPhysicsState& S, const FSimSensorConfiguration& C)
{ return S.PositionNedM + S.BodyFrdToNed.RotateVector(FluToFrd(C.PositionFluM)); }
FVector XoviumSensors::MountVelocity(const FSensorPhysicsState& S, const FSimSensorConfiguration& C)
{ return S.VelocityNedMps + FVector::CrossProduct(S.AngularVelocityNedRadps, MountPosition(S, C) - S.CenterOfMassNedM); }
FQuat XoviumSensors::MountAttitude(const FSensorPhysicsState& S, const FSimSensorConfiguration& C)
{ const auto Q = FluRotation(C.RotationFluRad); return S.BodyFrdToNed * FluRotationToFrd(Q); }
FVector XoviumSensors::NedToUnreal(const FVector& V) { return FVector(V.X, V.Y, -V.Z) * 100; }

TArray<FName> XoviumSensors::NoiseChannels(ESimSensorKind Kind)
{
    if (Kind == ESimSensorKind::Imu) return {TEXT("linear_acceleration.x"), TEXT("linear_acceleration.y"), TEXT("linear_acceleration.z"), TEXT("angular_velocity.x"), TEXT("angular_velocity.y"), TEXT("angular_velocity.z")};
    if (Kind == ESimSensorKind::Gps) return {TEXT("position.horizontal"), TEXT("position.vertical"), TEXT("velocity.horizontal"), TEXT("velocity.vertical")};
    if (Kind == ESimSensorKind::Magnetometer) return {TEXT("x"), TEXT("y"), TEXT("z")};
    if (Kind == ESimSensorKind::Barometer || Kind == ESimSensorKind::Airspeed) return {TEXT("pressure")};
    if (Kind == ESimSensorKind::Contact) return {TEXT("contact.position.x"),TEXT("contact.position.y"),TEXT("contact.position.z"),TEXT("contact.force.x"),TEXT("contact.force.y"),TEXT("contact.force.z"),TEXT("contact.depth")};
    if (Kind == ESimSensorKind::ForceTorque) return {TEXT("force.x"),TEXT("force.y"),TEXT("force.z"),TEXT("torque.x"),TEXT("torque.y"),TEXT("torque.z")};
    if (Kind == ESimSensorKind::Dvl) return {TEXT("bottom"),TEXT("water_mass")};
    if ((Kind == ESimSensorKind::Lidar || Kind == ESimSensorKind::GpuLidar || Kind == ESimSensorKind::RayLidar)) return {TEXT("range")};
    if (Kind == ESimSensorKind::Environmental) return {TEXT("scalar"),TEXT("vector.x"),TEXT("vector.y"),TEXT("vector.z")};
    if (Kind == ESimSensorKind::Altimeter) return {TEXT("vertical_position"), TEXT("vertical_velocity")};
    return {};
}

FVector XoviumSensors::UnrealToNed(const FVector& V) { return FVector(V.X,V.Y,-V.Z)*.01; }
FQuat XoviumSensors::FluRotationToFrd(const FQuat& Q) { return FQuat(Q.X,-Q.Y,-Q.Z,Q.W); }

FVector XoviumSensors::UnrealAxialToNed(const FVector& V) { return FVector(-V.X,-V.Y,V.Z); }
FQuat XoviumSensors::UnrealRotationToNed(const FQuat& Q) { return FQuat(-Q.X,-Q.Y,Q.Z,Q.W); }
