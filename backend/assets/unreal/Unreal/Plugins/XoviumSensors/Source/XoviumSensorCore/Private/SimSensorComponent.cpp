#include "SimSensorComponent.h"
#include "SensorManagerComponent.h"
#include "Misc/Crc.h"

USimSensorComponent::USimSensorComponent()
{
    PrimaryComponentTick.bCanEverTick = false;
    SetMobility(EComponentMobility::Movable);
}
void USimSensorComponent::InitializeSensor(USensorManagerComponent* M, const FSimSensorConfiguration& C, TSharedPtr<FSensorPreparedResources> Resources)
{
    Manager = M;
    Configuration = C;
    SetRelativeTransform(XoviumSensors::MountToUnreal(C));
    ApplyPreparedResources(MoveTemp(Resources));
    ResetInternal();
    ConfigurationApplied();
    OnSensorInitialized();
    if (!IsValid(this) || !Manager || !Manager->CanPublish(this)) return;
    Status.bRunning = C.bEnabled;
    if (Status.bRunning) OnSensorStarted();
}
void USimSensorComponent::ApplyConfiguration(const FSimSensorConfiguration& C, TSharedPtr<FSensorPreparedResources> Resources)
{
    bTriggerPending=false;
    const bool WasRunning = Status.bRunning;
    if (Configuration.UpdateRateHz != C.UpdateRateHz || Configuration.bEnabled != C.bEnabled) NextDueUs = 0;
    Configuration = C;
    SetRelativeTransform(XoviumSensors::MountToUnreal(C));
    ApplyPreparedResources(MoveTemp(Resources));
    ConfigurationApplied();
    Status.bRunning = C.bEnabled;
    if (WasRunning && !Status.bRunning) OnSensorStopped();
    if (IsValid(this) && Manager && !WasRunning && Status.bRunning) OnSensorStarted();
    if (IsValid(this) && Manager) OnSensorConfigurationChanged();
}
bool USimSensorComponent::ConfigureSensor(const FSimSensorConfiguration& C) { return Manager && Manager->ConfigureSensor(Configuration.SensorId, C); }
bool USimSensorComponent::SetSensorEnabled(bool Enabled) { return Manager && Manager->EnableSensor(Configuration.SensorId, Enabled); }
bool USimSensorComponent::SetSensorUpdateRate(double Rate)
{
    auto C = Configuration; C.UpdateRateHz = Rate; return ConfigureSensor(C);
}
void USimSensorComponent::StartSensor() { SetSensorEnabled(true); }
void USimSensorComponent::StopSensor() { SetSensorEnabled(false); }
void USimSensorComponent::ResetSensor() { if (Manager) Manager->ResetSensor(Configuration.SensorId); }
void USimSensorComponent::ResetInternal()
{
    ActiveNoiseSeed = Configuration.Seed ^ static_cast<int32>(FCrc::StrCrc32(*Configuration.SensorId));
    Random.Initialize(ActiveNoiseSeed);
    TriggerStatus=FCameraTriggerStatus(); bTriggerPending=false;
    NoiseStates.Reset(); PreviousSamplingTimeUs = -1; SamplingDeltaSeconds = 0;
    SensorReset();
    Status = FSimSensorStatus();
    Status.bRunning = Configuration.bEnabled;
    Status.LastMeasurement = FImuMeasurement();
    Status.LastMeasurement.SensorId = Configuration.SensorId;
    if (Manager) Status.LastMeasurement.VehicleId = Manager->VehicleId;
    NextDueUs = 0;
}
void USimSensorComponent::Shutdown()
{
    if (Status.bRunning) { Status.bRunning = false; OnSensorStopped(); }
    ReleaseResources();
    Manager = nullptr;
}
void USimSensorComponent::Sample(const FSensorPhysicsState& State)
{
    if (!Manager || !Manager->CanPublish(this)) return;
    if (!Status.bRunning) return;
    if (Configuration.Camera.bTriggered)
    {
        if (!bTriggerPending) return;
        bTriggerPending=false;
        SamplingDeltaSeconds=PreviousSamplingTimeUs<0?0:(State.TimeUs-PreviousSamplingTimeUs)*1.e-6;
        PreviousSamplingTimeUs=SamplingTimeUs=State.TimeUs;
        bPublished=false; TGuardValue<bool> Sampling(bSampling,true);
        ++TriggerStatus.Dispatched;TriggerStatus.LastCaptureTimeUs=State.TimeUs;
        OnSampleSensor(State);
        if (!HasPendingCapture()&&!bPublished) ++TriggerStatus.Failed;
        return;
    }
    if (NextDueUs == 0) NextDueUs = static_cast<double>(State.TimeUs);
    const bool bPeriodicDue=State.TimeUs+1.e-6>=NextDueUs;
    if(!bPeriodicDue&&!HasPendingBoundarySample())return;
    if(bPeriodicDue)
    {
        const double Period=1000000.0/Configuration.UpdateRateHz;
        NextDueUs+=(FMath::FloorToDouble((State.TimeUs-NextDueUs+1.e-6)/Period)+1)*Period;
    }
    SamplingDeltaSeconds = PreviousSamplingTimeUs < 0 ? 0 : (State.TimeUs - PreviousSamplingTimeUs) * 1.e-6;
    PreviousSamplingTimeUs = State.TimeUs;
    SamplingTimeUs = State.TimeUs;
    bPublished = false;
    TGuardValue<bool> Sampling(bSampling, true);
    OnSampleSensor(State);
}
void USimSensorComponent::OnSampleSensor_Implementation(const FSensorPhysicsState&) {}
bool USimSensorComponent::PublishImuMeasurement(FImuMeasurement M)
{
    const auto ValidVariance=[](const FVector& V) { return !V.ContainsNaN() && V.X>=0 && V.Y>=0 && V.Z>=0; };
    if (M.SpecificForceFrdMps2.ContainsNaN() || M.AngularVelocityFrdRadps.ContainsNaN()
        || (M.bHasOrientation && (M.OrientationFrdToReference.ContainsNaN() || !M.OrientationFrdToReference.IsNormalized()))
        || !ValidVariance(M.AccelerationVariance) || !ValidVariance(M.AngularVelocityVariance) || !ValidVariance(M.OrientationVariance)
        || static_cast<uint8>(M.OrientationReference)>static_cast<uint8>(EImuOrientationReference::Custom))
    { SetDiagnostic(TEXT("Invalid IMU measurement orientation/covariance.")); return false; }
    if (!BeginPublication(ESimSensorKind::Imu)) return false;
    Stamp(M.VehicleId,M.SensorId,M.TimeUs); Status.LastMeasurement=MoveTemp(M);
    Manager->Publish(Status.LastMeasurement);
    return true;
}

void USimSensorComponent::OnComponentDestroyed(bool bDestroyingHierarchy)
{
    if (Manager) Manager->ForgetSensor(this);
    Shutdown();
    Super::OnComponentDestroyed(bDestroyingHierarchy);
}

double USimSensorComponent::GaussianNoise(double StandardDeviation)
{
    const double U = FMath::Max(static_cast<double>(Random.GetFraction()), 1.e-12);
    return StandardDeviation * FMath::Sqrt(-2 * FMath::Loge(U)) * FMath::Cos(2 * UE_DOUBLE_PI * Random.GetFraction());
}
bool USimSensorComponent::BeginPublication(ESimSensorKind Expected)
{
    if (Configuration.Kind != Expected || !bSampling || bPublished || !Manager || !Manager->CanPublish(this)) return false;
    bPublished = true; ++Status.SampleCount; Status.LastTimeUs = SamplingTimeUs; Status.Diagnostic.Reset(); return true;
}
void USimSensorComponent::Stamp(FGuid& Vehicle, FString& Sensor, int64& Time)
{
    Vehicle = Manager->VehicleId; Sensor = Configuration.SensorId; Time = SamplingTimeUs;
}
bool USimSensorComponent::PublishGpsMeasurement(FGpsMeasurement M)
{
    if (!(FMath::IsFinite(M.LatitudeDeg) && FMath::Abs(M.LatitudeDeg) <= 90 && FMath::IsFinite(M.LongitudeDeg) && FMath::Abs(M.LongitudeDeg) <= 180 && FMath::IsFinite(M.AltitudeM) && !M.VelocityNedMps.ContainsNaN())) { SetDiagnostic(TEXT("Invalid Gps measurement.")); return false; }
    if (!BeginPublication(ESimSensorKind::Gps)) return false;
    Stamp(M.VehicleId, M.SensorId, M.TimeUs); Status.LastGps = MoveTemp(M);
    Manager->Publish(Status.LastGps); return true;
}
bool USimSensorComponent::PublishBarometerMeasurement(FBarometerMeasurement M)
{
    if (!(M.bValid && FMath::IsFinite(M.PressureVariancePa2) && M.PressureVariancePa2 >= 0 && FMath::IsFinite(M.GazeboReportedVariance) && M.GazeboReportedVariance >= 0 && FMath::IsFinite(M.PressurePa) && M.PressurePa > 0 && FMath::IsFinite(M.TemperatureK) && M.TemperatureK > 0 && FMath::IsFinite(M.PressureAltitudeM))) { SetDiagnostic(TEXT("Invalid Barometer measurement.")); return false; }
    if (!BeginPublication(ESimSensorKind::Barometer)) return false;
    Stamp(M.VehicleId, M.SensorId, M.TimeUs); Status.LastBarometer = MoveTemp(M);
    Manager->Publish(Status.LastBarometer); return true;
}
bool USimSensorComponent::PublishMagnetometerMeasurement(FMagnetometerMeasurement M)
{
    if (!(!M.FieldFrdTesla.ContainsNaN())) { SetDiagnostic(TEXT("Invalid Magnetometer measurement.")); return false; }
    if (!BeginPublication(ESimSensorKind::Magnetometer)) return false;
    Stamp(M.VehicleId, M.SensorId, M.TimeUs); Status.LastMagnetometer = MoveTemp(M);
    Manager->Publish(Status.LastMagnetometer); return true;
}
bool USimSensorComponent::PublishAirspeedMeasurement(FAirspeedMeasurement M)
{
    if (!(M.bValid && FMath::IsFinite(M.TemperatureK) && M.TemperatureK > 0 && FMath::IsFinite(M.AirDensityKgM3) && M.AirDensityKgM3 > 0 && !M.RelativeAirVelocityFrdMps.ContainsNaN() && FMath::IsFinite(M.DifferentialPressurePa) && FMath::IsFinite(M.IndicatedAirspeedMps) && FMath::IsFinite(M.TrueAirspeedMps))) { SetDiagnostic(TEXT("Invalid Airspeed measurement.")); return false; }
    if (!BeginPublication(ESimSensorKind::Airspeed)) return false;
    Stamp(M.VehicleId, M.SensorId, M.TimeUs); Status.LastAirspeed = MoveTemp(M);
    Manager->Publish(Status.LastAirspeed); return true;
}
bool USimSensorComponent::PublishLidarMeasurement(FLidarMeasurement M)
{
    const bool Gpu=Configuration.Kind==ESimSensorKind::GpuLidar || Configuration.Kind==ESimSensorKind::RayLidar;
    if (!M.Validate() || (Gpu&&!M.bHasScanMetadata) || (M.bHasScanMetadata && (!M.MatchesConfiguration(Configuration)
        || (Gpu?(M.TimeUs>SamplingTimeUs||(Status.SampleCount>0&&M.TimeUs<=Status.LastTimeUs)):M.TimeUs!=SamplingTimeUs))))
    { SetDiagnostic(TEXT("Invalid, stale or mismatched LiDAR measurement.")); return false; }
    if (!BeginPublication(Gpu?Configuration.Kind:ESimSensorKind::Lidar)) return false;
    const int64 Capture=Gpu?M.TimeUs:SamplingTimeUs;
    Stamp(M.VehicleId,M.SensorId,M.DeliveryTimeUs);M.TimeUs=Capture;Status.LastTimeUs=Capture;Status.LastLidar=MoveTemp(M);
    Status.Diagnostic=Status.LastLidar.Diagnostic;
    Manager->Publish(Status.LastLidar);return true;
}
bool USimSensorComponent::PublishContactMeasurement(FContactMeasurement M)
{
    if (!M.Validate()) { SetDiagnostic(TEXT("Invalid contact measurement."));return false; }
    if (!BeginPublication(ESimSensorKind::Contact)) return false;
    Stamp(M.VehicleId, M.SensorId, M.TimeUs); Status.Diagnostic=M.Diagnostic;Status.LastContact = MoveTemp(M);
    Manager->Publish(Status.LastContact); return true;
}
bool USimSensorComponent::PublishImageMeasurement(FImageMeasurement M)
{
    const bool HasPixels=!M.Pixels.IsEmpty();const int64 Size=int64(M.Width)*M.Height;
    const bool Depth=Configuration.Kind==ESimSensorKind::DepthCamera;
    const bool Wide=Configuration.Kind==ESimSensorKind::WideAngleCamera;
    if(M.Width<1||M.Height<1||Size>8388608||M.bDepth!=Depth
        ||(HasPixels&&(static_cast<uint8>(M.PixelFormat)>static_cast<uint8>(ECameraPixelFormat::Depth32f)
            ||(M.PixelFormat==ECameraPixelFormat::Depth32f)!=Depth
            ||M.RowStrideBytes!=M.Width*XoviumSensors::CameraBytesPerPixel(M.PixelFormat)
            ||M.Pixels.Num()!=int64(M.RowStrideBytes)*M.Height||M.TimeUs<0||M.TimeUs>SamplingTimeUs
            ||(Status.SampleCount>0&&M.TimeUs<=Status.LastTimeUs)||!M.Calibration.Validate()))
        ||(HasPixels&&(!M.Calibration.Distortion.Same(Configuration.Camera.Distortion)||M.Calibration.VisibilityMask!=Configuration.Camera.VisibilityMask))
        ||M.Calibration.bWideAngle!=Wide
        ||(Wide&&(!HasPixels||M.Width!=Configuration.ImageWidth||M.Height!=Configuration.ImageHeight||M.PixelFormat!=Configuration.Camera.ColorFormat
            ||M.Calibration.Lens.Width!=M.Width||M.Calibration.Lens.Height!=M.Height||M.Calibration.Lens.HorizontalFovRad!=Configuration.HorizontalFovRad
            ||!M.Calibration.Lens.Lens.SameProjection(Configuration.WideAngle)||M.CapturePositionNedM.ContainsNaN()||M.CaptureFrdToNed.ContainsNaN()||!M.CaptureFrdToNed.IsNormalized()))
        ||(!HasPixels&&!M.Texture))
    {SetDiagnostic(TEXT("Invalid or stale camera image/encoding/calibration."));return false;}
    if(!BeginPublication(Wide?ESimSensorKind::WideAngleCamera:Depth?ESimSensorKind::DepthCamera:ESimSensorKind::Camera))return false;
    const int64 CaptureTime=HasPixels?M.TimeUs:SamplingTimeUs;Stamp(M.VehicleId,M.SensorId,M.DeliveryTimeUs);M.TimeUs=CaptureTime;
    Status.LastTimeUs=CaptureTime;Status.LastImage=MoveTemp(M);Manager->Publish(Status.LastImage);return true;
}

bool USimSensorComponent::PublishAltimeterMeasurement(FAltimeterMeasurement M)
{
    if (!FMath::IsFinite(M.VerticalPositionM) || !FMath::IsFinite(M.VerticalVelocityMps) || !FMath::IsFinite(M.VerticalReferenceM))
    { SetDiagnostic(TEXT("Invalid altimeter measurement.")); return false; }
    if (!BeginPublication(ESimSensorKind::Altimeter)) return false;
    Stamp(M.VehicleId, M.SensorId, M.TimeUs); Status.LastAltimeter = MoveTemp(M);
    Manager->Publish(Status.LastAltimeter); return true;
}
double USimSensorComponent::ApplyConfiguredNoise(FName Channel, double Input, double Dt, double LegacyStdDev)
{
    const auto* Config = Configuration.NoiseModels.Find(Channel);
    if (!Config) return Input + GaussianNoise(LegacyStdDev);
    auto* Model = NoiseStates.Find(Channel);
    if (!Model)
    {
        Model = &NoiseStates.Add(Channel);
        Model->Reset(*Config, ActiveNoiseSeed ^ static_cast<int32>(FCrc::StrCrc32(*Channel.ToString().ToLower())));
    }
    else { FString Error; if (!Model->Configure(*Config, Error)) { SetDiagnostic(Error); return Input; } }
    return Model->Apply(Input, Dt);
}

bool USimSensorComponent::PublishDvlMeasurement(FDvlMeasurement M)
{
    if (!M.Validate()) { SetDiagnostic(TEXT("Invalid DVL measurement."));return false; }
    if (M.Estimates.IsEmpty()) { SetDiagnostic(TEXT("No DVL tracking mode produced an estimate."));return false; }
    if (!BeginPublication(ESimSensorKind::Dvl)) return false;
    Stamp(M.VehicleId,M.SensorId,M.TimeUs);Status.LastDvl=MoveTemp(M);Manager->Publish(Status.LastDvl);return true;
}

bool USimSensorComponent::PublishForceTorqueMeasurement(FForceTorqueMeasurement M)
{
    if (!M.Validate()) { SetDiagnostic(TEXT("Invalid force-torque measurement."));return false; }
    if (!BeginPublication(ESimSensorKind::ForceTorque)) return false;
    Stamp(M.VehicleId,M.SensorId,M.TimeUs);Status.Diagnostic=M.Diagnostic;Status.LastForceTorque=MoveTemp(M);Manager->Publish(Status.LastForceTorque);return true;
}

bool USimSensorComponent::PublishOpticalFlowMeasurement(FOpticalFlowMeasurement M)
{
    if(!M.Validate()||M.TimeUs>SamplingTimeUs||(Status.SampleCount>0&&M.TimeUs<=Status.LastTimeUs)
        ||M.Width!=Configuration.ImageWidth||M.Height!=Configuration.ImageHeight)
    {SetDiagnostic(TEXT("Invalid, stale or mismatched optical flow frame."));return false;}
    if(!BeginPublication(ESimSensorKind::OpticalFlow))return false;
    Stamp(M.VehicleId,M.SensorId,M.DeliveryTimeUs);Status.LastTimeUs=M.TimeUs;Status.Diagnostic=M.Diagnostic;
    Status.LastOpticalFlow=MoveTemp(M);Manager->Publish(Status.LastOpticalFlow);return true;
}
bool USimSensorComponent::PublishOpticalTactileMeasurement(FOpticalTactileMeasurement M)
{
    if(!M.Validate()||M.TimeUs>SamplingTimeUs||(Status.SampleCount>0&&M.TimeUs<=Status.LastTimeUs))
    {SetDiagnostic(TEXT("Invalid or stale optical tactile image."));return false;}
    if(!BeginPublication(ESimSensorKind::OpticalTactile))return false;
    const int64 CaptureTime=M.TimeUs;Stamp(M.VehicleId,M.SensorId,M.DeliveryTimeUs);M.TimeUs=CaptureTime;
    Status.LastTimeUs=CaptureTime;Status.LastOpticalTactile=MoveTemp(M);Manager->Publish(Status.LastOpticalTactile);return true;
}

namespace
{
bool CompleteCameraImage(const FImageMeasurement& M,bool Depth)
{
    return M.Width>0&&M.Height>0&&int64(M.Width)*M.Height<=8388608&&M.bDepth==Depth&&M.PixelFormat==(Depth?ECameraPixelFormat::Depth32f:ECameraPixelFormat::Rgb8)&&M.RowStrideBytes==M.Width*(Depth?4:3)&&M.Pixels.Num()==int64(M.RowStrideBytes)*M.Height&&M.TimeUs>=0&&M.Calibration.Validate()&&!M.Calibration.Distortion.bApplyToImage&&!M.CapturePositionNedM.ContainsNaN()&&!M.CaptureFrdToNed.ContainsNaN()&&M.CaptureFrdToNed.IsNormalized();
}
bool SameCalibration(const FCameraCalibration& A,const FCameraCalibration& B)
{
    const auto& X=A.Effective;const auto& Y=B.Effective;return X.Fx==Y.Fx&&X.Fy==Y.Fy&&X.Cx==Y.Cx&&X.Cy==Y.Cy&&X.Skew==Y.Skew&&A.OpticalFrameId==B.OpticalFrameId&&A.Distortion.Same(B.Distortion)&&A.VisibilityMask==B.VisibilityMask;
}
bool MatchingCloud(const FImageMeasurement& Image,const FOrganizedPointCloudMeasurement& Cloud)
{
    return Cloud.Validate()&&Cloud.Width==Image.Width&&Cloud.Height==Image.Height&&Cloud.TimeUs==Image.TimeUs&&SameCalibration(Cloud.Calibration,Image.Calibration)&&Cloud.CapturePositionNedM.Equals(Image.CapturePositionNedM,1.e-9)&&Cloud.CaptureFrdToNed.Equals(Image.CaptureFrdToNed,1.e-9);
}
}
FGuid USimSensorComponent::GetSensorVehicleId() const{return Manager?Manager->VehicleId:FGuid();}
bool USimSensorComponent::IsManagedSensor() const{return IsValid(this)&&Manager&&Manager->CanPublish(this);}
bool USimSensorComponent::CanContinueSampling() const{return IsManagedSensor()&&Configuration.bEnabled;}
bool USimSensorComponent::PublishDepthFrame(FImageMeasurement Depth,FOrganizedPointCloudMeasurement Cloud)
{
    if(!CompleteCameraImage(Depth,true)||!MatchingCloud(Depth,Cloud)||Depth.TimeUs>SamplingTimeUs||(Status.SampleCount>0&&Depth.TimeUs<=Status.LastTimeUs)){SetDiagnostic(TEXT("Invalid, mismatched or stale depth/cloud frame."));return false;}
    if(!BeginPublication(ESimSensorKind::DepthCamera))return false;
    Stamp(Depth.VehicleId,Depth.SensorId,Depth.DeliveryTimeUs);Stamp(Cloud.VehicleId,Cloud.SensorId,Cloud.DeliveryTimeUs);
    Status.LastTimeUs=Depth.TimeUs;Status.LastImage=MoveTemp(Depth);Status.LastPointCloud=MoveTemp(Cloud);Manager->Publish(Status.LastImage);
    if(CanContinueSampling())Manager->Publish(Status.LastPointCloud);return true;
}
bool USimSensorComponent::PublishRgbdMeasurement(FRgbdMeasurement M)
{
    const auto& C=M.Color;const auto& D=M.Depth;
    if(!CompleteCameraImage(C,false)||!CompleteCameraImage(D,true)||C.Width!=D.Width||C.Height!=D.Height||C.TimeUs!=D.TimeUs||!SameCalibration(C.Calibration,D.Calibration)||!C.CapturePositionNedM.Equals(D.CapturePositionNedM,1.e-9)||!C.CaptureFrdToNed.Equals(D.CaptureFrdToNed,1.e-9)||(M.bHasPointCloud&&!MatchingCloud(D,M.PointCloud))||C.TimeUs>SamplingTimeUs||(Status.SampleCount>0&&C.TimeUs<=Status.LastTimeUs)){SetDiagnostic(TEXT("Invalid, mismatched or stale RGBD capture."));return false;}
    if(!BeginPublication(ESimSensorKind::RgbdCamera))return false;
    M.TimeUs=C.TimeUs;M.SkippedCaptures=FMath::Max(C.SkippedCaptures,D.SkippedCaptures);Stamp(M.VehicleId,M.SensorId,M.DeliveryTimeUs);
    Stamp(M.Color.VehicleId,M.Color.SensorId,M.Color.DeliveryTimeUs);Stamp(M.Depth.VehicleId,M.Depth.SensorId,M.Depth.DeliveryTimeUs);
    if(M.bHasPointCloud)Stamp(M.PointCloud.VehicleId,M.PointCloud.SensorId,M.PointCloud.DeliveryTimeUs);
    Status.LastTimeUs=M.TimeUs;Status.LastRgbd=MoveTemp(M);Manager->Publish(Status.LastRgbd);
    if(CanContinueSampling()&&Status.LastRgbd.bHasPointCloud)Manager->Publish(Status.LastRgbd.PointCloud);return true;
}

bool USimSensorComponent::PublishSegmentationMeasurement(FSegmentationMeasurement M)
{
    if(!M.Validate()||M.Width!=Configuration.ImageWidth||M.Height!=Configuration.ImageHeight||M.Mode!=Configuration.Segmentation.Mode||M.BackgroundLabel!=Configuration.Segmentation.BackgroundLabel||M.TimeUs>SamplingTimeUs||(Status.SampleCount>0&&M.TimeUs<=Status.LastTimeUs))
    {SetDiagnostic(TEXT("Invalid, mismatched or stale segmentation frame."));return false;}
    if(!BeginPublication(ESimSensorKind::SegmentationCamera))return false;
    const int64 CaptureTime=M.TimeUs;Stamp(M.VehicleId,M.SensorId,M.DeliveryTimeUs);M.TimeUs=CaptureTime;
    Status.LastTimeUs=CaptureTime;Status.LastSegmentation=MoveTemp(M);Manager->Publish(Status.LastSegmentation);return true;
}

bool USimSensorComponent::PublishBoundingBoxMeasurement(FBoundingBoxMeasurement M)
{
    if(!M.Validate()||M.Width!=Configuration.ImageWidth||M.Height!=Configuration.ImageHeight||M.Mode!=Configuration.BoundingBox.Mode||M.Rgb8.IsEmpty()==Configuration.BoundingBox.bPublishImage||M.bHasOverlay!=Configuration.BoundingBox.bDrawBoxes||M.TimeUs>SamplingTimeUs||(Status.SampleCount>0&&M.TimeUs<=Status.LastTimeUs))
    {SetDiagnostic(TEXT("Invalid, mismatched or stale bounding-box frame."));return false;}
    for(const auto& B:M.Boxes)if(B.VisiblePixels<Configuration.BoundingBox.MinimumVisiblePixels||(!Configuration.BoundingBox.Classes.IsEmpty()&&!Configuration.BoundingBox.Classes.Contains(B.Object.ClassId))){SetDiagnostic(TEXT("Bounding-box frame violates configured detection filters."));return false;}
    if(!BeginPublication(ESimSensorKind::BoundingBoxCamera))return false;
    const int64 CaptureTime=M.TimeUs;Stamp(M.VehicleId,M.SensorId,M.DeliveryTimeUs);M.TimeUs=CaptureTime;
    Status.LastTimeUs=CaptureTime;Status.LastBoundingBox=MoveTemp(M);Manager->Publish(Status.LastBoundingBox);return true;
}

bool USimSensorComponent::PublishThermalMeasurement(FThermalMeasurement M)
{
    if(!M.Validate()||M.Width!=Configuration.ImageWidth||M.Height!=Configuration.ImageHeight||M.PixelFormat!=Configuration.Camera.ColorFormat||M.LinearResolutionK!=Configuration.Thermal.EffectiveResolution(M.PixelFormat)||M.bGazeboHeatQuantization!=Configuration.Thermal.bGazeboHeatQuantization||M.TimeUs>SamplingTimeUs||(Status.SampleCount>0&&M.TimeUs<=Status.LastTimeUs))
    {SetDiagnostic(TEXT("Invalid, mismatched or stale thermal frame."));return false;}
    if(!BeginPublication(ESimSensorKind::ThermalCamera))return false;
    const int64 CaptureTime=M.TimeUs;Stamp(M.VehicleId,M.SensorId,M.DeliveryTimeUs);M.TimeUs=CaptureTime;
    Status.LastTimeUs=CaptureTime;Status.LastThermal=MoveTemp(M);Manager->Publish(Status.LastThermal);return true;
}

bool USimSensorComponent::SupportsTriggeredCapture(ESimSensorKind Kind)
{
    return Kind==ESimSensorKind::Camera||Kind==ESimSensorKind::DepthCamera||Kind==ESimSensorKind::RgbdCamera
        ||Kind==ESimSensorKind::SegmentationCamera||Kind==ESimSensorKind::BoundingBoxCamera
        ||Kind==ESimSensorKind::ThermalCamera||Kind==ESimSensorKind::WideAngleCamera;
}
bool USimSensorComponent::TriggerCapture(bool,int64 AtTimeUs)
{return Manager&&Manager->TriggerSensor(Configuration.SensorId,AtTimeUs);}
FCameraTriggerStatus USimSensorComponent::GetTriggerStatus() const
{auto Result=TriggerStatus;Result.bCaptureInFlight=HasPendingCapture();return Result;}
void USimSensorComponent::PrepareStep(const FSensorPhysicsState& State)
{
    if(!Manager||!Manager->CanPublish(this))return;
    PreparePhysicsState(State);
    // Ray queries finish independently of the scan clock. Publish on the first
    // completed physics step so a low scan rate does not add a full period.
    if(!Status.bRunning||(!Configuration.Camera.bTriggered && Configuration.Kind!=ESimSensorKind::RayLidar))return;
    SamplingTimeUs=State.TimeUs;bPublished=false;TGuardValue<bool> Sampling(bSampling,true);
    const bool WasPending=HasPendingCapture();
    DeliverPendingCapture(State);
    if(Configuration.Camera.bTriggered&&WasPending&&!HasPendingCapture()&&!bPublished)++TriggerStatus.Failed;
}

bool USimSensorComponent::PublishLogicalCameraMeasurement(FLogicalCameraMeasurement M)
{
    if(!M.Validate()||M.NearM!=Configuration.MinRangeM||M.FarM!=Configuration.MaxRangeM||M.HorizontalFovRad!=Configuration.HorizontalFovRad||M.AspectRatio!=Configuration.LogicalCamera.AspectRatio)
    {SetDiagnostic(TEXT("Invalid logical camera detections or mismatched frustum."));return false;}
    if(!BeginPublication(ESimSensorKind::LogicalCamera))return false;
    Stamp(M.VehicleId,M.SensorId,M.TimeUs);Status.LastLogicalCamera=MoveTemp(M);Manager->Publish(Status.LastLogicalCamera);return true;
}

bool USimSensorComponent::PublishLogicalAudioMeasurement(FLogicalAudioMeasurement M)
{
    const auto& C=Configuration.LogicalAudio;
    if(!M.Validate()||M.TimeUs!=SamplingTimeUs||M.VolumeThreshold!=C.VolumeThreshold||M.bDetectEnabled!=C.bDetect||M.bEmitEnabled!=C.bEmit){SetDiagnostic(TEXT("Invalid or mismatched logical audio measurement."));return false;}
    if(!BeginPublication(ESimSensorKind::LogicalAudio))return false;
    Stamp(M.VehicleId,M.SensorId,M.TimeUs);Status.LastLogicalAudio=MoveTemp(M);Manager->Publish(Status.LastLogicalAudio);return true;
}

bool USimSensorComponent::PublishEnvironmentalMeasurement(FEnvironmentalMeasurement M)
{
    const auto& C=Configuration.Environmental;const auto Names=C.VariableNames();bool Same=Names.Num()==M.VariableNames.Num();
    for(int32 I=0;Same&&I<Names.Num();++I)Same=Names[I].Equals(M.VariableNames[I],ESearchCase::CaseSensitive);
    if(!M.Validate()||!Same||M.TimeUs!=SamplingTimeUs||M.DatasetId!=C.DatasetId||M.Output!=C.Output||M.Transform!=C.Transform||M.VectorBasis!=C.VectorBasis||!M.FrameId.Equals(C.FrameId.IsEmpty()?Configuration.SensorId:C.FrameId,ESearchCase::CaseSensitive))
    {SetDiagnostic(TEXT("Invalid, stale or mismatched environmental measurement."));return false;}
    if(!BeginPublication(ESimSensorKind::Environmental))return false;
    Stamp(M.VehicleId,M.SensorId,M.TimeUs);Status.LastEnvironmental=MoveTemp(M);Manager->Publish(Status.LastEnvironmental);return true;
}

// The same guard as every other typed publication cancels events after removal.
bool USimSensorComponent::PublishTouchMeasurement(FTouchMeasurement M)
{
    if(!M.Validate()||M.TimeUs!=SamplingTimeUs||M.TargetSubstring!=Configuration.Touch.TargetSubstring||M.RequiredDurationSeconds!=Configuration.Touch.DurationSeconds)
    {SetDiagnostic(TEXT("Invalid or mismatched touch measurement."));return false;}
    if(!BeginPublication(ESimSensorKind::Touch))return false;
    Stamp(M.VehicleId,M.SensorId,M.TimeUs);Status.Diagnostic=M.Diagnostic;Status.LastTouch=MoveTemp(M);Manager->Publish(Status.LastTouch);return true;
}
