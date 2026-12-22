#include "SensorManagerWidget.h"
#include "LogicalAudioSensorComponent.h"
#include "TouchSensorComponent.h"
#include "SensorJson.h"
#include "SensorManagerComponent.h"
#include "SensorWorldSubsystem.h"
#include "SimSensorComponent.h"
#include "CameraSensorComponent.h"
#include "Blueprint/WidgetTree.h"
#include "Components/Border.h"
#include "Components/Button.h"
#include "Components/CheckBox.h"
#include "Components/EditableTextBox.h"
#include "Components/ScrollBox.h"
#include "Components/TextBlock.h"
#include "Components/VerticalBox.h"
#include "Components/Image.h"
#include "Components/SizeBox.h"
#include "Engine/TextureRenderTarget2D.h"
#include "Engine/Texture2D.h"
#include "RHI.h"
#include "Engine/World.h"
#include "InputCoreTypes.h"
#include "TimerManager.h"
#include "Brushes/SlateColorBrush.h"
#include <cstdlib>
#include "JsonObjectConverter.h"
#include "Serialization/JsonSerializer.h"

namespace
{
using K = ESimSensorKind;
void StyleSensorMenu(UComboBoxString* Menu)
{
    auto Style=Menu->GetWidgetStyle();
    Style.ComboButtonStyle.SetMenuBorderBrush(FSlateColorBrush(FLinearColor(.82f,.85f,.88f)));
    Menu->SetWidgetStyle(Style);
    auto Row=Menu->GetItemStyle(); Row.TextColor=FSlateColor(FLinearColor::Black); Row.SelectedTextColor=FSlateColor(FLinearColor::White);
    Menu->SetItemStyle(Row);
}
struct FNumberField { const TCHAR* Key; const TCHAR* Label; double FSimSensorConfiguration::*Member; TArray<K> Kinds; };
const TArray<FNumberField> Numbers = {
    {TEXT("rate"), TEXT("Update rate (Hz; limited by physics rate)"), &FSimSensorConfiguration::UpdateRateHz, {}},
    {TEXT("baro_reference"), TEXT("Added pressure reference altitude (m)"), &FSimSensorConfiguration::BarometerReferenceAltitudeM, {K::Barometer}},
    {TEXT("alt_position_noise"), TEXT("Vertical position noise (m)"), &FSimSensorConfiguration::AltimeterPositionNoiseM, {K::Altimeter}},
    {TEXT("alt_velocity_noise"), TEXT("Vertical velocity noise (m/s)"), &FSimSensorConfiguration::AltimeterVelocityNoiseMps, {K::Altimeter}},
    {TEXT("accel_noise"), TEXT("Acceleration noise (m/s²)"), &FSimSensorConfiguration::AccelNoiseStdDev, {K::Imu}},
    {TEXT("gyro_noise"), TEXT("Gyro noise (rad/s)"), &FSimSensorConfiguration::GyroNoiseStdDev, {K::Imu}},
    {TEXT("noise"), TEXT("Noise standard deviation (selected measurement units)"), &FSimSensorConfiguration::NoiseStdDev, {K::Barometer,K::Airspeed,K::Magnetometer,K::Lidar,K::GpuLidar,K::RayLidar,K::Dvl,K::Environmental}},
    {TEXT("bias"), TEXT("Constant bias (selected measurement units)"), &FSimSensorConfiguration::Bias, {K::Barometer,K::Airspeed,K::Lidar,K::GpuLidar,K::RayLidar,K::Environmental}},
    {TEXT("position_noise"), TEXT("Position noise (m)"), &FSimSensorConfiguration::PositionNoiseM, {K::Gps}},
    {TEXT("velocity_noise"), TEXT("Velocity noise (m/s)"), &FSimSensorConfiguration::VelocityNoiseMps, {K::Gps}},
    {TEXT("fov"), TEXT("Horizontal field of view (radians)"), &FSimSensorConfiguration::HorizontalFovRad, {K::OpticalFlow,K::LogicalCamera,K::Camera,K::DepthCamera,K::RgbdCamera,K::SegmentationCamera,K::BoundingBoxCamera,K::ThermalCamera,K::WideAngleCamera,K::OpticalTactile}},
    {TEXT("min_range"), TEXT("Near clip / minimum range (m)"), &FSimSensorConfiguration::MinRangeM, {K::OpticalFlow,K::LogicalCamera,K::Camera,K::DepthCamera,K::RgbdCamera,K::SegmentationCamera,K::BoundingBoxCamera,K::ThermalCamera,K::WideAngleCamera,K::OpticalTactile,K::Lidar,K::GpuLidar,K::RayLidar}},
    {TEXT("max_range"), TEXT("Far clip / maximum range (m)"), &FSimSensorConfiguration::MaxRangeM, {K::OpticalFlow,K::LogicalCamera,K::Camera,K::DepthCamera,K::RgbdCamera,K::SegmentationCamera,K::BoundingBoxCamera,K::ThermalCamera,K::WideAngleCamera,K::OpticalTactile,K::Lidar,K::GpuLidar,K::RayLidar}},
    {TEXT("hmin"), TEXT("Horizontal minimum angle FLU (radians)"), &FSimSensorConfiguration::HorizontalMinRad, {K::Lidar,K::GpuLidar,K::RayLidar}},
    {TEXT("hmax"), TEXT("Horizontal maximum angle FLU (radians)"), &FSimSensorConfiguration::HorizontalMaxRad, {K::Lidar,K::GpuLidar,K::RayLidar}},
    {TEXT("vmin"), TEXT("Vertical minimum angle FLU (radians)"), &FSimSensorConfiguration::VerticalMinRad, {K::Lidar,K::GpuLidar,K::RayLidar}},
    {TEXT("vmax"), TEXT("Vertical maximum angle FLU (radians)"), &FSimSensorConfiguration::VerticalMaxRad, {K::Lidar,K::GpuLidar,K::RayLidar}}
};
struct FIntegerField { const TCHAR* Key; const TCHAR* Label; int32 FSimSensorConfiguration::*Member; TArray<K> Kinds; };
const TArray<FIntegerField> Integers = {
    {TEXT("seed"), TEXT("Random seed (takes effect on Reset)"), &FSimSensorConfiguration::Seed, {K::OpticalFlow,K::Environmental,K::Imu,K::Gps,K::Barometer,K::Magnetometer,K::Airspeed,K::Lidar,K::GpuLidar,K::RayLidar,K::Altimeter,K::Dvl,K::ForceTorque,K::Contact,K::OpticalTactile,K::Camera,K::DepthCamera,K::RgbdCamera,K::ThermalCamera,K::WideAngleCamera}},
    {TEXT("width"), TEXT("Image width (pixels)"), &FSimSensorConfiguration::ImageWidth, {K::OpticalFlow,K::Camera,K::DepthCamera,K::RgbdCamera,K::SegmentationCamera,K::BoundingBoxCamera,K::ThermalCamera,K::WideAngleCamera,K::OpticalTactile}},
    {TEXT("height"), TEXT("Image height (pixels)"), &FSimSensorConfiguration::ImageHeight, {K::OpticalFlow,K::Camera,K::DepthCamera,K::RgbdCamera,K::SegmentationCamera,K::BoundingBoxCamera,K::ThermalCamera,K::WideAngleCamera,K::OpticalTactile}},
    {TEXT("hsamples"), TEXT("Horizontal samples"), &FSimSensorConfiguration::HorizontalSamples, {K::Lidar,K::GpuLidar,K::RayLidar}},
    {TEXT("vsamples"), TEXT("Vertical samples"), &FSimSensorConfiguration::VerticalSamples, {K::Lidar,K::GpuLidar,K::RayLidar}}
};
struct FVectorField { const TCHAR* Key; const TCHAR* Label; FVector FSimSensorConfiguration::*Member; TArray<K> Kinds; };
const TArray<FVectorField> Vectors = {
    {TEXT("position"), TEXT("Mount FLU x, y, z (m)"), &FSimSensorConfiguration::PositionFluM, {}},
    {TEXT("imu_reference_rpy"), TEXT("Custom reference to NED roll, pitch, yaw (radians)"), &FSimSensorConfiguration::ImuCustomReferenceRpyNedRad, {K::Imu}},
    {TEXT("rotation"), TEXT("Mount FLU roll, pitch, yaw (radians)"), &FSimSensorConfiguration::RotationFluRad, {}},
    {TEXT("accel_bias"), TEXT("Acceleration bias FRD x, y, z (m/s²)"), &FSimSensorConfiguration::AccelBiasFrd, {K::Imu}},
    {TEXT("gyro_bias"), TEXT("Gyro bias FRD x, y, z (rad/s)"), &FSimSensorConfiguration::GyroBiasFrd, {K::Imu}},
    {TEXT("mag_bias"), TEXT("Magnetic bias FRD x, y, z (tesla)"), &FSimSensorConfiguration::MagneticBiasTesla, {K::Magnetometer}}
};
bool Applies(const TArray<K>& Kinds, K Kind) { return Kinds.IsEmpty() || Kinds.Contains(Kind); }
FString VectorText(const FVector& V) { return FString::Printf(TEXT("%.8g, %.8g, %.8g"), V.X, V.Y, V.Z); }
bool Number(const FString& Text, double& Value)
{
    const FString Trimmed = Text.TrimStartAndEnd(); if (Trimmed.IsEmpty()) return false;
    FTCHARToUTF8 Utf8(*Trimmed); char* End = nullptr; Value = std::strtod(Utf8.Get(), &End);
    return End != Utf8.Get() && *End == 0 && FMath::IsFinite(Value);
}
bool VectorValue(const FString& Text, FVector& Value)
{
    TArray<FString> Parts; Text.ParseIntoArray(Parts, TEXT(","), false); if (Parts.Num() != 3) return false;
    for (int32 I = 0; I < 3; ++I) if (!Number(Parts[I], Value[I])) return false; return true;
}
}
UButton* USensorManagerWidget::Button(UVerticalBox* Parent, const FString& Label)
{
    auto* B = WidgetTree->ConstructWidget<UButton>(); auto* Text = WidgetTree->ConstructWidget<UTextBlock>(); Text->SetText(FText::FromString(Label));
    auto Font = Text->GetFont(); Font.Size = 16; Text->SetFont(Font); Text->SetColorAndOpacity(FSlateColor(FLinearColor::Black));
    B->AddChild(Text); Parent->AddChildToVerticalBox(B); return B;
}
void USensorManagerWidget::Field(UVerticalBox* Parent, FName Key, const FString& Label)
{
    auto* Row = WidgetTree->ConstructWidget<UVerticalBox>(); Rows.Add(Key, Row); Parent->AddChildToVerticalBox(Row);
    auto* Text = WidgetTree->ConstructWidget<UTextBlock>(); Text->SetText(FText::FromString(Label)); Text->SetAutoWrapText(true);
    auto Font = Text->GetFont(); Font.Size = 16; Text->SetFont(Font); Row->AddChildToVerticalBox(Text);
    auto* Edit = WidgetTree->ConstructWidget<UEditableTextBox>(); Edit->WidgetStyle.SetFont(Font); Edit->SetForegroundColor(FLinearColor::Black);
    Fields.Add(Key, Edit); Row->AddChildToVerticalBox(Edit);
}
TSharedRef<SWidget> USensorManagerWidget::RebuildWidget()
{
    if (!WidgetTree) WidgetTree = NewObject<UWidgetTree>(this);
    auto* Border = WidgetTree->ConstructWidget<UBorder>(); Border->SetBrushColor(FLinearColor(.025f,.04f,.06f,.98f)); Border->SetPadding(FMargin(16));
    auto* Scroll = WidgetTree->ConstructWidget<UScrollBox>(); Border->AddChild(Scroll);
    auto* Box = WidgetTree->ConstructWidget<UVerticalBox>(); Scroll->AddChild(Box);
    auto* Title = WidgetTree->ConstructWidget<UTextBlock>(); Title->SetText(FText::FromString(OnFlightRoutingAction.IsBound()?TEXT("XOVIUM SENSOR MANAGER — F4 to close\nSimulation measurements · selected PX4 sources shown below"):TEXT("XOVIUM SENSOR MANAGER — F4 to close\nSimulation only · existing PX4 flight sensors continue")));
    auto Font = Title->GetFont(); Font.Size = 18; Title->SetFont(Font); Title->SetAutoWrapText(true); Box->AddChildToVerticalBox(Title);
    Button(Box,TEXT("Close"))->OnClicked.AddDynamic(this,&USensorManagerWidget::Close);
    Selection = WidgetTree->ConstructWidget<UComboBoxString>(); StyleSensorMenu(Selection); Box->AddChildToVerticalBox(Selection); Selection->OnSelectionChanged.AddDynamic(this,&USensorManagerWidget::SelectionChanged);
    AddKind = WidgetTree->ConstructWidget<UComboBoxString>(); StyleSensorMenu(AddKind);
    for (uint8 I=0; I<=static_cast<uint8>(K::RayLidar); ++I)
    {
        const auto Kind=static_cast<K>(I);
        if(Kind!=K::RayLidar || USensorManagerComponent::ClassForKind(Kind)) AddKind->AddOption(XoviumSensors::KindName(Kind));
    }
    AddKind->SetSelectedOption(TEXT("barometer")); Box->AddChildToVerticalBox(AddKind);
    Button(Box,TEXT("+ Add selected sensor type"))->OnClicked.AddDynamic(this,&USensorManagerWidget::AddSensor);
    Button(Box,TEXT("Remove selected sensor"))->OnClicked.AddDynamic(this,&USensorManagerWidget::Remove);
    Enabled = WidgetTree->ConstructWidget<UCheckBox>(); auto* Label = WidgetTree->ConstructWidget<UTextBlock>(); Label->SetText(FText::FromString(TEXT("Enabled (apply to change)")));
    Font.Size=16; Label->SetFont(Font); Enabled->AddChild(Label); Box->AddChildToVerticalBox(Enabled);
    Fields.Reset(); Rows.Reset();
    Field(Box,TEXT("recording"),TEXT("Recording options (JSON): sessionName, sensorIds, bRecordPhysics, maxQueuedMiB, maxRecordMiB, maxFileMiB. Default: this vehicle, all sensors; vehicleIds:[] records all vehicles."));
    Fields[TEXT("recording")]->SetText(FText::FromString(TEXT("{}")));
    Button(Box,TEXT("Start typed recording"))->OnClicked.AddDynamic(this,&USensorManagerWidget::StartRecording);
    Button(Box,TEXT("Stop recording and finish file"))->OnClicked.AddDynamic(this,&USensorManagerWidget::StopRecording);
    RecordingStatus=WidgetTree->ConstructWidget<UTextBlock>();RecordingStatus->SetAutoWrapText(true);Box->AddChildToVerticalBox(RecordingStatus);
    FlightRoutingBox=WidgetTree->ConstructWidget<UVerticalBox>();Box->AddChildToVerticalBox(FlightRoutingBox);
    FlightRoutingBox->SetVisibility(OnFlightRoutingAction.IsBound()?ESlateVisibility::Visible:ESlateVisibility::Collapsed);
    Field(FlightRoutingBox,TEXT("flight_routing"),TEXT("PX4 routing (JSON): bEnabled, imuId, gpsId, magnetometerId, barometerId, airspeedId, distanceId, distanceRayIndex, opticalFlowId. Flow requires a downward mount and PX4 SENS_FLOW_ROT=0. Blank IDs keep bridge defaults where available. Enabling uses selected sensors as flight inputs."));
    Button(FlightRoutingBox,TEXT("Apply PX4 routing"))->OnClicked.AddDynamic(this,&USensorManagerWidget::ApplyFlightRouting);
    Button(FlightRoutingBox,TEXT("Save PX4 routing profile"))->OnClicked.AddDynamic(this,&USensorManagerWidget::SaveFlightRouting);
    Button(FlightRoutingBox,TEXT("Load PX4 routing profile"))->OnClicked.AddDynamic(this,&USensorManagerWidget::LoadFlightRouting);
    FlightRoutingStatus=WidgetTree->ConstructWidget<UTextBlock>();FlightRoutingStatus->SetAutoWrapText(true);FlightRoutingBox->AddChildToVerticalBox(FlightRoutingStatus);
    Field(Box,TEXT("name"),TEXT("Name"));
    for (const auto& F : Numbers) Field(Box,F.Key,F.Label);
    for (const auto& F : Vectors) Field(Box,F.Key,F.Label);
    for (const auto& F : Integers) Field(Box,F.Key,F.Label);
    Field(Box,TEXT("atmosphere_altitude"),TEXT("Atmosphere altitude: geographic (AMSL) or world (Gazebo)"));
    Field(Box,TEXT("alt_reference"),TEXT("Vertical reference: auto, or world up height in metres"));
    Field(Box,TEXT("noise_models"),TEXT("SDF noise overrides (JSON by channel; startup bias changes require Reset)"));
    Field(Box,TEXT("imu_orientation"),TEXT("Orientation: Ned, Enu, Nwu, Initial, Custom, or Disabled"));
    Field(Box,TEXT("gps_frame"),TEXT("Georeference: bridge_local (terrain/PX4), or wgs84 (ECEF tangent plane)"));
    Field(Box,TEXT("real_gps"),TEXT("Real GPS receiver (JSON; bEnabled=true uses receiver errors instead of scalar GPS noise)"));
    Field(Box,TEXT("force_torque"),TEXT("Force-torque (JSON: constraint name/tag, frame, direction, joint-relative mount, N / N·m noise and biases)"));
    Field(Box,TEXT("dvl"),TEXT("DVL beams, tracking and water source (JSON; radians, metres; table values ENU m/s)"));
    Field(Box,TEXT("camera"),TEXT("Camera (JSON: bTriggered enables external capture; colorFormat, intrinsics/projection, opticalFrameId, noiseMean/stdDev, bHideOwner, bPublishPointCloud, RGBD depth clips)"));
    Field(Box,TEXT("segmentation"),TEXT("Segmentation (JSON: mode Semantic/Panoptic, backgroundLabel, backgroundColorSrgb, bPublishColoredMap). Label world objects with Sensor Label components."));
    Field(Box,TEXT("bounding_box"),TEXT("Bounding boxes (JSON: mode Visible2D/Full2D/Oriented3D, classes, minimumVisiblePixels, bPublishImage, bDrawBoxes). Class 255 is background."));
    Field(Box,TEXT("rt_lidar"),TEXT("Hardware ray tracing (JSON) — divergenceMrad, subRays, maxReturns, resolutionM, threshold, extinctionPerM, visibilityMask, bStrongest"));
    Field(Box,TEXT("gpu_lidar"),TEXT("GPU LiDAR (JSON: faceSize 0=automatic or 128/256/512/1024, visibilityMask unsigned 32-bit). Requires GPU rendering."));
    Field(Box,TEXT("lidar"),TEXT("LiDAR (JSON: frameId, bPublishPointCloud, bIgnoreOwner). CPU rays also use bTraceComplex and collisionChannel; GPU scans use rendered visibility. Invalid returns are infinite; use Hits/Read Lidar Point. Range noise channel: range."));
    Field(Box,TEXT("environmental"),TEXT("Environment (JSON: datasetId, datasetFile or datasetAsset, fileFormat Json/Csv, csv {timeColumn, xColumn, yColumn, zColumn, coordinates, bStaticTime}, output Scalar/Vector3, scalarVariable or variableX/Y/Z, vectorBasis, vectorHeadingRad, transform, frameId). Variable names are case-sensitive. Noise/bias are optional native extensions in field units."));
    Field(Box,TEXT("logical_audio"),TEXT("Logical audio (JSON: bDetect, volumeThreshold, bEmit, bPlayOnStart, emissionVolume, innerRadiusM, falloffDistanceM, playDurationSeconds, frameId). Levels 0–1; duration 0 plays indefinitely."));
    Field(Box,TEXT("logical_camera"),TEXT("Logical camera (JSON: aspectRatio, bIncludeOwner, frameId). Detects model origins; CPU only, no occlusion/image rendering."));
    Field(Box,TEXT("wide_angle"),TEXT("Wide-angle lens (JSON: model, bScaleToHorizontalFov, cutoffAngleRad, environmentSize, c1/c2/c3, focalScale, function). Use Get Lens Ray for calibrated FRD rays; pinhole intrinsics are metadata only."));
    Field(Box,TEXT("thermal"),TEXT("Thermal (JSON: bUseWorldAmbient, ambientTemperatureK/rangeK, min/maxTemperatureK, linearResolutionK, noiseStdDevK, biasK, bGazeboHeatQuantization). Camera colorFormat: Mono8 or Mono16. Author objects with Thermal Surface components."));
    Field(Box,TEXT("optical_tactile"),TEXT("Optical tactile (JSON: sensorSizeM, cameraOffsetM, extendedSensingM, pixelStride, depthNoiseStdDevM)"));
    Field(Box,TEXT("optical_flow"),TEXT("Optical flow (JSON: outputRateHz, features, confidenceMultiplier, bGyroEnabled, bExternalImages). Update rate controls Mono8 image capture; output rate controls integrated flow. PX4/Gazebo Classic extension."));
    Field(Box,TEXT("touch"),TEXT("Touch (JSON: targetSubstring, durationSeconds, bInitiallyArmed). Case-sensitive collision path match; one event after strictly exceeding the duration, then disarms. Checks each physics step; rate controls status updates. No measurement noise."));
    Field(Box,TEXT("contact"),TEXT("Contact manifold (JSON: collision filters, point limit, empty publication, optional m/N noise)"));
    Field(Box,TEXT("collision"),TEXT("Collision component name/tag (blank = vehicle body)"));
    Button(Box,TEXT("Apply configuration"))->OnClicked.AddDynamic(this,&USensorManagerWidget::Apply);
    Field(Box,TEXT("trigger_time"),TEXT("Capture time: next, or absolute simulation microseconds. Set camera bTriggered=true and Apply first."));
    TriggerButton=Button(Box,TEXT("Trigger selected camera"));TriggerButton->OnClicked.AddDynamic(this,&USensorManagerWidget::TriggerSelected);
    TriggerGroupButton=Button(Box,TEXT("Trigger all enabled triggered cameras together"));TriggerGroupButton->OnClicked.AddDynamic(this,&USensorManagerWidget::TriggerGroup);
    TouchArmButton=Button(Box,TEXT("Arm / restart touch timer"));TouchArmButton->OnClicked.AddDynamic(this,&USensorManagerWidget::ArmTouch);
    TouchDisarmButton=Button(Box,TEXT("Disarm touch"));TouchDisarmButton->OnClicked.AddDynamic(this,&USensorManagerWidget::DisarmTouch);
    AudioPlayButton=Button(Box,TEXT("Play logical audio source"));AudioPlayButton->OnClicked.AddDynamic(this,&USensorManagerWidget::PlayAudio);
    AudioStopButton=Button(Box,TEXT("Stop logical audio source"));AudioStopButton->OnClicked.AddDynamic(this,&USensorManagerWidget::StopAudio);
    Button(Box,TEXT("Reset selected sensor"))->OnClicked.AddDynamic(this,&USensorManagerWidget::Reset);
    Button(Box,TEXT("Save model profile"))->OnClicked.AddDynamic(this,&USensorManagerWidget::Save);
    Button(Box,TEXT("Load model profile"))->OnClicked.AddDynamic(this,&USensorManagerWidget::Load);
    Field(Box,TEXT("sdf_file"),TEXT("SDF file path (<sensor> or supported <plugin>)"));
    Field(Box,TEXT("sdf_context"),TEXT("SDF mount context (JSON, optional): idPrefix, parentFrame, parentMount, relativeFrames; force-torque requires bParentIsJoint and constraintName. FLU metres/radians."));
    Fields[TEXT("sdf_context")]->SetText(FText::FromString(TEXT("{}")));
    Button(Box,TEXT("Import SDF sensors"))->OnClicked.AddDynamic(this,&USensorManagerWidget::ImportSdf);
    Field(Box,TEXT("env_pressure"),TEXT("World sea-level pressure (Pa), or provider"));
    Field(Box,TEXT("env_temperature"),TEXT("World sea-level temperature (K)"));
    Field(Box,TEXT("env_wind"),TEXT("World wind NED x, y, z (m/s), or provider"));
    Field(Box,TEXT("env_magnetic"),TEXT("World magnetic field NED x, y, z (tesla), or provider"));
    Button(Box,TEXT("Apply environment to all simulation sensors"))->OnClicked.AddDynamic(this,&USensorManagerWidget::ApplyEnvironment);
    Field(Box,TEXT("env_water"),TEXT("Water current NED x, y, z (m/s), or unavailable"));
    Fields[TEXT("env_water")]->SetText(FText::FromString(TEXT("0, 0, 0")));
    Button(Box,TEXT("Set water_velocity field to uniform current"))->OnClicked.AddDynamic(this,&USensorManagerWidget::ApplyWaterCurrent);
    FillEnvironment();
    Notice = WidgetTree->ConstructWidget<UTextBlock>(); Notice->SetAutoWrapText(true); Box->AddChildToVerticalBox(Notice);
    Diagnostics = WidgetTree->ConstructWidget<UTextBlock>(); Diagnostics->SetAutoWrapText(true); Box->AddChildToVerticalBox(Diagnostics);
    Font.Size=14; Notice->SetFont(Font); Diagnostics->SetFont(Font);
    PreviewBox = WidgetTree->ConstructWidget<USizeBox>(); PreviewBox->SetHeightOverride(220); Box->AddChildToVerticalBox(PreviewBox);
    Preview = WidgetTree->ConstructWidget<UImage>(); PreviewBox->AddChild(Preview); PreviewBox->SetVisibility(ESlateVisibility::Collapsed);
    WidgetTree->RootWidget = Border; return Super::RebuildWidget();
}
void USensorManagerWidget::SetManager(USensorManagerComponent* M) { Manager=M; if (Selection) Refresh(); }
void USensorManagerWidget::NativeConstruct()
{
    Super::NativeConstruct(); bRefreshSelection=true;
    GetWorld()->GetTimerManager().SetTimer(RefreshTimer,this,&USensorManagerWidget::Refresh,.1f,true); Refresh();
}
void USensorManagerWidget::NativeDestruct() { if (GetWorld()) GetWorld()->GetTimerManager().ClearTimer(RefreshTimer); Super::NativeDestruct(); }
FReply USensorManagerWidget::NativeOnPreviewKeyDown(const FGeometry& G,const FKeyEvent& E)
{
    if (E.GetKey()==EKeys::F4 || E.GetKey()==EKeys::Escape) { Close(); return FReply::Handled(); } return Super::NativeOnPreviewKeyDown(G,E);
}
void USensorManagerWidget::SelectionChanged(FString Option,ESelectInfo::Type)
{ if (const auto* Id=Options.Find(Option)) { SelectedId=*Id; FillFields(); } }
void USensorManagerWidget::FillFields()
{
    auto* S=Manager?Manager->GetSensor(SelectedId):nullptr; if (!S) return; const auto& C=S->Configuration;
    auto Set=[&](FName Key,const FString& Value,bool Show=true) { Fields[Key]->SetText(FText::FromString(Value)); Rows[Key]->SetVisibility(Show?ESlateVisibility::Visible:ESlateVisibility::Collapsed); };
    Enabled->SetIsChecked(C.bEnabled); Set(TEXT("name"),C.SensorName);
    for (const auto& F:Numbers) Set(F.Key,FString::Printf(TEXT("%.8g"),C.*F.Member),Applies(F.Kinds,C.Kind));
    for (const auto& F:Vectors) Set(F.Key,VectorText(C.*F.Member),Applies(F.Kinds,C.Kind));
    for (const auto& F:Integers) Set(F.Key,FString::FromInt(C.*F.Member),Applies(F.Kinds,C.Kind));
    auto ForceJson=MakeShared<FJsonObject>();FJsonObjectConverter::UStructToJsonObject(FForceTorqueConfiguration::StaticStruct(),&C.ForceTorque,ForceJson,0,0);
    FString ForceText;FJsonSerializer::Serialize(ForceJson,TJsonWriterFactory<TCHAR,TCondensedJsonPrintPolicy<TCHAR>>::Create(&ForceText));Set(TEXT("force_torque"),ForceText,C.Kind==K::ForceTorque);
    auto DvlJson=MakeShared<FJsonObject>();FJsonObjectConverter::UStructToJsonObject(FDvlConfiguration::StaticStruct(),&C.Dvl,DvlJson,0,0);
    FString DvlText;FJsonSerializer::Serialize(DvlJson,TJsonWriterFactory<TCHAR,TCondensedJsonPrintPolicy<TCHAR>>::Create(&DvlText));Set(TEXT("dvl"),DvlText,C.Kind==K::Dvl);
    auto ContactJson=MakeShared<FJsonObject>();FJsonObjectConverter::UStructToJsonObject(FContactConfiguration::StaticStruct(),&C.Contact,ContactJson,0,0);
    FString ContactText;FJsonSerializer::Serialize(ContactJson,TJsonWriterFactory<TCHAR,TCondensedJsonPrintPolicy<TCHAR>>::Create(&ContactText));Set(TEXT("contact"),ContactText,C.Kind==K::Contact||C.Kind==K::Touch);
    Set(TEXT("collision"),C.CollisionName,C.Kind==K::Contact||C.Kind==K::Touch);
    auto CameraJson=MakeShared<FJsonObject>();FJsonObjectConverter::UStructToJsonObject(FCameraConfiguration::StaticStruct(),&C.Camera,CameraJson,0,0);
    FString CameraText;FJsonSerializer::Serialize(CameraJson,TJsonWriterFactory<TCHAR,TCondensedJsonPrintPolicy<TCHAR>>::Create(&CameraText));Set(TEXT("camera"),CameraText,C.Kind==K::OpticalFlow||C.Kind==K::Camera||C.Kind==K::DepthCamera||C.Kind==K::RgbdCamera||C.Kind==K::SegmentationCamera||C.Kind==K::BoundingBoxCamera||C.Kind==K::ThermalCamera||C.Kind==K::WideAngleCamera||C.Kind==K::OpticalTactile);
    const bool Triggerable=USimSensorComponent::SupportsTriggeredCapture(C.Kind);
    Set(TEXT("trigger_time"),TEXT("next"),Triggerable);
    TriggerButton->SetVisibility(Triggerable?ESlateVisibility::Visible:ESlateVisibility::Collapsed);
    TriggerGroupButton->SetVisibility(Triggerable?ESlateVisibility::Visible:ESlateVisibility::Collapsed);
    auto SegmentationJson=MakeShared<FJsonObject>();FJsonObjectConverter::UStructToJsonObject(FSegmentationConfiguration::StaticStruct(),&C.Segmentation,SegmentationJson,0,0);
    FString SegmentationText;FJsonSerializer::Serialize(SegmentationJson,TJsonWriterFactory<TCHAR,TCondensedJsonPrintPolicy<TCHAR>>::Create(&SegmentationText));Set(TEXT("segmentation"),SegmentationText,C.Kind==K::SegmentationCamera);
    auto BoxJson=MakeShared<FJsonObject>();FJsonObjectConverter::UStructToJsonObject(FBoundingBoxConfiguration::StaticStruct(),&C.BoundingBox,BoxJson,0,0);
    FString BoxText;FJsonSerializer::Serialize(BoxJson,TJsonWriterFactory<TCHAR,TCondensedJsonPrintPolicy<TCHAR>>::Create(&BoxText));Set(TEXT("bounding_box"),BoxText,C.Kind==K::BoundingBoxCamera);
    auto LidarJson=MakeShared<FJsonObject>();FJsonObjectConverter::UStructToJsonObject(FLidarConfiguration::StaticStruct(),&C.Lidar,LidarJson,0,0);
    FString LidarText;FJsonSerializer::Serialize(LidarJson,TJsonWriterFactory<TCHAR,TCondensedJsonPrintPolicy<TCHAR>>::Create(&LidarText));Set(TEXT("lidar"),LidarText,C.Kind==K::Lidar||C.Kind==K::GpuLidar||C.Kind==K::RayLidar);
    auto RayJson=MakeShared<FJsonObject>();
    FJsonObjectConverter::UStructToJsonObject(FRayLidarConfiguration::StaticStruct(),&C.RayLidar,RayJson,0,0);
    FString RayText;
    FJsonSerializer::Serialize(RayJson,TJsonWriterFactory<TCHAR,TCondensedJsonPrintPolicy<TCHAR>>::Create(&RayText));
    Set(TEXT("rt_lidar"),RayText,C.Kind==K::RayLidar);
    auto GpuJson=MakeShared<FJsonObject>();FJsonObjectConverter::UStructToJsonObject(FGpuLidarConfiguration::StaticStruct(),&C.GpuLidar,GpuJson,0,0);
    FString GpuText;FJsonSerializer::Serialize(GpuJson,TJsonWriterFactory<TCHAR,TCondensedJsonPrintPolicy<TCHAR>>::Create(&GpuText));Set(TEXT("gpu_lidar"),GpuText,C.Kind==K::GpuLidar);
    auto FlowJson=MakeShared<FJsonObject>();FJsonObjectConverter::UStructToJsonObject(FOpticalFlowConfiguration::StaticStruct(),&C.OpticalFlow,FlowJson,0,0);
    FString FlowText;FJsonSerializer::Serialize(FlowJson,TJsonWriterFactory<TCHAR,TCondensedJsonPrintPolicy<TCHAR>>::Create(&FlowText));Set(TEXT("optical_flow"),FlowText,C.Kind==K::OpticalFlow);
    auto TouchJson=MakeShared<FJsonObject>();FJsonObjectConverter::UStructToJsonObject(FTouchConfiguration::StaticStruct(),&C.Touch,TouchJson,0,0);
    FString TouchText;FJsonSerializer::Serialize(TouchJson,TJsonWriterFactory<TCHAR,TCondensedJsonPrintPolicy<TCHAR>>::Create(&TouchText));Set(TEXT("touch"),TouchText,C.Kind==K::Touch);
    const auto TouchVisibility=C.Kind==K::Touch?ESlateVisibility::Visible:ESlateVisibility::Collapsed;
    TouchArmButton->SetVisibility(TouchVisibility);TouchDisarmButton->SetVisibility(TouchVisibility);
    auto EnvironmentalJson=MakeShared<FJsonObject>();FJsonObjectConverter::UStructToJsonObject(FEnvironmentalConfiguration::StaticStruct(),&C.Environmental,EnvironmentalJson,0,0);
    FString EnvironmentalText;FJsonSerializer::Serialize(EnvironmentalJson,TJsonWriterFactory<TCHAR,TCondensedJsonPrintPolicy<TCHAR>>::Create(&EnvironmentalText));Set(TEXT("environmental"),EnvironmentalText,C.Kind==K::Environmental);
    auto AudioJson=MakeShared<FJsonObject>();FJsonObjectConverter::UStructToJsonObject(FLogicalAudioConfiguration::StaticStruct(),&C.LogicalAudio,AudioJson,0,0);
    FString AudioText;FJsonSerializer::Serialize(AudioJson,TJsonWriterFactory<TCHAR,TCondensedJsonPrintPolicy<TCHAR>>::Create(&AudioText));Set(TEXT("logical_audio"),AudioText,C.Kind==K::LogicalAudio);
    const auto AudioVisibility=C.Kind==K::LogicalAudio?ESlateVisibility::Visible:ESlateVisibility::Collapsed;
    AudioPlayButton->SetVisibility(AudioVisibility);AudioStopButton->SetVisibility(AudioVisibility);
    auto LogicalJson=MakeShared<FJsonObject>();FJsonObjectConverter::UStructToJsonObject(FLogicalCameraConfiguration::StaticStruct(),&C.LogicalCamera,LogicalJson,0,0);
    FString LogicalText;FJsonSerializer::Serialize(LogicalJson,TJsonWriterFactory<TCHAR,TCondensedJsonPrintPolicy<TCHAR>>::Create(&LogicalText));Set(TEXT("logical_camera"),LogicalText,C.Kind==K::LogicalCamera);
    auto LensJson=MakeShared<FJsonObject>();FJsonObjectConverter::UStructToJsonObject(FWideAngleConfiguration::StaticStruct(),&C.WideAngle,LensJson,0,0);
    FString LensText;FJsonSerializer::Serialize(LensJson,TJsonWriterFactory<TCHAR,TCondensedJsonPrintPolicy<TCHAR>>::Create(&LensText));Set(TEXT("wide_angle"),LensText,C.Kind==K::WideAngleCamera);
    auto ThermalJson=MakeShared<FJsonObject>();FJsonObjectConverter::UStructToJsonObject(FThermalCameraConfiguration::StaticStruct(),&C.Thermal,ThermalJson,0,0);
    FString ThermalText;FJsonSerializer::Serialize(ThermalJson,TJsonWriterFactory<TCHAR,TCondensedJsonPrintPolicy<TCHAR>>::Create(&ThermalText));Set(TEXT("thermal"),ThermalText,C.Kind==K::ThermalCamera);
    auto TactileJson=MakeShared<FJsonObject>();FJsonObjectConverter::UStructToJsonObject(FOpticalTactileConfiguration::StaticStruct(),&C.OpticalTactile,TactileJson,0,0);
    FString TactileText;FJsonSerializer::Serialize(TactileJson,TJsonWriterFactory<TCHAR,TCondensedJsonPrintPolicy<TCHAR>>::Create(&TactileText));Set(TEXT("optical_tactile"),TactileText,C.Kind==K::OpticalTactile);
    Set(TEXT("atmosphere_altitude"),C.bAtmosphereUseGeographicAltitude?TEXT("geographic"):TEXT("world"),C.Kind==K::Barometer||C.Kind==K::Airspeed);
    Set(TEXT("alt_reference"),C.bAltimeterUseInitialReference?TEXT("auto"):FString::Printf(TEXT("%.10g"),C.AltimeterReferenceM),C.Kind==K::Altimeter);
    Set(TEXT("imu_orientation"),C.bImuOrientationEnabled?StaticEnum<EImuOrientationReference>()->GetNameStringByValue(static_cast<int64>(C.ImuOrientationReference)):TEXT("Disabled"),C.Kind==K::Imu);
    Set(TEXT("gps_frame"),C.GpsGeoreference==EGpsGeoreference::Wgs84?TEXT("wgs84"):TEXT("bridge_local"),C.Kind==K::Gps);
    auto ReceiverJson=MakeShared<FJsonObject>(); FJsonObjectConverter::UStructToJsonObject(FRealGpsConfiguration::StaticStruct(),&C.RealGps,ReceiverJson,0,0);
    FString ReceiverText; FJsonSerializer::Serialize(ReceiverJson,TJsonWriterFactory<TCHAR,TCondensedJsonPrintPolicy<TCHAR>>::Create(&ReceiverText));
    Set(TEXT("real_gps"),ReceiverText,C.Kind==K::Gps);
    auto NoiseJson=MakeShared<FJsonObject>();
    for (const auto& Entry:C.NoiseModels)
    {
        auto Item=MakeShared<FJsonObject>(); FJsonObjectConverter::UStructToJsonObject(FSensorNoiseConfiguration::StaticStruct(),&Entry.Value,Item,0,0);
        NoiseJson->SetObjectField(Entry.Key.ToString(),Item);
    }
    FString NoiseText; FJsonSerializer::Serialize(NoiseJson,TJsonWriterFactory<TCHAR,TCondensedJsonPrintPolicy<TCHAR>>::Create(&NoiseText));
    Set(TEXT("noise_models"),NoiseText,!XoviumSensors::NoiseChannels(C.Kind).IsEmpty());
    auto* ModelsLabel=Cast<UTextBlock>(Rows[TEXT("noise_models")]->GetChildAt(0));
    ModelsLabel->SetText(FText::FromString(C.Kind==K::Airspeed?TEXT("SDF pressure noise overrides (JSON; hPa, as Gazebo implements it)"):
        C.Kind==K::Barometer?TEXT("SDF pressure noise overrides (JSON; Pa)"):TEXT("SDF noise overrides (JSON by channel; startup bias changes require Reset)")));
    auto* MountLabel=Cast<UTextBlock>(Rows[TEXT("position")]->GetChildAt(0));MountLabel->SetText(FText::FromString(C.Kind==K::ForceTorque&&C.ForceTorque.bMountRelativeToJoint?TEXT("Joint-relative mount FLU x, y, z (m)"):TEXT("Mount FLU x, y, z (m)")));
    auto* NoiseLabel=Cast<UTextBlock>(Rows[TEXT("noise")]->GetChildAt(0));
    const TCHAR* NoiseUnits=C.Kind==K::Dvl?TEXT("Beam speed noise standard deviation (m/s)"):C.Kind==K::Magnetometer?TEXT("Magnetic field noise standard deviation (tesla)"):
        (C.Kind==K::Lidar||C.Kind==K::GpuLidar||C.Kind==K::RayLidar)?TEXT("Range noise standard deviation (m)"):
        C.Kind==K::Airspeed?TEXT("Differential pressure noise standard deviation (Pa)"):TEXT("Pressure noise standard deviation (Pa)");
    NoiseLabel->SetText(FText::FromString(NoiseUnits));
}
void USensorManagerWidget::Refresh()
{
    RefreshRecording();
    if(OnFlightRoutingAction.IsBound())OnFlightRoutingAction.Broadcast(TEXT("Refresh"),FString());
    if (!IsValid(Manager)||!Selection) return;
    TArray<FString> Names; TMap<FString,FString> NewOptions;
    for (auto* S:Manager->GetAllSensors()) { const FString Name=S->Configuration.SensorName+TEXT(" [")+XoviumSensors::KindName(S->Configuration.Kind)+TEXT("] | ")+S->Configuration.SensorId; Names.Add(Name); NewOptions.Add(Name,S->Configuration.SensorId); }
    if (Names!=PreviousOptions||!PendingSelection.IsEmpty()||bRefreshSelection)
    {
        Options=MoveTemp(NewOptions); PreviousOptions=Names; Selection->ClearOptions(); FString Selected;
        for (const auto& Name:Names) { Selection->AddOption(Name); if (Options[Name]==(PendingSelection.IsEmpty()?SelectedId:PendingSelection)) Selected=Name; }
        if (Selected.IsEmpty()&&!Names.IsEmpty()) Selected=Names[0];
        if (!Selected.IsEmpty()) Selection->SetSelectedOption(Selected); else SelectedId.Reset();
        if (!Manager->HasPendingChanges()) { PendingSelection.Reset(); bRefreshSelection=false; }
    }
    auto* Selected=Manager->GetSensor(SelectedId);
    const bool TouchSelected=Selected&&Selected->Configuration.Kind==K::Touch;
    TouchArmButton->SetVisibility(TouchSelected?ESlateVisibility::Visible:ESlateVisibility::Collapsed);TouchDisarmButton->SetVisibility(TouchSelected?ESlateVisibility::Visible:ESlateVisibility::Collapsed);
    const bool AudioSelected=Selected&&Selected->Configuration.Kind==K::LogicalAudio;
    const bool CanPlayAudio=AudioSelected&&Selected->Configuration.LogicalAudio.bEmit;
    AudioPlayButton->SetVisibility(AudioSelected?ESlateVisibility::Visible:ESlateVisibility::Collapsed);
    AudioStopButton->SetVisibility(AudioSelected?ESlateVisibility::Visible:ESlateVisibility::Collapsed);
    AudioPlayButton->SetIsEnabled(CanPlayAudio);AudioStopButton->SetIsEnabled(CanPlayAudio);
    FString Text; PreviewBox->SetVisibility(ESlateVisibility::Collapsed);
    if (auto* S=Manager->GetSensor(SelectedId))
    {
        const auto& Status=S->GetNativeSensorStatus();
        Text=FString::Printf(TEXT("%s · samples: %lld · time: %.6f s\n"),Status.bRunning?TEXT("Enabled"):TEXT("Disabled — last reading retained"),static_cast<long long>(Status.SampleCount),Status.LastTimeUs/1000000.0);
        if(S->Configuration.Camera.bTriggered)
        {
            const auto T=S->GetTriggerStatus();
            Text+=FString::Printf(TEXT("Triggered · requests %lld · waiting %lld · coalesced %lld · dispatched %lld · cancelled %lld · failed %lld · GPU pending %s · last capture %lld µs\n"),T.Requests,T.PendingRequests,T.Coalesced,T.Dispatched,T.Cancelled,T.Failed,T.bCaptureInFlight?TEXT("yes"):TEXT("no"),T.LastCaptureTimeUs);
        }
        switch(S->Configuration.Kind)
        {
            case K::Imu: Text+=TEXT("Specific force FRD (m/s²): ")+VectorText(Status.LastMeasurement.SpecificForceFrdMps2)+TEXT("\nAngular velocity FRD (rad/s): ")+VectorText(Status.LastMeasurement.AngularVelocityFrdRadps);
                Text+=FString::Printf(TEXT("\nOrientation %s: %s\nAccel variance (m/s²)²: %s\nGyro variance (rad/s)²: %s"),
                    *StaticEnum<EImuOrientationReference>()->GetNameStringByValue(static_cast<int64>(Status.LastMeasurement.OrientationReference)),
                    Status.LastMeasurement.bHasOrientation?*Status.LastMeasurement.OrientationFrdToReference.ToString():TEXT("disabled / unavailable"),
                    *VectorText(Status.LastMeasurement.AccelerationVariance),*VectorText(Status.LastMeasurement.AngularVelocityVariance)); break;
            case K::ForceTorque:
            {
                const auto& F=Status.LastForceTorque;
                Text+=FString::Printf(TEXT("Wrench data: %s · frame %s · %s\n"),F.bDataAvailable?TEXT("available"):TEXT("unavailable"),*StaticEnum<EForceTorqueFrame>()->GetNameStringByValue(int64(F.Frame)),*StaticEnum<EForceTorqueDirection>()->GetNameStringByValue(int64(F.Direction)));
                if (F.bDataAvailable) Text+=TEXT("Force reference FRD (N): ")+VectorText(F.ForceReferenceFrdN)+TEXT("\nTorque reference FRD (N·m): ")+VectorText(F.TorqueReferenceFrdNm)+TEXT("\nSensor position NED (m): ")+VectorText(F.SensorPositionNedM);
                Text+=TEXT("\nConstraint: ")+F.ConstraintPath+TEXT("\nParent: ")+F.ParentBody+TEXT("\nChild: ")+F.ChildBody;
                break;
            }
            case K::Dvl:
                for (const auto& E:Status.LastDvl.Estimates)
                {
                    Text+=FString::Printf(TEXT("%s: %d/%d beams locked · data %s\n"),E.Mode==EDvlTrackingMode::Bottom?TEXT("Bottom"):TEXT("Water mass"),E.LockedBeams,E.Beams.Num(),E.bDataAvailable?TEXT("available"):TEXT("unavailable"));
                    if (E.bHasVelocity) Text+=TEXT("Velocity reference FRD (m/s): ")+VectorText(E.VelocityReferenceFrdMps)+TEXT("\n");
                    else Text+=TEXT("Velocity unavailable\n");
                    if (E.bHasTarget) Text+=FString::Printf(TEXT("Target range %.3f m · variance %.6g m²\n"),E.TargetRangeM,E.TargetRangeVarianceM2);
                    if (E.VelocityCovariance.Num()==9) Text+=FString::Printf(TEXT("Velocity variance diagonal (m/s)²: %.6g, %.6g, %.6g\n"),E.VelocityCovariance[0],E.VelocityCovariance[4],E.VelocityCovariance[8]);
                    for (const auto& B:E.Beams) Text+=FString::Printf(TEXT("Beam %d: %s · %.3f m\n"),B.BeamId,B.bLocked?TEXT("locked"):TEXT("unlocked"),B.RangeM);
                    if(E.Mode==EDvlTrackingMode::WaterMass&&E.WaterSource==EDvlWaterSource::EnvironmentalDataset)
                    {
                        const auto& D=E.WaterDataset;
                        Text+=FString::Printf(TEXT("Water dataset %s · revision %s · time cursor %lld µs\nZero-current axis/bin fallbacks: %d · previous dataset: %s\n"),
                            *D.DatasetId.ToString(),*D.DatasetRevision.ToString(),D.LastLookupUs,E.WaterFallbackAxisSamples,D.bUsingPreviousDataset?TEXT("yes"):TEXT("no"));
                        if(D.bIgnoringStaticTime||D.bIgnoringAngleUnits)Text+=TEXT("Gazebo DVL compatibility: static-time/angle-unit metadata ignored. Enable bRespectDatasetMetadata for native metadata behavior.\n");
                    }
                    if (!E.Diagnostic.IsEmpty()) Text+=E.Diagnostic+TEXT("\n");
                }
                break;
            case K::Altimeter: Text+=FString::Printf(TEXT("Vertical position: %.4f m · velocity: %.4f m/s\nReference world height: %.4f m (positive up)"),Status.LastAltimeter.VerticalPositionM,Status.LastAltimeter.VerticalVelocityMps,Status.LastAltimeter.VerticalReferenceM); break;
            case K::Gps:
            {
                const auto& G=Status.LastGps;
                Text+=FString::Printf(TEXT("Latitude: %.8f° · longitude: %.8f°\nAltitude: %.3f m · velocity NED (m/s): %s"),G.LatitudeDeg,G.LongitudeDeg,G.AltitudeM,*VectorText(G.VelocityNedMps));
                if (G.bReceiverModel) Text+=FString::Printf(TEXT("\nReal GPS: %s · fix %d · satellites %d/%d used/visible\nAccuracy H/V: %.3f / %.3f m · speed: %.3f m/s\nHDOP / VDOP: %.3f / %.3f · spoofing: %s\nAlmanac: %s · age: %.1f s"),
                    G.bValidFix?TEXT("valid"):TEXT("NO FIX"),G.FixType,G.SatellitesUsed,G.SatellitesVisible,G.HorizontalAccuracyM,G.VerticalAccuracyM,G.SpeedAccuracyMps,G.Hdop,G.Vdop,G.bSpoofing?TEXT("yes"):TEXT("no"),*G.AlmanacSource,G.AlmanacAgeSeconds);
                break;
            }
            case K::Barometer: Text+=FString::Printf(TEXT("Pressure: %.3f Pa\nTemperature: %.2f K · pressure altitude: %.3f m\nWhite-noise variance: %.6g Pa²"),Status.LastBarometer.PressurePa,Status.LastBarometer.TemperatureK,Status.LastBarometer.PressureAltitudeM,Status.LastBarometer.PressureVariancePa2); break;
            case K::Magnetometer: Text+=TEXT("Magnetic field FRD (tesla): ")+VectorText(Status.LastMagnetometer.FieldFrdTesla); break;
            case K::Airspeed: Text+=FString::Printf(TEXT("Differential pressure: %.3f Pa\nIndicated airspeed: %.3f m/s · true airspeed: %.3f m/s\nTemperature: %.3f K · density: %.6g kg/m³\nRelative airflow FRD (m/s): %s"),Status.LastAirspeed.DifferentialPressurePa,Status.LastAirspeed.IndicatedAirspeedMps,Status.LastAirspeed.TrueAirspeedMps,Status.LastAirspeed.TemperatureK,Status.LastAirspeed.AirDensityKgM3,*VectorText(Status.LastAirspeed.RelativeAirVelocityFrdMps)); break;
            case K::RayLidar:
            case K::GpuLidar:
            case K::Lidar:
            {
                int32 Hits=0; double Nearest=S->Configuration.MaxRangeM;
                for (int32 I=0; I<Status.LastLidar.Hits.Num(); ++I) if (Status.LastLidar.Hits[I]) { ++Hits; Nearest=FMath::Min(Nearest,Status.LastLidar.RangesM[I]); }
                Text+=FString::Printf(TEXT("Rays: %d · hits: %d · nearest: %s\nFrame: %s · organized cloud: %d bytes · %s\nPoints/intensity/ring on the LiDAR bus."),Status.LastLidar.RangesM.Num(),Hits,Hits?*FString::Printf(TEXT("%.3f m"),Nearest):TEXT("no return"),*Status.LastLidar.FrameId,Status.LastLidar.PointCloudData.Num(),Status.LastLidar.bIsDense?TEXT("all returns finite"):TEXT("invalid returns present"));
                if(S->Configuration.Kind==K::RayLidar)
                    Text+=FString::Printf(TEXT("\nVulkan RT · %d echoes · %lld skipped · delay %lld us"),
                        Status.LastLidar.Echoes.Num(),Status.LastLidar.SkippedCaptures,Status.LastLidar.DeliveryTimeUs-Status.LastLidar.TimeUs);
                if(S->Configuration.Kind==K::GpuLidar)Text+=FString::Printf(TEXT("\nGPU capture %lld us | delivered %lld us | skipped %lld | face %d px"),Status.LastLidar.TimeUs,Status.LastLidar.DeliveryTimeUs,Status.LastLidar.SkippedCaptures,Status.LastLidar.RenderFaceSize); break;
            }
            case K::Contact:
            {
                const auto& M=Status.LastContact;Text+=FString::Printf(TEXT("Contact data: %s | %d points%s\nTotal force FRD (N): %s\nTorque about sensor (N m): %s\nPhysics step %.6g s, solver time %.6f s\n"),M.bDataAvailable?TEXT("available"):TEXT("unavailable"),M.Points.Num(),M.bTruncated?TEXT(" (truncated)"):TEXT(""),*VectorText(M.TotalForceFrdN),*VectorText(M.TotalTorqueFrdNm),M.PhysicsStepSeconds,M.SolverTimeSeconds);
                for(int32 I=0;I<FMath::Min(8,M.Points.Num());++I){const auto& P=M.Points[I];Text+=FString::Printf(TEXT("%s → %s\n  position FRD (m) %s; normal %s; depth %.6g m\n  force (N) %s [%s]\n"),*P.CollisionComponent,*P.OtherComponent,*VectorText(P.PositionFrdM),*VectorText(P.NormalFrd),P.DepthM,*VectorText(P.ForceFrdN),P.bForceAvailable?TEXT("measured"):P.bSleeping?TEXT("sleeping; force unavailable"):TEXT("force unavailable"));}
                if(M.Points.Num()>8)Text+=TEXT("Showing first 8 points; full manifold is on the typed bus.\n");break;
            }
            case K::OpticalTactile:
            {
                const auto& T=Status.LastOpticalTactile;Text+=FString::Printf(TEXT("Tactile normal image: %dx%d, %d valid pixels\nCapture: %lld us | delivery: %lld us | skipped captures: %lld\nNormals: dimensionless FRD; points: metres. No force/deformation model.\n"),T.Width,T.Height,T.ValidPixelCount,T.TimeUs,T.DeliveryTimeUs,T.SkippedCaptures);
                const int32 Centre=(T.Height/2)*T.Width+T.Width/2;if(T.ValidPixels.IsValidIndex(Centre)&&T.ValidPixels[Centre])Text+=TEXT("Centre normal FRD: ")+VectorText(T.NormalsFrd[Centre])+TEXT("\n");
                break;
            }
            case K::ThermalCamera:
            {
                const auto& M=Status.LastThermal;double Centre=0;
                Text+=FString::Printf(TEXT("Thermal %dx%d | %s | %.6g K/code\nCapture %lld us | delivery %lld us | skipped %lld\n%d bytes | ambient %.3f K\n"),M.Width,M.Height,*StaticEnum<ECameraPixelFormat>()->GetNameStringByValue(int64(M.PixelFormat)),M.LinearResolutionK,M.TimeUs,M.DeliveryTimeUs,M.SkippedCaptures,M.Pixels.Num(),M.AmbientTemperatureK);
                if(M.ReadTemperature(M.Width/2,M.Height/2,Centre))Text+=FString::Printf(TEXT("Centre %.3f K (%.3f deg C)\n"),Centre,Centre-273.15);
                if(M.Validate())
                {
                    const int32 Bytes=M.PixelFormat==ECameraPixelFormat::Mono8?1:2,N=M.Width*M.Height;
                    auto Code=[&](int32 I){return int32(M.Pixels[I*Bytes])+(Bytes==2?int32(M.Pixels[I*Bytes+1])*256:0);};
                    int32 Lo=65535,Hi=0;for(int32 I=0;I<N;++I){const int32 V=Code(I);Lo=FMath::Min(Lo,V);Hi=FMath::Max(Hi,V);}
                    FImageMeasurement PreviewImage;PreviewImage.Width=M.Width;PreviewImage.Height=M.Height;PreviewImage.TimeUs=M.TimeUs;PreviewImage.RowStrideBytes=M.Width*3;PreviewImage.Pixels.SetNumUninitialized(N*3);
                    for(int32 I=0;I<N;++I){const uint8 Gray=Hi==Lo?128:uint8((Code(I)-Lo)*255/(Hi-Lo));PreviewImage.Pixels[I*3]=PreviewImage.Pixels[I*3+1]=PreviewImage.Pixels[I*3+2]=Gray;}
                    Text+=FString::Printf(TEXT("Preview auto-range %.3f to %.3f K; published data retains absolute temperature.\n"),Lo*M.LinearResolutionK,Hi*M.LinearResolutionK);UpdateImagePreview(PreviewImage);
                }
                break;
            }
            case K::BoundingBoxCamera:
            {
                const auto& M=Status.LastBoundingBox;
                Text+=FString::Printf(TEXT("%s: %dx%d | %d boxes\nCapture %lld us | delivery %lld us | skipped %lld\nRGB %d bytes%s\n"),*StaticEnum<ESensorBoundingBoxMode>()->GetNameStringByValue(int64(M.Mode)),M.Width,M.Height,M.Boxes.Num(),M.TimeUs,M.DeliveryTimeUs,M.SkippedCaptures,M.Rgb8.Num(),M.bHasOverlay?TEXT(" (green overlay)"):TEXT(""));
                for(int32 I=0;I<FMath::Min(8,M.Boxes.Num());++I){const auto& B=M.Boxes[I];Text+=FString::Printf(TEXT("%s: class %d, instance %d, %d visible pixels\n"),*B.Object.ObjectKey,B.Object.ClassId,B.Object.InstanceId,B.VisiblePixels);if(M.Mode==ESensorBoundingBoxMode::Oriented3D)Text+=TEXT("  centre FRD (m) ")+VectorText(B.CenterFrdM)+TEXT("; size (m) ")+VectorText(B.SizeM)+TEXT("\n");else Text+=FString::Printf(TEXT("  pixels (%.2f, %.2f) to (%.2f, %.2f)\n"),B.MinPixel.X,B.MinPixel.Y,B.MaxPixel.X,B.MaxPixel.Y);}
                if(!M.Rgb8.IsEmpty()){FImageMeasurement Image;Image.Width=M.Width;Image.Height=M.Height;Image.TimeUs=M.TimeUs;Image.RowStrideBytes=M.Width*3;Image.Pixels=M.Rgb8;UpdateImagePreview(Image);}break;
            }
            case K::SegmentationCamera:
            {
                const auto& M=Status.LastSegmentation;
                Text+=FString::Printf(TEXT("%s segmentation: %dx%d | %d visible objects\nCapture %lld us | delivery %lld us | skipped %lld\nLabels %d bytes | colors %d bytes\n"),M.Mode==ESensorSegmentationMode::Panoptic?TEXT("Panoptic"):TEXT("Semantic"),M.Width,M.Height,M.VisibleObjects.Num(),M.TimeUs,M.DeliveryTimeUs,M.SkippedCaptures,M.LabelsRgb8.Num(),M.ColoredRgb8.Num());
                int32 Class=0,Instance=0;if(M.ReadLabel(M.Width/2,M.Height/2,Class,Instance))Text+=FString::Printf(TEXT("Centre class %d | instance %d (dimensionless IDs)\n"),Class,Instance);
                if(!M.LabelsRgb8.IsEmpty()){FImageMeasurement Image;Image.Width=M.Width;Image.Height=M.Height;Image.TimeUs=M.TimeUs;Image.RowStrideBytes=M.Width*3;Image.Pixels=M.ColoredRgb8.IsEmpty()?M.LabelsRgb8:M.ColoredRgb8;UpdateImagePreview(Image);}
                break;
            }
            case K::RgbdCamera:
            {
                const auto& R=Status.LastRgbd;const auto& D=R.Depth;const auto& C=R.Color;
                Text+=FString::Printf(TEXT("RGBD: %dx%d aligned RGB8 + metric R32F\nCapture %lld us | delivery %lld us | skipped %lld\nRGB %d bytes | depth %d bytes | cloud %d bytes\nCalibration fx=%.3f fy=%.3f cx=%.3f cy=%.3f\n"),D.Width,D.Height,R.TimeUs,R.DeliveryTimeUs,R.SkippedCaptures,C.Pixels.Num(),D.Pixels.Num(),R.bHasPointCloud?R.PointCloud.Data.Num():0,D.Calibration.Effective.Fx,D.Calibration.Effective.Fy,D.Calibration.Effective.Cx,D.Calibration.Effective.Cy);
                if(!C.Pixels.IsEmpty())UpdateImagePreview(C);
                if(auto* Camera=Cast<UCameraSensorComponent>(S)){FLinearColor Color;double Depth;if(Camera->ReadPixel(D.Width/2,D.Height/2,Color,Depth))Text+=FString::Printf(TEXT("Centre forward depth: %.3f m\n"),Depth);else Text+=TEXT("Centre depth unavailable\n");}
                if(R.bHasPointCloud)Text+=R.PointCloud.bIsDense?TEXT("Organized FRD cloud: all points finite\n"):TEXT("Organized FRD cloud: contains invalid points\n");
                break;
            }
            case K::OpticalFlow:
            {
                const auto& M=Status.LastOpticalFlow;
                Text+=FString::Printf(TEXT("Optical flow image (right, down): %.9g, %.9g rad\nIntegrated gyro sensor FRD: %s rad (%s)\nQuality %d/255 | accepted %d/%d features | valid frames %lld/%lld\nInterval %lld..%lld us | delivered %lld us | skipped captures %lld\n"),M.AngularFlowImageRad.X,M.AngularFlowImageRad.Y,*VectorText(M.IntegratedGyroSensorFrdRad),M.bGyroAvailable?TEXT("available"):TEXT("unavailable"),M.Quality,M.AcceptedFeatures,M.TrackedFeatures,M.ValidFrames,M.Frames,M.IntegrationStartTimeUs,M.TimeUs,M.DeliveryTimeUs,M.SkippedCaptures);
                break;
            }
            case K::Touch:
            {
                const auto* Touch=Cast<UTouchSensorComponent>(S);const auto M=Touch?Touch->GetTouchState():Status.LastTouch;
                Text+=FString::Printf(TEXT("Touch: %s | target contact %s | data %s\nContinuous %.9g s; required > %.9g s\nEvents %lld | last event %lld us | state %lld us\nTarget substring: %s\n"),M.bArmed?TEXT("armed"):TEXT("disarmed"),M.bInContact?TEXT("yes"):TEXT("no"),M.bDataAvailable?TEXT("available"):TEXT("unavailable"),M.ContactDurationSeconds,M.RequiredDurationSeconds,M.EventCount,M.LastEventTimeUs,M.TimeUs,*M.TargetSubstring);
                Text+=FString::Join(M.MatchingCollisions,TEXT("\n"))+TEXT("\n");
                if(!M.Diagnostic.IsEmpty())Text+=M.Diagnostic+TEXT("\n");
                break;
            }
            case K::Environmental:
            {
                const auto& M=Status.LastEnvironmental;const FString Unit=M.Units.IsEmpty()?TEXT("unspecified field units"):M.Units;
                Text+=TEXT("Environmental field · ")+M.DatasetId.ToString()+TEXT(" · revision ")+M.DatasetRevision.ToString(EGuidFormats::Short)+TEXT("\n");
                if(M.Output==EEnvironmentalOutput::Scalar)Text+=FString::Printf(TEXT("Scalar %.9g %s\n"),M.ScalarValue,*Unit);
                else Text+=FString::Printf(TEXT("Vector %s %s · %s\n"),*VectorText(M.VectorValue),*Unit,(M.Transform==EEnvironmentalTransform::Local||M.Transform==EEnvironmentalTransform::SubtractVelocityLocal)?TEXT("sensor FRD"):TEXT("world NED"));
                Text+=TEXT("Variables: ")+FString::Join(M.VariableNames,TEXT(", "))+TEXT(" · frame ")+M.FrameId+TEXT("\n");
                Text+=TEXT("Field coordinates: ")+VectorText(M.FieldCoordinates)+TEXT("\n");
                if(M.bNoiseApplied)Text+=TEXT("Native seeded measurement noise/bias enabled\n");
                break;
            }
            case K::LogicalAudio:
            {
                const auto& M=Status.LastLogicalAudio;
                Text+=FString::Printf(TEXT("Logical audio · %d sources detected · normalized level 0–1\nThreshold %.6g · emitter %s · started %lld us\nNo microphone waveform or occlusion\n"),M.Detections.Num(),M.VolumeThreshold,M.bEmitEnabled?(M.bSourcePlaying?TEXT("playing"):TEXT("stopped")):TEXT("off"),M.SourceStartTimeUs);
                for(int32 I=0;I<FMath::Min(12,M.Detections.Num());++I){const auto& D=M.Detections[I];Text+=FString::Printf(TEXT("%s [%s/%s] level %.6g · %.6g m\n"),*D.Name,*D.SourceVehicleId.ToString(EGuidFormats::Short),*D.SourceId,D.Level,D.DistanceM);}
                if(M.Detections.Num()>12)Text+=TEXT("Additional sources available on the typed measurement bus.\n");
                break;
            }
            case K::LogicalCamera:
            {
                const auto& M=Status.LastLogicalCamera;
                Text+=FString::Printf(TEXT("Logical camera · CPU · %d model origins\nNear/far %.6g / %.6g m · HFOV %.6g rad · aspect %.6g\n"),M.Detections.Num(),M.NearM,M.FarM,M.HorizontalFovRad,M.AspectRatio);
                for(int32 I=0;I<FMath::Min(12,M.Detections.Num());++I){const auto& D=M.Detections[I];Text+=D.Name+TEXT(" [")+D.ModelId+TEXT("] FRD m: ")+VectorText(D.PositionFrdM)+TEXT("\n");}
                if(M.Detections.Num()>12)Text+=TEXT("Additional detections available on the typed measurement bus.\n");
                break;
            }
            case K::WideAngleCamera:
            {
                const auto& M=Status.LastImage;const auto& L=M.Calibration.Lens;
                Text+=FString::Printf(TEXT("Wide-angle %dx%d | %s | %d bytes\nCapture %lld us | delivery %lld us | skipped %lld\nLens %s | HFOV %.6g rad | cutoff %.6g rad | faces %dpx\nCalibrated FRD rays: Get Lens Ray. Pinhole K is metadata only.\n"),M.Width,M.Height,*StaticEnum<ECameraPixelFormat>()->GetNameStringByValue(int64(M.PixelFormat)),M.Pixels.Num(),M.TimeUs,M.DeliveryTimeUs,M.SkippedCaptures,*StaticEnum<EWideAngleLens>()->GetNameStringByValue(int64(L.Lens.Model)),L.HorizontalFovRad,L.Lens.CutoffAngleRad,L.Lens.EnvironmentSize);
                if(!M.Pixels.IsEmpty())UpdateImagePreview(M);break;
            }
            case K::Camera: case K::DepthCamera:
                Text+=FString::Printf(TEXT("Image: %d × %d · %s\n"),Status.LastImage.Width,Status.LastImage.Height,Status.LastImage.bDepth?TEXT("depth in metres via Read Pixel"):TEXT("RGB"));
                Text+=FString::Printf(TEXT("CPU frame: %d bytes · %s\nCapture %lld us, delivered %lld us, skipped %lld\nCalibration fx=%.3f fy=%.3f cx=%.3f cy=%.3f skew=%.3f\n"),Status.LastImage.Pixels.Num(),*StaticEnum<ECameraPixelFormat>()->GetNameStringByValue(int64(Status.LastImage.PixelFormat)),Status.LastImage.TimeUs,Status.LastImage.DeliveryTimeUs,Status.LastImage.SkippedCaptures,Status.LastImage.Calibration.Effective.Fx,Status.LastImage.Calibration.Effective.Fy,Status.LastImage.Calibration.Effective.Cx,Status.LastImage.Calibration.Effective.Cy,Status.LastImage.Calibration.Effective.Skew);
                if(S->Configuration.Kind==K::DepthCamera&&S->Configuration.Camera.bPublishPointCloud)Text+=FString::Printf(TEXT("Organized FRD cloud: %d bytes, dense=%d\n"),Status.LastPointCloud.Data.Num(),Status.LastPointCloud.bIsDense);
                if (auto* Camera=Cast<UCameraSensorComponent>(S); Camera && (!Status.LastImage.Pixels.IsEmpty()||Status.LastImage.Texture))
                {
                    if (Status.LastImage.bDepth)
                    {
                        FLinearColor Color; double Depth;
                        if (Camera->ReadPixel(Status.LastImage.Width/2,Status.LastImage.Height/2,Color,Depth)) Text+=FString::Printf(TEXT("Centre depth: %.3f m"),Depth);
                        else Text+=TEXT("Centre depth: outside configured range");
                    }
                    else UpdateImagePreview(Status.LastImage);
                }
                break;
        }
        if (!Status.Diagnostic.IsEmpty()) Text+=TEXT("\n")+Status.Diagnostic;
        Text+=TEXT("\n");
    }
    else Text=TEXT("No sensor selected. Choose a type and add a sensor.\n");
    if (!Manager->LastError.IsEmpty()) Text+=TEXT("Error: ")+Manager->LastError+TEXT("\n");
    for (const auto& Message:Manager->ImportDiagnostics) Text+=Message+TEXT("\n");
    Text+=FString::Printf(TEXT("Completed physics rate: %.6g Hz\nProfile: %s"),Manager->GetPhysicsRateHz(),*Manager->GetProfilePath()); Diagnostics->SetText(FText::FromString(Text));
}
void USensorManagerWidget::AddSensor() { K Kind; if (Manager&&XoviumSensors::ParseKind(AddKind->GetSelectedOption(),Kind)) PendingSelection=Manager->AddGenericSensor(Kind); }
void USensorManagerWidget::Remove() { if (Manager) Manager->RemoveSensor(SelectedId); }
void USensorManagerWidget::Reset() { if (Manager) Manager->ResetSensor(SelectedId); }
void USensorManagerWidget::Save() { if (Manager) Notice->SetText(FText::FromString(Manager->SaveSensorConfiguration()?TEXT("Saved model profile."):Manager->LastError)); }
void USensorManagerWidget::Load()
{
    if (!Manager) return;
    if (Manager->LoadSensorConfiguration()) { PendingSelection.Reset(); bRefreshSelection=true; Notice->SetText(FText::FromString(TEXT("Profile queued for the next physics step."))); }
    else Notice->SetText(FText::FromString(Manager->LastError));
}
void USensorManagerWidget::Close() { OnCloseRequested.Broadcast(); }
void USensorManagerWidget::SetFlightRoutingText(const FString& Json,const FString& Status,bool Update)
{
    if(FlightRoutingStatus)FlightRoutingStatus->SetText(FText::FromString(Status));
    if(auto* Field=Fields.Find(TEXT("flight_routing"));Field&&(Update||(*Field)->GetText().IsEmpty()))(*Field)->SetText(FText::FromString(Json));
}
void USensorManagerWidget::ApplyFlightRouting(){OnFlightRoutingAction.Broadcast(TEXT("Apply"),Fields[TEXT("flight_routing")]->GetText().ToString());}
void USensorManagerWidget::SaveFlightRouting(){OnFlightRoutingAction.Broadcast(TEXT("Save"),FString());}
void USensorManagerWidget::LoadFlightRouting(){OnFlightRoutingAction.Broadcast(TEXT("Load"),FString());}
void USensorManagerWidget::StartRecording()
{
    if(!GetWorld())return;auto* Bus=GetWorld()->GetSubsystem<USensorWorldSubsystem>();if(!Bus)return;
    FSensorRecordingOptions Config;if(Manager)Config.VehicleIds.Add(Manager->VehicleId);
    TSharedPtr<FJsonObject> Input,Canonical;FString Error;
    FString Text=Fields[TEXT("recording")]->GetText().ToString().TrimStartAndEnd();if(Text.IsEmpty())Text=TEXT("{}");
    if(!XoviumSensors::ParseUniqueJsonObject(Text,Input)
        ||!XoviumSensors::CanonicalSensorStructJson(Input,FSensorRecordingOptions::StaticStruct(),Canonical)
        ||!FJsonObjectConverter::JsonObjectToUStruct(Canonical.ToSharedRef(),&Config,0,0)||!Config.Validate(Error))
    {Notice->SetText(FText::FromString(Error.IsEmpty()?TEXT("Invalid recording options. Check names, types and limits."):Error));return;}
    const bool Started=Bus->StartRecording(Config);
    Notice->SetText(FText::FromString(Started?TEXT("Recording started. Closing this panel keeps recording active."):Bus->RecordingError));RefreshRecording();
}
void USensorManagerWidget::StopRecording()
{
    if(!GetWorld())return;auto* Bus=GetWorld()->GetSubsystem<USensorWorldSubsystem>();if(!Bus)return;
    const bool Complete=Bus->StopRecording();Notice->SetText(FText::FromString(Complete?TEXT("Recording stopped; queued measurements have been written."):Bus->RecordingError));RefreshRecording();
}
void USensorManagerWidget::RefreshRecording()
{
    if(!RecordingStatus||!GetWorld())return;auto* Bus=GetWorld()->GetSubsystem<USensorWorldSubsystem>();if(!Bus)return;
    const auto S=Bus->GetRecordingStatus();
    RecordingStatus->SetText(FText::FromString(FString::Printf(TEXT("Recording: %s · %lld written / %lld accepted · %lld rejected / %lld lost\nQueue %.2f MiB · file %.2f MiB\n%s%s%s"),
        *StaticEnum<ESensorRecordingState>()->GetNameStringByValue(static_cast<int64>(S.State)),static_cast<long long>(S.WrittenRecords),static_cast<long long>(S.AcceptedRecords),static_cast<long long>(S.RejectedRecords),static_cast<long long>(S.LostRecords),
        S.PendingBytes/(1024.0*1024),S.FileBytes/(1024.0*1024),*S.Path,S.Error.IsEmpty()?TEXT(""):TEXT("\n"),*S.Error)));
}
void USensorManagerWidget::ImportSdf()
{
    if(!Manager)return;
    FSensorSdfImportOptions Context;TSharedPtr<FJsonObject> Json,Canonical;
    FString Text=Fields[TEXT("sdf_context")]->GetText().ToString().TrimStartAndEnd();if(Text.IsEmpty())Text=TEXT("{}");
    if(!XoviumSensors::ParseUniqueJsonObject(Text,Json)||!Json.IsValid()
        ||!XoviumSensors::CanonicalSensorStructJson(Json,FSensorSdfImportOptions::StaticStruct(),Canonical)
        ||!FJsonObjectConverter::JsonObjectToUStruct(Canonical.ToSharedRef(),&Context,0,0))
    {Notice->SetText(FText::FromString(TEXT("Invalid SDF mount context. No sensor was imported.")));return;}
    TArray<FSensorSdfDiagnostic> Issues;TArray<FString> Ids;
    const bool Imported=Manager->ImportSdfDefinitionsFile(Fields[TEXT("sdf_file")]->GetText().ToString().TrimStartAndEnd(),Context,Ids,Issues);
    FString Result=Imported?FString::Printf(TEXT("%d sensor(s) queued for the next physics step. Save model profile to keep them."),Ids.Num()):TEXT("SDF import rejected. Active sensors are unchanged.");
    for(const auto& Issue:Issues)Result+=FString::Printf(TEXT("\n%s %s (line %d): %s"),Issue.Severity==ESensorSdfSeverity::Error?TEXT("Error"):TEXT("Warning"),*Issue.Path,Issue.Line,*Issue.Message);
    Notice->SetText(FText::FromString(Result));if(Imported){PendingSelection=Ids[0];bRefreshSelection=true;}
}
void USensorManagerWidget::Apply()
{
    auto* S=Manager?Manager->GetSensor(SelectedId):nullptr; if (!S) return; auto C=S->Configuration;
    auto Text=[&](FName Key) { return Fields[Key]->GetText().ToString(); };
    C.SensorName=Text(TEXT("name")); C.bEnabled=Enabled->IsChecked(); bool Valid=true;
    for (const auto& F:Numbers) if (Applies(F.Kinds,C.Kind)&&!Number(Text(F.Key),C.*F.Member)) Valid=false;
    for (const auto& F:Vectors) if (Applies(F.Kinds,C.Kind)&&!VectorValue(Text(F.Key),C.*F.Member)) Valid=false;
    for (const auto& F:Integers) if (Applies(F.Kinds,C.Kind))
    { double Value; if (!Number(Text(F.Key),Value)||Value<MIN_int32||Value>MAX_int32||FMath::FloorToDouble(Value)!=Value) Valid=false; else C.*F.Member=static_cast<int32>(Value); }
    if (C.Kind==K::Imu)
    {
        const auto Frame=Text(TEXT("imu_orientation")).TrimStartAndEnd();
        C.bImuOrientationEnabled=!Frame.Equals(TEXT("Disabled"),ESearchCase::IgnoreCase);
        if (C.bImuOrientationEnabled)
        {
            bool Found=false;
            for (int32 I=0;I<=static_cast<int32>(EImuOrientationReference::Custom);++I)
                if (Frame.Equals(StaticEnum<EImuOrientationReference>()->GetNameStringByValue(I),ESearchCase::IgnoreCase)) { C.ImuOrientationReference=static_cast<EImuOrientationReference>(I); Found=true; break; }
            if (!Found) Valid=false;
        }
    }
    if (C.Kind==K::Gps)
    {
        const auto Frame=Text(TEXT("gps_frame")).TrimStartAndEnd().ToLower();
        if (Frame==TEXT("bridge_local")) C.GpsGeoreference=EGpsGeoreference::BridgeLocal;
        else if (Frame==TEXT("wgs84")) C.GpsGeoreference=EGpsGeoreference::Wgs84;
        else Valid=false;
        TSharedPtr<FJsonObject> Input, Canonical; FRealGpsConfiguration ReceiverConfig;
        if (!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text(TEXT("real_gps"))),Input) || !Input
            || !XoviumSensors::CanonicalSensorStructJson(Input,FRealGpsConfiguration::StaticStruct(),Canonical)
            || !FJsonObjectConverter::JsonObjectToUStruct(Canonical.ToSharedRef(),&ReceiverConfig,0,0)) Valid=false;
        else C.RealGps=ReceiverConfig;
    }
    if (C.Kind==K::Barometer||C.Kind==K::Airspeed)
    {
        const auto Frame=Text(TEXT("atmosphere_altitude")).TrimStartAndEnd().ToLower();
        if (Frame==TEXT("geographic")) C.bAtmosphereUseGeographicAltitude=true;
        else if (Frame==TEXT("world")) C.bAtmosphereUseGeographicAltitude=false;
        else Valid=false;
    }
    if (C.Kind==K::ForceTorque)
    {
        TSharedPtr<FJsonObject> Input,Canonical;auto Force=C.ForceTorque;
        if (!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text(TEXT("force_torque"))),Input)||!Input
            ||!XoviumSensors::CanonicalSensorStructJson(Input,FForceTorqueConfiguration::StaticStruct(),Canonical)||!FJsonObjectConverter::JsonObjectToUStruct(Canonical.ToSharedRef(),&Force,0,0)) Valid=false;
        else C.ForceTorque=MoveTemp(Force);
    }
    if (C.Kind==K::Dvl)
    {
        TSharedPtr<FJsonObject> Input;FDvlConfiguration Dvl=C.Dvl;FString Error;
        if(!XoviumSensors::ParseUniqueJsonObject(Text(TEXT("dvl")),Input)||!Dvl.LoadJson(Input,Error))Valid=false;
        else C.Dvl=MoveTemp(Dvl);
    }
    if(C.Kind==K::OpticalFlow||C.Kind==K::Camera||C.Kind==K::DepthCamera||C.Kind==K::RgbdCamera||C.Kind==K::SegmentationCamera||C.Kind==K::BoundingBoxCamera||C.Kind==K::ThermalCamera||C.Kind==K::WideAngleCamera||C.Kind==K::OpticalTactile)
    {
        TSharedPtr<FJsonObject> Input,Canonical;auto Camera=C.Camera;
        if(!XoviumSensors::ParseUniqueJsonObject(Text(TEXT("camera")),Input)
            ||!XoviumSensors::CanonicalSensorStructJson(Input,FCameraConfiguration::StaticStruct(),Canonical)||!FJsonObjectConverter::JsonObjectToUStruct(Canonical.ToSharedRef(),&Camera,0,0))Valid=false;
        else C.Camera=MoveTemp(Camera);
    }
    if(C.Kind==K::SegmentationCamera)
    {
        TSharedPtr<FJsonObject> Input,Canonical;auto Value=C.Segmentation;
        if(!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text(TEXT("segmentation"))),Input)
            ||!XoviumSensors::CanonicalSensorStructJson(Input,FSegmentationConfiguration::StaticStruct(),Canonical)||!FJsonObjectConverter::JsonObjectToUStruct(Canonical.ToSharedRef(),&Value,0,0))Valid=false;
        else C.Segmentation=MoveTemp(Value);
    }
    if(C.Kind==K::Lidar||C.Kind==K::GpuLidar||C.Kind==K::RayLidar)
    {
        TSharedPtr<FJsonObject> Input;auto Value=C.Lidar;FString Error;
        if(!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text(TEXT("lidar"))),Input)||!Value.LoadJson(Input,Error))Valid=false;
        else C.Lidar=MoveTemp(Value);
    }
    if(C.Kind==K::RayLidar)
    {
        TSharedPtr<FJsonObject> Input;auto Value=C.RayLidar;FString Error;
        if(!XoviumSensors::ParseUniqueJsonObject(Text(TEXT("rt_lidar")),Input)||!Value.LoadJson(Input,Error))Valid=false;
        else C.RayLidar=Value;
    }
    if(C.Kind==K::GpuLidar)
    {
        TSharedPtr<FJsonObject> Input;auto Value=C.GpuLidar;FString Error;
        if(!XoviumSensors::ParseUniqueJsonObject(Text(TEXT("gpu_lidar")),Input)||!Value.LoadJson(Input,Error))Valid=false;
        else C.GpuLidar=Value;
    }
    if(C.Kind==K::OpticalFlow)
    {
        TSharedPtr<FJsonObject> Input;auto Value=C.OpticalFlow;FString Error;
        if(!XoviumSensors::ParseUniqueJsonObject(Text(TEXT("optical_flow")),Input)||!Value.LoadJson(Input,Error))Valid=false;
        else C.OpticalFlow=MoveTemp(Value);
    }
    if(C.Kind==K::Touch)
    {
        TSharedPtr<FJsonObject> Input;auto Value=C.Touch;FString Error;
        if(!XoviumSensors::ParseUniqueJsonObject(Text(TEXT("touch")),Input)||!Value.LoadJson(Input,Error))Valid=false;
        else C.Touch=MoveTemp(Value);
    }
    if(C.Kind==K::Environmental)
    {
        TSharedPtr<FJsonObject> Input;auto Value=C.Environmental;FString Error;
        if(!XoviumSensors::ParseUniqueJsonObject(Text(TEXT("environmental")),Input)||!Value.LoadJson(Input,Error))Valid=false;
        else C.Environmental=MoveTemp(Value);
    }
    if(C.Kind==K::LogicalAudio)
    {
        TSharedPtr<FJsonObject> Input;auto Value=C.LogicalAudio;FString Error;
        if(!XoviumSensors::ParseUniqueJsonObject(Text(TEXT("logical_audio")),Input)||!Value.LoadJson(Input,Error))Valid=false;
        else C.LogicalAudio=Value;
    }
    if(C.Kind==K::LogicalCamera)
    {
        TSharedPtr<FJsonObject> Input,Canonical;auto Value=C.LogicalCamera;
        if(!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text(TEXT("logical_camera"))),Input)
            ||!XoviumSensors::CanonicalSensorStructJson(Input,FLogicalCameraConfiguration::StaticStruct(),Canonical)||!FJsonObjectConverter::JsonObjectToUStruct(Canonical.ToSharedRef(),&Value,0,0))Valid=false;
        else C.LogicalCamera=MoveTemp(Value);
    }
    if(C.Kind==K::WideAngleCamera)
    {
        TSharedPtr<FJsonObject> Input,Canonical;auto Value=C.WideAngle;
        if(!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text(TEXT("wide_angle"))),Input)
            ||!XoviumSensors::CanonicalSensorStructJson(Input,FWideAngleConfiguration::StaticStruct(),Canonical)||!FJsonObjectConverter::JsonObjectToUStruct(Canonical.ToSharedRef(),&Value,0,0))Valid=false;
        else C.WideAngle=MoveTemp(Value);
    }
    if(C.Kind==K::ThermalCamera)
    {
        TSharedPtr<FJsonObject> Input,Canonical;auto Value=C.Thermal;
        if(!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text(TEXT("thermal"))),Input)
            ||!XoviumSensors::CanonicalSensorStructJson(Input,FThermalCameraConfiguration::StaticStruct(),Canonical)||!FJsonObjectConverter::JsonObjectToUStruct(Canonical.ToSharedRef(),&Value,0,0))Valid=false;
        else C.Thermal=MoveTemp(Value);
    }
    if(C.Kind==K::BoundingBoxCamera)
    {
        TSharedPtr<FJsonObject> Input,Canonical;auto Value=C.BoundingBox;
        if(!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text(TEXT("bounding_box"))),Input)
            ||!XoviumSensors::CanonicalSensorStructJson(Input,FBoundingBoxConfiguration::StaticStruct(),Canonical)||!FJsonObjectConverter::JsonObjectToUStruct(Canonical.ToSharedRef(),&Value,0,0))Valid=false;
        else C.BoundingBox=MoveTemp(Value);
    }
    if(C.Kind==K::OpticalTactile)
    {
        TSharedPtr<FJsonObject> Input,Canonical;auto Tactile=C.OpticalTactile;
        if(!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text(TEXT("optical_tactile"))),Input)
            ||!XoviumSensors::CanonicalSensorStructJson(Input,FOpticalTactileConfiguration::StaticStruct(),Canonical)||!FJsonObjectConverter::JsonObjectToUStruct(Canonical.ToSharedRef(),&Tactile,0,0))Valid=false;
        else C.OpticalTactile=MoveTemp(Tactile);
    }
    if (C.Kind==K::Contact||C.Kind==K::Touch)
    {
        C.CollisionName=Text(TEXT("collision"));TSharedPtr<FJsonObject> Input,Canonical;auto Contact=C.Contact;
        if(!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text(TEXT("contact"))),Input)||!Input
            ||!XoviumSensors::CanonicalSensorStructJson(Input,FContactConfiguration::StaticStruct(),Canonical)||!FJsonObjectConverter::JsonObjectToUStruct(Canonical.ToSharedRef(),&Contact,0,0))Valid=false;
        else C.Contact=MoveTemp(Contact);
    }
    if (C.Kind==K::Altimeter)
    {
        C.bAltimeterUseInitialReference=Text(TEXT("alt_reference")).TrimStartAndEnd().Equals(TEXT("auto"),ESearchCase::IgnoreCase);
        if (!C.bAltimeterUseInitialReference&&!Number(Text(TEXT("alt_reference")),C.AltimeterReferenceM)) Valid=false;
    }
    if (!XoviumSensors::NoiseChannels(C.Kind).IsEmpty())
    {
        TSharedPtr<FJsonObject> Json;
        if (!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text(TEXT("noise_models"))),Json)||!Json) Valid=false;
        else
        {
            C.NoiseModels.Reset();
            for (const auto& Entry:Json->Values)
            {
                const TSharedPtr<FJsonObject>* Item; FSensorNoiseConfiguration Noise;
                if (!Entry.Value->TryGetObject(Item)) { Valid=false; break; }
                auto Canonical=MakeShared<FJsonObject>();
                for (const auto& Field:(*Item)->Values)
                {
                    auto* Property=FindFProperty<FProperty>(FSensorNoiseConfiguration::StaticStruct(),FName(*Field.Key));
                    if (!Property||Field.Value->IsNull()) { Valid=false; break; }
                    if (Property->GetFName()==FName(TEXT("Type")))
                    {
                        FString Type;
                        if (!Field.Value->TryGetString(Type)||StaticEnum<ESensorNoiseType>()->GetValueByNameString(Type)==INDEX_NONE) { Valid=false; break; }
                    }
                    else if (Field.Value->Type!=EJson::Number) { Valid=false; break; }
                    Canonical->SetField(Property->GetName(),Field.Value);
                }
                if (!Valid||!FJsonObjectConverter::JsonObjectToUStruct(Canonical,&Noise,0,0)) { Valid=false; break; }
                C.NoiseModels.Add(FName(*Entry.Key),Noise);
            }
        }
    }
    if (!Valid) { Notice->SetText(FText::FromString(TEXT("Enter finite numbers, comma-separated vectors, integer counts, and valid noise/receiver JSON with known fields."))); return; }
    Notice->SetText(FText::FromString(Manager->ConfigureSensor(SelectedId,C)?TEXT("Configuration queued for the next physics step."):Manager->LastError));
}

void USensorManagerWidget::FillEnvironment()
{
    const auto* Bus=GetWorld()?GetWorld()->GetSubsystem<USensorWorldSubsystem>():nullptr; if (!Bus) return;
    const auto E=Bus->GetEnvironment();
    Fields[TEXT("env_pressure")]->SetText(FText::FromString(E.bOverrideAtmosphere?FString::Printf(TEXT("%.10g"),E.Atmosphere.SeaLevelPressurePa):TEXT("provider")));
    Fields[TEXT("env_temperature")]->SetText(FText::FromString(FString::Printf(TEXT("%.10g"),E.Atmosphere.SeaLevelTemperatureK)));
    Fields[TEXT("env_wind")]->SetText(FText::FromString(E.bOverrideWind?VectorText(E.WindNedMps):TEXT("provider")));
    Fields[TEXT("env_magnetic")]->SetText(FText::FromString(E.bOverrideMagneticField?VectorText(E.MagneticFieldNedTesla):TEXT("provider")));
}
void USensorManagerWidget::ApplyEnvironment()
{
    auto* Bus=GetWorld()?GetWorld()->GetSubsystem<USensorWorldSubsystem>():nullptr; if (!Bus) return;
    auto E=Bus->GetEnvironment();
    auto Text=[&](const TCHAR* Key){return Fields[Key]->GetText().ToString().TrimStartAndEnd();};
    E.bOverrideAtmosphere=!Text(TEXT("env_pressure")).Equals(TEXT("provider"),ESearchCase::IgnoreCase);
    E.bOverrideWind=!Text(TEXT("env_wind")).Equals(TEXT("provider"),ESearchCase::IgnoreCase);
    E.bOverrideMagneticField=!Text(TEXT("env_magnetic")).Equals(TEXT("provider"),ESearchCase::IgnoreCase);
    if ((E.bOverrideAtmosphere&&(!Number(Text(TEXT("env_pressure")),E.Atmosphere.SeaLevelPressurePa)||!Number(Text(TEXT("env_temperature")),E.Atmosphere.SeaLevelTemperatureK)))
        ||(E.bOverrideWind&&!VectorValue(Text(TEXT("env_wind")),E.WindNedMps))
        ||(E.bOverrideMagneticField&&!VectorValue(Text(TEXT("env_magnetic")),E.MagneticFieldNedTesla)))
    { Notice->SetText(FText::FromString(TEXT("Enter finite environment values, comma-separated vectors, or provider to restore physics inputs."))); return; }
    Notice->SetText(FText::FromString(Bus->SetEnvironment(E)?TEXT("Environment queued for all sensors at the next simulation boundary. PX4 flight sensors retain their existing inputs."):Bus->EnvironmentError));
}

void USensorManagerWidget::ApplyWaterCurrent()
{
    auto* Bus=GetWorld()?GetWorld()->GetSubsystem<USensorWorldSubsystem>():nullptr;if (!Bus) return;
    const auto Text=Fields[TEXT("env_water")]->GetText().ToString().TrimStartAndEnd();bool Accepted=false;
    if (Text.Equals(TEXT("unavailable"),ESearchCase::IgnoreCase)) Accepted=Bus->RemoveVectorField(TEXT("water_velocity"));
    else
    {
        FSensorVectorField Field;
        if (!VectorValue(Text,Field.UniformValue)) { Notice->SetText(FText::FromString(TEXT("Enter a finite NED current vector in m/s, or unavailable.")));return; }
        Accepted=Bus->SetVectorField(TEXT("water_velocity"),Field);
    }
    Notice->SetText(FText::FromString(Accepted?TEXT("Water-current field queued for the next simulation boundary."):Bus->EnvironmentError));
}

void USensorManagerWidget::UpdateImagePreview(const FImageMeasurement& M)
{
    if(GUsingNullRHI||M.bDepth||M.Width<1||M.Height<1)return;
    if(M.Pixels.IsEmpty()){if(M.Texture){FSlateBrush B;B.SetResourceObject(M.Texture);B.ImageSize=FVector2D(M.Width,M.Height);Preview->SetBrush(B);PreviewBox->SetVisibility(ESlateVisibility::Visible);}return;}
    if(!PreviewTexture||PreviewTexture->GetSizeX()!=M.Width||PreviewTexture->GetSizeY()!=M.Height)
    {PreviewTexture=UTexture2D::CreateTransient(M.Width,M.Height,PF_B8G8R8A8);PreviewTexture->SRGB=true;PreviewTexture->UpdateResource();}
    const int32 Count=M.Width*M.Height;auto* Data=static_cast<FColor*>(FMemory::Malloc(Count*sizeof(FColor)));
    for(int32 I=0;I<Count;++I)
    {
        if(M.PixelFormat==ECameraPixelFormat::Rgb8)Data[I]=FColor(M.Pixels[I*3],M.Pixels[I*3+1],M.Pixels[I*3+2],255);
        else{const uint8 Value=M.PixelFormat==ECameraPixelFormat::Mono16?M.Pixels[I*2+1]:M.Pixels[I];Data[I]=FColor(Value,Value,Value,255);}
    }
    auto* Region=new FUpdateTextureRegion2D(0,0,0,0,M.Width,M.Height);
    PreviewTexture->UpdateTextureRegions(0,1,Region,M.Width*4,4,reinterpret_cast<uint8*>(Data),[](uint8* Bytes,const FUpdateTextureRegion2D* R){FMemory::Free(Bytes);delete R;});
    FSlateBrush B;B.SetResourceObject(PreviewTexture);B.ImageSize=FVector2D(M.Width,M.Height);Preview->SetBrush(B);PreviewBox->SetVisibility(ESlateVisibility::Visible);
}

void USensorManagerWidget::TriggerSelected(){RequestCapture(false);}
void USensorManagerWidget::TriggerGroup(){RequestCapture(true);}
void USensorManagerWidget::RequestCapture(bool Group)
{
    if(!Manager)return;const auto Value=Fields[TEXT("trigger_time")]->GetText().ToString().TrimStartAndEnd();int64 Time=-1;
    bool Valid=!Value.IsEmpty();
    if(!Value.Equals(TEXT("next"),ESearchCase::IgnoreCase))
    {
        Time=0;for(TCHAR Digit:Value){if(Digit<'0'||Digit>'9'||Time>(MAX_int64-(Digit-'0'))/10){Valid=false;break;}Time=Time*10+Digit-'0';}
    }
    if(!Valid)
    {Notice->SetText(FText::FromString(TEXT("Capture time must be next or a nonnegative integer in simulation microseconds.")));return;}
    TArray<FString> Ids;
    if(Group){for(auto* S:Manager->GetAllSensors())if(S->Configuration.bEnabled&&S->Configuration.Camera.bTriggered)Ids.Add(S->Configuration.SensorId);}
    else Ids.Add(SelectedId);
    const bool Queued=Manager->TriggerSensors(Ids,Time);
    Notice->SetText(FText::FromString(Queued?TEXT("Capture request queued; waiting for its simulation time and all selected cameras to be ready."):Manager->LastError));
}

void USensorManagerWidget::PlayAudio()
{
    auto* S=Manager?Cast<ULogicalAudioSensorComponent>(Manager->GetSensor(SelectedId)):nullptr;
    Notice->SetText(FText::FromString(S&&S->PlayLogicalAudioSource()?TEXT("Play queued for the next physics boundary."):TEXT("Enable emission and Apply before playing a logical audio source.")));
}
void USensorManagerWidget::StopAudio()
{
    auto* S=Manager?Cast<ULogicalAudioSensorComponent>(Manager->GetSensor(SelectedId)):nullptr;
    Notice->SetText(FText::FromString(S&&S->StopLogicalAudioSource()?TEXT("Stop queued for the next physics boundary."):TEXT("Select a logical audio emitter first.")));
}

void USensorManagerWidget::ArmTouch()
{
    const bool Accepted=Manager&&Manager->ArmTouchSensor(SelectedId,true);
    Notice->SetText(FText::FromString(Accepted?TEXT("Touch arm/restart queued for the next physics boundary."):TEXT("Select a touch sensor before arming.")));
}
void USensorManagerWidget::DisarmTouch()
{
    const bool Accepted=Manager&&Manager->ArmTouchSensor(SelectedId,false);
    Notice->SetText(FText::FromString(Accepted?TEXT("Touch disarm queued for the next physics boundary."):TEXT("Select a touch sensor before disarming.")));
}
