Xovium Sensors Blueprint guide
==============================

Setup and first use
-------------------

This plugin ships with Xovium Installer for Ubuntu 24.04 x86-64 and Unreal
Engine 5.6.1. From the installer root, run ``./install.sh`` and select Unreal;
provide the Epic Linux engine ZIP when prompted. For an installed Unreal component,
run ``./install.sh --refresh-unreal --jobs 4`` to build and install updates.
The installer preserves the project's shared ``Plugins`` link.

Launch Unreal from the installed ``scripts/run.sh`` menu. Press **F4**, choose a
sensor type, and click **Add selected sensor type**. Select a sensor, edit its
settings, and press **Apply configuration**. The panel supports enable, disable,
reset, removal, saved profiles and recording. Press F4 or Escape to close it.
Numeric sensors work headlessly; rendered measurements require a GPU. New C++
classes require a rebuild and editor restart.

For an IMU Blueprint, enable **Show Plugin Content** in Unreal Editor, duplicate
``BP_IMUSensor`` and ``DA_GenericIMU``, set the definition's **Sensor Class** to your
Blueprint, and instantiate it with **Add From Definition**. Inherit the native
sampling event for normal use. The `runtime and Blueprint guide <https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/RuntimeSensors.md>`_ gives
exact IMU node connections, architecture and lifecycle examples. Detailed guides
and test fixtures stay in Git; source release ZIPs contain the runtime assets.


Selected PX4 inputs
-------------------

F4 can select managed IMU, GNSS/Real GPS, magnetometer, barometer, airspeed,
one LiDAR range cell and downward optical flow as flight inputs. Routing is opt-in per vehicle; its status
shows actual source IDs and freshness. The existing 4 ms PX4 synchronization
continues. See `Px4Routing.rst <https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/Px4Routing.rst>`_ for controls, Blueprint connections,
profiles, conversions and receiver limits. Other sensor families continue to
publish and record internally. Optical flow uses HIL_OPTICAL_FLOW with the
mounting, timing and receiver constraints described in that guide.

Recording all sensor families
-----------------------------

F4 provides Start typed recording, Stop recording and live recording status.
Closing F4 keeps recording active. Use SensorWorldSubsystem.StartRecording and
StopRecording directly in Blueprint or headless code. Unique files are stored
under Saved/SensorRecordings; Tools/xovrec.py inspects and exports them without
Unreal. See `Recording.rst <https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/Recording.rst>`_ for exact Blueprint connections, filtering,
lossless array formats, resource limits and incomplete-file recovery.

RGB and depth cameras
---------------------

Choose ``camera`` or ``depth_camera`` in F4, or use AddGenericSensor with Camera
or DepthCamera. Existing BP_RGBCamera/BP_DepthCamera and their generic definitions
inherit the native capture pipeline. Leave OnSampleSensor inherited for normal
GPU capture. The existing manager, scheduler, routing and profiles are shared.

The camera JSON control accepts colorFormat (Rgb8, Mono8, Mono16, BayerRggb8,
BayerBggr8, BayerGbrg8, BayerGrbg8), bCustomIntrinsics, intrinsics (fx, fy, cx, cy,
skew), bCustomProjection, projection (fx, fy, cx, cy), projectionTx/Ty,
opticalFrameId, noiseMean, noiseStdDev, bHideOwner and distortion. Brown distortion
uses the pinned Ogre pass for ordinary color cameras, with metadata-only mode
for other families; see `CameraDistortion.rst <https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/CameraDistortion.rst>`_. Depth outputs Depth32f
regardless of the stored color format. Calibration values use pixels. Color
noise follows the selected Ogre2 shader's nonlinear normalized-light behavior;
depth noise uses metres. Seed edits take effect on Reset. FOV, clips, mounting,
noise and calibration update without reallocating the GPU target; resolution or
RGB/depth capture-source changes rebuild it. Invalid edits are rejected together.

Subscribe to SensorWorldSubsystem.OnImageMeasurement. Pixels is a complete,
immutable row-major CPU image with PixelFormat and RowStrideBytes. Depth is
little-endian IEEE float32 forward optical depth in metres. Negative infinity
means too close, positive infinity means beyond range or absent geometry, and
NaN remains invalid. A depth point is PixelRayFrd(x+0.5,y+0.5) times depth.
Calibration includes the effective rendering intrinsics and optical frame name.
TimeUs is capture simulation time; DeliveryTimeUs is the later publication
boundary. CapturePositionNedM and CaptureFrdToNed describe the actual mount.

The GPU queue holds one pending frame per sensor. If readback is late, a new
capture is skipped and counted instead of accumulating work. Publication occurs
on a subsequent scheduled sensor callback. ReadPixel reads the most recent
completed processed CPU image and returns false until one is available; it never
waits for the GPU. Texture remains a mutable, raw GPU preview for existing users;
use Pixels for stable data and processed noise/format. F4 previews processed RGB
frames and shows centre depth, timestamps, byte counts and skipped captures at
10 Hz. Null-RHI sessions report image capture unavailable without inventing data;
offscreen GPU sessions support normal capture.

For an external image producer, make a Blueprint subclass of the corresponding
camera Blueprint or UCameraSensorComponent and override OnSampleSensor:

1. Obtain a fresh image with its simulation capture timestamp. Use an FColor array
   of sRGB bytes for color, or a float array of forward depth in metres for depth.
2. Call BuildColorImage(Colors, CaptureTimeUs) or
   BuildDepthImage(DepthM, CaptureTimeUs), then branch on success.
3. Set CapturePositionNedM and CaptureFrdToNed when the producer has its own pose.
4. Call PublishImageMeasurement with the returned measurement in that callback.

Both build nodes apply configured encoding, calibration and sensor-specific noise.
Use GetCameraCalibration and PixelRayFrd for downstream processing. Publication
rejects stale/future timestamps and malformed payloads. OnSensorStarted/Stopped
can start/stop the external producer; OnSensorConfigurationChanged discards its
pending frames. Reset the producer alongside the sensor when rewinding simulation.
Call manager EnableSensor, ConfigureSensor, ResetSensor and RemoveSensor for
lifecycle operations; changes take effect between sampling passes. Explicit
SaveSensorConfiguration/LoadSensorConfiguration round-trip the complete camera
configuration and existing Blueprint class reference.

See `GazeboCompatibility.rst <https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/GazeboCompatibility.rst>`_ for exact version/source comparisons,
Bayer-label and calibration differences, noise reproducibility limits and remaining
camera capabilities, recording and PX4 routing work.

SDF definitions
---------------

F4 can import a supported standalone SDF 1.12 sensor file. Use the optional mount
context for rigid frame transforms and ID prefixes, then save the model profile
to keep imported sensors. Unsupported fields and invalid rates produce explicit
diagnostics. Blueprint users can call ``Parse Sensor`` / ``Parse Sensor File``
or the manager's atomic ``Import Sdf Sensors`` / ``Import Sdf File`` nodes.
See `SdfImport.rst <https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/SdfImport.rst>`_ for examples, exact connections, frame/noise
semantics and the remaining system-plugin/legacy import scope. Existing camera,
Real GPS and DynamicTerrain integrations are preserved.

Optical tactile Blueprint
-------------------------

Choose ``optical_tactile`` in F4 or call AddGenericSensor(OpticalTactile).
BP_OpticalTactileSensor and DA_GenericOpticalTactile inherit the native asynchronous
depth-capture pipeline. Place the camera behind the sensing surface and configure
its image, clip, FOV and OpticalTactile sensing volume. F4 shows valid-pixel count,
capture/delivery times, skipped captures and the centre normal when valid. The
``optical_tactile`` JSON field exposes every sensing-volume and noise option.
Measurements contain dimensionless surface normals and metric points, not force.

A Blueprint subclass can leave OnSampleSensor inherited to use native GPU capture.
To use an existing external camera, override OnSampleSensor and connect:

1. Obtain the organized forward-depth array in metres and its capture timestamp.
2. ApplyTactileDepthNoise (optional, in-place depth array).
3. ReconstructDepthPoints -> PointsFrdM, then branch on success.
4. CalculateOpticalTactile(PointsFrdM, CaptureTimeUs) -> Measurement; branch on success.
5. PublishOpticalTactileMeasurement(Measurement).

An existing organized FRD point cloud can connect directly at step 4. Its width
and height must equal the sensor configuration. Publish only inside the scheduled
OnSampleSensor callback; stale/future timestamps and duplicate publication are
rejected. Subscribe to SensorWorldSubsystem.OnOpticalTactileMeasurement for the
complete immutable image. ValidPixels distinguishes unavailable/border pixels.
Use inherited OnSensorStarted/Stopped for external producer lifecycle; discard
its old frames on configuration changes/reset. New Blueprint classes are authored
in the editor, then instantiated through the existing manager at runtime.

RGBD and organized point clouds
-------------------------------

Choose ``rgbd_camera`` in F4 or AddGenericSensor(RgbdCamera), or instantiate
DA_GenericRGBDCamera / BP_RGBDCamera. One scheduled capture produces matching
RGB8, metric R32F depth and an optional organized XYZRGB cloud. The two native
scene captures use the same simulation boundary, pose and intrinsics; publication
waits for both readbacks and delivers one FRgbdMeasurement. The queue holds only
one pair. A slow half delays the whole pair and increments skipped captures.

Subscribe to SensorWorldSubsystem.OnRgbdMeasurement for the complete frame.
Color, Depth and PointCloud share TimeUs, DeliveryTimeUs and calibration. The
shared OnOrganizedPointCloudMeasurement event also publishes its cloud after
the RGBD event. Removing the sensor from the RGBD callback cancels that subsequent
cloud event. One complete RGBD frame increments the sensor sample count once.
ReadPixel returns the completed RGBD forward depth; use the Color image bytes for
RGB. F4 shows the RGB preview, centre depth, image/cloud byte counts and times.

The camera JSON has bPublishPointCloud (on by default for RGBD), optional
bOverrideDepthNear/DepthNearM and bOverrideDepthFar/DepthFarM. Those extra depth
limits apply after noise and do not erase RGB. The main camera near/far range
still limits both streams. RGBD always publishes RGB8; unsupported monochrome or
Bayer requests are rejected instead of ignored. RangeBackgroundSrgb specifies
normalized sRGB for pixels outside the main depth range (black by default).
Depth-only clipping preserves their scene color. Source noise perturbs FLU xyz
by the same value, equivalent to (+n,-n,-n) in the published FRD frame, and applies
a related perturbation to encoded RGB. A noisy point need not lie on the original
pixel ray. Read the compatibility notes before combining it with another model.

For a standalone DepthCamera, enable bPublishPointCloud to obtain an organized
cloud from the existing depth capture. Its color is per-frame inverse depth
grayscale, matching Gazebo DepthCameraSensor; this does not start another color
capture. Depth and cloud share a capture timestamp. The existing image event
remains available, followed by OnOrganizedPointCloudMeasurement.

Cloud Data contains Width*Height points in row order. Each 16-byte point holds
little-endian float32 forward/right/down metres at offsets 0/4/8 and B/G/R bytes
at 12/13/14, with a zero padding byte at 15. ReadOrganizedPoint(PointCloud,X,Y)
returns PositionFrdM, Color and a validity bool. Branch on that bool before using
coordinates: nonfinite points are retained explicitly. bIsDense means all xyz
values are finite; it does not assert that noisy points remain within clip limits.
Calibration and capture pose travel with the cloud. Native consumers can use
GetNativeSensorStatus by const reference to avoid copying large frames; copy a
packet when it must survive the next publication.

An external synchronized producer connects these nodes inside OnSampleSensor:

1. BuildRgbdFrame(Colors, DepthM, CaptureTimeUs) -> RGBD measurement; branch on success.
2. If the producer has an external pose, set identical CapturePositionNedM and
   CaptureFrdToNed on Color, Depth and the enabled PointCloud.
3. PublishRgbdMeasurement(Measurement).

For an external depth-only producer, use BuildDepthImageAndCloud(DepthM,
CaptureTimeUs) -> Image, PointCloud, then PublishDepthFrame(Image, PointCloud).
The processing nodes apply noise once, retaining correlated depth/cloud values.
Mismatched timestamps, extents, calibrations, poses and malformed payloads reject
the whole publication. Start/stop, enable, configure, reset, remove and explicit
profile save/load use the same lifecycle APIs as the other cameras.

Segmentation cameras (in development)
------------------------------------

Add ``segmentation_camera`` from F4, or instantiate
``/XoviumSensors/BP_SegmentationCamera`` through Add Sensor / Add From Definition
with ``DA_GenericSegmentationCamera``. The sensor inherits scheduled native GPU
capture. Configure the ordinary camera extent, near/far clip, mounting pose,
rate and intrinsics; the Segmentation JSON selects ``Semantic`` or ``Panoptic``,
background label (0..255), normalized sRGB background color and colored output.
Rendering requires a GPU; null-RHI/headless mode reports an explicit diagnostic.
The project enables Custom Depth-Stencil Pass with Stencil (``r.CustomDepth=3``).

Add a ``Sensor Label Component`` to each actor to classify. Set Class Id (0..255),
Object Key (an authored stable string, or blank to generate a UUID), and Instance
Id (0 allocates, otherwise 1..65535). Empty Component Selectors labels all
primitives owned by that actor; names/tags can select a subset. Call Apply Label
after adding/removing matching primitives. Configure Label validates before
queueing the change. The world subsystem's Set Visual Label / Remove Visual
Label nodes provide the same API for procedural actors. Changes become visible
together at the next completed simulation boundary. An object key cannot be
shared by different live actors; per-class instance IDs remain reserved after
removal, so deleting another object never renumbers surviving labels. Author a
persistent Object Key when identity must survive actor reconstruction.

Blueprint connections:

* Native sampling: derive a Blueprint from Segmentation Sensor Component and
  leave Event On Sample Sensor inherited, or call Parent: On Sample Sensor once.
* Subscribe: Get World Subsystem (Sensor World Subsystem) -> Bind Event to
  On Segmentation Measurement. Filter Vehicle Id and Sensor Id, then use Read
  Segmentation Label with integer X/Y for Class Id and Instance Id.
* External mask producer: Event On Sample Sensor(State) -> Build Segmentation
  Frame(Tokens, Objects, State.TimeUs) -> Branch(success) -> Publish Segmentation
  Measurement. Tokens are row-major world capture tokens, zero for background;
  Objects comes from Enumerate Visual Labels. Publication is accepted only
  during this sensor's scheduled callback, once per callback. Do not also call
  the native parent sampling path in an external-producer Blueprint.
* Initialize/Start/Stop/Configuration Changed hooks can acquire or release an
  external producer. Use manager Enable/Configure/Reset/Remove operations;
  removal inside a subscription cancels the next capture and publication.

LabelsRgb8 contains semantic [class,class,class] or panoptic
[instance_low,instance_high,class] bytes. Panoptic instance zero is background.
ColoredRgb8 is an optional visualization; use labels and VisibleObjects for
identity, because visualization colors can collide. Measurements include actual
capture and delivery timestamps, calibration, sensor pose and skipped captures.
F4 previews the delivered color map and shows the center label, object count and
frame diagnostics. The sensor restores existing primitive stencil settings
before returning; its post-process material belongs only to its capture camera.

Opaque and translucent geometry pass actual-source rendered comparisons and
lifecycle tests. Transparent surfaces are opaque only for label captures, as in
Gazebo; original material slots and ordinary RGB output are restored afterward.
Material-driven vertex displacement on translucent surfaces is not reproduced
by this label pass. The full sensor ecosystem rollout remains pending. Segmentation IDs are exact, so nonzero camera image noise is rejected.

Bounding-box cameras
--------------------

``boundingbox_camera`` provides visible/full 2D and oriented 3D boxes using the
shared object labels, capture scheduler and typed bus. F4 exposes mode, class and
pixel filters, optional RGB overlays and profiles. Native geometry supports
static/procedural meshes. See `BoundingBoxCamera.rst <https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/BoundingBoxCamera.rst>`_ for exact
Blueprint connections, coordinate conventions, source deviations and limits.

Thermal camera Blueprint
------------------------

Choose ``thermal_camera`` in F4, call AddGenericSensor(ThermalCamera), or instantiate
DA_GenericThermalCamera with BP_ThermalCamera. Keep OnSampleSensor inherited to
use native GPU capture. The shipped Blueprint/definition assets require no runtime
graph editing. Create new subclasses in Unreal Editor, compile/save them, then
select their existing class when adding a sensor. The generic material and linear
UV ramp texture are included in installer/release asset validation.

Add ThermalSurfaceComponent to a scene actor, set TemperatureK (for example
315.25), and leave ComponentSelectors empty to tag all its primitives. For a
texture, enable bUseHeatSignature, choose a Texture2D with sRGB disabled, and set
SignatureMinTemperatureK/SignatureMaxTemperatureK. The texture's linear red
channel and the mesh's UV0 define temperature; visible lighting is independent.
Use ConfigureSurface for atomic live edits. On component removal the world
registry releases its primitive ownership at the next physics boundary.

The F4 thermal JSON accepts bUseWorldAmbient, ambientTemperatureK, ambientRangeK,
minTemperatureK, maxTemperatureK, linearResolutionK, noiseStdDevK, biasK,
bGazeboHeatQuantization and bGazeboL8ResolutionFallback. Select Mono16 or Mono8
in camera.colorFormat. Setting bUseWorldAmbient=true reads the shared atmosphere's
sea-level temperature; otherwise the explicit ambient value is used. The panel
shows kelvin, K/code, image size, capture/delivery timestamps and skipped captures.
Its grayscale preview is auto-ranged for display; use raw codes/resolution for
measurement. Profiles retain all fields, class and definition references.

Subscribe to SensorWorldSubsystem.OnThermalMeasurement. Use ReadTemperature with
Measurement, X and Y -> success + Kelvin; branch on success. The measurement's
Pixels are immutable row-major little-endian codes, with RowStrideBytes and
LinearResolutionK defining layout. VehicleId plus SensorId is the routing key.

For an external physical temperature producer, subclass BP_ThermalCamera and
wire OnSampleSensor as follows:

1. Capture arrays with the same dimensions and a valid FSensorPhysicsState.
   SourceIndices is 0 for ambient and 1..N for the Surfaces array. Every surface
   has a unique SourceId and validated absolute-temperature configuration.
2. Provide SignatureRed (linear 0..1 per pixel) when a visible source uses UV heat.
   Provide AmbientColors (linear unlit RGB8 per pixel) when AmbientRangeK > 0.
   Unused arrays may be empty; ordinary display RGB is not a heat signature.
3. Connect arrays and CaptureState -> BuildThermalFrame -> success branch.
4. Connect the returned Measurement -> PublishThermalMeasurement, inside the
   scheduled callback. The build node applies configured source quantization,
   kelvin noise/bias, calibration and capture pose/time. Publication validates the
   complete payload and rejects stale/future timestamps.

OnSensorStarted/Stopped start/stop an external producer. OnSensorConfigurationChanged
must discard its pending frames. Manager ConfigureSensor/EnableSensor/ResetSensor/
RemoveSensor apply between sampling passes; removal during publication cancels
later delivery. Reset explicitly restarts the deterministic noise stream. Use
SaveSensorConfiguration/LoadSensorConfiguration for per-model profiles under
Saved/SensorProfiles. Headless numeric/configuration APIs construct no widgets;
rendered images require an offscreen or visible GPU session.

`ThermalSourceFindings.rst <https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/ThermalSourceFindings.rst>`_ lists the measured source differences,
including translucent ambient color and the tiny positive near plane. These are
artistic temperature images, without radiometric emissivity or heat transfer.

Wide-angle camera Blueprint
---------------------------

Choose ``wide_angle_camera`` in F4 or add DA_GenericWideAngleCamera, which selects
BP_WideAngleCamera. It inherits six native capture views and publishes immutable
RGB8/Mono8/Mono16 images on OnImageMeasurement. The lens JSON controls five presets
or a custom radial mapping; GetLensRay and ProjectDirection supply actual fisheye
calibration. See `WideAngleCamera.rst <https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/WideAngleCamera.rst>`_ for exact Blueprint connections,
rendering conventions, runtime/profile behavior and measured source differences.

Triggered capture
-----------------

The seven camera families support ``Camera.bTriggered``. Use Trigger Capture
on the sensor, or Trigger Sensor / Trigger Sensors on its manager. Requests
may target an absolute simulation time; grouped cameras capture a common
physics boundary after all are ready. A single request delivers its image
without a second trigger. F4 exposes selected/group triggers, scheduling and
live status. See `TriggeredCamera.rst <https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/TriggeredCamera.rst>`_ for exact Blueprint
connections, lifecycle behavior, source comparisons and the disabled-sensor
compatibility difference. Trigger mode uses the existing camera assets.

Logical camera
--------------

``BP_LogicalCamera`` / ``DA_GenericLogicalCamera`` provide CPU model-origin
frustum detection with typed relative poses, F4 controls and saved profiles.
It runs headlessly and uses shared world snapshots. See
`LogicalCamera.rst <https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/LogicalCamera.rst>`_ for actor registration, Blueprint wiring,
actual Gazebo comparisons and documented numerical corrections.

GPU LiDAR
---------

Use BP_GpuLidar / DA_GenericGpuLidar or select gpu_lidar in F4 for native
rendered range and reflectivity scans. Add LidarSurfaceComponent to scene
objects for authored reflectivity and visibility masks. The existing typed
LiDAR bus carries immutable capture/delivery timestamps and organized FRD
clouds. Read `GpuLidarSourceFindings.rst <https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/GpuLidarSourceFindings.rst>`_ for exact Blueprint
connections, settings, source comparisons, clipping and deformation/particle
limitations. Offscreen GPU capture is supported; null-RHI reports unavailable.

Logical audio
-------------

BP_LogicalAudioSensor / DA_GenericLogicalAudio provide CPU spherical logical
source detection and optional emission. F4 exposes source/detector settings,
play/stop and normalized level diagnostics. Profiles and headless operation use
the existing manager. See `LogicalAudio.rst <https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/LogicalAudio.rst>`_ for exact Blueprint
connections, source timing, validation and differences from Gazebo transport.

Environmental sensors
---------------------

BP_EnvironmentalSensor / DA_GenericEnvironmental sample scalar or vector
space-time datasets with sparse interpolation, mounted position/velocity,
case-sensitive variables and six coordinate references. F4, profiles and headless
APIs use the existing manager. DA_ExampleEnvironment provides authored temperature
and wind fields; custom data can come from native JSON, Gazebo CSV, a data asset or the shared
world registry. Read `EnvironmentalSensors.rst <https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/EnvironmentalSensors.rst>`_ for exact Blueprint
connections, file formats, source comparisons and remaining SDF/recording work.

Touch sensing
-------------

BP_TouchSensor / DA_GenericTouch monitor selected vehicle collision bodies using
the shared Chaos collector. A case-sensitive target path substring must remain
in contact for strictly more than the configured seconds. One event is published
at the actual physics boundary, then the detector disarms. F4 provides arm/restart,
disarm, configuration and live state. Status rate does not limit event detection.
See `TouchSensors.rst <https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/TouchSensors.rst>`_ for the exact Blueprint connections and source
semantics; SDF plugin import and recording remain part of the full ecosystem work.
