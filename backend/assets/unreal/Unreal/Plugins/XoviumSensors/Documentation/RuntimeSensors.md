# Unreal sensor runtime and Blueprint authoring

Unreal 5.6.1 includes the **Xovium Sensors** plugin. It reads supported sensor definitions
from the selected model's existing `.xovmodel` export. During simulation, press
**F4**, choose a type in the add menu, and click **Add selected sensor type**. Select
an instance to edit its settings, enable or disable it, reset it, or remove it. Press **Apply configuration** to apply edited fields at the next
physics boundary. F4, Escape, or Close returns to the simulation. Camera keys 1–3
remain available when the panel is closed.

F4 also imports standalone SDF sensor definitions and supported Gazebo system-plugin
blocks. Logical-audio plugins create their sources and microphones together; touch
and optical tactile use explicit native collision/depth-camera bindings. See the
[SDF import guide](https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/SdfImport.rst)
for Blueprint nodes, shipped examples, required context and unsupported fields.

F4 also records typed measurements, image bytes and point clouds under
`Saved/SensorRecordings`. Closing the panel keeps recording active; use **Stop
recording and finish file** to drain the writer. Blueprint and headless code use
the same subsystem API. The shipped Python reader inspects and exports recordings;
see the [recording guide](https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/Recording.rst).

F4 can optionally route selected managed IMU, GNSS/Real GPS, magnetometer,
barometer, airspeed and a LiDAR range cell to PX4. Unselected channels retain the
existing flight inputs; the 4 ms clock and actuator exchange continue. Other
sensor families publish and record inside the simulation. Routing profiles,
fallback/suppression and exact Blueprint nodes are described in the
[PX4 routing guide](https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/Px4Routing.rst).

Mount positions use forward/left/up (FLU), metres, and right-handed roll/pitch/yaw
radians. Biases and readings use sensor-local forward/right/down (FRD), m/s² and
rad/s. Stationary, level IMUs report about **−9.80665 m/s² on Z**; free fall reports
zero specific force. Mounting offset includes tangential and centripetal acceleration
relative to the rigid body's center of mass. IMUs on `base_link` and fixed children
are supported; articulated-link mounts produce a diagnostic.

Sensors use completed Chaos steps at **250 Hz by default**. Launch with
`--hz 500` or `--hz 1000` to use 2 ms or 1 ms steps. Sensor rates range from
**0.01 Hz to the active physics rate**, up to 1000 Hz; the panel rejects faster
requests. Non-divisor rates have up to one physics step of timing quantization.
PX4 flight sensors and actuator exchange remain at 250 Hz in every mode.
Each measurement carries its actual simulation timestamp. Repeated/paused states
are never resampled. Noise uses separate acceleration/gyro standard deviations
and a deterministic sequence derived from the configured seed and stable sensor ID.
Editing the seed takes effect on **Reset**; ordinary configuration changes retain
the sequence. Render throughput changes wall-clock speed, not the simulation step.

**Save model profile** writes the complete active sensor configuration to
`simulation/unreal-engine/bridge/Unreal/Saved/SensorProfiles/<model>-<instance>.json`.
**Load model profile** validates all entries before replacing the active sensors.
Profiles are loaded explicitly and do not modify `.xovmodel` files. Shared model
edits continue to use Xovium Model Editor. Existing camera keys 1–3 remain available;
managed RGB cameras also produce their own image textures and panel previews.

The broader Gazebo Jetty compatibility port is **in development**. Its pinned
sources, sensor inventory, comparison results and remaining gaps are documented
in [GazeboCompatibility.rst](https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/GazeboCompatibility.rst).
The additional altimeter, DVL and force-torque sensor are available through the runtime library and Blueprint
assets; the model editor's nine-type schema remains unchanged.

| Type | Runtime output and configuration |
| --- | --- |
| IMU | Sensor-local FRD specific force (m/s²), angular velocity (rad/s), configurable orientation reference, diagonal noise covariance, independent noise and biases. |
| GPS/GNSS | Latitude/longitude (degrees), altitude (m), velocity NED (m/s), antenna offset, native NavSat noise, and optional Real GPS receiver quality/satellite/error model. Bridge-compatible or WGS84 georeference. |
| Barometer | Absolute pressure (Pa), temperature (K), pressure altitude (m), pressure noise and bias. Gazebo geopotential-height pressure law, explicit reference altitude, and configurable sea-level weather. Correct Pa² variance plus a separate Gazebo compatibility value. |
| Altimeter | Vertical position relative to the initial or configured world height (m), vertical velocity (m/s), and reference height. Positive up; mounting-offset motion is included. Independent position/velocity noise. |
| Magnetometer | Mounted FRD field vector (tesla), vector bias and noise. The supplied NED field matches the existing bridge's constant-field approximation; it is not a global magnetic model. |
| Airspeed | Signed pitot differential pressure (Pa), indicated and true axial airspeed (m/s), temperature, density and relative airflow. Includes wind, mounting orientation and angular offset velocity; reverse flow stays negative. |
| DVL | Bottom-relative and water-relative velocity (m/s), per-beam locks/ranges, covariance and diagnostics. Configurable beam cones, reference rotation, tracking selection, named water fields and shared scalar datasets from JSON/CSV/assets. Native collision queries work headless. |
| Force-torque | Actual Chaos joint reaction force (N) and torque (N m), selected sensor/parent/child FRD frame and direction, mounting lever arm, six noise channels and explicit unavailable/stabilization diagnostics. |
| RGB camera | Immutable RGB, monochrome or Bayer frames; calibrated intrinsics/projection, clip/FOV, deterministic image noise and processed live preview. Configurable owner visibility and per-camera surface masks. |
| Depth camera | Immutable float32 metric forward-depth images, calibrated rays, explicit invalid returns and depth noise. Optional organized FRD point clouds use the same capture. Asynchronous readback carries capture/delivery timestamps; `Read Pixel` reads the completed frame without blocking. |
| Segmentation camera | Semantic/panoptic RGB8 masks, stable object labels, color previews and F4/profile controls. Opaque and translucent geometry validated against Gazebo; original materials and ordinary RGB rendering are preserved. |
| RGBD camera | Synchronized RGB8, metric depth and organized XYZRGB points with matching calibration, pose and capture time. Separate depth limits preserve RGB; F4 shows the color preview and depth/cloud diagnostics. |
| Bounding-box camera | Visible/full 2D and oriented 3D boxes from labeled static, instanced, bone-skinned and procedural geometry, optional synchronized RGB overlays, class filters and stable identities. |
| Thermal camera | Absolute Kelvin images from authored object temperatures or linear UV heat signatures; source quantization, ambient variation, functional Kelvin noise/bias and timestamped immutable Mono8/Mono16 output. |
| Wide-angle camera | Six native views, configurable fisheye/radial lens, calibrated FRD rays, immutable RGB/mono frames and deterministic noise. |
| Logical camera | CPU model-origin frustum detection, stable model IDs, relative FRD poses and shared world snapshots. Runs headlessly; includes F4 and profile configuration. |
| Environmental probe | Scalar/vector space-time fields, mounted lookup, world/local and velocity-relative vectors, native JSON/Gazebo CSV/data assets, units, deterministic optional noise and shared datasets. Simulation only. |
| Logical audio | CPU spherical source detection, independent normalized levels, mounted emitters, play/stop/duration and typed source identities. No microphone waveforms or occlusion. |
| CPU LiDAR | Collision ray scans with minimum-range segments, FLU scan angles, metre ranges, FRD points, hit flags and organized clouds. Missing returns are infinite; finite returns use source-compatible Gaussian noise and clamping. |
| GPU LiDAR | Native rendered range/reflectivity scans, visibility masks, vertex near clipping and organized FRD clouds. Bounded asynchronous capture; explicit material-deformation and particle limitations. |
| Touch | Continuous target-contact duration, one-shot events, arm/disarm/reset and live diagnostics. Checks every physics step independently of the status rate; uses shared Chaos contacts. |
| Contact | Actual Chaos contact manifolds: points, normals, penetration, raw impulses and measured forces where available. Collision names/tags, other-body filters, multiple/welded shapes, sensor-frame force and moment, and explicit sleeping/unavailable diagnostics. |
| Optical tactile | Depth-derived normal images and FRD points with validity masks, sensing-volume controls, deterministic optional depth noise and asynchronous capture diagnostics. |

The Unreal sensor library also includes `optical_tactile`, with
`BP_OpticalTactileSensor` and `DA_GenericOpticalTactile`. It publishes geometric
surface-normal images from asynchronous metric depth capture, with explicit valid
pixels and capture/delivery timestamps. These are unit directions, not force or
material deformation. F4 exposes the sensing volume, image settings, stride and
optional depth noise. Blueprint connections and limitations are shipped in
[the plugin guide](https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/README.rst)
and the Gazebo compatibility document. The broader sensor port remains in progress.

Thermal cameras are available as `thermal_camera`, `BP_ThermalCamera` and
`DA_GenericThermalCamera`. Add `ThermalSurfaceComponent` to objects for authored
Kelvin temperatures or UV heat textures. F4 exposes thermal settings and previews;
measurements remain simulation-only. The [thermal guide](https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/ThermalSourceFindings.rst)
documents source comparisons, clipping and translucent-color approximations.

CPU LiDAR uses the existing `BP_RaySensor` and `DA_GenericRay`. Its [guide](https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/CpuLidar.rst) covers minimum-range ray segments, organized FRD clouds, invalid returns, collision filters, noise, Blueprint nodes and actual Gazebo comparisons. The upgrade is validated against real Gazebo CPU LiDAR and native Chaos raycasts; GPU LiDAR has a separate [native runtime and Blueprint guide](https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/GpuLidarSourceFindings.rst), with remaining particle and deformation work tracked explicitly.

Logical cameras use `BP_LogicalCamera` and `DA_GenericLogicalCamera`. Their [guide](https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/LogicalCamera.rst) explains actor registration, exact Blueprint connections and Gazebo comparison results. RGB, depth, RGBD, segmentation, bounding-box, thermal and wide-angle cameras also support manual, scheduled and synchronized [triggered capture](https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/TriggeredCamera.rst).

All types share the same IDs, scheduling, enable/remove/reset, explicit profiles,
and typed Blueprint/native subscriptions. Model-imported mounts remain rigid; the
force-torque component can bind an existing articulated Chaos constraint. The runtime
uses its existing compiled collision bodies; it does not create articulated physics
or individual collision components from model metadata.

IMU, altimeter, barometer, airspeed, magnetometer, native NavSat, DVL, force-torque and contact configurations support named SDF noise overrides, including
mean, startup bias, correlated bias and quantization. The panel accepts a JSON
map such as `{"linear_acceleration.x":{"type":"Gaussian","stdDev":0.02,"dynamicBiasStdDev":0.001,"dynamicBiasCorrelationTime":3600}}`.
Missing channels retain the existing white-noise settings. Startup bias and seed
changes take effect on Reset; other changes preserve the random sequence and
current bias. As in Gazebo 10.1.1, the IMU and force-torque sensor advance drift with simulation time;
altimeter, barometer, airspeed, magnetometer, NavSat and DVL noise APIs do not advance dynamic bias.
Barometer overrides use channel `pressure` in Pa; airspeed overrides use that
channel in **hPa**, matching Gazebo's implementation. Existing scalar noise and
bias fields in `.xovmodel` and the panel stay in Pa.

The F4 panel also exposes world atmosphere, wind and magnetic-field inputs.
Enter sea-level pressure in Pa, temperature in K, and NED wind/field vectors;
`provider` restores the physics provider's inputs. Apply Environment commits the
validated set at the next new simulation timestamp for all managed vehicles.
These settings affect simulation sensor measurements; existing flight physics
and PX4 flight sensors retain their inputs. World overrides last for the session.
Blueprint/headless code uses `Sensor World Subsystem.Set Environment` with the
same validation and boundary behavior. Physics providers can supply an
`Atmosphere` directly in each `Sensor Physics State`.

Pressure/airspeed configurations retain geographic AMSL altitude by default;
select `world` for Gazebo world-up comparisons. The barometer's extra reference
altitude is added after that selection. The formulas follow Gazebo's troposphere
approximation (physically intended below 11 km); above it they extrapolate, as
Gazebo does. Invalid temperature/pressure domains produce diagnostics and no
sample. Pressure altitude is the inverse **standard** pressure law, so custom
weather can make it differ from geometric altitude.

DVL uses `bottom` and `water_mass` noise channels in m/s. Its F4 JSON field accepts
the full beam/tracking configuration; partial edits preserve other values. For
water-only tracking enter `{"bottomMode":"Never","waterMode":"Always"}`. Set a
NED current vector with **Set water_velocity field to uniform current**; use
`unavailable` to remove the field. Missing water data is reported explicitly.
Blueprint/headless callers can supply a uniform or regular space/time grid through
`Sensor World Subsystem.Set Vector Field`. Fields change at simulation boundaries
and last for the session; per-model profiles retain the field name and full sensor
configuration. Gazebo Jetty discards applied water noise; `bApplyWaterNoise=true`
opts into corrected behavior. The compatibility document explains collision vs
rendered range differences and Gazebo's moving-target lookup defect.

For Gazebo-style independent velocity columns, select `waterSource: EnvironmentalDataset`
and configure `waterDataset` in the same F4 JSON field. Shared datasets, JSON/CSV
files and data assets support sparse grids, independent axis timelines and geographic
coordinates. Values are ENU m/s. Dataset revisions, lookup timestamps and zero-current
fallback counts appear in live readings. See the shipped
[DVL environmental guide](https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/DvlEnvironmentalData.rst)
for the working CSV example, Blueprint connections, metadata options and documented
safe deviations from Gazebo's cursor failures.

Force-torque sensors bind a `PhysicsConstraintComponent` on the manager's actor.
In F4, set the `force_torque` JSON to, for example,
`{"constraintName":"LoadCell","frame":"Sensor","direction":"ParentToChild"}`.
A selector matches a unique component name or tag; an empty selector requires
exactly one constraint. Missing, ambiguous, disconnected or broken joints report
unavailable data. Mounts are joint-relative FLU metres/radians by default;
`bMountRelativeToJoint=false` uses the vehicle mount. Torque is measured about the
sensor origin in all output frames. Noise channels `force.x/y/z` use N and
`torque.x/y/z` use N m. Separate constant biases and standard deviations are in the
same JSON. The sensor reads the existing solver; it does not change vehicle mass,
inertia, constraint stabilization or solver iterations. Enabled stabilization
is exposed in the measurement and diagnostics because it can affect reactions.

Contact sensors capture the latest completed physics manifold through one shared
post-solve callback. F4's `contact` JSON accepts collision names/tags, for example
`{"collisionNames":["LeftFoot","RightFoot"],"otherComponentNames":["terrain"]}`.
An empty list uses the existing single collision selector or the vehicle root.
Mount pose changes the reported sensor coordinates and moment origin; it does not
move the selected collision geometry. Sleeping bodies retain contact geometry,
with force explicitly unavailable until the solver updates it. Zero contacts are
published by default; `bPublishEmpty=false` selects Gazebo-style contact-only
publication. Optional position/depth noise uses metres and force noise uses N;
these are Unreal extensions, disabled by default. The compatibility notes explain
solver differences and Gazebo's body-ordering force-sign defect.

GPS sensors can enable the bundled Xovium-Tech Real GPS receiver in F4 using the
receiver JSON field, for example `{"bEnabled":true,"quality":"Normal"}`.
It supports synthetic or file-backed Yuma satellite constellations, fix quality,
visibility, correlated errors, geographic degradation zones and spoofing ramps.
Diagnostics show fix validity, satellite counts, accuracy and almanac age.
Relative almanac paths resolve under the Unreal project directory. Configuration
prepares files before applying; invalid files leave the active sensor unchanged.
The `bridge_local` georeference preserves terrain/PX4 alignment; `wgs84` enables
ECEF tangent-plane coordinates for Gazebo comparison scenarios. See the shipped
[compatibility notes](https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/GazeboCompatibility.rst)
for noise units, coordinate differences and remaining integration work.

Cameras require GPU rendering (`--offscreen` is supported); `--headless`/null RHI
reports capture unavailable without inventing frames. Image capture is limited to
60 Hz, 4096 pixels per side and 8 megapixels. LiDAR allows at most 16,384 rays per
scan and 500,000 rays per simulation second per sensor. These limits reject unsafe
configurations before applying them. Large scans and images can reduce simulation
wall-clock speed.

Image events carry the capture-request physics timestamp and a reusable GPU texture;
the render thread fills it asynchronously, and the next capture overwrites it.
`CameraSensorComponent.ReadPixel` synchronizes an explicit CPU read; avoid full-frame
readbacks in the physics loop. Depth texture red values are Unreal centimetres;
use `DepthScaleToMetres` (0.01), or `ReadPixel`, for metres. Recording and immutable
frame storage are separate features.

To upgrade only an existing Unreal installation, preserving managed-file edits:

```bash
./install.sh --refresh-unreal --dry-run
./install.sh --refresh-unreal --jobs 4
```

This rebuilds the Unreal integration and bundled sensor modules without changing
system packages or rebuilding other simulators. Standard installation and
`--refresh-launchers` also install the plugin. Plugin source lives under
`backend/assets/unreal/Unreal/Plugins/XoviumSensors` and installs into
`simulation/unreal-engine/plugins/XoviumSensors`; the project's `Plugins` link is
preserved. Native extensions require an editor restart and C++ rebuild.

#### Sensor architecture and Blueprint authoring

```mermaid
flowchart LR
    Model[Selected model export] --> Manager[Sensor manager]
    Chaos[Completed Chaos step] --> State[Shared physics state]
    State --> Scheduler[World sensor scheduler]
    Manager --> Sensors[Native or Blueprint sensors]
    Scheduler --> Sensors
    GPU[RGB and depth capture] --> Sensors
    Sensors --> Bus[Typed measurement bus]
    Bus --> Panel[F4 diagnostics]
    Panel --> Manager
    Chaos --> PX4[Existing PX4 bridge]
```

`XoviumSensorCore` provides `USimSensorComponent`, `UImuSensorComponent`,
`USensorManagerComponent`, `USensorWorldSubsystem`, and `USensorDefinition`.
`XoviumSensorRendering` provides RGB/depth capture. `XoviumSensorUI` provides the native UMG panel. The project supplies physics state;
the core does not depend on PX4, terrain, or rendering. Components have no Tick.
Sampling and Blueprint events run on the game thread. Configuration and lifecycle
requests are queued; calling `AddSensor` returns a reserved ID, and the component
becomes available through `GetSensor` after the next completed physics step.

In Unreal Editor, enable **Show Plugin Content**, open **Xovium Sensors**, and
duplicate `BP_IMUSensor` and `DA_GenericIMU` into your project's content folder.
Set the new definition's **Sensor Class** to your Blueprint and edit its **Defaults**.
The shipped Blueprint inherits the tested native IMU algorithm. Use the manager's
**Add From Definition** node to instantiate your template during play. **Add Sensor**
also accepts any already-loaded, concrete `SimSensorComponent` Blueprint class and
a `SimSensorConfiguration`. New instances need an empty Sensor ID to generate a UUID.

To implement the IMU algorithm visually, override **On Sample Sensor** and connect:

1. `On Sample Sensor.State` → `Calculate Configured Imu Measurement.State` (target: self).
2. Its result and configuration `Accel Bias Frd` / `Gyro Bias Frd` → `Apply Bias`.
3. `Apply Bias` result → `Apply Gaussian Noise.Measurement`; event execution →
   `Apply Gaussian Noise` execution. This node uses this sensor's seeded generator.
4. Noise result → `Publish Imu Measurement.Measurement`; noise execution output →
   publication execution input. The bus stamps the ID, vehicle ID, and sample time.

The first two nodes are pure. The configured calculation uses the sensor's
captured initial reference when that mode is selected. The static
`Calculate Imu Measurement` remains available for standalone calculations; it
marks orientation unavailable in Initial mode because it has no lifecycle history.

Orientation can be Ned, Enu, Nwu, Initial, Custom, or Disabled. Custom RPY maps
the reference frame to world NED. Initial captures the first physics boundary,
even while disabled; Reset captures a new reference. Mount edits preserve that
reference. Measurements include a validity flag and covariance diagonals;
orientation is ideal ground truth with zero covariance, as in Gazebo.

This override replaces the inherited sampling event;
do not additionally call the parent event. Publication is accepted only during the
scheduled callback and at most once per sample. Lifecycle hooks are
`On Sensor Initialized`, `On Sensor Started`, `On Sensor Stopped`, and
`On Sensor Configuration Changed`. Subscribe to the world subsystem's
`On Imu Measurement` event and filter by **Vehicle ID + Sensor ID**.
The subsystem also exposes `On Gps Measurement`, `On Barometer Measurement`,
`On Magnetometer Measurement`, `On Airspeed Measurement`, `On Lidar Measurement`,
`On Contact Measurement`, `On Dvl Measurement`, and `On Image Measurement`. Each has a typed struct.
Use `Add Generic Sensor` with the sensor-kind enum for the built-in implementations.
For custom definitions, set `Measurement Type` to the model type name in the table
(`gps`, `barometer`, `depth_camera`, etc.) and choose the matching native component
or a Blueprint subclass. Profiles retain the class and definition reference.

`BP_AirPressureSensor` and `BP_AirSpeedSensor` inherit the complete native sample
pipeline. For a visual override, connect `Event On Sample Sensor.State` and
`Configuration` to `Calculate Configured Barometer` or `Calculate Airspeed`.
Pass that measurement through `Apply Barometer Noise` or `Apply Airspeed Noise`,
then to the matching `Publish ... Measurement` node. Connect the event execution
pin to Apply Noise, then its execution pin to Publish. Do not also call the
parent sampling event. These helpers preserve units, metadata and pressure-to-speed
conversion. The existing `Calculate Barometer(Altitude M)` node remains available
for a standard-weather calculation.

`BP_DVLSensor` and `DA_GenericDVL` provide the native DVL pipeline. For an override,
connect execution **On Sample Sensor → Query Dvl Targets → Calculate Dvl → Publish
Dvl Measurement**. Connect the event's `State` to both query and calculation, the
query's targets output to `Calculate Dvl.Targets`, and its measurement output to
publication. `Calculate Dvl` already applies configured noise; do not add noise a
second time or also call the parent event. `Beam Axis Frd` exposes the configured
beam direction. Lifecycle, reset, profiles and subscription filtering use the
same manager APIs as IMU. The new class is also available through Add Generic
Sensor with kind `Dvl`; the model-editor schema is unchanged.

`BP_ForceTorqueSensor` and `DA_GenericForceTorque` inherit the native joint-wrench
pipeline. To override it, connect execution **On Sample Sensor → Query Constraint
Wrench → Apply Force Torque Noise → Publish Force Torque Measurement**. Connect
`On Sample Sensor.State` to both `Query Constraint Wrench.State` and the pure
`Calculate Force Torque.State`; connect the query output to
`Calculate Force Torque.Wrench` and the component's `Configuration` to its `Config`
input. Feed the calculation output into `Apply Force Torque Noise.Measurement`,
leave `Delta Time Seconds=-1` to use the sampling interval, and connect its output to publication.
Do not also call the parent sampling event. Subscribe to **On Force Torque
Measurement** on the world subsystem and filter by vehicle and sensor IDs. The
manager's existing enable/configure/reset/remove APIs work for this class too;
`Add Generic Sensor` accepts kind `ForceTorque` without changing model-editor files.

`BP_ContactSensor` and `DA_GenericContact` now inherit the manifold pipeline.
For an override, connect execution **On Sample Sensor → Query Contacts → Calculate
Contact Measurement → Publish Contact Measurement**. Connect the event's `State`
to both query and calculation, the query result to the calculation's `Measurement`,
and its result to publication. The calculation applies the mount and configured
noise and computes total force/moment; do not apply noise again or call the parent
event. Check `bDataAvailable` and each point's `bForceAvailable` before using forces.
Subscribe to **On Contact Measurement** with the usual vehicle/sensor ID filter.

Example C++ calls, each made on the game thread:

```cpp
USensorManagerComponent* Manager = Plane->GetSensorManager();
FSimSensorConfiguration Config;
Config.SensorName = TEXT("Offset IMU");
Config.PositionFluM = FVector(0.2, 0.0, 0.1);
Config.UpdateRateHz = 100;
const FString Id = Manager->AddSensor(ImuBlueprintClass, Config);
// On a subsequent simulation step, after GetSensor(Id) becomes non-null:
Manager->EnableSensor(Id, false);
// Re-enable on a later step, then remove when finished:
Manager->EnableSensor(Id, true);
Manager->RemoveSensor(Id);
```

For synchronized RGB/depth, choose **rgbd_camera** in F4 or instantiate
`BP_RGBDCamera` / `DA_GenericRGBDCamera`. Subscribe to **On RGBD Measurement**
for the complete frame; **On Organized Point Cloud Measurement** also receives its
cloud. Set `camera.bPublishPointCloud` to select cloud output. Depth cameras can
enable the same option without a second capture. Cloud points contain float32
FRD metres and BGR bytes in a 16-byte stride; **Read Organized Point** exposes a
pixel's coordinates, color and validity. The plugin [Blueprint guide](https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/README.rst)
details separate depth limits, exact processing/publication nodes and profile use.

The editor-only helper `backend/assets/unreal/tools/create_sensor_templates.py` in a Git checkout
recreates missing sample assets through UE's Python commandlet after compilation.
It preserves existing assets. Runtime sampling has no Python dependency. Packaged
runtime graph compilation and native plugin hot-loading are not implemented.

All nine model-editor sensor types have runtime implementations. The expanded
Unreal library also includes image-derived optical flow, with Blueprint assets,
Classic SDF plugin import, profiles and typed recording. Its bounded Mono8 capture
supports up to 250 Hz with separately configured integrated output. See the
[optical-flow guide](https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/OpticalFlow.rst).

F4 can select managed IMU, GNSS, magnetometer, barometer, airspeed, LiDAR distance
and downward optical flow as PX4 inputs. Routing is opt-in; other measurements
stay on the simulation bus. The existing 4 ms flight exchange remains active.
Flow mounting is applied before transmission, so PX4 `SENS_FLOW_ROT` must be 0.
See [PX4 routing](https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/Px4Routing.rst).
Latency/failure scenarios, ROS 2 and broader armed-motion verification remain
future work; the full Gazebo compatibility matrix is still in development.

Unreal automation tests are available as `Xovium.Sensors` when installed from a Git checkout; source release ZIPs exclude the tests:

```bash
XOVIUM_PREFIX=$(./install.sh --cli --print-prefix)
"$XOVIUM_PREFIX/simulation/unreal-engine/engine/Engine/Binaries/Linux/UnrealEditor-Cmd" \
  "$XOVIUM_PREFIX/simulation/unreal-engine/bridge/Unreal/PX4Unreal.uproject" \
  -unattended -nullrhi -nosound -nop4 -notraceserver -traceautostart=0 \
  -ExecCmds="Automation RunTests Xovium.Sensors; Quit"
```

The tests cover IMU and standard-sensor physics, sample rates, deterministic noise,
runtime removal, multiple vehicles, all-type imports/profiles, collision scans,
contact detection, and the shipped Blueprint template. `Xovium.Sensors.CameraCapture`
also checks GPU RGB/depth pixels when run without `-nullrhi` (use `-RenderOffscreen`
for an offscreen Vulkan run); under null RHI it checks the unavailable diagnostic. Python tests exercise installer upgrades, symlink ownership,
edited-file protection, required artifacts, and session model selection. Simulator
and GPU validation still requires the installed runtimes.

## Touch sensing

Touch sensors use `BP_TouchSensor` / `DA_GenericTouch` and the shared contact
collector. In F4 choose `touch`, set its target substring and duration, then arm
it. Completion requires strictly more than the configured simulation seconds;
other simultaneous contacts are allowed. Subscribe to `On Touch Measurement`
and branch on `bTriggered`, filtering both vehicle and sensor IDs. Full node
wiring and source differences are in
[`TouchSensors.rst`](https://github.com/Xovium-Tech/xovium-installer/blob/main/backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/TouchSensors.rst).
