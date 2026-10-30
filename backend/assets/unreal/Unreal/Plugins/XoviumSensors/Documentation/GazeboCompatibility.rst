Gazebo compatibility implementation
===================================

This work extends XoviumSensors. It does not replace the existing sensor manager,
scheduler, Blueprint API, PX4 transport, camera streaming, or DynamicTerrain.
The full port is in development. The presence of a sensor in the library is not
evidence of Gazebo compatibility; comparison results must support that claim.

Current source work: optical flow
---------------------------------

The optical-flow component is implemented and validated in the isolated UE
workspace. It is a PX4/Gazebo Classic extension with actual image feature
tracking, typed output, recording, ideal gyro integration at capture boundaries,
F4 controls, compiled Blueprint assets and profiles. See ``OpticalFlow.rst`` for
pinned sources, exact estimator comparisons and deliberate timing/filter fixes.
The subsequent integration adds strict Classic camera/plugin SDF import and
optional downward PX4 HIL_OPTICAL_FLOW routing. The full 195-test headless and
GPU suites pass in the isolated project. Actual textured motion verifies the
body-axis mapping; four disarmed Cessna/rover runs verify packets and the PX4
receiver at 20/30 Hz with gyro present/absent. Plain-ground live tests report
quality zero explicitly. The installed build also passes all 195 tests in each
mode and four live receiver scenarios. The managed rollout retains 53 sensor
assets, 137 model files and the existing camera, Real GPS and terrain sources.
Full rollout evidence is recorded separately.

Current source work: selected PX4 inputs
----------------------------------------

``Px4Routing.rst`` describes opt-in managed IMU, GNSS/Real GPS, magnetometer,
barometer, airspeed and LiDAR distance routing through the existing 4 ms flight
exchange. It documents F4 and Blueprint configuration, per-model profiles,
source freshness/fallback, exact wire units and pinned receiver limits. The
optical-flow extension described above adds a seventh route. Broader armed-motion
verification remains open.

The selected-input checkpoint passed 183 headless and 183 rendered tests in both
isolated and installed builds, plus 22 disarmed live PX4 scenarios. Real packets
and receiver topics verify source selection, SI conversion, no-fix metadata,
low-rate freshness and the existing 4 ms simulator clock. See the routing guide
and rollout report for exact scope; armed-flight acceptance remains open.

The preceding typed-recording checkpoint is installed and validated with 176
headless/GPU tests. All 21 existing measurement families can be recorded through
the world bus; see ``Recording.rst``. Standalone SDF sensor/system-plugin import
and strict diagnostics are documented in ``SdfImport.rst``. Current evidence and
the remaining full-goal scope are tracked in ``implementation-status.json``;
managed rollout evidence is recorded separately. Historical checkpoints below
retain their original counts and scope.

Wide-angle increment: isolated validation
----------------------------------------

The 18th runtime type, wide_angle_camera, now uses six native GPU views and
calibrated radial stitching. The full rendered suite passed 95 tests; the final
four wide-angle tests also passed after adding rear/up/down reference geometry.
Thirty actual-source scenarios produce 90 reference frames, including 84 native
rendered comparisons and separate noise/format checks. All 2720 checked marker
pixels match within one pixel. See WideAngleCamera.rst for exact scope, numerical
thresholds, Blueprint connections and explicit source deviations.

Local installation checkpoint: 2026-10-29
----------------------------------------

The installer has repaired the local Unreal component with the validated
18-type library including wide-angle cameras. All 55 required artifacts and
39 Blueprint, definition, material and texture assets are present. The shared
Plugins symlink, all 137 existing model files, and managed source ownership
checks are preserved. The 337 recorded camera/terrain integration files and
preserved Xovium-Tech/gz-real-gps-plugin source remain unchanged.

Installed automation passed all 95 tests with zero failures or test warnings.
The isolated rendered suite also passed 95 tests; the final four wide-angle
checks passed again with 128 measured Gazebo noise frames. Isolated null-RHI
validation passed 95 tests. Twenty Python installer checks and syntax checks
passed, and the installer executable and UE 5.6.1 modules built successfully.

Cessna and rover each passed installed disarmed offscreen PX4 smoke tests at
250 and 1000 Hz physics, five simulated seconds per run. Each managed wide-angle
camera delivered 149 calibrated 64x48 RGB8 frames (9216 bytes each), with zero
skipped captures. Existing flight sensor exchange retained 4000-us timestamps.
Measured real-time factors were rc_cessna 250 Hz: 0.92x, rc_cessna 1000 Hz: 0.44x, r1_rover 250 Hz: 1.00x, r1_rover 1000 Hz: 0.51x.
These are disarmed smoke checks; they do not validate armed motion or image
content. Labeled/thermal geometry and actual lens images are checked separately
by Unreal automation against recorded Gazebo scenes.

Earlier phase notes below describe their historical checkpoints. The full
sensor ecosystem, SDF import, recording, selected managed PX4 routing and
remaining physics/rendering extensions are still in development. The F4 binding
removes Unreal's Detail Lighting debug shortcut so the sensor panel does not
select the view mode that hides material colors.

Reference versions and provenance
---------------------------------

The target is Unreal Engine 5.6.1 (installed changelist 44394996) and Gazebo
Jetty: gz-sensors 10.1.1, gz-sim 10.5.0, gz-rendering 10.0.2, gz-physics 9.5.1,
gz-math 9.3.0, gz-msgs 12.0.2, and libsdformat 16.1.0 / SDF specification 1.12.
``gazebo-source-lock.json`` records exact release tags, commits and archive
hashes. These match the installed Jetty development libraries. Harmonic is
installed separately; its sensor implementations are not the reference for
this port. PX4 remains v1.16.0 at the commit recorded in the lock file.

Reference source archives are downloaded to the isolated build directory
``.build/gazebo-reference``. No Gazebo runtime library is linked into Unreal.
``gazebo-sensor-inventory.json`` records each implementation, its source hash,
outputs, configuration fields, dependencies, current coverage and missing work.
It covers all 18 concrete sensor classes in gz-sensors' CMake component list,
sensor-bearing gz-sim system plugins, and the separate Classic classes below.
``Sensor``, ``RenderingSensor`` and ``Lidar`` are infrastructure/base classes.

Licensing review
----------------

All seven pinned Gazebo repositories have Apache-2.0 root licenses. The native
sensor implementation files and the audited gz-sim system files retain Open
Source Robotics Foundation Apache-2.0 headers. The selected SDFormat schema and
gz-math geographic transforms use that license as well. Apache terms are
included in ``ThirdParty/Gazebo-Apache-2.0.txt``. Any adapted implementation must
identify its origin and changes in its file header and in ``ThirdParty/NOTICE``.
Root licenses do not override notices on individual files or bundled code.

Gazebo's air-pressure and correlated-noise code also refers to RotorS. The pinned RotorS IMU and pressure implementation files were inspected and
carry Apache-2.0 notices (not BSD); their contributors are recorded in NOTICE. PX4 v1.16.0 and
the selected Real GPS plugin carry BSD-3-Clause notices. Existing terrain and
camera plugin licenses stay with those separately installed sources. No Classic
or community implementation has been copied into the runtime by this audit.

Existing framework assessment
-----------------------------

* ``USimSensorComponent`` is a Blueprintable scene component with lifecycle and
  sampling hooks, seeded random state and guarded typed publication. It has no
  individual Tick. ``UImuSensorComponent`` provides reusable calculation nodes.
* ``USensorManagerComponent`` owns instances and stable string IDs, generates
  UUIDs for additions, queues mutations, and applies them between sampling
  passes. Vehicle GUID plus sensor ID is the bus identity. Full profiles retain
  class and definition references under Saved/SensorProfiles.
* ``USensorWorldSubsystem`` registers managers and publishes typed native and
  Blueprint delegates. Sampling is driven by completed physics snapshots;
  there is no second scheduler to introduce.
* ``APX4Plane`` and ``UPX4PostPhysicsComponent`` provide completed 4/2/1 ms Chaos
  state, COM derivatives, gravity, attitude, angular velocity and acceleration.
  Vehicle-specific aerodynamic/rover models remain the physics providers.
* The existing MAVLink link sends HIL_SENSOR, HIL_GPS and actuator-synchronized
  state. Managed sensor measurements initially remain simulation-only. Routing
  selected measurements into this exchange is unfinished; sending another
  independent IMU clock would break lockstep semantics.
* ``XoviumSensorRendering`` owns the RGB/depth scene capture and explicit GPU
  readback. ``XoviumSensorUI`` owns the F4 panel and 10 Hz diagnostics. Core has
  no dependency on either rendering or PX4. Null-RHI has explicit diagnostics.
* BP_IMUSensor and DA_GenericIMU are real shipped assets. Other native classes
  are Blueprintable; per-sensor Blueprint assets still need to be authored and
  compiled as the catalog grows.
* Current noise is white Gaussian plus fixed biases. Correlated drift,
  quantization, latency, failure injection and recording were absent at audit.
* Mounts remain model FLU metres/radians; physics is NED SI; measurements are
  sensor FRD unless their type explicitly says otherwise. Conversion helpers
  in SensorTypes are reused and extended centrally.
* Existing style is U-prefixed components, reflected typed structures, small
  native calculation methods and Unreal automation tests. Runtime configuration
  must validate completely before applying; none of the new work may bypass it.

Initial compatibility matrix
----------------------------

The following summarizes the audit before upgrades. The JSON inventory is the
per-sensor status/evidence ledger; ``In development`` includes existing working
sensors that have not yet passed the Gazebo comparison gates.

==================== ========================== ===============================================
Gazebo sensor        Existing Unreal            Required action
==================== ========================== ===============================================
IMU                  Mounted specific force     Per-axis drift/noise, orientation, covariance
NavSat               Tangent-plane GPS          WGS84, noise semantics, Real GPS preservation
Magnetometer         Mounted field + noise      Per-axis noise, environment configuration
Altimeter            Absent                     Relative height, reference, vertical velocity
Air pressure         Layered ISA barometer      Geopotential model, reference, environment
Air speed            Forward pitot              Signed flow, hPa noise compatibility, density
DVL                  Absent                     Bottom/water beams, covariance, relative motion
Force-torque         Absent                     Actual constraint wrench, frames, six noises
RGB camera           UE scene capture           Calibration, distortion, noise, trigger, frames
Depth camera         Metric GPU depth           Full image/cloud, validity/noise, calibration
RGBD                 Absent                     Synchronized aligned RGB/depth/cloud
Segmentation         Absent                     Semantic/panoptic masks, stable labels
Bounding boxes       Absent                     Full/visible 2D, oriented 3D, occlusion
Thermal              Native, source-compared    Kelvin/UV heat, properties, noise, BP/F4/profiles
Wide-angle           Native, source-compared    Six views, radial lenses, calibrated FRD rays
Logical camera       Native CPU                 Model-origin frustum and typed relative poses
GPU LiDAR            Native GPU, in development Scan/cloud, surfaces, noise, Blueprint/UI/profiles
CPU LiDAR            Native, source-compared    Organized FRD scans/clouds, noise and filters
Contact system       Overlap boolean            Manifolds, normals, depth, forces, filtering
Optical tactile      Absent                     Depth normal image and contact integration
Logical audio        Native CPU                 Logical source/detector attenuation/threshold
Environmental sensor Native CPU                 Shared scalar/vector fields, transforms, BP/UI
Touch system         Native component           Sustained target-contact event; other contacts allowed
==================== ========================== ===============================================

Source findings that affect implementation
-----------------------------------------

* Jetty's CpuLidarSensor is a concrete gz-sensors component with an external
  raycast-result interface. No CpuLidarSensor factory wiring was found in the
  pinned gz-sim tree. It is not accurate to call Xovium's collision rays a port
  of GpuLidarSensor. The two must be compared independently.
* Altimeter's reference is its initial world height in gz-sim. SetPosition
  subtracts that reference; output velocity is world vertical, not sensor z.
* AirPressureSensor uses geopotential altitude with radius 6356766 m and a
  troposphere lapse formula. Existing layered ISA is different. Its reported
  ``variance`` is sqrt(stddev) in this pinned release; this is dimensionally
  inconsistent and must be documented rather than silently copied as Pa².
* AirSpeedSensor keeps signed differential pressure. It adds configured noise
  in hPa before multiplying the published result by 100. Its default reference
  altitude is zero and its internal temperature/density arithmetic is float.
  Existing Xovium clamps reverse flow and uses georeferenced altitude.
* NavSatSensor applies horizontal position noise to latitude/longitude in
  degrees in this release, despite the misleading metres-labelled noise enum.
  Geographic conversion is provided by gz-sim/gz-math, not NavSatSensor itself.
  Keep a documented Gazebo compatibility mode distinct from receiver-quality
  modelling in Real GPS and the existing metre-based Xovium configuration.
* GaussianNoiseModel draws a startup bias and randomly flips its sign; the
  dynamic process updates that same bias with phi=exp(-dt/tau) and variance
  sigma²*tau/2*(1-exp(-2*dt/tau)). It rounds when precision exceeds 1e-6, even
  for a Gaussian model. Only sensors passing dt (IMU and force-torque here)
  advance dynamic bias; blindly applying drift to every type is incompatible.
* DVL is a modern custom-type sensor with bottom and water-mass tracking, beam
  geometry, depth returns, velocity estimates and uncertainty. It is not a
  copy of the vehicle's ground velocity.
* BoundingBoxCameraSensor accepts full 2D, visible 2D and oriented 3D modes.
  Segmentation supports semantic/panoptic outputs. Occlusion is significant.
* OpticalTactilePlugin consumes one depth camera and one box contact sensor.
  Its image contains calculated surface normals; names referring to forces do
  not make it a calibrated force/deformation model.
* Logical audio is spherical, linear volume attenuation plus a detection
  threshold and source state. It does not generate microphone waveforms.
* EnvironmentalSensorSystem adds scalar/vector table measurements and four
  world/local/velocity transform modes. Its source has no noise implementation.
* Triggered capture is a camera/Sensor facility, not another concrete sensor
  type. Native manual/scheduled/group APIs now cover the seven camera families;
  see TriggeredCamera.rst for source behavior and lifecycle differences.

Separate legacy and extension inventory
---------------------------------------

The pinned Gazebo Classic 11 source has SonarSensor, RFIDSensor, RFIDTag,
WirelessReceiver, WirelessTransmitter and MultiCameraSensor. SDF accepting these
names does not establish modern Jetty support. Sonar can be supplied as a
documented UE extension after native sensors; its simplified beam intersections
must not be advertised as acoustic wave propagation. Multicamera functionality
can use synchronized native camera instances rather than replacing capture.

Modern RFComms and AcousticComms are communications systems, not those Classic
wireless sensor classes. Pose/odometry/joint-state/kinetic-energy publishers,
PerformerDetector and battery systems provide state/region measurements; their
scope and output compatibility must be reviewed in the other-sensors phase.
Label, Thermal, EnvironmentPreload, WindEffects, ParticleEmitter and the physics
system provide environment/render/physics inputs rather than independent
sensor classes. Keep these dependencies in the implementation inventory.

PX4's separate Gazebo Classic integration includes optical flow and range/sonar
plugins. The installed PX4 simulator MAVLink endpoint already accepts
HIL_OPTICAL_FLOW and DISTANCE_SENSOR. This does not connect the managed Unreal
sensors automatically: explicit routing, units, rate and validity tests remain.
Do not change PX4 firmware until an actual unsupported interface is identified.

Preserved Xovium integrations
----------------------------

* Camera: keep the pinned GstPlaneCameraSystem multi-camera streamer and current
  native UE camera capture; extend capture instead of replacing it with Ogre.
* Terrain: keep the DynamicTerrain plugin, shared georeference, collision and
  imagery providers, installer ownership checks and Plugins symlink.
* Real GPS: the user selected Xovium-Tech/gz-real-gps-plugin. It was referenced
  by the workspace README but not installed in this checkout at audit. Its
  pinned source is recorded separately. Preserve its almanac/visibility,
  quality, antenna, spoofing and dropout behaviour when integrating; do not
  substitute generic NavSat white noise for those features. It is a Xovium
  extension, not native Gazebo NavSat functionality.

Validation and remaining gates
------------------------------

Implement incrementally and build after every sensor. The required gates are:

1. Native class and Blueprint lifecycle through the existing manager and bus.
2. Typed configuration, complete validation, runtime changes and profile round
   trips, including mounting and multiple vehicles with identical model IDs.
3. SDF 1.12 sensor-only import with diagnostics for every unsupported field;
   full model/world/joint import is outside this plan.
4. Gazebo comparisons using the pinned executable libraries, with stored
   scenarios, parameters and actual results. Distribution tests compare mean,
   variance, temporal correlation and deterministic repeatability separately.
5. Sensor-specific tolerances: double inertial/altimeter calculations 1e-9 SI;
   geographic position 1e-7 degrees and 1 mm altitude; pressure 0.01 Pa where
   matching double formulas; float airspeed 0.02 Pa; mounted ray distances 1 cm.
   Rendering thresholds must be set from geometric/calibration fixtures and
   precision, with explicit engine differences, before marking them validated.
6. Actual constraint/contact tests, labelled image/thermal/depth fixtures,
   occlusion and GPU LiDAR tests; plausible values alone do not pass.
7. Shared environment settings, recording, high-frequency fresh physics states,
   selected PX4 input routing, CPU/GPU/multi-vehicle benchmarks and headless
   tests. Providers now declare their actual completed-step rate before adding
   sensors. The Unreal bridge supports 250/500/1000 Hz without duplicate-state
   sampling; requests above that provider's rate are rejected. Full rendering,
   mechanical and multiple-vehicle performance gates remain open.
8. Blueprint assets, shipped documentation/attributions, installer/release
   completeness, preserved-plugin hashes, then installed Cessna/rover smoke
   tests. Do not roll an incomplete unvalidated port over the working install.

The overall goal remains open until these gates cover every required sensor
and deliverable. A green test for one calculation does not close a full sensor
or the complete ecosystem port.

First verified increment
------------------------

The shared scalar noise model now implements None, Gaussian and Gaussian
quantized semantics, signed startup bias, the Gazebo correlated-bias recurrence
and the precision threshold. Each named channel has a deterministic stream.
Runtime changes retain the stream and accumulated bias; reset initializes both.
IMU supports independent ``linear_acceleration.x/y/z`` and
``angular_velocity.x/y/z`` overrides in addition to its existing fixed bias and
legacy white-noise settings. Only the override replaces a channel's legacy
noise; unrelated channels are unchanged.

``UAltimeterSensorComponent`` now reports positive-up reference-relative height,
vertical velocity and reference world height. Auto reference captures the first
physics boundary even if disabled; Reset establishes a new reference. Explicit
reference is configurable while running. Mount changes retain the reference.
``vertical_position`` and ``vertical_velocity`` have independent noise models.
As in Gazebo, their dynamic bias is not advanced (no dt passed to Apply).
The F4 panel includes the type, mounting, reference, noise and readings. Profiles
retain every typed setting. Recording and SDF import remain separate open gates.

``tests/gazebo/numeric_reference.cpp`` links the actual installed Jetty libraries
and produces the fixture in ``TestData/gazebo-jetty-numeric.json``. It calls
AltimeterSensor and NoiseFactory rather than reimplementing reference formulas.
Regenerate it with the commands in ``tests/gazebo/generate_reference.py``.
Unreal automation compares six altitude/velocity/reference/mean scenarios to
1e-9 SI, positive/negative quantization ties and the small-precision threshold,
and 200,000-sample distributions for white noise, startup bias and correlated
bias. Tolerances are recorded alongside the assertions. It separately verifies
random continuity, reproducibility, invalid configuration, references, mounting,
profiles, timestamps and callback removal. This validates the numeric increment,
not the unfinished full catalog.

The rate comparison exposed a deliberate scheduler difference: for boundaries
4,000 through 1,000,000 us, Gazebo produces 250/101/31 samples at 250/100/30 Hz;
Xovium produces 250/100/30. Gazebo anchors next-update time at zero and truncates
periods to milliseconds, so 30 Hz becomes a 33 ms period. Xovium retains its
fractional-microsecond period and anchors at the first fresh state. We preserve
Xovium's correct requested long-term rate and document this deviation.

There are now native-derived Blueprint and definition assets for the ten current
runtime types. ``tools/sensor_templates.json`` drives creation and installer
artifact validation; existing assets are never overwritten by the authoring
script. The broader camera, DVL, mechanical and specialized assets are still
required when their implementations are added. No placeholder assets represent
unimplemented sensor classes.

Navigation and Real GPS increment
---------------------------------

The user-selected Xovium-Tech Real GPS core is bundled under
``ThirdParty/RealGps`` at commit
``68f8cfb9cfc9e0b3b4e710f392e98b2ab3637bd7`` with its BSD-3-Clause license.
Receiver.cc, Almanac.cc and Geometry.cc retain their measurement algorithms.
``upstream.json`` records original hashes. The sole receiver API extension,
``AdoptConfiguration``, adopts already validated settings/orbits while keeping
RNG, correlated-error and last-fix history. Reset starts the newly configured
seed. The Unreal Core module catches standard exceptions at its boundary;
no Gazebo runtime is linked into Unreal.

``UGpsSensorComponent`` / ``BP_NavSatSensor`` expose optional ``RealGps`` settings
in ``FSimSensorConfiguration``. The complete upstream settings are supported:
quality (Excellent/Normal/Poor/Spoofing/Denied), deterministic UTC epoch and leap
seconds, elevation mask, Yuma path and age limit, correlation time, spoof start,
ramp and ENU offset, and ordered geographic degradation zones (last match wins).
The sensor's existing rate and seed supply the receiver's rate and seed. Seeds
are mixed with stable sensor IDs; vehicle IDs route measurements independently.
Blank almanac uses the upstream explicitly synthetic 24-satellite constellation.
No live orbit download or RTK solver is implied. An almanac path is absolute or
relative to the Unreal project directory.

Typed GPS measurements include fix validity/type, visible and used satellites,
quality, HDOP/VDOP, horizontal/vertical/speed accuracy, spoofing status, almanac
source and age. Denial and stale almanacs publish explicit no-fix measurements,
retaining the last fix as in upstream; they never report frozen coordinates as
a valid fix. These fields appear in F4 diagnostics. Existing PX4 flight sensors
remain active; selected managed-GPS routing to HIL_GPS remains an open phase.

Configuration resources are prepared before commands enter the existing manager
queue. A bad/missing/stale almanac rejects the request without changing a sensor.
Profile loading prepares every sensor before enqueuing the replacement. The
validated orbit snapshot survives file edits/deletion between validation and
the next physics boundary. Normal reconfiguration retains receiver random-state
continuity. Disabling a sensor stops sampling, while subsequent enable uses the
elapsed simulation time. Reset while the receiver mode is disabled applies the
new seed on its next activation. Removal releases receiver resources.

Coordinate compatibility is explicit:

* ``BridgeLocal`` (default) retains the installed DynamicTerrain/PX4 projection
  and its +/-85 degree origin limit. The terrain integration is preserved.
* ``Wgs84`` uses the receiver core's ECEF tangent-plane conversion, including
  dateline/polar cases and altitude curvature. Native NavSat velocity stays in
  world ENU (published as NED), matching gz-sim 10. Real GPS velocity follows
  the receiver's geographic ENU basis through ECEF, matching its Gazebo adapter.
* WGS84 is appropriate for georeferenced compatibility scenarios. It does not
  change the terrain's flat projection; long-distance differences between those
  projections are expected. Geoid/ellipsoid separation is not applied.

F4 exposes ``gps_frame`` as ``bridge_local`` or ``wgs84`` and a receiver JSON
object. The object is also available as typed Blueprint fields. For example::

  {"bEnabled":true,"quality":"Normal","elevationMaskDeg":10,
   "noiseCorrelationSeconds":30,"almanacPath":""}

Nested zones and spoofOffsetEnuM use normal reflected JSON objects. Invalid
names, enum values, wrong JSON types and invalid ranges reject the whole edit.
Profiles save all fields and existing class/definition references. Blueprint
classes can keep inherited sampling or call the native parent from their sample
override; the existing GPS bus and lifecycle APIs are reused. No widget is
constructed in headless operation.

Native NavSat additionally supports ``position.horizontal`` (degrees),
``position.vertical`` (metres), ``velocity.horizontal`` and ``velocity.vertical``
(m/s) noise overrides. Each horizontal model is shared by its two axes, matching
Gazebo. Overrides replace the corresponding legacy metre/velocity noise. As in
Gazebo, no dt is passed, so dynamic bias is not advanced. Real GPS instead uses
its own correlated receiver model; combining it with SDF noise overrides is
rejected to avoid silently stacking two error models. Latitude outside +/-90
from excessive noise is rejected visibly, whereas Gazebo wraps to +/-180;
this is a deliberate geographic-validity difference.

Magnetometer overrides ``x``, ``y``, ``z`` apply after body/mount rotation in
sensor FRD tesla. They retain constant magnetic bias and the shared physics
snapshot's configurable world magnetic field. Like Gazebo, no dt is passed.

``tests/gazebo/real_gps_reference.cpp`` executes unmodified upstream source and
its adapter against Gazebo Math 9.3.0. The saved fixture covers six geographic
scenarios, forty receiver scenario/time combinations and 12,000 independent
seeds. UE tests compare geometry/fix/constellation/DOP/accuracy and distributions
across libstdc++/libc++ RNG implementations, plus runtime changes, resource
preparation, profiles, deterministic identity, outage/recovery and UI parsing.
``generate_real_gps_reference.py`` verifies original source hashes before running.
The numeric Gazebo runner also executes NavSat and Magnetometer sensors directly:
four position/velocity/noise/dateline cases and four body/mount/field/noise cases.
These validate the navigation increment; SDF import, recording, PX4 routing and
the remaining catalog gates stay open.

IMU orientation and high-frequency increment
--------------------------------------------

IMU now supplies specific force, angular rate, quaternion and diagonal
acceleration/angular-rate/orientation covariance through its existing typed bus.
The white-noise variance is stddev squared; fixed bias, correlated bias and
quantization do not augment covariance, matching Gazebo's messages. Unreal keeps
double precision whereas Gazebo's covariance message uses float precision.
Orientation is ideal ground truth and zero covariance; ``bHasOrientation``
explicitly marks disabled or unavailable orientation.

Reference modes are NED (Xovium default), ENU, NWU, Initial, and Custom. The
reference quaternion maps that reference to world NED; the reported quaternion
maps sensor FRD to the reference. Reference selection changes only the quaternion;
acceleration and angular velocity remain sensor-local FRD. Named transformations follow the actual
ImuSensor table. Custom RPY is fixed-axis, right-handed, relative to world NED.
Initial captures sensor mounting attitude at the first completed boundary even
if disabled, preserves it on mount/configuration edits, and recaptures on Reset.
The SDF importer must select Initial when no orientation frame is authored.
Gazebo's implemented CUSTOM parent is ``world`` only; GRAV_UP, GRAV_DOWN and
arbitrary custom parent frames are in SDF but not implemented in ImuSensor 10.1.1.
They must be diagnosed by the importer, not claimed as native compatibility.

Blueprint sampling should use ``Calculate Configured Imu Measurement`` with the
sample event's State and self as target, then existing Apply Bias, Apply Gaussian
Noise, and Publish Imu Measurement nodes. This pure instance calculation retains
captured reference history. The existing static calculation remains source/API
compatible and supports named/custom frames; Initial has no valid orientation
there because a standalone calculation has no startup history. F4 includes
reference selection, custom RPY, quaternion availability and variance units.
Profiles retain these fields and class/definition references.

``tests/gazebo/imu_reference.cpp`` executes the pinned ImuSensor, subscribes to
actual IMU transport messages, and saves forty cases. They cover all five
references, stationary/free-fall/accelerating/rotating states, rotated and offset
mounts, angular acceleration, disabled orientation, and per-axis covariance.
Prescribed rigid-body states are the comparison inputs; this is not a claim
that Chaos and Gazebo dynamics trajectories are identical. Tests compare SI
inertial output to 1e-9, quaternions up to sign, and float covariance precision.
Shared noise distribution, drift/correlation and seeded tests remain applicable.

The physics provider can now launch at 250, 500 or 1000 Hz using ``--hz``. Each
rate executes real completed Chaos steps (4, 2 or 1 ms) and differentiates the
shared state at that interval. It does not invent intermediate measurements.
The sensor manager defaults to 250 Hz and rejects faster configurations unless
its provider declares a higher rate before sensors/states are registered. An
active provider cannot be changed silently. Sensor rate changes remain queued
and take effect at a fresh boundary. Pause/repeated states publish nothing.

PX4's existing HIL sensor/actuator exchange remains at 250 Hz. Physics steps
between exchange boundaries use the last controls; the flight acceleration is
computed over the full 4 ms exchange interval. Modular IMU acceleration is from
each fine step. Bootstrap also retains the 4 ms flight clock. This adds a
provider capability without moving flight sensors to the modular bus.

``tests/unreal_high_rate_smoke.py`` launches the isolated project against the
installed PX4 v1.16 binary, with a transparent TCP observer and separate unused
instance ports. It verifies real HIL_SENSOR timestamp spacing of exactly 4000 us
and Cessna actuator responses at all three physics rates. Both Cessna and rover
produce 1250/2500/5000 modular IMU samples in five simulation seconds. The rover
is disarmed and emits no actuator messages in this test. These are connection,
clock and sampling smoke tests, not armed-flight acceptance. The model source
files and installed project are not edited. Rendered mode additionally verifies
both managed Cessna cameras publish; it is not an image-quality comparison.

``Xovium.Sensors.ImuBatchBenchmark`` saves a native scheduler/math/noise/bus
benchmark for four vehicle managers with eight independently seeded IMUs each
at 1000 Hz. It verifies all 160,000 deliveries across five simulation seconds.
Chaos and renderer costs are excluded and measured separately by smoke runs.
High physics rates also increase game/render frame work; wall-clock throughput
is hardware/scene dependent. Full multi-vehicle physics and camera/GPU profiling
remain required for the overall port.

Observed validation on this workstation: the six headless PX4 cases maintained
1.0 real-time factor. Rendered Cessna at 1000 Hz with two managed 30 Hz cameras
maintained correct sample/timestamp counts at 0.54 real-time factor. The native
32-IMU benchmark delivered 160,000 samples in approximately 0.088 seconds
(0.552 microseconds/sample); this is not a whole-simulator benchmark. The first
rendered smoke attempt timed out during a fresh shader-cache compilation before
simulation startup. Reusing the installed Zen shader cache and allowing first-
start compilation completed the test. Installed rollout is still deferred until
the full port's required behavior and validation are complete.


Air pressure, airspeed and shared environment increment
-------------------------------------------------------

The existing UBarometerSensorComponent and UAirspeedSensorComponent now follow
Gazebo Sensors 10.1.1 AirPressureSensor.cc and AirSpeedSensor.cc. Existing sensor
kinds, assets, stable IDs, typed events, lifecycle and profiles are retained.
This completes their numeric upgrade, not their remaining SDF/recording/PX4 gates.

Air pressure uses geopotential height R*h/(R+h), R=6356766 m, gravity 9.80665
m/s², gas constant 8314.32/28.9644 J/(kg K), and lapse 0.0065 K/m. Defaults are
101325 Pa and 288.15 K. The former layered/isothermal approximation was removed
because it diverged from the selected Gazebo implementation. The new law
extrapolates above its troposphere design range (11 km), like Gazebo; it does not
claim a full multi-layer atmosphere. Invalid domains, nonpositive noisy pressure
and nonfinite outputs are diagnosed without publication or invented clamped data.
PressureAltitudeM inverts the standard defaults, including conversion from
geopotential to geometric metres. It is pressure altitude, not measured truth
altitude when weather/noise/bias changes pressure.

The pressure sensor's ``pressure`` noise channel uses Pa. Gaussian mean,
quantization and static startup bias are supported through the shared noise
model; Apply has dt=0, matching this sensor's Gazebo call. PressureVariancePa2
is white standard deviation squared, excluding constant/startup/drift bias.
Jetty publishes sqrt(stddev) in FluidPressure.variance, which is dimensionally
incorrect; GazeboReportedVariance exposes that exact compatibility value while
the SI field remains correct. Quantization variance is not included by Gazebo.
The SDF DOM's reference_altitude is ignored by Jetty Load and gz-sim's air-pressure
system; its explicit SetReferenceAltitude API works. Xovium's
BarometerReferenceAltitudeM implements that API and the schema's intended meaning.
An eventual SDF importer must report this upstream difference explicitly.

Airspeed computes sensor-frame mount velocity minus rotated world wind. Mount
velocity includes omega cross (mount position minus centre of mass). Differential
pressure keeps the sign of the sensor X component; sideways flow does not become
forward pitot speed. True/indicated speed estimates use sign(dp)*sqrt(2*abs(dp)/rho)
with local/reference density respectively. RelativeAirVelocityFrdMps remains the
unnoised physical flow. TemperatureK and AirDensityKgM3 are also published.
The default float density path uses T=288.15-0.0065*h and
rho=1.225/(288.15/T)^4.256, matching Jetty, which differs slightly from the
pressure sensor's geopotential law. Jetty applies its SDF pressure noise in hPa
before multiplying by 100 despite its noise enum's PASCALS name; Xovium overrides
match this. Existing .xovmodel scalar noise and constant bias stay in Pa. The
noise helper preserves a separate float rounding path for SDF overrides.

``bAtmosphereUseGeographicAltitude`` defaults true to preserve existing Xovium
georeference behavior. False uses world-up mount position, which matches gz-sim
world Z. Geographic altitude adds OriginAltitudeM. Air pressure additionally adds
BarometerReferenceAltitudeM; airspeed has no separate SDF reference field. The
comparison fixture selects world mode. The geographic convention is an explicit
Xovium integration choice, not an assertion that Gazebo uses world georeference
altitude for these two sensors.

FSensorPhysicsState now carries FSensorAtmosphere, with configurable sea-level
pressure and temperature. Non-default weather is a Xovium extension: the pressure
law replaces its sea-level inputs; airspeed scales sea-level density by
(P0/101325)*(288.15/T0) and uses the new T0 in its temperature/density ratio. Lapse
and the Jetty density exponent stay fixed. This is a dry-air approximation,
without humidity or multi-layer atmosphere. Defaults execute the Gazebo path.

SensorWorldSubsystem.SetEnvironment accepts optional atmosphere, NED wind and
NED magnetic-field overrides, validates the complete set and queues it. Pending
environment changes commit before the next strictly newer global simulation
boundary; a callback cannot change later sensors or other vehicles sharing its
current timestamp. All providers in a world use the same monotonic simulation
epoch. Paused/repeated states do not commit changes. Clearing override flags
restores provider values. The subsystem also clears all typed subscriptions and
environment state on teardown (including the previously omitted altimeter events).

F4 has sensor altitude/reference controls, pressure-noise units and live pressure
variance, air temperature/density/relative flow. The world section uses ordinary
pressure/temperature/vector fields; 'provider' restores defaults from providers.
World overrides are session settings, not per-model profile fields. Sensor
altitude/reference/noise settings do round trip through model profiles.
Environment overrides affect modular simulation sensors, not vehicle dynamics or
the preserved PX4 flight-sensor pipeline. The same APIs work without widgets.

Blueprints can keep the inherited native sampling pipeline. For explicit graphs:
On Sample Sensor.State plus Configuration -> Calculate Configured Barometer or
Calculate Airspeed -> matching Apply ... Noise -> matching Publish ... Measurement.
Execution connects Event -> Apply Noise -> Publish. Do not also call the parent.
The helpers update pressure altitude, signed speed and noise metadata. The old
Calculate Barometer(AltitudeM) node remains a standard-weather calculation.

``tests/gazebo/atmosphere_reference.cpp`` executes the pinned sensors and captures
real transport messages. ``generate_atmosphere_reference.py`` writes versioned
fixture/provenance data. Twelve pressure cases cover sea level, negative/positive
altitude, 11/15 km, API/SDF reference differences, mean, quantization and reported
variance. Fourteen airspeed cases cover still/forward/reverse/crosswind, rotated
body/mounts, mounting-offset motion, altitude, noise mean and quantization.
Acceptance is 1e-7 Pa for pressure and 1e-4 Pa / K for float airspeed outputs.
Nonzero white-noise pressure compares metadata, not an identical random draw.

An additional 6000 actual messages from each sensor compare pressure-noise mean
and variance against Unreal. Means target 3 Pa (+/-0.3 Pa) and variance 16 Pa²
(+/-1.2 Pa²); cross-engine means/variances tolerate 0.4 Pa / 1.5 Pa². Deliberately
configured dynamic bias remains unadvanced, exercising Gazebo's no-dt behavior.
Tests cover deterministic repeats, configuration continuity, explicit reset,
profile round trips, rotated pressure mounts, invalid-domain recovery, world
changes requested during publication, two vehicles sharing IDs/timestamps,
provider restoration, and actual panel controls with invalid-edit rejection.

The reference executes prescribed states; it is not an armed-flight or coupled
Gazebo-vs-Chaos dynamics test. SDF import, recording, selected PX4 routing and
full motion/environment flight tests remain open. Other audited sensor categories
also remain required before installed rollout.

This increment passed 30 unique Unreal automation tests in UE 5.6.1, plus the
installer build, 200 workspace script/configuration syntax checks and 164 source
release checks. All 337 recorded camera/terrain preservation hashes remain equal.
The reviewable working-tree source archive contains 428 files, including the
plugin assets, source, reference fixtures and licenses. It is not a binary release.

Four additional headless real-PX4 smoke runs (Cessna and rover at 250/1000 Hz
completed physics) add a pitot only to each isolated test export. Over five
simulated seconds, barometer and airspeed each publish 250 samples, GPS 150 and
magnetometer 500, without diagnostics. IMUs publish 1250/5000 respectively.
The transparent TCP observer records only 4000-us HIL_SENSOR intervals; Cessna
exchanges actuator responses and the disarmed rover produces none. All four
runs report 1.00 real-time factor. These are disarmed connection/clock/sampling
checks, not flight performance or visual tests. Evidence:
.build/sensor-validation/runtime/high-rate-29ee1d64cf/results.json.
The installed working simulator has not been replaced by this incomplete port.

DVL bottom and water tracking increment
---------------------------------------

UDvlSensorComponent extends the same manager, scheduler and typed bus. The shipped
BP_DVLSensor and DA_GenericDVL instantiate it. The default four beams have 2-degree
apertures, 30-degree tilts and rotations 45/135/225/315 degrees. Configuration
stores radians and metres. Both Piston and PhasedArray device labels are supported;
Jetty uses the same calculation for these labels. Minimum/maximum range default
0.1/100 m, scan resolution 0.01, update rate 30 Hz. Beam IDs are stable integers
within a sensor; sensor and vehicle identity use the existing string/GUID pair.

The acoustic-frame beam axis is Rx(rotation)*Ry(tilt)*X, transformed through
Ry(pi/2) into sensor FLU, then through the shared FLU/FRD conversion. A symmetric
azimuth/elevation scan covers the union of all beam footprints, uses Gazebo's odd
ray-count rule and upper-exclusive scan patches, and selects the closest return
inside each cone. Unreal traces ECC_Visibility complex collision, ignoring the
owner. Rendering-only geometry without matching collision is therefore invisible
to this implementation. It works in Null-RHI without a rendering dependency.
Limits are 3–32 beams, 65,536 candidate rays, 16,384 traced rays per sample, and
500,000 traced rays per simulation second. Invalid or empty cone grids are rejected
before configuration commits. These explicit resource limits are UE extensions.

Each bottom beam measures the dot product of its nominal axis and sensor velocity
relative to the reflection point. Mount velocity includes the sensor's COM lever
arm. Dynamic targets use Chaos velocity at the actual collision point, including
the target's angular velocity. Non-simulated targets fall back to component linear
velocity; arbitrary animation-driven rotation needs a supplied target velocity
through CalculateDvl and is not inferred. The lowest range is the target range.
An Eigen SVD reconstructs velocity and covariance from locked beam speeds. Fewer
than three locks or rank-deficient axes report no observable 3D velocity. The rank
check is stricter than Jetty, which allows a pseudoinverse of deficient geometry.

ReferenceRpyFluRad rotates the output into reference-local FRD. Velocities are m/s;
row-major 3x3 covariances are (m/s)^2; range variance is m^2. FDvlMeasurement contains
one result per selected mode, allowing Always/Always to include both estimates
while retaining one scheduler publication. Best chooses lowest covariance trace
when any valid velocity exists, otherwise most locked beams; ties prefer bottom.
Per-mode availability/diagnostics and per-beam locks remain visible in F4.

Water tracking samples a named vector field (default water_velocity). Boundaries
are sensor-down planes, default 20 and 60 m; five midpoint bins sample each beam
between them. A closer bottom blocks that water beam. Mean range and uniform-layer
range variance follow Jetty. Welford statistics estimate each beam's mean speed
and sample variance; the whole-vector covariance uses configured noise variance,
as Jetty does, rather than bin variance. Bounds, 2–256 bins and a nonempty field
name are required when water mode is enabled. Missing fields produce unavailable
data with a diagnostic; there is no invented current or velocity measurement.

SensorWorldSubsystem.SetVectorField accepts FSensorVectorField: either a uniform
NED vector or a regular NED grid of vectors with strictly increasing time slices.
Grid values are time-major, then Z/Y/X (X fastest); OriginNedM and SpacingM are in
metres. Interpolation is trilinear in space and linear in time; out-of-domain
samples return zero, matching Gazebo's lookup fallback. Grid dimensions are 2–256
per axis with at most two million total vectors. Validation precedes immutable
shared storage; changes/removals commit at the next new global simulation boundary.
Repeated/paused timestamps retain the active field. These APIs work headless.
This API remains the default DVL environment input. Selecting
``WaterSource=EnvironmentalDataset`` additionally binds the scalar-field registry
shared with managed environmental sensors. DVL supports sparse grids, independent
axis sessions, georeferenced JSON/CSV/assets and case-sensitive velocity columns.
Values remain GLOBAL/ENU m/s regardless of position-coordinate reference. Binding
revisions, time support and per-bin zero-current fallback counts are published.
See DvlEnvironmentalData.rst for complete configuration, Blueprint connections,
source comparisons and the explicit metadata-respecting native extension. Native
code avoids the source's invalid Y-cursor/Z-grid access and owns retained datasets.

F4 can set/remove a uniform water_velocity current. It keeps that action separate
from wind/weather changes so applying atmosphere does not overwrite a loaded grid.
The complete DVL JSON accepts partial edits without resetting omitted fields and
rejects unknown properties, wrong scalar/enum types and malformed beams. Profiles
retain beam definitions, tracking settings, noise, seed, mount, class/definition
references and field name. World fields themselves are session state. Live readings
show mode, lock count, velocity, covariance, range, availability and diagnostics.
Blueprint node connections are documented in the root README. CalculateDvl includes
noise; custom graphs must not apply it twice or also invoke parent sampling.

The bottom and water_mass noise channels use the shared Gazebo Gaussian model in
m/s. Both use dt=0 as in Jetty; deterministic streams continue through edits and
restart only on explicit reset. Jetty's water estimator calls Apply but discards
the returned value. This is reproduced by default and verified with a deliberately
large mean/stddev. bApplyWaterNoise opts into applying each bin's noise as an
explicit correction. Whole-vector covariance continues using the Jetty formula.

Actual-source differences verified by the reference harness:

* Ogre2GpuRays uses a 128x128 first-pass cubemap for the default beams. Its nearest
  texels quantize range, while Unreal intersects exact collision rays. The fixture
  shows differences up to about 0.38 m at an 80 m-deep plane. Tests verify Unreal
  against analytical ray-plane intersections within 0.1 mm, and bound cross-engine
  range differences by the cubemap angular texel error atan(sqrt(2)/128). Tests do
  not assert centimetre equality between these different geometry backends.
* Jetty PostUpdate passes an acoustic-local point to Camera::Project, whose input
  is a world point. In the moving-plane fixture, VisualAt loses the target entity
  and Jetty publishes velocity relative to a static world despite prescribed
  target motion. The captured result is retained as evidence. Unreal's target
  point velocity and published beams are checked against physical translation plus
  angular velocity separately; the static-target estimator is also compared with
  the actual Jetty output. This known lookup defect is not reproduced in Unreal.
* Missing water input in Jetty can yield an empty Always-mode protobuf. Unreal
  makes this an explicit unavailable typed result. Rank deficiency is likewise
  explicit rather than yielding a misleading fully observed velocity.

The reference harness tests actual pinned DopplerVelocityLog with headless Ogre2
and transport. Its 20 scenes cover static/moving/rotated targets, reference rotation,
zero/one/three/four beam locks, mean/covariance noise, constant/sheared/time-varying
water, discarded water noise, obstruction, missing environment and mode selection.
Each scene runs in a fresh process because the pinned renderer asserts when a
second scene is created after the first is destroyed; all processes shut down
normally. Ten thousand additional actual publications on fixed rendered targets
measure the noise distribution. Unreal's noise means/covariances agree within five
standard errors, with deterministic repeat, continuity and reset tests. Ordinary
velocity comparisons use 1e-8 m/s and covariance 1e-10 (m/s)^2; noisy individual
samples compare broad distribution bounds, not identical cross-engine RNG draws.

Source: tests/gazebo/dvl_reference.cpp; producer: generate_dvl_reference.py;
fixture: TestData/gazebo-dvl-reference.json, with source SHA-256 and version lock.
DVL still requires SDF import, recording and broader coupled-motion validation.
It publishes on the internal typed bus; no raw-DVL flight input is added to PX4.
The existing flight clock and transport remain unchanged.

This increment passed 36 unique UE 5.6.1 automation tests, 18 Python tests,
203 workspace script/configuration syntax checks and 165 release syntax checks.
The installer builds; all three native module libraries and all 22 Blueprint/
definition assets are present. The 437-file source archive includes the Apache,
Real GPS and Eigen notices. Fresh/repeated installer tests caught a read-only
permission inherited from the engine's Eigen license; the shipped copy is now
0644 and repeat installation passes. All 337 recorded camera/terrain hashes and
the five unmodified Real GPS source hashes remain equal.

The four-vehicle benchmark uses two 30 Hz DVLs per vehicle, both tracking modes,
22 collision rays per sample and five water bins per beam. It delivers 1200
measurements in 0.02784 seconds (23.20 microseconds each), including native collision
queries, SVD/noise, scheduling and bus publication. Physics states are prescribed
at 1000 Hz; the timing excludes Chaos advancement and rendering. This is a local
microbenchmark, not a full-scene performance guarantee.

Four headless Cessna/rover runs at 250/1000 Hz physics each deliver 150 DVL samples
over five simulated seconds alongside pitot/barometer/GPS/magnetometer/IMU.
All report 1.00 real-time factor; actual HIL_SENSOR intervals remain 4000 us.
Cessna exchanges actuator responses; the disarmed rover emits none as expected.
These checks establish disarmed transport/scheduling, not coupled moving-target
accuracy or flight behavior. Evidence:
.build/sensor-validation/runtime/high-rate-54ea764f0c/results.json.
The broader port remains unfinished and isolated; installed rollout is still open.

Force-torque constraint increment
---------------------------------

UForceTorqueSensorComponent reads actual UPhysicsConstraintComponent reactions.
It extends the existing Core manager, scheduler, profile and typed bus, with no
PX4 or rendering dependency. BP_ForceTorqueSensor / DA_GenericForceTorque provide
the native pipeline; the root README specifies the equivalent Blueprint node
connections. Add Generic Sensor accepts ForceTorque. The default rate is 100 Hz,
bounded by the existing provider's completed-step frequency (up to 1000 Hz).

ConstraintName selects a component name or tag on the manager's owning actor.
Empty means its sole constraint. The selector is rechecked for each sample so
runtime additions/removals cannot silently retain an ambiguous binding. Missing,
ambiguous, uninitialized, disconnected or broken joints publish bDataAvailable=false
with a diagnostic. These packets remain timestamped status observations, not a
claim of zero physical force. Valid constraints recover on the next sample.

UE 5.6.1's GetConstraintForce exposes solver impulses despite the API name.
PBDJointContainerSolver::ScatterOutput divides the positional lambda by solver dt
once, and the joint proxy copies those impulse values unchanged. Native conversion
divides by completed PhysicsStepSeconds a second time to obtain force/torque.
Linear Unreal cm units convert by 0.01; angular cm^2 units by 0.0001. Axial vectors
use (-X,-Y,Z) for Unreal-to-NED, unlike polar vectors (X,Y,-Z). The provider supplies
the actual completed duration; zero falls back to the manager's declared fixed
rate. A custom provider with variable steps must supply each duration explicitly.
Sensor sampling intervals must never substitute for the solver duration.

Frame1 is the child body, Frame2 the parent; either can be world. GetGlobalPose
provides the actual child-side joint anchor rather than the editor component pose.
The raw wrench acts parent-to-child at that anchor. Mount pose is joint-relative
FLU by default; bMountRelativeToJoint=false uses the existing vehicle-relative
mount. The scene component follows a joint-relative mount when sampled. Wrench
transport uses T_sensor_origin = T_joint - (p_sensor-p_joint) cross F, entirely in
NED before rotation. Frame Sensor/Parent/Child selects the output axes, all FRD;
all modes report torque about the sensor origin. Direction ChildToParent negates
both vectors. SDF defaults Child and ChildToParent are preserved. Measured units
are N and N m, positions NED metres. Parent/child orientations are read at the
current boundary, including a freely rotating articulated joint.

The sensor leaves the existing physics setup intact. Chaos inertia conditioning,
joint mass conditioning, projection and shock propagation can change effective
constraint dynamics. Their enabled flags are included in typed measurements and
a diagnostic; this is not silently presented as an ideal physical load-cell result.
Comparisons disable these stabilizers on their dedicated test bodies and increase
solver iterations for the long lever fixture. Vehicle settings are never changed
by adding, configuring or removing a force-torque sensor. Iterative-solver residuals
and the difference between Chaos and DART remain physical-backend limitations.

Six named channels, force.x/y/z (N) and torque.x/y/z (N m), use the shared Gaussian
model. Independent ForceNoiseStdDevN / TorqueNoiseStdDevNm and reference-frame
vector biases supply defaults. Named overrides add Gaussian means, startup bias,
correlated drift and quantization. As in Gazebo, direction/frame conversion
precedes noise, and elapsed sampling time is cast to float before drift advances.
Unavailable samples do not fabricate noisy wrenches. Configuration preserves RNG
and bias continuity; explicit reset replays the initial sequence. Profiles retain
all fields, class/definition references and noise channels. F4 has full strict
force_torque JSON editing, mount/rate/seed/lifecycle controls and live force, torque,
frame, direction, availability, body identities, timestamps and sample counts.
Unknown fields/types/enums and invalid noise are rejected before any edit commits.

Actual Gazebo references are produced by tests/gazebo/force_torque_reference.cpp
and generate_force_torque_reference.py. The fixture records the producer hash and
pinned versions. Eighteen transport-message cases cover all three reference frames,
both directions, rotated/translated mounts, noise means and quantization. Twelve
thousand additional actual force-torque publications establish six-channel noise
means, variance and temporal correlation. Unreal checks deterministic repeat,
configuration continuity, reset and statistical agreement, without asserting that
different random generators produce identical individual draws.

Four actual gz-sim/DART worlds suspend a 2 kg body at dt=0.004/0.001 s with COM
lever arms 0/1 m. Their reaction is compared with completed Chaos steps, including
a 100 Hz sensor on both physics frequencies. Added Unreal checks apply arbitrary
three-axis force and torque, test a rotated/translated sensor, and exercise a free
revolute axis, broken/disconnected joints, profile round trips, two vehicle routes
using the same model ID, removal from a publication callback and headless F4
configuration parsing.

A fifth actual Gazebo system scene exposes a source-level deviation: gz-sim
ForceTorque.cc rotates force into sensor axes, then crosses it with an offset still
in joint axes. When rotation and translation are both nonzero, the resulting torque
mixes frames. The fixture preserves that observed value; tests check it against
the pinned source expression, then independently require Unreal's correctly
transported physical moment. Unrotated/no-offset cases and the standalone Gazebo
sensor's frame/direction/noise behavior retain direct numeric comparisons. This
upstream system defect is documented rather than reproduced in the native sensor.

The current component binds existing runtime constraints; it does not import or
create Gazebo joints, skeletal-asset internal constraints or articulated .xovmodel
physics. SDF sensor import and recording remain pending for the broader port.
Force-torque publishes through the internal typed bus; no direct PX4 flight input
is added. Existing PX4 timing and flight sensors remain responsible for transport.

Validation of this increment: 43 unique UE 5.6.1 automation tests pass, including
seven force-torque tests; 18 Python tests pass. The UE modules and installer build
successfully. Syntax checks pass for 204 workspace scripts/configurations and
166 release scripts/configurations. The 444-file source archive contains all
24 Blueprint/definition assets, fixtures and required notices; all three module
libraries are present in the isolated build. The 337 camera/terrain preservation
hashes and five unmodified Real GPS source hashes still match.

The force-torque benchmark advances one real Chaos world with four constrained
2 kg bodies and two 1000 Hz sensors per body. Over 1000 physics steps it delivers
8000 valid weight-reaction packets in 0.101035 seconds, or 12.63 microseconds per
packet including physics, joint selection, transformations, scheduling and typed
publication. Bodies use 128 position and 32 velocity solver iterations with
conditioning disabled for the physics comparison. This is a small local physics
benchmark, without rendering or PX4, not a full-scene throughput guarantee.

Four further isolated Cessna/rover runs at 250/1000 Hz preserve all managed native
sample counts and the 4000-us PX4 flight interval, at measured real-time factor
1.00. These models do not contain load-cell joints; actual wrench behavior is
validated by the Chaos/DART fixtures above. Evidence:
.build/sensor-validation/force-verified-tests/index.json and
.build/sensor-validation/runtime/high-rate-843091f920/results.json.
The broader port remains in development; the installed build has not been replaced
with the incomplete full port.

Contact manifold increment
--------------------------

The existing UContactSensorComponent now consumes actual Chaos contact manifolds.
Its public class, bInContact, OtherComponents and typed bus remain available.
The old bounding-volume overlap/1 mm skin approximation has been removed. Static
objects that merely overlap without a simulated collision do not generate a
fabricated physics contact. BP_ContactSensor and DA_GenericContact inherit the new
pipeline; the README gives the exact equivalent Blueprint graph.

One FSensorContactCollector per world registers a native post-solve callback.
UE 5.6.1 requires Presimulate registration too for this callback list; that hook
only maintains registration and does not modify physics. Watch-list changes cross
the engine's input queue; physics-thread code reads no UObjects. The callback
visits current awake and sleeping constraints for watched body proxies and copies
bounded value records. Game-thread code consumes the completed output once per
shared simulation boundary, then resolves component identities through the engine
scene's proxy/shape mapping. Welded shape indices map back to their original
components. No individual sensor Tick, hit-notification flag changes, forced wake,
physics mutation or rendering dependency is introduced.

CollisionNames is a list of component names/tags on the manager's actor. Tags
select every matching component. Empty uses the existing CollisionName field,
then the vehicle root. All requested selectors must resolve; partial binding is
reported unavailable. OtherComponentNames optionally allow-lists other components
by name/tag. bIncludeSameActor controls internal collisions. Physical collision
responses remain authoritative. This binds existing physics geometry; it does not
create collision shapes from model-editor metadata. Destroyed/recreated bodies,
changed selectors and removal during publication are handled through the existing
boundary lifecycle. A newly watched proxy waits for its first completed capture.

Each point carries both component paths and shape indices, world NED position,
sensor-local FRD position, normals in both frames, signed separation, nonnegative
penetration depth, raw impulse (N s), and force on the selected body (N). The other
body's force is equal and opposite. Normals point toward the selected body. World
positions are the midpoint of the two shape contact points at collision detection;
penetration is max(-Phi,0). Contacts with positive separation and no impulse are
excluded. The configured mount changes the reported coordinate frame and moment
origin, not collision geometry.

Chaos stores positional pushout and velocity impulse separately. The complete
measured impulse is NetImpulse + NetPushOut / solver_dt, converted from cm to m.
Force divides that impulse by the actual captured solver duration, independent of
sensor rate. TotalForceFrdN sums available point forces; TotalTorqueFrdNm sums
r cross F about the sensor origin. Sleeping contacts retain current manifold
geometry but mark bForceAvailable=false and bSleeping=true; cached old impulses
are not relabeled as fresh measurements. Adding a sensor never wakes the body.
Raw impulses remain unmodified when optional measurement noise is enabled.

The callback retains the latest completed solver substep. Measurements carry the
existing physics-boundary timestamp, solver time and actual substep duration.
The shared scheduler honors 0.01 Hz through the provider's maximum rate, currently
up to 1000 Hz. Lower-rate contact sensors sample the latest manifold; brief contacts
between sampling times are not accumulated as events. Repeated/paused timestamps
cannot publish again. Empty available measurements are published by default to
clear the old contact state. bPublishEmpty=false selects contact-only publication;
F4 then indicates when the current boundary has no contacts while the last packet
keeps its original timestamp. Unavailable capture/bindings remain explicit status
packets. Configuration and profiles use existing atomic validation and lifecycle.

Capture is bounded at 65,536 raw points per world boundary. Per-sensor MaxPoints
is 1–65,536, default 4096. Hitting either limit sets bTruncated with a diagnostic;
partial totals are not silently represented as complete. F4 shows total forces,
moments, availability, solver timing and the first eight points with units, while
the complete point array remains on the typed bus. Its strict contact JSON accepts
partial field edits and rejects unknown fields, malformed lists, wrong types,
invalid limits and negative/nonfinite noise before applying anything.

Gazebo contact output is noiseless. Optional Unreal extensions provide independent
position/depth noise in m and force noise in N. Named channels are
contact.position.x/y/z, contact.force.x/y/z and contact.depth. The existing seeded
Gaussian/quantized model is used with dt=0; no undocumented contact drift model is
invented. Point order is sorted by component identity, shape indices and position
before noise. Given identical raw histories/configurations, results repeat; edits
retain the random sequence and explicit reset replays it. Force noise applies only
to available forces, and normal vectors remain the actual geometric normals.

Actual comparisons use tests/gazebo/contact_reference.cpp and
TestData/gazebo-contact-reference.json. Seven fresh Gazebo/DART worlds cover 2 kg
and 5 kg bodies, 250/1000 Hz steps, a body supported by two separate collisions,
separation, a missing selected collision and requested 10 Hz publication. Both
body-side and floor-side transport messages are captured with names, point arrays,
normals, depth, paired forces and timestamps. The fixture carries the producer's
SHA-256 and source lock.

Two pinned-source behaviors differ deliberately:

* gz-sim's Contact system ignores the generic sensor update_rate and publishes
  each physics boundary with nonempty contacts. The 10 Hz fixture still produces
  495 packets over 500 4 ms steps (the initial gap delays contact). Unreal honors
  the existing manager rate and provides the explicit empty-publication option.
* Physics.cc reverses collision identity ordering when populating the other body's
  ContactSensorData, but does not reverse the underlying normal/force. Actual body
  and floor messages therefore retain the same body_1_force sign. Unreal chooses
  the selected collision's side and reports opposite forces on the two bodies.

Chaos and DART can choose different points and distribute force differently
across a statically indeterminate manifold. Tests compare the measured aggregate
support force against both the actual DART result and mass times gravity, check
point geometry/normals and equal/opposite reactions, and do not assert identical
per-point force distribution. The 2 kg raw Chaos probe captures four points and
19.613 N aggregate support. Other tests cover welded shapes, sleeping/waking,
filters, truncation, mount moments, deterministic noise, profile and Blueprint
round trips, scheduling, removal callbacks and a shared four-vehicle physics
benchmark. SDF import, recording and optical tactile use of these measurements
remain open in the broader port. Contact has no direct PX4 flight-sensor input.

Validation of this increment: 51 unique UE 5.6.1 automation tests pass, including
eight contact tests. Impact impulses agree with independent linear momentum
changes at 250/1000 Hz. After impact motion settles, averaged friction opposes
the applied load and agrees with momentum over the same measurement interval;
this avoids assuming that each iterative-solver impulse is perfectly steady.
The existing Contact Blueprint loads and samples real manifolds without replacing
its asset. Per-bone skeletal-asset bodies are not enumerated by the current default
body selector; primitive and welded shapes are covered.

All 18 Python tests pass. The Unreal modules and installer build successfully;
206 workspace and 167 release script/configuration syntax checks pass. The
450-file source archive includes all 24 Blueprint/definition assets, fixtures and
notices, and all three module libraries exist in the isolated build. All 337
camera/terrain hashes and five unmodified Real GPS source hashes remain equal.

The shared contact benchmark advances four 2 kg bodies in one Chaos world with
two 1000 Hz contact sensors per body. It publishes 8000 packets containing
31032 points over 1000 physics steps in 0.129369 seconds
(16.17 microseconds per packet, including physics advancement,
capture, transforms, scheduling and publication). It excludes rendering and PX4.

Four further headless Cessna/rover PX4 smoke runs at 250/1000 Hz publish 500 contact
packets over five simulated seconds with fresh data. Cessna has four measured
force-bearing points; the suspension-supported rover reports a valid empty
manifold. All previous native sensor counts remain correct, flight HIL_SENSOR
intervals stay 4000 us and measured real-time factor is 1.00. These are disarmed
transport/scheduling checks, not armed-flight validation. Evidence:
.build/sensor-validation/contact-complete-tests/index.json and
.build/sensor-validation/runtime/high-rate-56fa0ace9e/results.json.
The full port remains in development and isolated from the installed build.

Optical tactile image increment
------------------------------

The pinned OpticalTactilePlugin publishes geometric unit normals inferred from
an organized depth point cloud. Despite names such as ``normal_forces`` and
``ComputeNormalForces``, its source still has a TODO to multiply by contact forces.
It implements neither elastic deformation nor a physical force image. Contact
markers are a separate visualization; they do not gate or alter the published
normal image. Xovium's native optical tactile sensor preserves that distinction.

``UOpticalTactileSensorComponent`` extends the existing camera component in the
Rendering module and uses the existing manager, scheduler and typed bus. Core
contains only configuration and measurement structures. A SceneCapture2D supplies
R32F forward depth in Unreal centimetres, converted to SI before pinhole
reconstruction. Default calibration uses square pixels and pixel-centred sampling;
custom intrinsics/projection use the shared calibrated camera path. The
mount is the camera optical origin, with forward/right/down axes. SensorSizeM,
CameraOffsetM and ExtendedSensingM describe the aligned sensing volume in that
camera frame: x is in [offset-extension, offset+size.x+extension], and y/z are
within half the corresponding size plus extension. This matches upstream's
assumption of a camera behind the tactile surface. Arbitrarily rotated sensing
volumes relative to the optical axis are not represented by this configuration.

For each sampled interior pixel, the estimator uses the horizontal and vertical
neighbouring depth slopes. In FRD its normal is normalize(-1, dx/dy, dx/dz),
matching the source's FLU result after the shared FLU-to-FRD convention. This is
the source's two-slope estimator, rather than a cross-product replacement. The
published PointsFrdM are the measured positions relative to the camera. Normals
are dimensionless. Neither vector is a force in newtons.

PixelStride reproduces ``visualization_resolution``: that upstream setting
actually changes the published image sparsity even with visualization disabled.
The UE default is 1 (dense interior), rather than Gazebo's default 30. Set 30 to
reproduce its default sparsity. Zero stride is rejected; upstream accepts zero
and would not advance its image loops. Image dimensions must be at least 3x3,
at most 1 megapixel, and within the common 4096-per-side/60-Hz camera limits.

Readback is asynchronous and bounded to one frame per sensor. The render thread
polls a GPU fence; the game thread processes completed CPU data at a scheduled
sample. It never waits for GPU idle in the production sampling loop. If a frame
is still pending at the next due boundary, that capture is skipped and diagnosed.
TimeUs remains the capture's physics boundary; DeliveryTimeUs records when the
image was published. The output owns its CPU arrays; a later capture cannot
mutate an earlier packet. Configuration changes, disable, reset and removal
discard pending frames. Render commands retain only their native readback record,
not the sensor UObject. The shared camera path now rebuilds GPU resources only
for resolution or RGB/depth capture-source changes. FOV, clips, calibration,
rate, name, seed and mount edits reuse them.

Borders, unsampled pixels, nonfinite depth, points outside the sensing volume
and degenerate slopes produce zero vectors with ValidPixels=0. The validity mask
and ValidPixelCount are explicit. This improves upon upstream NaNs for invalid
neighbours and its finite normal at a missing central pixel. Upstream also labels
a three-float-per-pixel payload R_FLOAT32 and does not populate its image header
timestamp; Xovium exposes the full typed vector and correct capture time.

DepthNoiseStdDevM is an optional UE extension: independent white Gaussian metric
depth noise before reconstruction. Default zero preserves the noiseless source
algorithm. The usual stable sensor ID, seed/reset and RNG continuity rules apply.
No fabricated constant image is produced under null RHI; the sensor reports the
need for a rendered/offscreen GPU session. Explicit Blueprint calculation nodes
can still process externally supplied point clouds without a renderer.

The actual-source fixture is generated by
``tests/gazebo/generate_optical_tactile_reference.py``. Its C++ producer includes
the pinned, unmodified private implementation in a development-only executable
and captures its actual transport image. Seven prescribed organized clouds cover
flat, tilted, curved, sparse, outside-volume, discontinuous edge and missing depth.
Five additional actual Ogre2 depth scenes cover a plane, tilted plane, moved
camera, rotated camera and empty view. Their real point clouds feed the unchanged
upstream optical tactile implementation. Unreal rendered outputs are compared
against those scenes with 0.003-per-axis normal tolerance and 3 cm central depth
tolerance for renderer pixel-centre conventions. The fixture
records producer and upstream source hashes. Additional native GPU tests use real
Unreal plane geometry, metric depth, a tilted plane, moved/rotated mounts,
resolution changes, disable/re-enable and removal from a subscription callback.

SDF import, recording and upstream marker-style contact visualization remain
part of the broader port. Dynamic deformable-material experiments are outside
the upstream implementation and are not claimed here. The existing
contact sensor supplies physical manifolds separately. Optical tactile has no
direct PX4 flight-sensor input.

Validation for this increment: UE 5.6.1 build succeeds; all 56 sensor automation
checks pass under null RHI with zero warnings, and all six selected rendered
checks pass on the RTX 4060 Laptop GPU. The latter includes the native RGB/depth
camera regression, full tactile lifecycle, source comparison and F4 controls.
All 18 Python installer tests pass; installer compilation, 215 workspace syntax
and resource checks, 168 extracted-release syntax checks, and the 459-file source
archive pass. All 26 Blueprint/definition assets and three module libraries are
verified. The 24 previously shipped assets are byte-preserved, as are all 337
camera/terrain integration hashes and the five unmodified Real GPS source files.

The rendered benchmark uses one scene, four managers and eight 64x64 tactile
cameras at 30 Hz. Over one simulated second it delivered 232 images and 891808
valid pixels in 0.186 wall seconds, with maximum capture-to-delivery latency 36 ms.
Eight final frames remain in flight, as expected. The test synchronizes the GPU
at physics boundaries for deterministic accounting; its time includes those
waits and excludes physics advancement/PX4. It is not a full-simulator real-time
performance claim. Production readback does not issue GPU-idle waits.

Separate rendered Cessna and rover PX4 smoke runs at 1000 Hz completed five
simulated seconds. Each produced 149 tactile images (one in flight), no skipped
captures, expected native sensor counts and unchanged actual TCP HIL intervals
of 4000 microseconds. Cessna also produced both authored RGB camera streams;
rover has no authored RGB cameras. Their tiny default tactile volume is empty,
which is a valid image; real nonempty surface measurements are covered by the
rendered geometry tests. Measured real-time factors were 0.31 and 0.35. These are
disarmed clock/data tests, not armed-flight or real-time-performance acceptance.
The full ecosystem port remains in development and installed rollout is deferred
until its remaining requirements are validated.


RGB/depth immutable image increment
----------------------------------

The existing UCameraSensorComponent now publishes immutable CPU frames through
the original typed image bus. RGB and depth use the same bounded asynchronous
GPU readback helper as optical tactile. Each frame includes format, row stride,
calibration, capture pose, capture timestamp, later delivery timestamp and skipped
capture count. All UObject processing/publication remains on the game thread;
render commands retain only the shared frame and readback resources. There is no
per-sensor Tick, blocking GPU read or unbounded frame queue. Configuration changes,
disable/reset/removal discard pending frames; old delivered CPU bytes remain
unchanged. Texture is retained as the existing mutable raw GPU preview API.
ReadPixel now reads the latest completed processed CPU frame and never stalls.

Native captures support RGB8, Mono8, Mono16 and all four 8-bit Bayer patterns.
Mono output follows Ogre2's single red-channel storage, not weighted luminance.
Depth is little-endian IEEE R32F forward optical depth in metres. The raw GPU
texture remains Unreal centimetres, with DepthScaleToMetres=0.01; that scale must
not be applied to the SI Pixels payload. F4 exposes all calibration, encoding,
noise, owner visibility, 32-bit visual masks and seed fields using validated camera JSON and previews
processed color pixels. See the plugin README.rst for exact Blueprint nodes and
external-producer lifecycle connections. Existing camera assets are preserved.

Default intrinsics are fx=fy=width/(2*tan(horizontal_fov/2)), cx=width/2 and
cy=height/2. Custom intrinsics include skew. Explicit projection takes precedence
for rendering; tx/ty remain stereo metadata and do not physically translate the
camera, as in Gazebo. PixelRayFrd(x+0.5,y+0.5) returns an unnormalized unit-forward
ray (1,right,down). The scene capture uses this calibrated finite near/far
projection. GPU targets are rebuilt only for extent or capture-source changes.
Optical tactile uses the same calibration and captures through the shared helper.

The actual pinned Ogre2 RGB noise shader samples three uniform offsets per frame,
then a float sinusoidal pixel hash and Box-Muller Gaussian. The normalized
perturbation is sign(z)*abs(z)^2.1, added equally to linear-light RGB channels,
clamped and encoded as sRGB. Float hash quantization creates rare zero values;
the shader replaces zero with 1e-12, creating measurable heavy tails. A continuous
Gaussian substitute gave about half the actual rendered variance. The Unreal
implementation preserves this arithmetic and uses per-sensor deterministic frame
offsets. Depth uses the same hash with uniforms clamped to [0.001,1] and additive
metric noise. Zero noise does not consume random samples. Ordinary configuration
and seed edits preserve random state until Reset. Identical inputs/seeds reproduce
UE outputs; GPU-vendor sine differences and the different upstream RNG preclude
bit-for-bit agreement with Gazebo. Distribution comparison is against actual
rendered output, not a reimplementation used as the oracle.

Depth far clipping uses radial distance from the lens; near clipping uses forward
depth. Both use the upstream 1e-6 m tolerance. Ogre2 renders its depth near plane
at 90% of the configured near limit: a visible surface in that margin becomes
negative infinity, while geometry wholly before the renderer plane disappears
and yields positive infinity. Far/absent surfaces are positive infinity; supplied
NaN remains invalid. Range classification precedes noise. Although the source's
final shader declares another range clamp, actual pinned publications keep
noise-created out-of-range values: a 0.15 m plane with mean -0.2 publishes -0.05 m.
UE preserves that observed behavior. Consumers must check finite noisy depths
against their own range requirements when necessary.

Documented renderer/source differences:

* Pinned Gazebo's GBRG8 and GRBG8 conversion branches swap their advertised Bayer
  layouts. UE uses standard Bayer labels and compares those layouts against the
  opposite upstream label in the fixture.
* Gazebo CameraInfo reports K skew as zero even when rendering with custom skew.
  UE retains configured skew in both Intrinsics and Effective calibration, and
  keeps the separate projection metadata. The optical frame name is metadata;
  measurements and rays explicitly use FRD, not ROS optical right/down/forward.
* The tested Ogre2 DistortionPass is unavailable; nonzero RGB distortion emits
  an upstream diagnostic and leaves the image unchanged. DepthCameraSensor has
  an unimplemented distortion stage. The native RGB camera now offers the Brown
  pass from the same release's Ogre renderer, with explicit metadata-only mode
  for other camera families. SDF imports name that renderer difference. See
  CameraDistortion.rst for square-map/crop semantics, bounds and comparisons.
* Color is processed after 8-bit UE capture/readback; the upstream shader can
  operate before final quantization. Actual uniform-background encoding and
  deterministic mean cases agree within one byte. This does not claim identical
  lighting, tone mapping, materials, antialiasing or particle rendering.

The comparison fixture TestData/gazebo-camera-reference.json comes from actual
CameraSensor/DepthCameraSensor and Ogre2 with transport CameraInfo. Its 27 cases
cover seven encodings, default/custom intrinsics and projection precedence,
stereo metadata, distortion availability, signed noise means, near/far clipping,
radial far edges, noise crossing clip boundaries and empty scenes. Two 1000-frame
noise runs contain 768000 pixels each. The fixture records producer SHA-256,
SDF input and the pinned source lock. Rendered UE tests also validate metric
geometry, tilted-plane calibrated rays, immutable frames, resize, disable/reset,
removal during callbacks, profile transactions and strict F4 JSON editing.

This is an RGB/depth upgrade within the complete port. The following increment
adds organized depth clouds and synchronized RGBD. Segmentation, bounding boxes,
remaining sensor families, SDF
import, recording and selected PX4 routing remain open. GPU timing evidence excludes coupled vehicle
physics unless explicitly stated. The preserved existing camera streamer,
Real GPS receiver and DynamicTerrain remain separate integrations.

Validation for this increment: Unreal 5.6.1 compiles all three modules; all 61
sensor automation tests pass without warnings and all 11 rendered camera/tactile
checks pass. All 18 Python installer/profile tests pass, and the installer builds.
The four-vehicle/eight-camera benchmark delivers 232 complete frames
(39911424 bytes) at 256x192 and 30 Hz over one simulated second, with
noise enabled, no skipped captures and 36000 us maximum capture-to-delivery
latency. Elapsed wall time is 0.737537 s on the RTX 4060 Laptop GPU.
It includes test-only GPU synchronization at each boundary, rendering, readback,
processing and bus publication; it excludes physics/PX4 advancement. This small
scene benchmark does not establish high-resolution production throughput.

Two disarmed isolated PX4 GPU smoke runs at 1000 Hz complete five simulated
seconds for Cessna and rover. Each delivers 5000 IMU samples, the expected native
sensor counts and 149 tactile frames; Cessna additionally delivers 149 complete
frames from each authored RGB camera. One frame remains in flight per stream.
The rover has no authored RGB cameras. Actual HIL sensor intervals remain exactly
4000 us, and Cessna actuator exchange continues. Measured real-time factors are
0.52 and 0.58 respectively; this rendered workload is slower than real time.
Evidence: .build/sensor-validation/runtime/high-rate-14a7fb5fdf/results.json.
All 337 camera/terrain preservation hashes and five unmodified Real GPS source
hashes match. No installation rollout has been performed for this incomplete
full port; the existing working installation is retained.


RGBD and organized depth clouds
-------------------------------

RGBD extends the existing UCameraSensorComponent, scheduler and typed bus. It
captures color and forward metric depth at one physics boundary with matching
pose and calibration, waits for both asynchronous readbacks, and publishes one
immutable FRgbdMeasurement. The optional organized cloud shares that boundary.
DepthCamera can publish the same packed cloud without starting a color capture.
The shipped BP_RGBDCamera and DA_GenericRGBDCamera use this implementation; F4,
Blueprint configuration, explicit profiles, lifecycle and removal cancellation
use the existing APIs. See README.rst for the exact Blueprint node connections.

The reference producer in tests/gazebo/rgbd_reference.cpp executes the pinned
RgbdCameraSensor and DepthCameraSensor against Ogre2. Its 20 cases capture real
Image, CameraInfo and PointCloudPacked transport messages, including tilted,
translated and rotated geometry, default/custom calibration, near/far/empty
returns, separate depth limits, noise and depth-only point-cloud coloring. Two
1000-frame cases supply 384000 noisy pixel/point observations. The fixture retains
its source lock, producer hash and SDF. Runtime code does not link Gazebo.

Compatibility details:

* Native packed points are 16 bytes: little-endian float32 FRD xyz metres, then
  B/G/R/padding bytes. Gazebo uses the same stride and packing but FLU axes.
  Both retain invalid points and a density flag. DepthCamera cloud colors use
  per-frame inverse depth grayscale; they are not a second RGB scene capture.
* The upstream depth shader adds one Gaussian draw to every FLU coordinate and
  forward depth, so native FRD noise is (+n,-n,-n). RGBD applies the corresponding
  signed abs(n)^2.1 perturbation to encoded sRGB. Standalone RGB CameraSensor
  instead perturbs linear-light RGB. These models remain deliberately distinct.
* Main-range invalid pixels use configurable RangeBackgroundSrgb (default black)
  and signed infinite coordinates. Separate RGBD depth limits apply after noise
  and preserve the captured color. RGBD accepts RGB8 only, diagnosing other
  formats that the selected upstream implementation silently ignores.
* Upstream separate depth clipping depends on a depth-image subscriber; a
  points-only subscription can bypass it. Native output selection always applies
  configured limits, so adding a listener cannot change the physical reading.
* With an explicit projection, the captured upstream cloud's lateral/vertical
  coordinates are enlarged by 1/0.9. With custom skewed intrinsics it also drops
  row-dependent skew and reconstructs an expanded bounding frustum. Native
  clouds use the calibrated pixel ray and actual forward depth. Tests preserve
  these upstream deviations as evidence instead of reproducing the geometry
  error; rendered tilted-plane tests check the native ray reconstruction.
* Noise can move a valid point off its original ray or beyond the main range,
  including a finite negative forward depth. This matches the observed upstream
  post-noise behavior. bIsDense only reports finite xyz. Nonfinite/nonpositive
  depth-only grayscale normalization maps to black explicitly, avoiding an
  undefined float-to-byte conversion in the upstream path.

Native Unreal deferred point-light volumes that extend beyond the finite camera
far plane can lose their light contribution. The RGB alignment scene keeps its
light volume inside that plane; widening the camera range also restores the
contribution. This is a known native-rendering limitation, affecting standalone
RGB and RGBD alike. Scene lighting is not claimed to match Ogre2 photometrically.

RGBD image/cloud agreement is tested within 1e-5 metres for processing fixtures
and three millimetres for actual native custom-projection geometry. Noise mean
uses a 0.002-metre threshold, variance 4%, cross-axis moment 0.0004 square metres,
and quantized color/grayscale variance 15%. GPU renderers do not have identical
lighting pipelines; color alignment is tested using the native captured pixel,
while byte-level noise/packing comparisons use the actual Gazebo reference.

Null RHI reports that capture is unavailable and emits no invented frame. RGBD
has no direct PX4 flight-sensor input. SDF import, recording, common trigger
support and the other camera families remain part of the unfinished full port.

Validation for this increment: UE 5.6.1 compiles all modules; 66 full-suite
sensor automation checks and 16 combined rendered camera/tactile checks pass,
with no automation warnings. The installer builds and all 18 Python tests pass.
Workspace syntax/resource checks cover 219 files; the extracted source release
covers 170. The 469-file archive includes all 121 plugin files, all 28 sample
assets and required notices. All three module libraries are valid ELF artifacts.
The previous 26 assets, 337 preserved integration hashes and five unmodified
Real GPS source files remain byte-identical.

Four vehicle managers with one 256x192 RGBD sensor each delivered 116 complete
frames and 116 clouds (131137536 bytes) in 0.612 wall seconds over one simulated
second. Four final pairs remained in flight; maximum latency was 36 ms and no
capture was skipped. This includes eight actual GPU scene captures, readback,
noise, cloud generation and typed publication, with test-only GPU waits. It
excludes advancing vehicle physics and PX4, so it is not a full-simulator
real-time performance claim.

Separate offscreen Cessna and rover PX4 runs at 1000 Hz completed five simulated
seconds with 149 RGBD frames/clouds each, no skipped captures, exact 64x48 payload
sizes and identical color/depth/cloud capture times. Existing native counts,
tactile streams and actual 4000-microsecond flight exchange were preserved.
Measured real-time factors were 0.26 and 0.20. These are disarmed connection/data
checks; armed motion and final performance acceptance remain open. Installed
rollout remains pending the complete sensor port.

Segmentation native capture and comparison
------------------------------------------

The source fixture runs unmodified SegmentationCameraSensor and Ogre2 segmentation
rendering for 14 cases and records three actual labels/color/CameraInfo transport
frames per case. Cases cover semantic/panoptic output, unlabeled occlusion, class
limits, near/far planes, transparency, custom calibration, background settings,
multiple visuals, movement, removal and recreation. Test code and provenance are
in tests/gazebo/segmentation_reference.cpp and
TestData/gazebo-segmentation-reference.json.

Native captures use the existing calibrated camera/scheduler/readback path. A
world registry assigns stable object keys, class IDs, per-class 16-bit instance
IDs and 24-bit capture tokens. One to three 8-bit stencil passes reconstruct each
token from the same capture boundary. A single pending frame bounds GPU queue
memory. Original primitive custom-depth settings are restored after capture;
normal scene materials and the viewport post-process stack are unchanged.

Source differences identified so far:

* Upstream panoptic IDs can change when another visual is removed. Native IDs
  remain reserved per object key, so surviving objects are never renumbered.
* Upstream groups multiple visuals using parent pointers and sorted names; the
  result changes with naming. Native grouping is explicit: one actor label can
  cover selected primitives, independent of their names or creation order.
* Pinned CameraSensorUtil builds positive skew in an upward-Y projection. Its
  rendered image-space skew has the opposite sign to a standard intrinsic K.
  Native calibrated rays and rendering retain standard K semantics. The
  symmetric custom-intrinsics fixture isolates this difference by reflecting
  rows about cy, with every other calibration value held constant.
* SegmentationCamera's default CameraInfo focal length can reflect Ogre's
  pre-render projection (28.97056 in the 32x24 fixture), while the actual masks
  use the configured 60-degree HFOV (fx=27.71281). Native metadata describes the
  effective capture projection.
* Gazebo disables transparent blending in its label pass. Native capture uses a
  scoped opaque surface material for translucent primitives, including unlabeled
  foreground occluders. Original material slots and stencil settings are restored
  before returning to the game loop. A compiled, colored half-opacity material
  verifies ordinary RGB bytes are identical before and after native captures.
  This label pass does not reproduce material-driven vertex displacement on
  translucent surfaces; mesh transforms, skinning and component geometry remain
  the source of geometry. Opaque/masked materials retain their original shaders.
* The visualization palette matches the pinned Linux GNU engine explicitly.
  Native output uses numeric labels for identity and avoids upstream recursive
  color-collision retries. A palette collision cannot change numeric labels.

Runtime material clipping also excludes UE's white dummy stencil resource when
no custom-depth geometry is visible. This avoids interpreting an empty scene
as a real object with capture token 255.

Segmentation validation gate (UE 5.6.1): the 14 actual source scenarios pass
rendered masks, including transparency. Class/instance encoding and the pinned
palette match all 42 transport frames. Runtime tests cover class/instance limits,
multiple primitives, pause, enable/disable, resets, rate/mount/extent/output edits,
profiles, invalid transactions, removal in callbacks and headless diagnostics.
The four-vehicle benchmark uses 257 labeled objects and two stencil passes per
camera at 256x192, 30 Hz. It includes test-driven GPU completion and excludes
vehicle physics/PX4; timings are recorded in the implementation-status ledger.
Shared SDF import, recording, triggering and final deployment remain open phases.

Bounding-box native capture and comparison
-----------------------------------------

BoundingBoxSensorComponent implements visible_2d, full_2d and 3d over the shared
visual-label capture and scheduler. Per-primitive tokens preserve which parts
were actually visible before merging by persistent object identity. Static mesh
buffers are cached and procedural sections copied at capture; pending frames
retain their original geometry and pose. RGB annotation captures share the same
simulation boundary. The typed output, Blueprint classes, F4 controls, explicit
profiles and headless diagnostics use the existing architecture.

The pinned actual-source reference contains 48 cases / 144 transport frames.
Visible bounds agree exactly. Full cube projections differ by less than
0.000023 pixels, after explicitly correcting a source last-row clamp from 48 to
47 in a 48-pixel image. Full sphere projections differ by up to 0.0423 pixels
because UE and Ogre use different sphere tessellations. Single/grouped 3D boxes
agree within 0.0002 metres after converting Ogre view coordinates to sensor FRD.
Grouped cubes use the same corner weighting; imported UE cube vertex duplication
otherwise changes PCA, as it should for different point-cloud input.

The native full projection clips crossing triangles at the near plane and keeps
viewport-spanning geometry, correcting source projection/culling edge cases.
Native annotation lines include endpoints and clip near-crossing wireframes.
These visual corrections are separate from numeric detector compatibility.
Detailed mode semantics, exact Blueprint connections and the remaining native
skeletal/instanced geometry limits are in BoundingBoxCamera.rst.

Tests cover immutable capture-time geometry, transparent occlusion, class 0/255,
class/pixel filters, multi-part visible/hidden objects, mounting/calibration,
disable/re-enable, runtime edits, profiles, removal during callbacks and the
headless path. Four vehicles sharing one sensor ID produce distinct routing
identities; the benchmark uses 257 labeled objects, two stencil planes and one
RGB pass at 256x192, 30 Hz. Its wall timing includes explicit GPU completion and
excludes vehicle physics/PX4. SDF import, recording and final rollout remain open.


Triggered camera validation increment
-------------------------------------

The existing camera scheduler now supports manual events, future simulation
timestamps and synchronized groups across RGB/depth/RGBD/segmentation/
bounding-box/thermal/wide-angle cameras. Completed triggered images publish
without another trigger. Blueprint APIs, F4 controls, profile persistence and
status use the existing framework. All 100 isolated GPU automation tests pass,
including the five new trigger tests and all continuous camera regressions.

Actual pinned Gazebo CameraSensor rendering/transport supplied 13 cases;
native direct comparisons cover no request, both Boolean values, burst
coalescing and rate bypass with exact capture timestamps. Native disable
cancels requests while upstream force can override Active=false. Future
scheduling, fresh-state enforcement, GPU readiness and synchronized groups
are explicit Unreal extensions. See TriggeredCamera.rst for the full contract.
Shared SDF import, recording and the other outstanding phases
remain open. Historical validation sections above describe their stage.


Logical camera validation increment
-----------------------------------

The native CPU logical camera uses model origins and ignores occlusion/mesh
size, matching the actual pinned LogicalCameraSensor. It publishes complete
relative transforms and shares one immutable actor-pose snapshot across
cameras at a physics boundary. Compiled Blueprint/definition assets, F4,
profiles, raw model import and headless APIs are available. The actual-source
fixture covers 16 scenarios. Zero-near plane degeneracy and a tiny-near
roundoff rejection are explicitly recorded and corrected; duplicate model
names retain separate native IDs. See LogicalCamera.rst for exact wiring,
units, model registration, validation and remaining shared-system work.


Bounding-box geometry extension
-------------------------------

Full/3D capture now includes ordinary/hierarchical instanced meshes and
completed skeletal bone poses. Capture-time copies survive edits during GPU
readback. Compound instance components retain one label; individual-instance
labels are not implied. Active morphs, GPU deformers and cloth return explicit
unsupported full-geometry diagnostics while visible_2d continues to work.
The additional actual-source fixture compares 54 frames of equivalent final
surfaces in all three modes. See BoundingBoxCamera.rst for exact granularity,
pose-update requirements and numerical acceptance. Shared import/recording
and the broader ecosystem port remain unfinished.

CPU LiDAR range compatibility increment
---------------------------------------

The existing ray component now implements the pinned CpuLidarSensor contract
using native Chaos queries, optional organized XYZ/intensity/ring clouds,
source-specific range noise and strict Blueprint/F4/profile configuration.
See CpuLidar.rst for exact node wiring, invalid-return handling, collision and
noise differences, real Bullet/Chaos comparisons and validation thresholds.
GPU LiDAR now has a separate native runtime in development; see
GpuLidarSourceFindings.rst for comparisons and remaining work. Installer rollout evidence
for this source increment is recorded in cpu-lidar-rollout-validation.json in
the workspace validation directory.

Environmental component increment
---------------------------------

The runtime library now includes environmental_sensor (22 kinds). Native shared
scalar/vector lookup, mounted velocity/frame transforms, JSON/assets, Blueprint
publication, F4 and profiles are implemented. EnvironmentalSensors.rst documents
actual Gazebo system comparisons, independent timing semantics and native limits.
CSV preload/SDF import and recording remain open; the full ecosystem is still in
development. Earlier validation sections describe their historical checkpoints.

Environmental CSV input increment
----------------------------------

The environmental probe now accepts Gazebo CSV through sensor configuration,
profiles, F4 and a shared world file-loading API. Column names, coordinate/time
options and source lexical behavior are preserved. Malformed files reject
transactionally. Gazebo Common 7.4.0 is pinned with the existing Jetty sources.
EnvironmentalSensors.rst details actual CSV/preload comparisons and the remaining
SDF plugin import and recording work.

Touch implementation
--------------------

The native ``UTouchSensorComponent`` reuses shared Chaos contacts and the existing
manager, scheduler and typed bus. It preserves strict duration, case-sensitive
target substring and one-shot arm semantics. Other simultaneous contacts are
allowed by the actual gz-sim 10.5.0 source, despite its debug message saying
"exclusively". See ``TouchSensors.rst`` for Blueprint wiring, runtime controls,
source comparison, native safety differences and remaining SDF/recording work.

Camera visibility extension
---------------------------

All native camera outputs now honor the existing shared surface registry's
visibility bits, with capture-local filtering and mask metadata. Actual pinned
Ogre2 RGB/wide-angle outputs are compared directly; the ignored masks in its
depth, RGBD, thermal, segmentation and box passes are documented differences,
not claimed parity. Native support includes all 32 bits. See CameraVisibility.rst
for Blueprint/F4/SDF controls, defaults, boundary semantics and comparison scope.
