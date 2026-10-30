Xovium sensor stabilization audit
================================

2026-10-30. UE 5.6.1; installed PX4 v1.16.0, commit
``6ea3539157ca358c70a515878b77077af7d4611d``.

The current camera visibility increment is built, validated and installed.
Feature expansion is stopped. The system has substantial working sensor
functionality, but **flight readiness has not been established**. The audit
found a reproducible queued-configuration defect, a GPS identity defect in the
installed PX4 receiver, and important recovery and physics limitations.
Recommendations below have not been implemented.

Existing camera integrations, DynamicTerrain, Real GPS, PX4, F4, recording and
sensor implementations remain present. The Real GPS receiver core is from
``Xovium-Tech/gz-real-gps-plugin`` at
``68f8cfb9cfc9e0b3b4e710f392e98b2ab3637bd7``; it is not a renamed ideal GPS.
The plugin currently has Core, Rendering and UI modules. No further module or
architecture changes were made for this audit.

A. Implemented sensors
----------------------

The full inventory is in `sensor-inventory.csv <sensor-inventory.csv>`_ and
`sensor-inventory.json <sensor-inventory.json>`_. Each row contains the source
location and hash, C++ class, Blueprint assets, runtime configuration, output,
frequency, noise, SDF support, recording, PX4 routing, named tests actually
passed, and limitations. This table summarizes that inventory.

**A** = implemented and validated within the listed component-test scope;
**B** = implemented, but intended-use validation is incomplete;
**C** = partially implemented, with material unsupported behavior;
**D** = missing dedicated implementation. A does not mean exhaustive validation,
full Gazebo equivalence, or suitability for flight.

.. list-table:: Sensor implementation and validation
   :header-rows: 1
   :widths: 22 8 40 30

   * - Sensor / mode
     - Status
     - Executed validation
     - Main boundary
   * - IMU
     - A
     - Gravity, free fall, acceleration, rotating/offset mounts, noise, scheduling, lifecycle
     - Native high rates are reduced to the 250 Hz PX4 exchange
   * - NavSat / GPS
     - A
     - Georeference, WGS84/reference comparisons, accuracy conversion, import/publication
     - No geoid conversion; PX4 identity defect S3
   * - Real GPS receiver mode
     - B
     - Upstream-core comparison, receiver lifecycle, denied-fix PX4 delivery
     - Real-sky calibration and armed loss/recovery untested
   * - Magnetometer
     - A
     - Reference field transforms, noise and measured PX4 delivery
     - Shared field, not spatial magnetic interference
   * - Barometer
     - A
     - Atmospheric pressure, noise continuity, environment edits, PX4 delivery
     - Troposphere formula; weather/dynamics mismatch S4
   * - Airspeed / pitot
     - A
     - Signed axial relative wind, pressure/noise units, PX4 delivery
     - Flight forces use a different air model, S4
   * - Altimeter
     - A
     - Relative altitude/velocity, reference reset, mounts, profiles
     - Geometric height, not terrain clearance
   * - Doppler velocity log
     - A
     - Beam solver, moving targets/water fields, noise, Chaos queries and lifecycle
     - Collision-cone approximation; no acoustic propagation
   * - Force–torque
     - A
     - Constraint reaction, articulated joint, impulse/dt, noise and lifecycle
     - Requires an available Chaos constraint
   * - Contact
     - A
     - Manifolds, impact momentum, friction, welded shapes, filters and lifecycle
     - Sleeping contact force may be unavailable; point cap
   * - RGB camera
     - A
     - GPU pixels/formats, calibration, noise, Brown distortion, visibility, lifecycle
     - Bounded GPU readback can skip frames
   * - Depth camera
     - A
     - Metric depth, clipping/clouds, rendered capture and lifecycle
     - GPU required; explicit invalid-depth values
   * - RGBD camera
     - A
     - Aligned RGB/depth/clouds, noise, multiple vehicles and lifecycle
     - RGB8; substantial optional cloud payload
   * - Segmentation camera
     - A
     - Rendered semantic/panoptic labels, encoding, transactions and lifecycle
     - Requires authored labels; no learned detector
   * - Bounding-box camera
     - C
     - Rendered boxes, static/instanced/skinned geometry, snapshots and lifecycle
     - Full/3D boxes exclude active morph targets/GPU deformers
   * - Thermal camera
     - A
     - Kelvin encoding, authored surfaces, GPU capture, noise and lifecycle
     - Authored temperatures, not heat-transfer physics
   * - Wide-angle camera
     - A
     - Lens projection, six-view rendering, formats/noise and lifecycle
     - Six captures; RGB/mono only
   * - Logical camera
     - A
     - Frustum/model-origin queries, shared snapshots and lifecycle
     - No occlusion or image processing
   * - CPU LiDAR / rangefinder
     - A
     - Collision scans, noise, scheduling, lifecycle and PX4 selected-ray delivery
     - Collision geometry; one ray forwarded to PX4
   * - GPU LiDAR
     - C
     - Rendered range/projection, noise, multiple vehicles and lifecycle
     - Particles excluded; deformed material geometry approximated
   * - Optical tactile
     - C
     - GPU depth/normal output, noise and lifecycle
     - No elastomer mechanics or calibrated force reconstruction
   * - Logical audio source/detector
     - A
     - Attenuation, playback state, shared queries and lifecycle
     - Logical levels, not audio waveforms/acoustics
   * - Environmental scalar/vector probe
     - A
     - Dataset/CSV interpolation, coordinate conversion, noise and reload/lifecycle
     - Samples fields; does not apply physical forces
   * - Touch-duration sensor
     - A
     - Continuous-contact timing, Chaos events, profiles and lifecycle
     - Event logic, not pressure sensing
   * - Image-based optical flow
     - B
     - Real algorithm, textured GPU tests, axis transforms, timing and transport
     - Live PX4 smoke quality was zero; usable closed-loop fusion untested
   * - Triggered capture mode
     - A
     - Seven camera families, busy/cancel/lifecycle and trigger scheduling
     - Mode, not an additional sensor type
   * - Sonar, RFID, wireless, multicamera container
     - D
     - Catalog/registry/source inspection only
     - No dedicated implementation; ordinary cameras can coexist

There are 24 runtime kinds; Real GPS and triggered capture are additional modes,
not extra kinds. The four missing categories are known absent extensions, not a
request or plan to implement them. Existing external camera components and
DynamicTerrain are preserved integrations, not additional managed sensor kinds.

All managed kinds use the shared scheduler and typed recording bus. Blueprint
templates and definitions were loaded by the executed catalog tests. Recording
verification decoded 22 measurement families plus configuration and physics
records: 24 serialized struct types. Shared output types explain the difference
from the number of runtime kinds.

Native scalar/inertial rates are 0.01–1000 Hz, limited by the active 250/500/1000 Hz
physics provider. Ordinary cameras and GPU LiDAR cap at 60 Hz; optical flow caps
capture at 250 Hz with a separate output rate. Ray/pixel budgets further restrict
valid settings. These are configuration limits, not sustained-performance claims.
Defaults and per-sensor noise channels are listed in the inventory. In particular,
SDF GPS horizontal noise is in degrees and SDF pitot noise in hPa; the legacy
native controls use metres and Pa respectively. Several reference noise models
receive dt=0, so configuring their dynamic bias does not produce evolving drift.

B. PX4 integration
------------------

The router and MAVLink transport deliver measurements to real PX4 uORB topics.
Six disarmed tests passed: the original Cessna and rover tests in isolated and
installed environments, followed by both installed vehicles with current model
assets and valid-fix NavSat input. Packet CRCs, payload conversion and freshness flags were checked
against typed-bus values. These are transport/receiver checks, not estimator or
controller acceptance tests.

.. list-table:: Observed installed smoke behavior
   :header-rows: 1
   :widths: 18 36 18 28

   * - Input
     - Frames / units / route
     - Observed managed rate
     - What remains unproved
   * - IMU
     - Sensor FRD rotated to body FRD; m/s² and rad/s; HIL_SENSOR
     - 100 Hz, 500 samples / 5 sim seconds
     - Armed estimator/control behavior, vibration and saturation response
   * - GPS / Real GPS
     - Degrees, metres and NED m/s to 1e-7 degrees, mm and cm/s; HIL_GPS
     - 30 Hz, 150 / 5 s
     - Original Real GPS runs intentionally had no fix; current NavSat runs received fix=3. Armed navigation/recovery and identity S3 remain
   * - Magnetometer
     - Sensor to body FRD; tesla to gauss; HIL_SENSOR
     - 100 Hz, 500 / 5 s
     - Dynamic heading fusion and magnetic disturbance response
   * - Barometer
     - Pa to hPa; K to Celsius; HIL_SENSOR
     - 50 Hz, 250 / 5 s
     - Flight altitude fusion, pressure transients and environmental consistency
   * - Airspeed
     - Signed differential Pa to hPa; HIL_SENSOR
     - 50 Hz, 250 / 5 s
     - Dynamic pressure during flight and airspeed-assisted control
   * - LiDAR distance
     - Selected ray in metres to cm; DISTANCE_SENSOR, orientation/quaternion
     - 20 Hz, 100 / 5 s
     - Range fusion while moving/tilting; GPU LiDAR live routing not exercised here
   * - Optical flow
     - Image angular flow rotated to body XY; integrated radians and µs; HIL_OPTICAL_FLOW
     - About 20 Hz, 99 / 5 s
     - Nonzero-quality live fusion; quality=0, observed intervals=48–52 ms

The HIL clock remains 250 Hz / 4 ms even when native measurements update less
often. Freshness bits prevent repeated samples from appearing new. At native
500/1000 Hz, the bridge forwards the latest sample at each 250 Hz boundary; it
does not transport every sample or an accumulated IMU delta.

Native records distinguish capture and delivery times. GPS/flow carry capture
microseconds on the wire; distance carries capture milliseconds. The installed
PX4 receiver stamps GPS, distance and flow using receipt-time hrt. Flow's
``timestamp_sample`` is receipt time, while GPS's is zero in captured uORB data.
HIL_SENSOR uses the current flight boundary, not each constituent sample's
original timestamp. Delay compensation and capture-to-fusion alignment have
not been validated. GPS simulation-relative time also populates PX4's
``time_utc_usec``; it is not demonstrated UTC. See S5.

Identity is vehicle GUID + stable string ID inside UE. PX4 receives one selected
source per routing group: primary HIL id 0, GPS id 0, flow id 0, and configurable
distance id 0–255. Native source replacement does not create a distinct PX4
IMU/GPS/magnetometer/barometer calibration instance. PX4 generates its own device
IDs; GPS currently loses its generated ID after the first publication (S3).
Changing range IDs can allocate additional finite PX4 publication instances;
the receiver does not reclaim them when a UE component is removed.

Removing/disabling a selected native source is detected. The first five groups
default to the existing ideal bridge sensor; explicit ``Suppress`` stops their
measurement updates. Distance and flow have no fallback. Clearing a route or
disabling managed routing restores bridge behavior; it does not necessarily
remove a PX4 sensor. PX4 connection loss is different: it exits UE (S2).

Armed-flight acceptance still requires an actual configured aircraft/rover
closed loop: verify actuator order/sign/range and airframe mass/inertia/force
response, establish estimator health with valid GPS and textured flow, then
exercise arm, takeoff/drive, commands/disturbances, landing/stop, and controlled
sensor dropout/reselection. Capture ULog, typed measurements, wire traffic and
physics truth together. Assess tracking error, EKF innovations, timestamps,
lever arms, delays, saturation, stale controls and recovery. No such armed run
was performed or inferred from these smokes.

C. Runtime modularity
---------------------

An additional audit probe executed all five requested sensor types while
prescribed 250 Hz simulation states advanced. It used real components, the
manager, typed publications and GPU camera capture. This probe did not run a
live PX4 receiver or a full vehicle dynamics scene; existing collision tests
and the separate PX4 smokes supply those narrower pieces of evidence.

.. list-table:: Executed runtime operations
   :header-rows: 1

   * - Sensor
     - Add / attach / remove / recreate
     - Disable / enable
     - Reconfigure / move / rate
     - PX4 route disconnect / reconnect
   * - IMU
     - Pass
     - Pass
     - Pass; measured 50 Hz after change
     - Native router pass; live receiver switching untested
   * - GPS (NavSat mode)
     - Pass
     - Pass
     - Pass; measured 50 Hz after change
     - Native router pass; live receiver switching untested
   * - Barometer
     - Pass
     - Pass
     - Pass; measured 50 Hz after change
     - Native router pass; live receiver switching untested
   * - RGB camera
     - Pass
     - Pass
     - Pass; measured 50 Hz after change
     - No raw-image PX4 input; incompatible route rejected
   * - CPU LiDAR
     - Pass
     - Pass
     - Pass; measured 50 Hz after change
     - Native router pass; live receiver switching untested

Invalid 1001 Hz changes were rejected without altering committed configuration.
Removal immediately revoked publication permission and destroyed the component
at the next boundary. Recreating the same ID resumed publication and routing.
Existing suites also exercised callback removal, teardown, two-vehicle identity,
profiles, F4 controls, headless operation and Blueprint catalog loading.
Headless rendering tests can return without capture; GPU validation is separate.

**Exception:** two helper edits before the same boundary can overwrite each
other (S1). Add must reach a boundary before selecting its ID in the router.
Edits cannot commit while physics is paused. Remounting does not automatically
update PX4 lever-arm/calibration parameters. Flow routing accepts a downward
boresight only and expects ``SENS_FLOW_ROT=0``. LiDAR forwards one representable
0.01–655.34 m scan cell. Native component modularity therefore exceeds the
currently verified PX4 instance-management support.

D. Critical problems
--------------------

Paths below are relative to the installer repository unless beginning
``../xovium``. P means
``backend/assets/unreal/Unreal/Plugins/XoviumSensors/Source``;
B means ``backend/assets/unreal/Unreal/Source/PX4Unreal/Private``;
N means ``backend/assets/unreal/native``.

1. **S1 — queued helper edits lose prior changes (reproduced).**
   ``P/XoviumSensorCore/Private/SensorManagerComponent.cpp:107`` and ``:112``
   copy committed configuration for EnableSensor/MoveSensor. ApplyPending at
   line 152 later applies each full copy. Move then disable before one boundary
   disables the sensor but restores its old mount. The audit assertion failed
   on this exact sequence. SetSensorUpdateRate has the same read-copy pattern
   in ``SimSensorComponent.cpp:38``. Current workaround: submit one complete
   ConfigureSensor configuration, or separate helper calls by completed steps.

2. **S2 — PX4 transport loss terminates simulation (confirmed behavior).**
   ``N/src/mavlink_link.cpp:187`` detects disconnect; the transport probe showed
   in-place accept is rejected until explicit close/listen reset.
   ``B/PX4Plane.cpp:734`` stops physics, closes transport and requests process
   exit. There is no automatic in-session PX4 reconnect. This is a recovery
   limitation, distinct from the working native route toggles. Full two-process
   restart recovery under armed conditions is untested.

3. **S3 — GPS device identity is lost in installed PX4 (observed).**
   ``../xovium/px4/source/src/modules/simulation/simulator_mavlink/SimulatorMavlink.cpp:408``
   initializes a zeroed GPS message. Its existing-publisher branch at line 456
   publishes before assigning a device ID; assignment occurs only in the new
   publisher branch. Both installed smoke captures show ``device_id: 0``.
   The measurements arrive, but stable receiver identity is not correct.
   This is in the current PX4 source; it was not patched during this audit.

4. **S4 — sensor weather and aircraft force models disagree (source-confirmed).**
   ``P/XoviumSensorCore/Private/SensorWorldSubsystem.cpp:74`` overrides weather
   for measurements. ``StandardSensorComponents.cpp:81`` uses wind-relative
   pitot velocity and weather-dependent density. ``B/PX4Plane.cpp:558`` passes
   ground-relative velocity to aerodynamics; ``N/include/ue_px4/flight_model.hpp:58``
   uses fixed density 1.168 kg/m³ and fixed aircraft coefficients. Changing F4
   wind/atmosphere changes sensor readings without corresponding lift/drag.
   Even baseline sensor/dynamics density agreement needs validation. This
   materially limits physical interpretation of wind/airspeed experiments.

5. **S5 — capture-time identity is lost at the PX4 boundary (source and uORB evidence).**
   ``N/src/mavlink_link.cpp:136`` supplies one HIL boundary timestamp;
   ``SimulatorMavlink.cpp:443``, ``:452``, ``:862`` and ``:1489`` show GPS UTC/receipt
   stamping, flow receipt stamping and distance receipt stamping. A delayed GPU
   flow sample reaches the estimator with receipt-time ``timestamp_sample``.
   The integration interval survives, but correct measurement-time fusion is
   unproved. Dynamic tests must measure delay and configure/verify compensation;
   passing CRC, cadence and disarmed uORB checks is insufficient.

The source review did not establish an additional material race or unbounded
recording queue. Game-thread lifecycle handling, immutable rendering frames and
bounded recording/readback queues are present and exercised. Overflow/skipped
frames are explicit. The old bridge sampler and managed sensors coexist for
fallback; that intentional duplication should not be removed casually.

Performance evidence remains bounded. The initial flow smokes recorded 48 cumulative skipped captures each; the
current-model reruns recorded 90 for Cessna and 18 for rover. Small synthetic benchmarks measured 160,000 IMU
samples in 0.086 s; four RGB plus four depth cameras at 256×192/30 Hz took
0.850 wall seconds per simulated second and delivered about 40 MB. These exclude
full vehicle physics/PX4, and GPU benchmarks synchronize in the test harness.
They do not establish sustained full-scene performance. Production capture does
not use the test harness's global GPU wait. No performance refactor was made.

E. Recommended next steps — not implemented
-------------------------------------------

1. **End-to-end PX4 correctness:** resolve identity/time/recovery findings, then
   run the instrumented armed-control acceptance described in B. Require
   positive-quality flow and valid GPS before claiming those fusion paths work.
2. **Measurement physics:** reconcile weather and aircraft forces; verify
   acceleration, lever arms, signed pressure, magnetic frames, GPS altitude
   convention and measurement noise against physical trajectories.
3. **Runtime modularity:** address S1 and test live receiver route/source changes,
   dropouts, instance limits and calibration persistence during controlled runs.
4. **Performance:** measure complete-scene CPU/GPU cost, queue depth, skipped
   captures, recording bandwidth and timestamp latency at intended sensor loads.
5. **Optional Gazebo compatibility:** keep frozen until the above are accepted.

Validation and preservation evidence
------------------------------------

`sensor-audit-evidence.json <sensor-audit-evidence.json>`_ records result paths,
hashes, observed GPS identity fields and the audit findings. Full local evidence
is under ``.build/sensor-validation``.

.. list-table:: Separate check results
   :header-rows: 1

   * - Check
     - Result / scope
   * - Python tests
     - 31 passed; visibility-python.log
   * - Syntax checks
     - 276 workspace and 203 release files passed
   * - Installer build
     - Passed; visibility-installer-build.log
   * - UE 5.6.1 compilation
     - Isolated and installed passed; audit-only probe removed from isolated module, clean rebuild passed
   * - Unreal automation
     - 200 passed in each isolated/installed headless/GPU run; zero failures/warnings. GPU runs establish rendering coverage
   * - Additional runtime audit
     - RuntimeModularity passed for all five types; QueuedEditComposition failed, reproducing S1. Not folded into the passing production-suite count
   * - Disconnect audit
     - Native socket probe passed: disconnect detection and explicit transport reset; does not establish automatic UE recovery
   * - Local PX4 smoke tests
     - Six disarmed scenarios passed, including two current-model/valid-fix GPS rechecks; no armed flight or closed-loop acceptance
   * - Recording
     - Independent decoding passed for all 24 serialized struct types
   * - Installer repair / repeat installation
     - Passed; 435 managed hashes checked, 97 required artifacts present, nine tested libraries unchanged on repeat
   * - Preservation
     - Initial checkpoint preserved 337 integration files, 137 model files and 54 prior assets; see subsequent model recheck below. Plugins symlink remains ../../plugins
   * - Release archive
     - 683 entries validated; SHA256 23677f33c970ca4cb3b7acd8814968de3a3d3a152c1ff8f6391752bd2cbf3b1b

The audit added report files and two diagnostic probes outside shipping modules.
No recommendations were implemented. Existing unrelated working-tree changes
were retained; "clean build" here means no temporary probe in the production
target and a successful build, not a reset or commit of the working tree.

Current-state recheck
---------------------

The continuation check found 45 generated model files modified at approximately
04:08 UTC, after the initial audit snapshot at 03:54 UTC. Their writer was not
established. The audit retained these changes. The 435 managed files, nine tested
libraries, 293 tested source/assets and 337 preserved integration files still
match their recorded hashes. Both model project.json definitions are unchanged.

The existing installed Cessna and rover GPU/PX4 smoke tests were rerun against
these current model assets and passed. Both received NavSat fix=3 while GPS
device_id remained zero; the HIL clock stayed at 4 ms. This strengthens valid-fix
GPS delivery evidence without resolving S3 or proving flight readiness. The
current-model hashes did not change during these tests. Full details are in
``sensor-audit-model-recheck.json`` and the evidence file's current-state entry.
