Selected sensor inputs for PX4
=============================

Xovium's existing PX4 transport can consume selected managed IMU, GNSS,
magnetometer, barometer, airspeed, LiDAR distance and optical-flow measurements. Routing is
opt-in per vehicle. Unselected channels retain the existing flight sensors;
other managed sensors continue publishing and recording inside Unreal.
No PX4 firmware changes are required. The transport still sends its primary
HIL_SENSOR (id 0) every 4 ms and exchanges actuator controls in the existing
lockstep loop. The startup/bootstrap exchange still uses the original sensors.

This implementation targets UE 5.6.1 and the pinned PX4 v1.16.0 source recorded
in gazebo-source-lock.json. SimulatorMavlink.cpp/.hpp were inspected for primary
IMU FIFO conversion, SensorSource masks, simulator clock advancement, HIL_GPS,
DISTANCE_SENSOR and optical-flow handling. These sources carry BSD-3-Clause;
the adapter is native Xovium code using the existing generated MAVLink headers.
Camera, Xovium-Tech Real GPS and DynamicTerrain integrations remain available.

F4 and Blueprint use
--------------------

On a PX4 vehicle, F4 includes a PX4 routing JSON field and Apply, Save and Load
buttons. Start with the complete default JSON shown in that field. Set bEnabled
to true and fill the desired IDs from this vehicle's sensor list. Empty IDs
preserve the existing bridge channel. For example::

  {
    "bEnabled": true,
    "imuId": "the-model-imu-id",
    "gpsId": "the-model-gps-id",
    "magnetometerId": "",
    "barometerId": "the-model-barometer-id",
    "airspeedId": "",
    "distanceId": "",
    "opticalFlowId": "",
    "distanceRayIndex": -1,
    "distanceDeviceId": 0,
    "unavailable": "BridgeFallback",
    "maxAgePeriods": 3,
    "maxDelaySeconds": 0.1
  }

Apply accepts partial JSON edits; save/load use the complete configuration.
Names, JSON types, enum values, numeric limits and bindings are validated before
queuing. Unknown or duplicate properties reject the entire edit. Set bEnabled
false to restore the original bridge inputs, including after removing a source.
The seven status lines refresh at 10 Hz and report source IDs, state, sample time,
age, forwarded sample count and errors. Managed means a fresh selected sample;
Waiting means no new publication since the previous flight boundary. Fallback
and Suppressed include their reason. Applying an edit changes flight inputs.

Blueprint connections on the existing vehicle:

1. Get Sensor Router from the PX4Plane reference.
2. Get its Configuration, edit with Set Members in PX4SensorRoutingConfiguration,
   then call Configure Routing. Branch on the returned boolean; read Last Error
   on failure. Configure Routing Json offers the same strict partial edits.
3. Observe Get Routing Status or Describe Routing. Configuration changes are
   committed after sensor sampling at the next completed flight boundary.
4. Call Save Routing Profile / Load Routing Profile and inspect their return
   values. Set bEnabled false with Configure Routing to disable forwarding.

The router subscribes to the existing typed bus. A Blueprint sensor subclass
publishing through the normal sensor API is eligible just like its native
parent. There is no extra sensor Tick. The router resides in PX4Unreal; Core
has no PX4 dependency. The optional UI delegate forwards Apply/Save/Load/Refresh
actions to its host. Headless runs use exactly the same router and transport.

Profiles and lifecycle
----------------------

Profiles live under Saved/PX4SensorRoutes and use the sensor manager's model and
vehicle-instance filename. They select existing sensor IDs; save the separate
SensorProfiles configuration to retain newly created sensor definitions and
load those definitions before applying their route profile. The router does not
create missing sensors. A saved route profile is read at startup and bound after
the selected model's creation commands have completed. An explicit
-XoviumPx4SensorRoutes=/absolute/path.json overrides that startup file.
Missing or invalid profiles produce diagnostics and preserve the existing
bridge. Reads are limited to 64 KiB; saves use a unique temporary file and rename.
.xovmodel files and the editor schema are unchanged.

Routing identity includes the owning vehicle UUID, sensor string ID and component
identity. Two vehicles can reuse model IDs. Disabled or removed sensors cannot
forward cached values, including removal from inside a publication callback.
Re-creating the same ID binds a new component. Destroying the router unsubscribes
all seven native delegates. Callback-time mounting is retained in the cached
body-frame vectors, so later mounting edits cannot relabel an older sample.

Samples and freshness
---------------------

Physics/sensor sampling supports 250, 500 or 1000 Hz as configured by the existing
provider. The flight exchange remains 250 Hz. For faster sources, each flight
boundary consumes the most recent sample; it does not average or preintegrate
four IMU samples. Mount offset acceleration remains part of the sensor output.
For slower sources, HIL_SENSOR clears that group's fields_updated bits on flight
boundaries without a new value. GNSS, distance and flow messages are sent once per new
sample. Pausing simulation produces no extra samples or clock messages.

A selected source is unavailable when absent, disabled, wrong-kind, malformed,
from the future, or older than maxAgePeriods/updateRateHz + maxDelaySeconds.
Optical-flow freshness uses its integrated output rate rather than camera
capture rate in this calculation.
BridgeFallback restores the existing derived channel for that boundary;
Suppress clears its freshness bits. Distance and flow have no legacy channel to
restore, so either policy suppresses these unavailable sources. Waiting for the
next ordinary low-rate sample is not a fallback. The primary id-0 clock packet
is still sent when every managed group is suppressed. Without fresh IMU data,
PX4 may produce no actuator response. That boundary polls without blocking and
holds prior controls for at most 200 ms of simulation time, then clears drive.
The next fresh IMU boundary restores the ordinary blocking lockstep exchange.
This permits deliberate low-rate or unavailable IMU tests without freezing time;
it does not make low-rate IMUs suitable for flight control.

Wire mapping and limits
-----------------------

* IMU: sensor-local FRD specific force (m/s²) and angular velocity (rad/s) are
  rotated by the mount into body FRD. HIL_SENSOR fields 0..5 are updated together.
  PX4's primary FIFO casts these values to int16; components outside its
  approximately 16 g / 2000 degree/s range are rejected with a visible reason.
* Magnetometer: sensor FRD tesla is rotated into body FRD and multiplied by
  10000 for gauss. The three magnetic freshness bits move together.
* Barometer: measured Pa becomes hPa, K becomes degrees C, and measured pressure
  altitude remains metres. Pressure, temperature and altitude freshness is grouped.
* Airspeed: measured signed differential pressure Pa becomes hPa. Its wind,
  density, orientation and noise come from the existing pitot sensor. Managed
  rover pitot values are forwarded too; the legacy rover channel remains zero.
* GNSS: measured degrees become signed 1e-7 degrees, altitude metres becomes
  signed millimetres, and NED velocities m/s become signed cm/s. Course derives
  from measured horizontal velocity and is unknown below 0.1 m/s. Fix and Real
  GPS satellite count are preserved; a valid no-fix measurement is forwarded
  as no-fix, never replaced by a good fix. Generic GNSS has no constellation
  model and reports satellites unknown (255). Generic accuracy is the configured
  white-noise sigma: horizontal RMS of two axes and vertical sigma. Gazebo's
  horizontal degree-noise override is converted with local WGS84 curvature;
  constant bias/drift is not inferred as receiver-reported uncertainty.
  Real GPS uses its own reported accuracy. Accuracy saturates to uint16 cm
  (655.35 m); this pinned PX4 receiver treats the MAVLink unknown value 65535 as
  that finite magnitude. Fix loss still remains explicit. Speed/position values
  that cannot fit their signed wire representation are rejected.
* Distance: select one CPU or GPU LiDAR scan cell. -1 selects the centre, using
  the lower index for even axis sizes. Valid range limits must be representable
  as distinct centimetre values between 0.01 and 655.34 m. Finite ranges use
  centimetres; positive/negative infinity becomes one centimetre outside the
  maximum/minimum. NaN is rejected. Mount and scan angle determine cardinal
  orientation or custom quaternion (body FRD, wxyz). Angular scan increments
  describe this cell's FOV. The message uses laser type and configured device
  ID. Variance is white range-noise sigma squared, converted to cm²; values above
  254 cm² become MAVLink unknown (255). Pinned PX4 treats 255 as 0.0255 m², an
  interface limitation. Invalid returns report zero effective PX4 signal quality.
* Optical flow: select an ``optical_flow`` sensor with its boresight along body
  FRD +Z (down), within 1e-6 per direction component. Other camera directions
  remain supported on the simulation bus but are rejected by this downward-flow
  interface. The capture quaternion rotates observable image angular flow
  ``(0, imageY, -imageX)`` and integrated sensor FRD gyro into body axes. Body
  X/Y flow is sent in HIL_OPTICAL_FLOW. A native FLU pitch +pi/2 mount maps image
  X/Y directly to body flow X/Y; roll about the boresight changes that mapping.
  PX4 ``SENS_FLOW_ROT`` must be 0 because mounting is already applied here. The
  pinned default is 0; this adapter does not change vehicle parameters.
  Integration duration is the actual capture interval in uint32 microseconds,
  quality remains 0..255 and absent gyro becomes three NaNs. Quality zero keeps
  its real interval and available gyro, unlike Classic's zeroed interval/gyro.
  No range is invented or associated with a differently timed scan: distance
  is -1 (unknown), with the selected distance channel available separately.
  Temperature and sensor ID are zero placeholders in this wire message; PX4's
  pinned receiver ignores both. This is not a thermometer or a redundant-flow
  receiver implementation.

HIL_SENSOR uses the actual flight boundary timestamp. HIL_GPS retains the source
sample timestamp; DISTANCE_SENSOR retains source time quantized to milliseconds.
HIL_OPTICAL_FLOW retains the capture boundary and exact integration duration.
The pinned receiver stamps these latter uORB measurements with current simulator
hrt, so asynchronous GPU capture age is visible in router status but cannot be
expressed as its uORB timestamp_sample through this interface. Managed extra
messages follow the clock packet. HIL_STATE_QUATERNION remains physical truth.

Real GPS can be configured in the exported project.json parameters.real_gps
object with the same typed fields used by F4; relative almanac paths resolve
beside that export. For example {"bEnabled":true,"quality":"Denied"} exercises
receiver loss. The existing receiver source and algorithms are preserved.

Verification and remaining scope
--------------------------------

PX4 routing automation covers all six bus outputs, rotated mounting, two vehicles
sharing IDs, reset/disable/re-enable/removal, callback removal, stale/future data,
receiver no-fix, receiver conversion limits, atomic profiles, real F4 callbacks,
1000 Hz sampling through 250 Hz exchange, pause and runtime 30 Hz rate changes.
The independent native socket test decodes actual packets, all 32 freshness-mask
combinations, SI conversions, range sentinels and unchanged physical truth.

The live smoke test uses --route-managed and optional --route-real-gps-denied.
It captures both directions of the real PX4 connection, validates packet CRCs,
compares every fresh selected payload against opt-in native bus traces, checks
cleared freshness between updates and verifies 4 ms flight/actuator exchange.
-XoviumPx4RoutingTrace enables those verbose input traces; it is off normally.
Validation results and installation checkpoint are recorded separately.

The optical-flow extension uses the native image estimator described in
OpticalFlow.rst. Its route has mounting, timing, validity, lifecycle and packet
tests; live receiver and rollout results are tracked separately. A LiDAR cell
is a rangefinder input, not a full PX4 obstacle
map. Multiple redundant flight receivers, raw DVL, camera transport to PX4,
armed flight coverage and the remaining full-ecosystem gates remain separate.

Local validation checkpoint (2026-10-30)
----------------------------------------

UE 5.6.1 builds passed in isolated and installed workspaces. Each workspace
passed 183 automation tests headlessly and with GPU rendering, without failures
or test warnings. Thirty Python checks, syntax checks, source inventory hashes,
the native packet test and installer build passed. Thirteen isolated and nine
installed live PX4 scenarios passed across Cessna/rover and 250/500/1000 Hz:
CPU/GPU range, camera coexistence, Real GPS denial, 30 Hz IMU and disabled routing.
Selected inputs were compared with CRC-verified wire packets; seven PX4 uORB
topics were inspected. These remain disarmed tests. Artifact ownership, repeat
installation and preservation are recorded in px4-routing-rollout-validation.json
under the local .build/sensor-validation evidence directory.

Optical-flow rollout (2026-10-30)
--------------------------------

The seventh selected input is installed. Both isolated and installed UE builds
pass 195 headless and 195 GPU tests. The native packet test verifies flow capture
time, integration duration, radians, unavailable gyro, quality-zero data and
atomic rejection. Eight disarmed Cessna/rover scenarios pass with 20/30 Hz output,
250/1000 Hz physics and gyro present/absent. Actual wire packets are CRC checked
and compared with native measurements; eight PX4 receiver topics are inspected.
Textured-motion automation checks useful image flow separately from the plain
ground used in the live transport tests. Broader armed-motion and ecosystem
validation remain open; see optical-flow-routing-rollout-validation.json.
