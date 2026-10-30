CPU LiDAR / ray sensor
======================

This extends the existing ULidarSensorComponent, ``lidar`` kind,
BP_RaySensor, DA_GenericRay and typed LiDAR bus. It does not replace the
manager, scheduler or PX4 bridge. Runtime dependencies remain Unreal Core,
Engine and Chaos; neither Gazebo nor a rendering module is linked.

Reference: gz-sensors 10.1.1 CpuLidarSensor, gz-sim 10.5.0 Physics RaycastData,
gz-physics 9.5.1 DART with Bullet collision detection, SDFormat 16.1.0 / SDF
1.12. Exact commits and licenses are in gazebo-source-lock.json and
ThirdParty/NOTICE. The target engine is Unreal 5.6.1, CL 44394996.
CpuLidarSensor is a concrete externally supplied ray-result consumer. The
pinned gz-sim tree does not wire it into a native CPU LiDAR system. Our
reference driver explicitly connects actual Physics raycasts to that sensor.
GPU LiDAR is a separate implementation and is not represented by these rays.

Configuration and data contract
-------------------------------

Existing horizontal/vertical samples, angle bounds, MinRangeM, MaxRangeM,
mounts, rate, seed and scalar noise/bias fields remain public. New ``Lidar``
options provide FrameId, bPublishPointCloud, bIgnoreOwner, bTraceComplex and
CollisionChannel. Defaults preserve complex ECC_Visibility queries and owner
exclusion. Configurations permit 1–16,384 rays per scan, at most 500,000 rays
per simulation second, and rates no faster than the active physics provider.
These are resource limits, not a guarantee of real-time execution.

Angles are right-handed model FLU radians; positive horizontal angles point
left and positive vertical angles point up. Angles are inclusive endpoints,
with step (maximum-minimum)/(samples-1). A single sample uses the minimum
angle and zero step. This corrects the previous midpoint behavior. Source CPU
LiDAR uses sample counts directly and ignores scan and range resolution;
there is no interpolation or range quantization in this native path.

All rays start at minimum range and end at maximum range. A fully occluding
object closer than minimum range does not block an object beyond the start
of the ray. Query results contain a hit flag, fraction over this segment and
intensity. No hit or a nonfinite fraction produces positive infinity. A finite
fraction yielding a range below minimum produces negative infinity; above
maximum produces positive infinity. Finite noisy returns clamp to both limits.
A maximum-range finite hit remains distinguishable from a miss via Hits.

Measurements retain RangesM, PointsFrdM, Hits, sample counts, vehicle UUID,
sensor string ID and actual completed-step TimeUs. They add sensor NED pose,
frame ID, angular/range metadata, intensities and an optional organized cloud.
Rows correspond to vertical channels; horizontal index changes fastest.

The packed cloud is little endian, 18 bytes per point: float32 FRD x/y/z at
0/4/8, float32 intensity at 12, uint16 vertical ring at 16. RowStep is
18*HorizontalSamples. There is no alignment padding. Invalid coordinates
preserve IEEE scalar arithmetic, including infinity and zero-times-infinity
NaN, matching the source after FLU-to-FRD conversion. bIsDense is true only
when all ranges are finite. Optional cloud output does not change noise draws.

Unreal FVector values cannot safely contain infinities. PointsFrdM therefore
contains zero for invalid returns, and Hits is false. Use Read Lidar Point or
check Hits before consuming the convenience vector array. Packed-cloud users
must test finiteness themselves. Legacy Blueprint publishers without the new
bHasScanMetadata flag retain the previous finite-range/vector contract. Native
frames always carry metadata and strict range/point/cloud consistency checks.

Noise and collision differences
------------------------------

The ``range`` noise override accepts Gaussian mean/stddev/startup bias and
correlated-bias configuration through the shared noise model. Units are metres.
The legacy NoiseStdDev and fixed Bias remain available; a named override
replaces legacy white noise, while fixed Bias remains additive. One stream is
shared by all valid rays in row-major order; misses do not consume draws.

Like CpuLidarSensor, range noise receives dt=0. Dynamic bias therefore remains
static. Startup bias changes require Reset. Rate, pose, name, output selection
and noise edits preserve random-state continuity. Seed changes take effect on
Reset. Equal histories and IDs/seeds produce equal native results across
vehicles; matching Gazebo's random sequence is not promised.

Gazebo's CPU noise activation condition omits bias_stddev when it is the only
nonzero setting. Native Xovium honors that requested startup deviation; the
comparison test records this deliberate correction. GaussianQuantized and
nonzero precision are rejected, whereas the source warns and ignores an
unsupported noise type. SDF's lidar noise uses a child ``<type>`` element;
using the ordinary noise ``type`` attribute incorrectly selects the schema's
Gaussian default. The source fixture checks this explicitly. Extended bias
fields are consumed by the source Noise DOM but absent from the lidar SDF
schema; they are not advertised as schema-valid lidar fields.

Chaos rays intersect collision geometry; render-only objects and materials
without collision do not contribute. Collision responses and the selected
channel control filtering. The source Physics ray result has no reflectivity;
native physics intensity is zero. Blueprint/custom providers can supply finite
intensity values. This is not a physical optical reflectance model.

A ray starting inside a closed collision has no entering surface. Native
initial-penetration hits are suppressed to match the tested Bullet interior
case. Chaos's closest-blocking-hit behavior can hide a farther object when the
ray starts inside another collision. Mesh sidedness and collision cooking can
also differ between engines; these are physics-backend limits, not guaranteed
triangle-for-triangle equivalence. The comparison fixture uses analytic boxes.

Blueprint and lifecycle use
---------------------------

Use BP_RaySensor directly or create a Blueprint subclass of LidarSensorComponent
in Unreal Editor and compile it. The existing BP_RaySensor inherits the native
pipeline and automatically receives the upgraded behavior; its saved asset and
public class path remain unchanged.

To customize the pipeline, override Event On Sample Sensor and connect:

1. State -> Query Lidar Rays (Target Self). Branch on success.
2. State and returned Results -> Build Lidar Measurement. Branch on success.
3. Store Measurement in a local variable and pass it by reference to Apply
   Lidar Noise. Branch on success.
4. Local Measurement -> Publish Lidar Measurement (Target Self).

Do not call the parent sample event as well; it already publishes one scan.
Generate Lidar Rays exposes minimum/maximum local FRD segments for an alternate
query provider. Supply one result for every segment to Build Lidar Measurement.
Use Read Lidar Point with horizontal/vertical indices to access a finite point
and intensity. Subscribe to the existing On Lidar Measurement delegate on the
world subsystem and route by both VehicleId and SensorId.

Create through Add Sensor with ULidarSensorComponent, BP_RaySensor or a compiled
subclass. Creation attaches and initializes at a completed physics boundary.
Configure/Move/Enable/Reset use the existing manager queue. Disable stops scans;
re-enable starts at the next eligible state. Removal during a measurement
callback immediately cancels further publication, then unregisters and destroys
at the safe boundary. No sensor has its own Tick, and all Blueprint hooks run
on the game thread. Headless operation uses the same collision and data APIs.

F4 exposes counts, angle bounds, ranges, rate, mount, noise, bias and seed, plus
strict JSON for Lidar options and the ``range`` noise channel. Diagnostics show
finite hits, nearest return, frame ID, cloud size and invalid-return state.
All fields and class/definition references round-trip through per-model Saved
profiles. Invalid edits reject atomically. Existing model import recognizes
ray counts, angle/range bounds, noise, bias, frame_id, publish_point_cloud,
ignore_owner, trace_complex and collision_channel; unknown LiDAR fields produce
a diagnostic instead of silently creating a partially configured sensor.
The model-editor submodule and schema are unchanged.

Verification
------------

The actual-source generator is tests/gazebo/cpu_lidar_reference.cpp, built and
executed against pinned Gazebo libraries. Its fixture is
TestData/gazebo-cpu-lidar-reference.json with producer SHA-256. It captures 21
cases: five numeric/scan/pose cases, ten real DART/Bullet worlds and six noise
cases with 10,000 draws each. Transport supplies actual LaserScan and
PointCloudPacked metadata and bytes. Nonfinite JSON numbers use explicit
``inf``, ``-inf`` and ``nan`` strings.

Xovium.Sensors.CpuLidarGazeboReference compares ray segments, ranges, intensity,
scan metadata, packed FRD points and rings. Ten equivalent Chaos scenes cover
walls, boxes, occlusion, moved/rotated mounts, interior rays, minimum-range
obstructions, misses, a multi-channel grid and far returns. Numeric tolerance
is 1e-12 metres, packed float tolerance 1e-6 and cross-engine box intersection
tolerance 5e-3 metres. A separate analytic slab-intersection check requires
native results within 2e-5 metres. The actual capture has 18 source ray results
more than 2e-5 metres from analytic boxes: maximum native analytic error is
4.66e-7 metres, source analytic error is 4.471e-3 metres. Per-ray differences
are retained in the comparison evidence; neither miss masks nor geometry are
altered to hide physics-backend error. Noise tests compare mean/variance, signed startup bias,
source omissions, clamp effects, zero-dt behavior, seed reset, continuity and
invalid-input rejection before random draws.

Additional tests cover Blueprint assets, full profiles/imports, actual F4
parsing, lifecycle/removal, owner/channel filters, rates and four vehicles with
12 LiDARs at 250/100/30 Hz. Saved/SensorBenchmarks/cpu-lidar-*.json contains
comparison, distribution and CPU collision/publication timing evidence.
Overall SDF import, typed recording and managed PX4 routing remain part of the
larger ongoing port. These simulation measurements do not replace the existing
PX4 flight-sensor exchange until that routing work is validated.
