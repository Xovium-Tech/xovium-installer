GPU LiDAR source comparison and native projection
=================================================

Status: in development with a functional native GPU LiDAR runtime. It has
bounded scene capture/readback, typed scans/clouds, Blueprint/definition assets,
F4 controls and profiles. Actual Ogre2 comparison covers rigid rendered geometry,
clipping, masks, reflectivity and range noise. Particle scattering and preserving
arbitrary material vertex deformation remain open; diagnostics expose those
limitations. The CPU ray sensor remains available as a separate sensor.

Reference versions are gz-sensors 10.1.1, gz-rendering 10.0.2 (Ogre2), and
SDFormat 16.1.0 / SDF 1.12, pinned in gazebo-source-lock.json. The native build
targets Unreal 5.6.1, CL 44394996. Apache-2.0 attribution and changes are in
ThirdParty/NOTICE and the adapted implementation's header.

Actual-source fixture
---------------------

tests/gazebo/gpu_lidar_reference.cpp runs the installed, pinned
GpuLidarSensor and Ogre2 renderer. It subscribes to actual LaserScan and
PointCloudPacked transport and captures the pre-noise GPU callback. It also
downloads the renderer's real RGBA32 lookup texture through Ogre's public
texture API and records allocated first-pass dimensions and sampler modes.
The fixture is not generated from a second implementation of the formulas.

generate_gpu_lidar_reference.py records 41 working scenes and two isolated
source process failures in TestData/gazebo-gpu-lidar-reference.json. Each
working scene contains three aligned scan/cloud/raw frames and the authored
geometry, visibility, reflectivity and capture pose. Scenarios include empty
scenes, occlusion, mounted and moving sensors, target movement, interior views,
near/far clipping, full-sphere scans, face seams, single rows/columns, zero
angular spans, dense scans, noise, reflectivity and runtime visibility changes.
Noise cases additionally accumulate 128 frames / 19,840 rays each. Nonfinite
numbers use explicit JSON strings. Producer and executable hashes are saved.

The two resolution-above-one cases use separate processes with core dumps
disabled. Only a SIGABRT accompanied by an allocation/protobuf failure is
accepted as an observed upstream failure; unrelated runner errors fail fixture
generation. Ogre resources are released before renderer teardown.

Projection and rendering contract
---------------------------------

FSensorGpuLidarLookup reuses the native forward/right/back/left/up/down face
axes. It caches row-major nearest texel indices, normalized FRD raster rays,
axial-to-radial multipliers and the required faces. Configuration validates
bounded angular grids and commits only after the complete lookup succeeds.
Changing mounts, rates or noise does not require rebuilding angular lookups.
Explicit face size is zero for the source automatic choice, or a power of two
from 128 to 1024. The default chooses the next power of two based on samples
within a 90-degree view, clamped to 128–1024.

Ogre's lookup angles span inclusive endpoints, except that a zero angular span
uses 1e-4 radians internally. A single sample uses the minimum angle. A single
vertical row makes the renderer's maximum angle equal its minimum; the scan's
SDF metadata still retains the authored upper bound. Source single-axis step
metadata may contain infinity or NaN. Native measurement metadata must remain
safe and explicit instead of copying undefined arithmetic.

The actual second-pass material uses nearest filtering and WRAP addressing.
Thus a lookup coordinate equal to one wraps to texel zero of the same face.
The native helper preserves this observable edge behavior. It uses the same
float UV conversion and face tie ordering as the source. The intended cloud
angle and the selected raster ray differ by up to the cubemap pixel spacing.
Metric depth must be multiplied by the raster ray's axial-to-radial factor,
not by the nominal scan angle's factor.

The helper samples supplied metric camera-axis depths; it performs no scene
intersection. The renderer must supply positive infinity for background and
must apply geometry clipping before readback. Raw ranges below minimum become
negative infinity; ranges above maximum become positive infinity. Raw NaN
survives until the post-noise Clamp, which maps NaN to maximum range, clamps
finite values and preserves both infinities. Invalid reflectivity, dimensions,
range bounds and aliased output arrays are rejected transactionally.

The source combines a cube near plane of minimum/sqrt(3) with a per-vertex
spherical clip distance. That vertex distance is interpolated across triangles;
it is not a per-fragment exact spherical cut. A large surface can therefore
produce negative-infinity returns inside the nominal minimum sphere, while a
nearer surface entirely behind the cube plane disappears and reveals a farther
object. The reference includes both cases. The native rendered comparison includes this behavior, using the same
source triangles and a vertex-interpolated radial clip distance.

Reflectivity is authored laser_retro, independent of ordinary RGB lighting.
The source clamps it to [0,2000], writes value/2000 to R16_UNORM, and multiplies
the sampled code by 2000. EncodeGpuLidarRetro implements that conversion.
Hardware midpoint rounding can differ by one 16-bit code; it is not a physical
BRDF or an inverse-square intensity model. Visibility masks apply to rendered
objects; CPU collision responses do not define GPU visibility.

Source defects and noise semantics
---------------------------------

GpuLidarSensor passes ray counts to the renderer but does not pass horizontal
or vertical SDF scan resolution. Lidar::RangeCount independently multiplies
counts by resolution. In the captured source, resolution 0.5 produces smaller
scan metadata with unfilled NaN tails in a ray-sized array, while the cloud
retains the renderer's full dimensions. Resolution 2 corrupts memory and
aborts. Xovium must validate consistent dimensions and explicitly translate
supported resampling settings; reproducing memory corruption is not a goal.

GPU range noise applies to every raw ray, including infinities and NaNs, and
therefore consumes noise draws for misses. CPU LiDAR skips invalid returns.
Both source paths supply dt=0, so correlated bias does not advance. The source
ignores bias_stddev when it is the only nonzero noise setting, and warns and
ignores GaussianQuantized. Lidar SDF noise uses a child ``<type>`` element;
extended bias fields accepted by the source DOM are not all in the authoritative
lidar schema. The common native noise model can preserve per-sensor streams;
the GPU component preserves GPU draw ordering and the activation test above.

The observed Gaussian range delta mean/variance are approximately
0.0306262 m and 0.0100864 m² for requested 0.03 m / 0.1 m. Strong clamped noise
produces 3,998 minimum and 2,612 maximum returns in 19,840 samples. Clamp counts
compare float endpoints because the renderer stores float ranges.

The source also has particle-depth scattering: a particle mask, scatter
probability and positive Gaussian displacement can replace an otherwise farther
return. This is an identified remaining GPU feature; the 41-scene fixture does
not claim to validate it. Source material switching attempts to preserve vertex
deformation through compatible solid shader variants. Native deformation and
particle behavior need explicit implementation or documented approximations.

Validation boundaries
---------------------

GpuLidarProjectionGazeboReference compares native lookup values and texel/face
choices against all actual source lookup textures. GpuLidarDepthGazeboReference
feeds independent analytic box raster depths through native conversion and
compares against real Ogre frames. That oracle excludes the partial near_tilt
vertex-clipping case; GpuLidarGazeboRendered tests it on actual native triangles.

The analytic finite range tolerance is max(20 micrometres,
2*FLT_EPSILON*range²/(minimum/sqrt(3))). Native rendering uses a 0.2 mm raster
budget plus a conservative float depth propagation allowance:
max(0.0002 m, 8*FLT_EPSILON*range²/(minimum/sqrt(3))). The latter includes vertex
transforms, raster depth and UE metric-depth reconstruction. This is a comparison
acceptance budget, not a correction applied to sensor output or a claimed bound
for all world coordinates. The measured maximum over the 96 native reference
frames / 57,813 rays is 0.00027179718017578125 m. Invalid classifications must
match exactly. Reflectivity tolerance is one R16_UNORM code (2000/65535) plus
0.0001 for float decode. These results do not establish cross-renderer equality
for arbitrary meshes, distant world origins or graphics hardware.

GpuLidarGazeboNoiseStatistics compares six source scenarios and 128 frames per
scenario with native output. Tests cover Gaussian mean/variance, signed startup
bias, inactive bias_stddev-only settings, zero-dt correlated bias, invalid rays
and minimum/maximum clamp frequencies. Native deterministic streams reproduce
within UE; they do not reproduce Gazebo's different RNG sample-for-sample.

Native component and Blueprint connections
------------------------------------------

Choose gpu_lidar in F4, AddGenericSensor(GpuLidar), or AddFromDefinition with
DA_GenericGpuLidar. BP_GpuLidar derives from UGpuLidarSensorComponent. Leave
OnSampleSensor inherited for native rendered capture. All lifecycle operations
use the existing manager and shared physics scheduler; there is no sensor Tick.
The existing CPU BP_RaySensor is unchanged.

The GPU settings JSON accepts faceSize (0,128,256,512,1024) and visibilityMask
(unsigned 32-bit). Shared LiDAR settings accept frameId, bPublishPointCloud and
bIgnoreOwner. CPU collisionChannel/bTraceComplex do not affect GPU returns.
Scan counts, inclusive FLU angles, range limits, mount, rate, noise, bias and seed
use the existing controls. Maximum rate is 60 Hz; scans have at most 16,384 rays
and 500,000 rays/s. Null RHI/headless publishes no fabricated scan and reports
that a rendered/offscreen GPU session is required.

Add LidarSurfaceComponent to an object, set a stable SourceId (or let it generate
one), LaserRetro and VisibilityMask, and optionally select primitive names/tags.
For Blueprint runtime changes, call ConfigureSurface with the component's
complete configuration. Native callers may use SensorWorldSubsystem.SetLidarSurface
and RemoveLidarSurface. Changes take effect at a shared physics boundary. Missing
selectors, duplicate ownership, invalid masks and nonfinite values reject the
whole edit. Unannotated surfaces use zero retro and all visibility bits. Disabled
annotations restore these defaults; disable an object's renderer to hide it.

Subscribe to SensorWorldSubsystem.OnLidarMeasurement. Filter VehicleId and
SensorId together. Branch on bGpuRendered to distinguish GPU and CPU scans.
TimeUs is the capture-request physics boundary; DeliveryTimeUs is the boundary
at publication. RangesM/Intensities/Hits are organized by vertical row then
horizontal column. ReadLidarPoint returns safe local FRD points only for valid
hits. Packed PointCloudData retains the shared 18-byte XYZ/intensity/ring layout.
Invalid ranges remain infinities; their packed IEEE coordinates can contain NaN.
F4 displays units, capture/delivery times, skipped captures and diagnostics.

A custom Blueprint provider can connect OnSampleSensor.State to
BuildGpuLidarMeasurement.CaptureState, supply equally sized radial-metre
RawRanges and decoded Intensities, then connect a successful Measurement to
PublishLidarMeasurement. bApplyNoise controls the native range noise step.
Leave the inherited callback for normal GPU capture; do not call the inherited
CPU QueryLidarRays node to pretend a physics scan is a rendered scan. Lifecycle
example: AddFromDefinition -> configure mount/rate -> receive typed scan ->
EnableSensor(false) -> EnableSensor(true) -> RemoveSensor. Seed changes preserve
random state until ResetSensor. Invalid edits do not partially apply.

One in-flight scan bounds resources. Each needed cube face uses an RGBA32F
readback: RGB carries encoded retro/surface presence, alpha is metric axial
centimetres converted to metres before radial lookup. Production sampling never
waits for GPU idle. Late readback skips captures with an explicit counter.
Configuration/disable/reset/removal cancel pending delivery. Rate/noise edits
reuse existing face targets; angular coverage or face-size changes rebuild only
affected views. Shared profile save/load stores class/definition references and
all configuration, rejecting duplicate JSON keys before converter overwrites.

Rendering boundaries and remaining work
---------------------------------------

The LiDAR pass temporarily substitutes unlit retro materials while enqueueing
its own views, then restores each original material slot. It does not change
ordinary RGB lighting, viewport view mode, or CPU collision responses. Rigid,
instanced and engine vertex-factory geometry use the native rendering path;
source comparisons currently establish rigid procedural boxes only. Original
material World Position Offset is not preserved: the capture reports an
undisplaced-mesh approximation in both measurement and status diagnostics.
Particle components are excluded with a diagnostic until the source particle
depth/scattering model is implemented. Neither is silently advertised as exact
Gazebo behavior. Source-comparison coverage for other deformation types remains
required.

The multi-vehicle benchmark records native capture/readback, typed cloud bytes,
latency, skipped frames and wall time. Its test-only GPU waits make output
repeatable; it excludes vehicle physics/PX4 and is not a real-time guarantee.
Live PX4 smoke checks are separate. Managed sensor measurements remain simulation
only; the existing flight-sensor stream and actuator exchange continue unchanged.
SDF import, typed recording, selected PX4 routing and the remaining ecosystem
phases are still required by the full plan.

Measured native benchmark
--------------------------

On the RTX 4060 Laptop GPU, four vehicle managers with two panoramic 20 Hz
LiDARs each produced 152 scans / 834,480 cloud bytes during one simulated
second, with eight final captures still in flight. Each scan has 305 rays and
128-pixel faces. Maximum delivery latency was 52,000 us with no skipped scans;
wall time was 0.769171 s. This includes the test-only synchronization described
above and excludes vehicle physics/PX4. The complete isolated rendered sensor
suite passed 123 tests with zero test failures or warnings. Installer and live
vehicle evidence is recorded separately for the rollout.
