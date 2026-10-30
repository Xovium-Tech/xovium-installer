Thermal camera: native capture and source comparison
===================================================

Reference: gz-sensors 10.1.1, gz-rendering 10.0.2 Ogre2, gz-sim 10.5.0,
UE target 5.6.1. Source pins are in gazebo-source-lock.json. The standalone
reference executable uses the actual source sensor and renderer, with 52 cases
and 156 frames across L16/L8. TestData/gazebo-thermal-reference.json records
pixels, effective resolution, calibration, timestamps and authored scene values.
TestData/thermal-signature.png is a generated red-channel UV heat ramp.

Verified source behavior
------------------------

* Each output code represents code * resolution kelvin. L16 is the default.
  L8 with a resolution below 1 K falls back to 3 K at sensor creation. Later
  renderer resolution changes work and do not use that creation-time fallback.
* Heat sources may supply a uniform temperature or a texture's red channel
  mapped into authored min/max temperatures. Heat values first pass through an
  RGBA8 normalized buffer, even with L16 output. Thus a requested 315.25 K at
  0.01 K/code produces code 31611, corresponding to approximately 316.11 K.
  A fine output resolution does not remove this intermediate quantization.
* Unassigned surfaces use unlit diffuse color to vary ambient temperature.
  With grayscale g = .299r + .587g + .114b, temperature is
  ambient - ambientRange/2 + grayscale * ambientRange. Source comments say
  darker is warmer, but the executable does the reverse. The empty black
  background is ambient - ambientRange/2, not the midpoint.
* Camera Gaussian noise (tested standard deviation .007 and mean .2) has no
  effect on the captured pixels in either format. The thermal renderer uses
  its own compositor; attached ordinary camera noise passes do not affect it.
* Uniform heat-source temperature edits work. Sensor min/max limits and linear
  resolution edits work. Ambient temperature/range and heat-signature range
  edits after the first frame leave stale source uniforms/materials: zero
  pixels change in the captured edit cases.
* ThermalSensor system-plugin resolution/min/max fields and Thermal object's
  temperature/heat-signature fields are separate from ordinary camera SDF.
  World atmosphere supplies ambient temperature; Sensors.cc approximates the
  range using atmosphere gradient and view height. The source uses integer
  width/height division in that calculation. These are artistic temperature
  images, not a radiometric emissivity/heat-transfer simulation.

Native implementation
---------------------

UThermalSensorComponent uses the existing manager, scheduler and typed bus.
Uniform temperatures use shared primitive-label captures and immutable world
property snapshots. UV0 heat textures use a separate unlit HDR pass that packs
the linear red sample into three integer bytes, read through RGBA16f without
exposure or display gamma. Integer masks replace floating fmod/floor packing,
which rendered black in the tested UE 5.6 Vulkan material compiler. An optional
BaseColor pass supplies the source's unlit ambient-color approximation. Lighting
never determines an authored heat-source temperature. Materials are restored
before returning to the game loop; a rendered regression compares ordinary scene
color before/after thermal work byte for byte.

The default Mono16 payload is little-endian kelvin codes. Mono8 is selectable in
Camera.ColorFormat. Camera configuration supplies resolution, FOV, calibration,
mount and far clipping. Thermal noise and constant bias are in kelvin; seed edits
preserve random continuity until Reset. Set bGazeboHeatQuantization=false to
avoid the source's RGBA8 heat bottleneck. Ordinary camera noise is rejected;
it has no effect in the measured Gazebo thermal implementation.

Each sensor has one pending asynchronous frame. Capture-time surface properties,
pose and time travel with the GPU readback. Delayed captures are counted and
skipped instead of accumulating. Runtime changes discard stale pending work;
image-size changes rebuild the targets. Null RHI reports capture unavailable;
offscreen GPU sessions work. Core headless configuration and numeric APIs remain
available. Thermal output is simulation-only, with no PX4 flight input.

Numeric codec comparison
------------------------

The native helper uses explicit float arithmetic and nearest-even UNORM rounding.
The scalar reference tests isolate 84 captured frames. Two recorded conditions
have a one-code difference from the source GPU: L8 ambient (.2,.4,.6) diffuse
color produces 98 in Ogre versus 99 in the CPU codec, and L16 background at
0.02 K/code produces 14707 versus 14708 at the half-code boundary. Other checked
scalar values agree exactly. These are explicit test expectations, not a blanket
tolerance or a claim of byte-identical GPU conversion. The exact driver/shader
cause of the L8 difference remains unresolved; rendered native comparison must
report it. One code corresponds to the effective resolution, including 3 K for
coarse default L8. High-precision native mode avoids the separate RGBA8 heat
source bottleneck but still quantizes to the configured output resolution.

Surface property authoring
-------------------------

Add ThermalSurfaceComponent to an actor and set Configuration.TemperatureK in
kelvin. ComponentSelectors selects primitive names or component tags; an empty
list selects all of that actor's primitives. SourceId may be authored as a stable
string or left empty to generate a UUID. No Tick is added. ConfigureSurface
validates the entire edit, queues it and retains the previous configuration on
failure. ApplySurface reapplies editor-authored settings. GetSourceId returns the
active identity, which cannot change while registered.

The same headless API is SensorWorldSubsystem.SetThermalSurface(Actor, Config),
RemoveThermalSurface(SourceId, ExpectedActor) and EnumerateThermalSurfaces(). Edits
become visible at the next strictly newer shared physics boundary. Every vehicle
sampling the same boundary sees the same property snapshot. Captured copies retain
their previous values. Unregistering the component or destroying its actor removes
the property. One primitive belongs to one thermal source, including disabled
sources; remove the old source before transferring ownership.

HeatSignature stores a texture asset reference with UV0 red-channel min/max kelvin
configuration. Core validates the configuration without loading renderer resources.
The capture component requires a loaded Texture2D with sRGB disabled and reports
a visible diagnostic if its reference, resource or shaders are unavailable. Thermal properties are independent of segmentation labels and do not
modify ordinary visual materials. Tests cover invalid edits, selectors, identity
conflicts, disable/re-enable, texture references, removal, teardown and multi-vehicle
boundary consistency.

Rendered comparison and limits
------------------------------

ThermalGazeboRendered rebuilds the 52 actual Gazebo scenarios in Unreal and checks
all 156 frames pixel by pixel. The fixture includes the actual gz-common 7.4.0
unit-box vertices, normals, UV0 and triangles; an engine-specific cube UV layout
would invalidate the heat-signature comparison. 137 frames match byte for byte.
The other 19 are checked against these explicit differences:

* Ambient (.2,.4,.6) color conversion differs by at most one output code in L8
  and L16. L16 background at an edited 0.02 K/code also differs by one code.
* Ambient/range edits immediately affect native background pixels. Gazebo's
  captured source frames retain stale settings. Native expectations use the
  newly authored kelvin values, with one output code for float rounding.
* Heat-signature range edits immediately affect native UV temperatures. The
  source retains stale min/max values. A 50 K shift is checked within one R8
  heat quantization bin plus one output code; that is an uncertainty in the
  already-quantized source reference, not an unrestricted image tolerance.
* Unassigned translucent primitives are opaque occluders for thermal capture,
  with the engine default opaque material supplying ambient variation. Their
  original diffuse color cannot be obtained from the deferred BaseColor buffer.
  Differences are bounded by the configured ambient range, not a physical
  temperature-error claim. Author a ThermalSurfaceComponent for known object
  temperature, or use AmbientRangeK=0 to eliminate this approximation. Tagged
  translucent heat objects match the source fixture exactly.
* AmbientRangeK > 0 requires deferred rendering for BaseColor capture. Forward
  rendering reports a diagnostic; AmbientRangeK=0 works without that pass.
* The source depth-clamps geometry before the configured near plane. Native
  thermal capture uses a 0.1 mm positive projection plane and retains the same
  near-case heat image. Geometry at or behind that tiny plane remains clipped;
  this is not a general emulation of Ogre rasterizer depth clamping.
* Native configuration rejects negative absolute temperatures. The source's
  negative-temperature scenario is compared using its equivalent clamped 0 K
  native input; invalid negative property edits are tested separately.

The raw transport test sends all 256 byte values through all three HDR channels,
rejects wrong GPU formats/extents and checks normal scene-color preservation.
Lifecycle tests cover capture-time geometry/properties, callback removal,
resize/rate changes, disable/re-enable, invalid texture recovery, profile and
Blueprint class round trips. ThermalMultiVehicleGpu measures four cameras on
two vehicles, both single-pass uniform and three-pass UV/ambient operation.
The benchmark includes explicit GPU waits in the test harness; runtime readback
remains asynchronous. See implementation-status.json for current evidence and
rollout status. Full Gazebo coverage, SDF import and recording remain in progress.
