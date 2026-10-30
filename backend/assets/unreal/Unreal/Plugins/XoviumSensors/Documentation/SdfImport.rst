SDF sensor import
=================

The native importer reads a standalone ``<sensor>`` or supported system ``<plugin>``
element using SDF 1.12 and behavior observed in SDFormat 16.1.0, Gazebo Sensors
10.1.1 and Gazebo Sim 10.5.0. All 24 existing native sensor kinds have import paths,
including the separately classified PX4/Gazebo Classic optical-flow extension.
It reuses the existing sensor manager, classes, scheduler, environment and bus.
It does not load Gazebo, execute plugin libraries, or import model/world physics.
Full ecosystem compatibility remains in development.

Using the importer
------------------

In F4, enter the absolute path of a sensor definition in **SDF file path**,
set the optional mount context, then select **Import SDF sensors**. Diagnostics
include the XML path and line. A successful import is applied at the next fresh
physics boundary. Use **Save model profile** to persist it. Import does not edit
``.xovmodel`` files. Existing PX4 flight sensors continue to use their transport.

Shipped examples are ``TestData/sdf-imu-example.sdf``,
``TestData/sdf-camera-example.sdf`` and ``TestData/sdf-dvl-example.sdf``.
They use 250, 30 and 30 Hz respectively. Camera capture requires rendering;
lightweight sensors work headlessly through the same API.

Blueprint and C++ entry points:

* ``Sensor Sdf Library / Parse Sensor``: XML text + import options -> complete
  configuration + diagnostics + success. Failure leaves configuration unchanged.
* ``Parse Sensor File``: the same operation from a local file.
* ``Parse Definitions``: XML text -> an array of complete configurations. Use this
  for a logical-audio plugin containing multiple sources and microphones. The
  single-sensor parser rejects a batch instead of discarding components.
* ``Sensor Manager / Import Sdf Sensors``: array of standalone XML definitions +
  options + Replace Existing -> IDs + diagnostics + success. Every definition,
  ID, class and prepared resource must validate before any change is queued.
* ``Import Sdf Definitions File``: append every component from one file and return
  all IDs. The F4 panel uses this API and displays the component count.
* ``Import Sdf File``: compatibility API; appends all components but returns only
  the first ID. Prefer the array API for new Blueprint graphs.

For a custom Blueprint class, connect ``Parse Sensor`` success to the existing
``Add Sensor`` node, passing its configuration and your compiled class. The
class must support that configuration's kind. The manager convenience imports
instantiate the corresponding native class. All ordinary lifecycle, sampling,
configuration, removal and typed subscription nodes remain available.

The manager's provider rate always overrides the caller's import physics rate.
A zero or absent SDF rate means every physics step; a positive rate must fit the
provider and sensor resource limits. There is no silent rate clamp. In particular,
a camera without a rate will fail at a 250 Hz provider because cameras support
at most 60 Hz. Specify an explicit camera rate. Existing fixed-step timestamp
and non-divisor scheduling semantics apply.

Optical-flow cameras are a separate bounded capture path, supporting up to
250 Hz. ``TestData/sdf-optical-flow-example.sdf`` imports the recognized Classic
camera plugin at 100 Hz capture and 20 Hz output. See ``OpticalFlow.rst`` for
source-specific image constraints, plugin fields, ideal gyro semantics and
compatibility differences. Unknown sensor plugins are rejected, not executed.

Frames, identity and activation
-------------------------------

The sensor name remains its string ID, prefixed only when ``IdPrefix`` is given.
The bus also includes the vehicle UUID. Duplicate IDs within a vehicle or batch
are rejected; identical model IDs on different vehicles are allowed.

Mount inputs use FLU metres and fixed-axis RPY radians. ``ParentMount`` is the
parent-to-vehicle transform. ``RelativeFrames`` contains explicit frame-to-parent
transforms, not world transforms. The importer composes the parent, named frame
and sensor pose. Missing frames and nonrigid mounts are rejected. Euler poses
support ``degrees``; ``quat_xyzw`` accepts finite nonzero quaternions, normalizes
nonunit values with a warning, and rejects ``degrees=true``. Quaternion-to-RPY
conversion preserves the coupled roll/yaw orientation at exactly or near
positive/negative 90-degree pitch, including composed parent mounts.

Force-torque import requires ``bParentIsJoint=true`` and a native constraint
binding (an empty constraint name selects the vehicle's sole constraint). Its
pose remains joint-relative. Other sensor kinds require a rigid link parent.
Importing this context does not create a joint.

``bEnabled`` controls native activation. SDF ``always_on`` is retained as metadata:
the pinned Gazebo sensor base does not implement that field as an activation
switch. Source topic/frame/visualization/metrics metadata survives profile saves.
Gazebo transport topics are not constructed; topic and requested metrics or GUI
visualization generate explicit warnings. Native subscriptions route by vehicle
and sensor ID.

Supported translations
----------------------

* IMU: per-axis acceleration/gyro noise, orientation enable, NED/ENU/NWU, and
  CUSTOM with world parent. With no explicit reference, startup orientation is
  used as in gz-sim. CUSTOM world is interpreted as the standard Gazebo ENU world.
* NavSat (including gps alias): position/velocity horizontal/vertical noise,
  WGS84 geographic conversion and mounting. The optional Real GPS receiver is
  disabled for imported native NavSat definitions; the existing Real GPS
  integration and its configuration remain available independently.
* Magnetometer, altimeter, air pressure and airspeed: source noise channels and
  existing environment/physics models. Atmospheric altitude is world-up.
* Force-torque: joint-relative pose, parent/child/sensor frame, direction and
  force/torque axis noise. Contact: native collision name/tag and topic metadata.
* RGB, depth, RGBD, segmentation, bounding-box, thermal and wide-angle cameras:
  resolution, encoding, FOV, clips, triggers, supported image noise, calibration,
  optical frame, visibility masks, RGBD depth clips, segmentation/box modes and wide-angle lens.
  Nondefault masks include warnings for Ogre2 pass/reserved-bit differences;
  native filtering applies consistently to every image plane. See CameraVisibility.rst.
  Brown coefficients and center import with an explicit warning: ordinary RGB
  cameras apply the pinned Ogre pass; other families retain calibration metadata
  without image application. Ogre2 does not support that pass. See CameraDistortion.rst.
* CPU and GPU LiDAR: sample counts, angular limits, ranges and Gaussian noise.
  GPU visibility masks are supported. Scan interpolation is not yet supported.
* Logical camera: near/far planes, aspect ratio and FOV.
* Custom ``gz:type="dvl"``: beam arrangement, degrees, device type, ranges,
  resolution, tracking, noise, reference rotation, water columns/bounds/bins.
  Water columns bind the separately registered native ``water_velocity`` dataset.

Unknown properties and unsupported sensor kinds are errors. Full model/world XML
and legacy sonar/RFID/wireless/multicamera definitions remain unsupported. Native
system-plugin forms and their required context are described below.
Automatic camera file saving and nonunit LiDAR scan resolution are
also rejected. Authored anti-aliasing counts are retained with a warning because
Unreal uses a different render pipeline.

Source details and deviations
-----------------------------

Noise means on sensor-local Y/Z axes change sign when FLU measurements become
FRD. Standard deviations and symmetric randomly signed startup bias retain their
source distribution. NavSat already applies noise in geographic/ENU coordinates
inside its native component; its vertical mean must not be inverted a second time.
Gazebo applies horizontal NavSat position noise directly to degrees, despite the
schema's metre description. An explicit warning identifies this source behavior.

Pinned Gazebo ignores air-pressure ``reference_altitude`` during load, camera
inner ``pose`` during capture, LiDAR range ``resolution`` for quantization, and
DVL reference translation. These are diagnosed; outer sensor pose is effective.
Use the native barometer reference option explicitly to enable that extension.
The pinned DVL discards its water-noise result; ``bApplyWaterNoise`` stays false.
Thermal defaults to L16 for non-L8/L16 input as in the source. Native Kelvin noise
is a separate extension, not an imported ordinary camera-noise setting.

Input is bounded to 8 Mi-characters, 65,536 elements, 64 levels and 128 attributes
per element. File reads are capped at 32 MiB. Batch imports allow 1–128 definitions
with a combined 8 Mi-character limit and at most 128 resulting components. Numbers must be finite decimal values;
trailing garbage, underflow to zero, duplicates and malformed values are rejected.
This is deliberately stricter than several permissive source-parser cases.

Reference fixture ``gazebo-sdf-sensor-reference.json`` contains 105 actual parser
observations. XML acceptance, typed DOM parsing, native configuration validation
and successful sensor publication are distinct checks. See implementation-status
for the tested scope and outstanding work; source DOM acceptance alone is not a
claim of a working imported sensor.

System-plugin definitions
-------------------------

The importer translates these definitions into existing native components; it
never loads the library named by ``filename``. Plugin names must match the exact
classes below and their canonical ``gz-sim-...-system`` filenames (Linux
``lib...so`` spelling is also accepted). Unknown plugin classes are errors.

Environmental probes use a regular sensor element with ``type="custom"`` and
``gz:type="environmental_sensor/<variable>"``. The suffix supplies the default
scalar field. ``output_format`` supports ``scalar`` and ``vector3``;
``environment_variable`` overrides the scalar field, and
``environment_variable_x/y/z`` select vector fields. Missing vector axes are zero.
``transform_type`` supports GLOBAL, LOCAL, ADD_VELOCITY_GLOBAL and
ADD_VELOCITY_LOCAL. Despite their names, the ADD modes subtract sensor velocity,
matching the actual Gazebo code. Scalar transforms are ignored with a warning,
as in Gazebo. ``frame_id`` is retained. Data vectors use Gazebo LOCAL with zero
heading; geographic dataset position mapping remains independently configured.
For a headed world, explicitly configure native ``VectorHeadingRad`` after import.

``EnvironmentalDatasetId`` in the import options selects an existing world
dataset (default ``environment``). Use the existing environmental dataset API or
F4 environment controls to register it. No CSV/world preload is guessed from a
sensor fragment. Missing data generates runtime diagnostics without fabricated
measurements. Native scheduling respects the imported update rate; the pinned
Gazebo environmental system bypasses that rate. The shipped temperature example
is ``sdf-environmental-example.sdf``.

``gz::sim::systems::LogicalAudioSensorPlugin`` / 
``gz-sim-logicalaudiosensorplugin-system`` supports repeated ``source`` and
``microphone`` elements. Each requires an unsigned 32-bit ``id`` and accepts a
parent-relative ``pose``. Sources require ``attenuation_function=linear``,
``attenuation_shape=sphere``, ``inner_radius``, ``falloff_distance``,
``volume_level``, ``playing`` and whole-second ``play_duration`` (zero is forever).
Microphones accept ``volume_threshold`` (default zero). Levels are normalized,
not sound pressure or waveforms. Source IDs become ``source_<id>`` and microphone
IDs become ``mic_<id>``, preceded by ``IdPrefix``. Duplicate IDs within a role
reject the whole import. A source and microphone may share their numeric ID.
All components initially use the physics rate. Use native play/stop nodes and
ordinary configuration changes at runtime. Out-of-range values are rejected
instead of relying on source clamping. ``sdf-logical-audio-example.sdf`` creates
one source and one microphone and works headlessly.

``gz::sim::systems::TouchPlugin`` / ``gz-sim-touchplugin-system`` requires
``target`` and ``time``. ``enabled`` sets the initial armed state, not component
activation. The managed ID is ``<IdPrefix>touch``. Repeated ``collision`` elements
bind native component names/tags; if omitted, ``ContactCollisions`` in the import
options must list the intended contact-bearing components. Scoped Gazebo names
need corresponding native tags or explicit rebinding. The shared Chaos provider
supplies contacts, so ``create_contact_sensor_for_collision`` is retained as
metadata; this importer does not create model geometry or a Gazebo ECS component.
``namespace`` is metadata; use native arm/reset and typed touch events. Invalid or
negative durations and empty collision selectors are rejected. See
``sdf-touch-example.sdf`` and adapt its ``sensor_body`` binding to the vehicle.

``gz::sim::systems::OpticalTactilePlugin`` /
``gz-sim-opticaltactileplugin-system`` requires two explicit context inputs because
its dependencies belong to the parent model: ``OpticalTactileDepthSensor`` is the
standalone depth-camera XML and ``OpticalTactileSizeM`` is the box collision size.
The depth camera must align with the parent box and sit on its negative X axis.
Its pose, resolution, clips, calibration and rate configure the native capture;
the camera-to-box distance is derived from that pose. The depth source topic,
frame and flags survive as metadata. Triggered depth capture and ordinary camera
noise are explicitly rejected by the current tactile component; its optional
native depth noise remains a separate extension. Arbitrary lateral/rotated
camera placements are rejected. The managed ID is ``<IdPrefix>optical_tactile``.

Optical tactile accepts ``enabled``, ``extended_sensing`` and
``visualization_resolution`` (source default 30). The latter sparsifies the
published normals, not only visualization. A zero stride is rejected because the
source loop cannot progress. ``namespace``, ``force_length`` and
``visualize_sensor/contacts/forces`` are retained as metadata; requested Gazebo
markers receive warnings. Outputs are geometric unit normals, not force in
newtons or elastic deformation. Contacts are not fused into this output in the
pinned source. Native depth capture requires a GPU; headless mode diagnoses it.
``sdf-optical-tactile-example.sdf`` and ``sdf-optical-tactile-context.json`` form a
complete import example. Paste the context JSON into the F4 context field.

For Blueprint batch creation, connect ``Parse Definitions`` success to a
``For Each Loop`` over configurations and call ``Add Sensor`` with a compatible
compiled class for each. This graph is useful for individually customized class
choices; use manager ``Import Sdf Sensors`` when the entire batch must be atomic.
The source-comparison tests now pass the environmental, audio, touch and tactile
configuration through these importers before comparing recorded Gazebo outputs.
The model JSON importer and SDF importer also share the same singularity-safe
quaternion-to-RPY conversion.
