Logical audio sources and detectors
==================================

Target: Unreal Engine 5.6.1 (CL 44394996), Gazebo Sim 10.5.0 in the pinned
Jetty source set. The reference is LogicalAudio.cc and
LogicalAudioSensorPlugin.cc, including the actual loaded system's transport
services and published messages. This is a logical level sensor, not an audio
renderer or microphone. No waveform, sound device, Doppler effect, propagation
delay, occlusion, source summation or background noise is simulated.

Runtime use
-----------

Press F4, select ``logical_audio``, and add a sensor. It starts as a detector.
Its ``logical_audio`` JSON settings are::

    {"bDetect":true,"volumeThreshold":0.1,
     "bEmit":false,"bPlayOnStart":true,"emissionVolume":0.8,
     "innerRadiusM":1,"falloffDistanceM":8,
     "playDurationSeconds":0,"frameId":"audio-detector"}

Enable ``bEmit`` to add an emitter at that component's mount. A component can
be a detector, an emitter, or both. For a source without a detector, set
``bDetect`` false and ``bEmit`` true. Apply the configuration, then use the
Play/Stop buttons. Zero duration plays indefinitely. Positive durations are
unsigned whole seconds. Reset restores the configured play-on-start state and
starts its clock at the next physics boundary. Applying configuration preserves
the play clock; changing duration can therefore expire an already-running
source at the next boundary. Disabling a component silences its emitter and
stops its publications; its simulation play clock continues. Re-enabling does
not implicitly restart an expired source.

The panel shows individual source IDs, vehicle IDs, normalized levels,
distances in metres, play status, timestamps and sample counts. Readings remain
simulation-only. An emitter can be attached to any actor that has the existing
SensorManagerComponent and supplies the common simulation clock. Headless
operation uses the same components and subsystem without creating widgets.

Levels and timing
-----------------

Source level is normalized to [0,1], not dB. If stopped, or if configured volume
is below 0.00001, the level is zero. At distance d from a playing source with
volume v, inner radius r and falloff distance f::

    d <= r: level = v
    d >= f: level = 0
    otherwise: level = -v / (f-r) * (d-r) + v

Falloff distance is the absolute radius where level becomes zero; it is not
an extra width beyond the inner radius. Detection requires both
``level >= 0.00001`` and ``level >= volumeThreshold``. Each source produces an
independent detection. There is no occlusion, even through collision geometry.
Source orientation does not affect spherical attenuation. Detector orientation
rotates reported relative positions into sensor-local FRD; distances and levels
are unchanged. Mounts use model FLU metres/radians; world poses use NED metres.
All conversion uses the existing shared helpers.

Play while already playing leaves its original start time unchanged. When both
play and stop are queued for one boundary, stop wins, matching Gazebo's fixed
service processing order. Duration expires strictly after the requested number
of seconds, not at equality. Requests, registration and configuration apply
between sampling passes. One source pose/playback snapshot is built per fresh
world physics boundary; all detectors share it. Registration from a different
manager that arrives after that world's snapshot appears at the next boundary.
Managers must use the same monotonically increasing world simulation clock.
Removal cancels source availability immediately, including during callbacks;
component destruction and registry cleanup remain safely queued.

The configured detector rate uses the existing scheduler (0.01 Hz through the
active physics rate, up to 1000 Hz). No component has its own Tick. Paused or
repeated states do not publish. This intentionally differs from the Gazebo
system, which can publish again at the same timestamp while paused. The native
bus publishes one typed frame per detector sample, including an empty detection
array when no source is heard. Gazebo publishes a separate Double message for
each detected source and no message for an empty detector. Each native detection
retains the source route and level; the frame adds timestamp, poses, distance,
frame ID and emitter state. Empty frames make cessation observable.

Blueprint connections
---------------------

The shipped ``BP_LogicalAudioSensor`` derives from
``ULogicalAudioSensorComponent``; ``DA_GenericLogicalAudio`` supplies its class
and detector defaults. Use the existing manager:

1. ``Default Configuration`` with Kind ``Logical Audio`` -> ``Set Members in
   Sim Sensor Configuration``. Set SensorId if importing an existing ID,
   UpdateRateHz, PositionFluM, RotationFluRad and LogicalAudio.
2. ``Add Sensor``: Target = your SensorManagerComponent, Sensor Class =
   BP_LogicalAudioSensor, Config = that configured structure. Store its returned
   ID. An empty ID means validation failed; inspect the manager's LastError.
3. At the next completed physics boundary, ``Get Sensor`` with that ID ->
   ``Cast to LogicalAudioSensorComponent``. Connect Play Logical Audio Source
   or Stop Logical Audio Source to UI/gameplay events. These queue changes.
4. ``Get World Subsystem`` (SensorWorldSubsystem) -> bind
   ``On Logical Audio Measurement``. Break LogicalAudioMeasurement, filter
   VehicleId and SensorId, then ForEach Detections -> Break LogicalAudioDetection
   for SourceVehicleId, SourceId, Level, DistanceM and PositionFrdM.
5. ``Enable Sensor`` false/true, ``Configure Sensor``, ``Move Sensor``,
   ``Reset Sensor`` and ``Remove Sensor`` use the existing manager and stored ID.
   After removal, no source registration or detector publication remains.

For a custom Blueprint subclass, leave OnSampleSensor inherited to keep the
native publication path. If overriding for extra behavior, connect
``Event On Sample Sensor`` execution and State pins to ``Parent: On Sample
Sensor``. Observe the typed bus for its result. No Blueprint Tick is needed.

Reusable calculation nodes are also exposed: ``Calculate Logical Audio Level``
takes Playing, EmissionVolume, InnerRadiusM, FalloffDistanceM, SourceNedM and
DetectorNedM; feed its return into ``Detect Logical Audio`` with Threshold.
``Enumerate Logical Audio Sources`` on the world subsystem provides the latest
immutable source snapshot. Feed that and the OnSampleSensor State into
``Build Logical Audio Frame`` on the sensor. On success its Measurement connects
to ``Publish Logical Audio Measurement`` during that sampling callback. Use this
custom path only instead of calling the parent, since a component can publish
once per sample. The inherited path additionally removes sources cancelled by
another callback during the current sampling pass.

Profiles, imports and validation
--------------------------------

Save/load uses the existing per-model SensorProfiles transaction and retains all
settings, class/definition references, IDs, mounts and rates. It stores initial
configuration, not an in-progress play clock. A profile load recreates sources
at a new physics boundary. Invalid types, fractional durations, out-of-range
levels, invalid radii and duplicate JSON keys reject the whole edit/profile.
Native runtime validation is stricter than Gazebo's input normalization: it
rejects invalid radii/volume instead of silently clamping them. Thresholds must
be in [0,1], radii satisfy 0 <= inner < falloff <= 1,000,000 m, duration is
0..4294967295 whole seconds, and frame IDs are at most 256 characters.
Generic noise/bias settings are rejected because this Gazebo source has none.

Existing project.json imports accept type ``logical_audio`` and these explicit
parameter names: ``detect``, ``volume_threshold``, ``emit``, ``playing``,
``volume``, ``inner_radius``, ``falloff_distance``, ``play_duration`` and
``frame_id``. Unknown parameters produce diagnostics and reject that sensor.
This does not change the model-editor schema. Full SDF system-plugin import,
typed recording and the broader ecosystem work remain tracked separately.

Reference evidence
------------------

``tests/gazebo/logical_audio_reference.cpp`` calls the actual pinned numeric
helpers and loads the actual LogicalAudioSensorPlugin through SystemLoader.
Its runtime services, entity components and Double transport messages supply
``TestData/gazebo-logical-audio-reference.json``. The generator records source,
producer, executable and installed library hashes. It covers 2700 numeric
cases, 60 upstream normalization cases and 12 lifecycle frames: repeated play,
stop, simultaneous requests, exact duration boundary, expiration, moving
microphone, empty detection and paused repetition. Native scalar acceptance
is <= 1e-12 normalized level with exact detection classification.

``Xovium.Sensors.LogicalAudio*`` tests compare these outputs and exercise
configuration, Blueprint assets, UI controls, mounts, immutable snapshots,
disable/re-enable/reset, callback removal, duplicate model IDs across vehicles,
profiles, strict imports and headless operation. The benchmark uses 32 sources
and eight 100 Hz detectors on four managers sharing a 1000 Hz world clock;
it measures registry and publication cost separately from physics and PX4.

The first isolated run matched all 2700 levels and classifications exactly,
including 17 actual transport detections across the lifecycle fixture. The
benchmark published 800 detector frames / 25,600 individual source detections
from 1000 shared snapshots in approximately 0.10 seconds on the validation host.
This CPU-only measurement excludes physics, rendering and PX4 exchange. The
full installed checkpoint and reproducible evidence are recorded separately in
``.build/sensor-validation/logical-audio-rollout-validation.json``.
