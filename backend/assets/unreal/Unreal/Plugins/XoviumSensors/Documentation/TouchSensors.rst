Touch contact-duration sensor
=============================

``UTouchSensorComponent`` extends the existing contact component and uses the
shared Chaos manifold collector. Its reference is the model-level TouchPlugin
system in gz-sim 10.5.0, not a concrete gz-sensors sensor class. The native target
is Unreal Engine 5.6.1. It reports simulation-only contact events and diagnostics;
there is no PX4 flight-sensor input for this Boolean event.

Runtime behavior
----------------

``Touch.TargetSubstring`` matches either collision's full Unreal component path,
case-sensitively. It can match part of the owning actor or component name. The
selected vehicle collisions come from ``Contact.CollisionNames`` (component name,
full path or tag). Empty selectors select the vehicle's initialized physics
collision components. The legacy ``CollisionName`` field still selects one body.
These are Unreal object names, not imported Gazebo scoped entity names. Tag
selection is a native extension. Optional other-component filters and same-actor
filtering retain the existing Contact configuration semantics.
``Contact.bPublishEmpty`` controls ordinary Contact measurements only; Touch
heartbeats follow ``UpdateRateHz`` independently. Contact measurement-noise
settings are rejected for Touch.

The component checks every completed fresh physics state. A matching contact
starts a timer; no matching contact clears it. Other simultaneous contacts do not
cancel a matching contact. Completion requires elapsed simulation seconds
**strictly greater** than ``Touch.DurationSeconds``. Completion produces one
``bTriggered=true`` measurement and disarms the detector. No force, impulse or
minimum penetration is required. Sleeping bodies can retain qualifying contact
geometry. The sensor's mounting transform remains configurable, but does not
move the selected vehicle collision shapes or change duration detection.

``Touch.bInitiallyArmed`` defaults to false, matching the source system. Use
``Set Touch Armed(true)`` or the manager's ``Arm Touch Sensor(Id, true)`` to arm or
restart the timer. False disarms. These actions are queued and applied between
sampling passes. Reset restores the configured initial arm state and clears
native counters. Saved profiles contain configuration, not a transient arm state.
Changing the target, duration or collision binding restarts the interval; changing
only the status rate or mounting transform preserves it. Changing the configured
initial arm value also applies that arm value at the next boundary.

``UpdateRateHz`` schedules diagnostic heartbeats. A completed touch also requests
one sample at its actual physics boundary, even between heartbeats, without
shifting the heartbeat schedule. Thus a sensor with a 100-second heartbeat still
detects a brief contact interruption and reports a completion immediately.
There is no individual Tick. Paused/repeated states do not advance detection.
Removal cancels publication through the same manager guard as other sensors.

``FTouchMeasurement`` carries vehicle-instance identity, stable string sensor ID,
physics timestamp, armed/contact/data flags, matching collision paths, required
and elapsed seconds, interval start, event count and last event timestamp.
``On Touch Measurement`` on the world subsystem delivers both heartbeat and
event measurements; branch on ``bTriggered`` to handle the source-style event.
``Get Touch State`` gives the latest per-physics-step diagnostic state without
waiting for a heartbeat. The F4 panel refreshes this state at 10 Hz and includes
configuration, collision selectors, arm/restart, disarm and the standard
add/remove/enable/reset/profile controls.

Blueprint connections
---------------------

Create a Blueprint derived from ``TouchSensorComponent``, or use the shipped
``BP_TouchSensor`` with ``DA_GenericTouch``. The native parent performs contact
capture and duration detection. An empty Blueprint subclass inherits this work.

* Creation: ``Get Sensor Manager -> Add From Definition(DA_GenericTouch)``.
  Retain the returned sensor ID, then call ``Arm Touch Sensor(Id, true)``.
  Pending creation followed by an arm command is supported in the same boundary.
* Event consumer: ``Get World Subsystem(SensorWorldSubsystem) -> Bind Event to
  On Touch Measurement -> Break Touch Measurement -> Branch(bTriggered)``.
  Filter both ``VehicleId`` and ``SensorId`` before acting on an event.
* Sampling override: ``Event On Sample Sensor(State) -> Parent: On Sample
  Sensor(State)`` preserves native publication. If the Blueprint intentionally
  builds its own output, use ``Get Touch State -> Publish Touch Measurement``
  during this callback. Do not call both publishers for one sample.
* Lifecycle: ``Set Touch Armed(false)`` disarms without changing configuration;
  ``Reset Sensor`` restores the initial arm default; ``Remove Sensor(Id)``
  unregisters capture and cancels further publication.

Profiles preserve the complete nested Touch and Contact configuration, rate,
mount, class and definition references. Native project.json sensor entries use
``type: touch`` and parameters ``target``, ``time`` (seconds), ``armed`` and
``collision_names``. Unsupported Touch parameters produce import diagnostics.
The model-editor schema and .xovmodel files are unchanged. Full SDF plugin XML
import and typed recording remain part of the wider ecosystem implementation.

Source compatibility and explicit differences
---------------------------------------------

The source's zero-time timer sentinel is retained: contact starting at exactly
simulation time zero starts again on the next update. Strict elapsed comparison
uses double seconds as in the source. At a nonzero epoch, floating-point
subtraction can be slightly above the nominal duration even when integer
microseconds differ by exactly that duration; native behavior follows the actual
source and telemetry retains enough precision to show this. The actual reference executable loads
TouchPlugin, supplies ECM contacts, exercises its enable service and reset, and
captures Boolean transport messages. ``TestData/gazebo-touch-reference.json``
records source, executable and shared-library hashes for reproducibility.

Native configuration rejects negative/nonfinite duration and empty/whitespace
only targets atomically. The source accepts negative duration and can emit on the
first contact. Touch does not support fabricated measurement noise or bias;
nonzero Touch/Contact noise options are rejected for this sensor kind.

Unavailable capture cannot establish continuity and interrupts the interval.
Truncated capture with a positive target contact still proves contact; without
one it interrupts continuity and reports a diagnostic. Disabling the managed
sensor clears the interval and stops publication; re-enabling does not count the
disabled time. Source Boolean output has no timestamp, heartbeat, event count or
collision paths; those are typed native diagnostics. UE physics and Gazebo
physics need not create identical contact manifolds, so source timeline
comparison and real Chaos integration tests are separate checks.

The existing R1 rover suspension uses wheel ray queries and keeps the chassis
above the ground. Its resting wheel support does not create a Chaos contact
manifold. Touch therefore remains armed without a ground-contact event in that
scenario; an actual chassis collision can qualify. Cessna resting body contacts
do produce a duration event. The smoke checks distinguish these cases using the
ordinary Contact sensor as independent manifold evidence.
