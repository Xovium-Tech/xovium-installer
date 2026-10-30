Logical camera
==============

Target: Unreal Engine 5.6.1 and pinned Gazebo Jetty gz-sensors 10.1.1,
gz-sim 10.5.0 and gz-math 9.3.0. This is a CPU sensor in XoviumSensorCore.
It works with Null RHI and uses the existing scheduler and typed data bus.

Detection contract
------------------

The camera detects model origins within its horizontal-FOV/aspect-ratio
frustum. It publishes model names, stable IDs, relative positions and
orientations, sensor world pose, frustum metadata, frame ID and the actual
physics-boundary timestamp. Empty frames are valid measurements. Positions
are metres; FOV is radians. World poses are NED, local poses are FRD. Mounts
remain FLU metres/radians through the shared conversion helpers.

This follows the actual LogicalCameraSensor implementation: visibility,
collision, occlusion, mesh dimensions and segmentation labels do not affect
detection. A large mesh crossing the frustum is excluded if its origin is
outside. Collinear models behind other geometry remain detectable. There is
no rendered image, GPU resource, individual Tick or line trace.

Near clip must be nonnegative; far must be greater than near and at most
1,000,000 m. Horizontal FOV is in [0.001, pi) radians; width/height aspect
ratio is in [1e-6, 1e6]. Native defaults are near 0.1 m, far 100 m, FOV pi/3,
aspect 1 and 10 Hz. The common provider-aware rate limits apply. The pinned
sensor has no measurement-noise model: nonzero scalar noise/bias, noise
channel models and triggered mode are rejected with diagnostics.

Models and shared world state
-----------------------------

An actor is automatically a model if it owns a non-editor primitive or a
sensor manager. Attach ``Sensor Model Component`` to include an actor with
no geometry, give it a persistent Model ID/display Name, or set Enabled to
false to exclude it. ``Configure Model`` validates and queues a change;
``Apply Model`` queues the component's authored configuration. The subsystem
also exposes ``Set Logical Model`` and ``Remove Logical Model``. Removing an
explicit registration restores automatic discovery when the actor qualifies.

Generated actor UUIDs remain stable for that actor's lifetime. Vehicle IDs
use their manager identity. Explicit authored IDs allow persistence across
runs; IDs are immutable during registration and duplicates are rejected.
Names may repeat: native output retains separate IDs. Gazebo Sim's source
map keys by unscoped model name, so duplicate names overwrite one another.
Unreal actors are the model unit; individual components/instances are not
separate logical models. Register separate actors for separate model poses.

Metadata changes commit between sampling passes. The world scans actors only
when a logical camera samples and shares that immutable pose array with all
cameras at the same boundary. Changes made from publication callbacks become
visible at a later boundary. Destroyed actors are removed on the next scan.
This samples current world state, not historical poses. Multi-vehicle physics
providers must submit coherent world states; out-of-order timestamps do not
reconstruct past actor poses. The owner vehicle's pose comes directly from
its completed physics snapshot to avoid presentation interpolation. Other
model poses come from the actor scene at snapshot time.

Include Owner defaults true, matching source collection. A mount behind the
vehicle can see its own origin. Setting Include Owner false is an explicit
native extension. Hidden actors remain eligible. Detection sorting is stable
by name then ID. Invalid poses are skipped with a visible diagnostic.

Blueprint wiring and lifecycle
------------------------------

``BP_LogicalCamera`` is a compiled subclass of ``Logical Camera Sensor
Component``. ``DA_GenericLogicalCamera`` references it and supplies defaults.
Use the existing manager's ``Add From Definition`` and retain the returned
sensor ID. Configure, move, enable, reset and remove use the same manager
APIs as other sensors. Components are created/configured between passes;
removal during a callback cancels later publication.

The supplied Blueprint inherits native sampling. To author a subclass with
additional logic, override ``On Sample Sensor`` and connect its execution
and State pins to ``Parent: On Sample Sensor``. Bind a listener to the world
subsystem's ``On Logical Camera Measurement`` event and filter Vehicle ID
and Sensor ID. Break ``Logical Camera Measurement`` to access Detections;
For Each Loop and Break ``Logical Camera Detection`` expose Model ID, Name,
Position FRD M and Model FRD To Sensor FRD quaternion.

For a fully custom sampling graph, omit the parent call and connect:

1. On Sample Sensor.State -> Capture Logical Models.State on Sensor World
   Subsystem. Use the current event State, not a synthetic timestamp.
2. Capture Logical Models.Return Value -> Build Logical Frame.Models;
   On Sample Sensor.State -> Build Logical Frame.State; Target = self.
3. Get Owner -> Logical Model ID.Actor on the same subsystem -> Build Logical
   Frame.Owner Model ID. This enables accurate owner-pose substitution.
4. Build Logical Frame.Return Value -> Branch.Condition; execute the Branch
   after Build Logical Frame. True -> Publish Logical Camera Measurement,
   Target self, Measurement = Build Logical Frame.Measurement.

``Contains Model Origin`` is a pure frustum helper for an already local FRD
point. Do not call both the native parent and custom publication graph.
No noise node is required for this sensor. ``Enumerate Logical Models``
returns the last snapshot; it does not initiate a scene scan.

Runtime configuration and profiles
----------------------------------

F4 offers logical_camera in the sensor library. Select it and edit near/far
metres, horizontal FOV radians and Logical camera JSON, for example::

  {"aspectRatio":1.5,"bIncludeOwner":true,"frameId":"front-logical"}

Apply validates the complete configuration atomically. The 10 Hz diagnostics
show timestamp, sample count, model count, frustum and the first twelve
relative positions; the typed bus carries every detection. Save/load profiles
preserve the class/definition, mount, rate and complete logical configuration.
Model actor registrations are scene metadata and are not sensor profiles.
Headless applications use exactly the same manager/subsystem APIs.

Existing raw project.json imports accept type logical_camera and parameters
near, far, horizontal_fov, aspect_ratio, include_owner and frame_id, together
with the existing min_range/max_range aliases. Unknown logical fields are
reported and that instance is rejected. The model editor/schema is unchanged.
SDF sensor import and typed recording remain separate unfinished phases.
Logical detections are Simulation only; they have no direct PX4 input. The
existing flight sensor stream and actuator synchronization remain active.

Actual-source validation and numerical deviations
------------------------------------------------

``tests/gazebo/logical_camera_reference.cpp`` executes the actual pinned
LogicalCameraSensor. The shipped JSON records 16 scenarios, input model
poses, published detections/timestamps/world sensor pose and gz-math's actual
six plane normals/offsets, with a producer hash. Scenarios include changed
FOV/aspect/near/far, translated and rotated mounts, empty/collinear models,
moving/removed models, zero near and near = 1e-8 m.

Native comparison checks more than 1,000 unambiguous origin inclusions and
400 relative poses. Position tolerance is 1e-8 m; quaternion absolute dot
error is below 1e-12. Points within 2e-8 m in the clipping inequalities are
reported separately because Gazebo uses strict signed-plane tests and native
math uses inclusive planes with 1e-9 * max(1, far) metre tolerance.

Two source defects are deliberately corrected:

* Near = 0 makes four gz-math plane normals zero. The source admits 46 extra
  origins in this fixture, including behind-camera/outside-frustum points.
  Native tests verify the mathematical frustum and explicitly count these
  source false positives.
* Near = 1e-8 leaves an unnormalized left-plane normal (length about 1.1e-7).
  Its computed offset rejects the interior point (1.1e-7, 0, 0) m. The fixture
  retains its negative plane distance; native tests require this source
  rejection and the corrected inclusion. Other non-boundary points still
  undergo strict source comparison.

Lifecycle tests cover callback changes/removal, destroyed actors, duplicate
names/IDs, hidden/occluded models, mounting, disable/re-enable, profiles,
compiled Blueprint assets, raw import, two-vehicle routing and F4 validation.
The CPU benchmark uses four vehicles, eight cameras at 100 Hz, 500 models and
1,000 Hz physics timestamps: 800 frames, 400,000 detections and 100 shared
world scans per simulation second. Timing excludes physics/PX4/rendering;
see Saved/SensorBenchmarks/logical-benchmark.json for the measured run.
