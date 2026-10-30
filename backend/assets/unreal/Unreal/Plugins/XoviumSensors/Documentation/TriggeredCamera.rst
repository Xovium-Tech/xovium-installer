Triggered camera capture
========================

Target: Unreal Engine 5.6.1 and pinned Gazebo Jetty gz-sensors 10.1.1.
This extends the existing sensor manager, scheduler and typed measurement bus.
It is a camera mode, as in Gazebo, and does not add a separate sensor type.

Supported cameras
-----------------

RGB, depth, RGBD, segmentation, bounding-box, thermal and wide-angle cameras
all support ``Configuration.Camera.bTriggered``. Existing compiled Blueprint
classes and definition assets support this configuration; no duplicate class
is needed. Optical tactile and non-camera sensors reject this setting.

The default remains continuous capture. In triggered mode, no capture occurs
without an accepted request. Requests bypass the configured update rate.
``TriggerCapture(true)`` and ``TriggerCapture(false)`` both request a capture:
Gazebo's actual ``SensorPrivate::OnTrigger`` ignores the Boolean payload.
Requests due on the same boundary coalesce into one capture per camera.

Native Blueprint APIs
---------------------

* On a sensor, ``Trigger Capture`` accepts a Boolean event and ``At Time Us``.
* On its manager, ``Trigger Sensor`` accepts the stable sensor ID and time.
* ``Trigger Sensors`` accepts a distinct-ID array for synchronized captures.
  IDs are scoped to that manager's vehicle instance.
* ``Get Trigger Status`` reports accepted requests, waiting requests, coalesced
  requests, dispatched captures, cancellations, failures, last capture time
  and whether GPU readback is in flight.

``At Time Us = -1`` means the next fresh physics boundary. A nonnegative value
is an absolute simulation timestamp in microseconds. A past timestamp means
the next boundary, not a historical image. Scheduled time is quantized upward
to the physics boundary. Pausing simulation does not consume requests.
There is no wall-clock trigger timer or individual component Tick.

A synchronized group waits until every selected camera has released its
previous readback and its label-capture shaders are ready. All members then
capture the same physics state and timestamp. Readback deliveries can occur
at different later boundaries; use capture timestamps to align them. GPU
backpressure can delay a group beyond its requested time. Waiting requests
remain visible. The manager limits outstanding command/batch count to 1024
and each group to 1024 distinct members. Invalid groups are rejected before
queueing. Overlapping groups due together coalesce shared members.

Lifecycle and asynchronous delivery
-----------------------------------

Each physics boundary applies queued configuration/lifecycle commands, polls
readbacks, delivers completed triggered frames, dispatches ready trigger
groups and runs sampling. Native readback delivery has its own publication
guard and does not require a second trigger. Continuous capture retains its
existing cadence. No game-thread GPU wait is introduced in production.

Disabling, resetting, removing or configuring a camera cancels scheduled
groups containing it. Configuration edits also discard obsolete in-flight
images. Other members see group cancellation in their status. Profile
replacement cancels the old cameras and their requests. Reset clears trigger
counters as well as noise history. Removal during a bus callback prevents
further capture/publication and releases resources at the normal boundary.
Callbacks can queue requests, which apply on the next boundary.

A permanent capture failure, including Null RHI, increments ``Failed`` and
retains the diagnostic without fabricating an image. Missing label resources
or incomplete shaders keep a group waiting, with the resource diagnostic
visible. The APIs are available headlessly; actual images require a GPU.

Blueprint wiring example
------------------------

1. Select ``DA_GenericRGBCamera`` (or another supported camera definition).
   Set its configuration's ``Camera > Triggered`` to true, then save
   the definition or pass that configuration to the existing Add Sensor node.
2. Use ``Add From Definition`` on the vehicle's Sensor Manager. Keep its
   returned sensor ID. Creation occurs at a physics boundary. In a sensor
   subclass, ``On Sensor Started`` can request its first capture: connect its
   execution pin to ``Trigger Capture``, Target self, At Time Us -1.
3. Connect an input/event execution pin to ``Trigger Sensor`` on the same
   manager, with the stored ID and At Time Us -1. For a scheduled stereo pair,
   connect ``Make Array`` of the two IDs to ``Trigger Sensors`` and provide
   their shared desired simulation timestamp.
4. Subscribe to the existing typed image/RGBD/segmentation/bounding-box/thermal
   bus as appropriate. Use measurement ``Time Us`` as capture time and
   ``Delivery Time Us`` as delivery time. RGBD color/depth/cloud retain their
   common capture timestamp and calibration.
5. A custom camera Blueprint overriding ``On Sample Sensor`` should connect
   its execution pin to ``Parent: On Sample Sensor`` and connect the State
   pin unchanged. The scheduler invokes this event once per dispatched
   capture. Native pending-image delivery runs separately. Do not add Tick
   or call On Sample Sensor manually as a trigger mechanism.

Runtime panel and profiles
--------------------------

In F4, select a camera, set ``bTriggered`` to true in Camera JSON and Apply.
After the configuration boundary, use Trigger selected camera or Trigger all
enabled triggered cameras together. The capture-time field accepts ``next``
or a nonnegative integer in simulation microseconds. Diagnostics refresh
with the existing 10 Hz panel timer. Trigger mode is saved in complete model
profiles. Raw project.json imports use parameters.triggered (Boolean). Transient requests, counters
and in-flight images are deliberately not persisted. The SDF importer is a
separate unfinished phase; these APIs do not subscribe to Gazebo transport.

Source comparison and intentional differences
--------------------------------------------

The executable ``tests/gazebo/trigger_reference.cpp`` links the pinned actual
CameraSensor and renders complete 32x24 RGB images. It exercises 13 cases:
no request, false/true requests, rate bypass, burst coalescing/draining,
inactive sensor, trigger-mode disable/re-enable and explicit forced update.
``TestData/gazebo-trigger-reference.json`` records source timestamps/counts
and a producer hash. Native GPU tests directly compare the first six cases,
including immutable output timestamps and delivery without a second request.
Separate tests cover scheduling, profile round trips, all seven families,
F4 controls, headless errors, busy synchronization, cancellation and removal.

The trigger facility is inherited from ``gz-sensors/src/Sensor.cc`` by all
seven camera families. Their actual Load methods read SDF camera triggered
and trigger_topic fields. Source behavior and its tests were inspected;
no Gazebo renderer or transport library is embedded in the Unreal plugin.
See the shipped Gazebo license/notice for source attribution.

Gazebo consumes a trigger before updating and treats it as a forced update,
which can capture even when ``Sensor::Active`` is false. Xovium preserves its
existing disable contract: disabled cameras reject requests and cancel queued
ones. Unreal also requires fresh physics states; it does not capture multiple
images at one repeated timestamp. Its asynchronous queue, future scheduling,
group readiness and delivery timestamps are native extensions. The source
transport topic is replaced by vehicle-scoped manager APIs until explicit
external transport integration is added. These measurements remain Simulation
only; the existing PX4 flight stream and actuator synchronization are unchanged.
