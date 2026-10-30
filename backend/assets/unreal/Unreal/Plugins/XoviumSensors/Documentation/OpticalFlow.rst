Optical flow: PX4 / Gazebo Classic extension
==========================================

Status
------

Native image tracker, capture component, typed bus, recording payload, runtime
configuration and profile support are implemented. Estimator comparison and
component validation have passed in the isolated workspace. BP_OpticalFlowSensor
and DA_GenericOpticalFlow are authored and compiled. SDF plugin import translates
the recognized Classic camera plugin. Optional PX4 HIL_OPTICAL_FLOW routing is
implemented for downward cameras. Live disarmed receiver validation passes on
Cessna and rover; installed rollout is recorded separately. See Px4Routing.rst
for frame conversion and receiver limits.
This is not part of Gazebo Jetty's native sensor catalog. Existing camera,
Xovium-Tech Real GPS and DynamicTerrain integrations remain in use.

Reference implementation and dependencies
-----------------------------------------

The target engine is Unreal Engine 5.6.1, CL 44394996. Its OpenCV plugin supplies
OpenCV 4.5.5 and OpenCVHelper. XoviumSensorRendering links those engine libraries;
Core has no OpenCV or rendering dependency. No Gazebo renderer is embedded.
Python and system OpenCV are not required by the runtime estimator. The engine's
OpenCV plugin also declares optional editor Python packages; Unreal's Python
startup installer may install them when that editor feature is enabled.

The actual reference sources are:

* PX4-SITL_gazebo-classic commit
  ``70683dc759cbd3ebccfa78429b564f8b1fb5d149``:
  ``src/gazebo_opticalflow_plugin.cpp``, ``src/gazebo_mavlink_interface.cpp``,
  ``msgs/OpticalFlow.proto`` and ``models/px4flow/px4flow.sdf.jinja``.
* OpticalFlow commit ``28ef45c1fcb532b2bfd54c16b059c6a545143b2f``:
  ``src/flow_opencv.cpp``, ``src/optical_flow.cpp`` and their headers.
* AIT KLT feature tracker commit
  ``9b5b567ae77f93d1ef4d36151529ba2506a46e7a``:
  ``src/trackFeatures.cpp`` and ``include/trackFeatures.h``.
* PX4 v1.16.0 ``6ea3539157ca358c70a515878b77077af7d4611d``:
  ``SimulatorMavlink::handle_message_optical_flow`` and
  ``msg/SensorOpticalFlow.msg`` define the receiver contract.

The default Gazebo plugin uses OpenCV feature tracking, not the alternative
PX4Flow block matcher. FAST threshold 10, a 4x4 feature grid, Lucas-Kanade 9x9
windows with three pyramid levels, 20 features and the 1.645 confidence
multiplier follow that actual implementation. Accepted image displacements are
summed over the output interval, then converted with atan2(sum, focal_length).
Quality is the integer average of valid-frame feature-quality scores, 0..255.
It is not a calibrated uncertainty or a synthetic vehicle-velocity estimate.

PX4 and AIT BSD-3-Clause notices are retained in the adapted source and in
``ThirdParty``. The Gazebo plugin is an Apache-2.0 behavior reference.
OpenCV's engine-supplied Apache-2.0 license is also shipped. See
``ThirdParty/NOTICE`` for attribution and changes.

Intentional corrections
-----------------------

The source's global previous image, feature arrays and publication timestamp
are per-sensor state here. No sensor can modify another's tracker or clock.
Capture time is signed 64-bit simulation microseconds rather than render wall
time narrowed to uint32. The first frame initializes history and cannot produce
a measurement. Duplicate/backward capture timestamps and incomplete images are
rejected without advancing valid history. Explicit reset permits a new epoch.

A zero-variance confidence interval accepts identical feature displacement;
the source's strict less-than comparison otherwise rejects stationary textured
images, and any exact uniform displacement axis. Blank/low-contrast images
still report quality zero. Border coordinates equal to image dimensions are
rejected. Images have bounded, complete feature bins. OpenCV exceptions produce
diagnostics and reset tracking history; they do not fabricate flow.

Output deadlines retain simulation-time phase and include the boundary. At
100 Hz capture and 20 Hz output, intervals are 50 ms; the upstream strict
comparison yields 60 ms. Non-divisor rates alternate interval lengths with at
most one fresh-image-step quantization, without cumulative frequency drift.
Missed image deadlines do not generate duplicate/backfilled measurements.

Native interface and units
--------------------------

``UOpticalFlowSensorComponent`` extends the existing camera component. The
scheduler controls image capture through ``UpdateRateHz``; no individual Tick
is enabled. Defaults are 64x64 Mono8, 0.25 rad horizontal FOV, 100 Hz capture and
20 Hz integrated output. Up to 250 Hz is accepted subject to the active physics
rate, 32..512 pixels per side (multiples of four), and 16 megapixels per simulation
second. Output rate cannot exceed capture rate. GPU throughput can lower actual
image frequency; one pending readback bounds memory and skipped captures are
reported. Neither optical flow nor capture claims to run at real-time speed on
every GPU.

Mounts retain FLU metres/radians. The camera looks along sensor FRD +X; image
right is sensor +Y and image down is sensor +Z. ``AngularFlowImageRad`` is raw,
uncompensated image displacement in these two image directions. It is not
already rotated into PX4 body axes. Capture metadata contains sensor-to-NED and
sensor-to-body quaternions. A downward-looking mount is FLU pitch +pi/2;
additional roll changes the correspondence between image and vehicle axes.

The shared completed physics steps integrate angular velocity in sensor FRD.
Each captured image stores the cumulative integral at that boundary. Published
``IntegratedGyroSensorFrdRad`` subtracts the endpoints of the exact image
integration interval, including skipped captures. Delivery delay never extends
the gyro interval. This is an ideal shared-state gyro, not an independently
selected noisy IMU topic. Disabling gyro marks it unavailable. No distance is
invented from flow or vehicle ground truth.

``FOpticalFlowMeasurement`` includes capture/delivery/integration-start times,
flow radians, gyro radians and availability, 0..255 quality, accepted/tracked
feature counts for the latest image, valid/total interval frames, skipped
captures, calibration and capture pose. Quality zero is a valid diagnostic
measurement. Native and Blueprint subscriptions use the existing world bus
and composite vehicle/sensor identity. Recordings use the same bounded writer
and reflected CBOR payload as other sensors.

Noise uses the existing camera image-noise model before Mono8 conversion and
tracking. Scalar measurement noise/bias, point clouds, triggered captures,
nonzero intrinsic skew and non-Mono8 formats are explicitly rejected. Constant
mount and calibration changes reset image/gyro history and cancel old pending
captures. Noise/rate edits also start a fresh integration interval while
preserving the base sensor random stream. The configured seed takes effect on
explicit Reset, as for the other sensors. Only capture resource changes rebuild
the inherited GPU target.

Gazebo Classic SDF import
-------------------------

Import ``TestData/sdf-optical-flow-example.sdf`` through the existing F4 SDF
controls or ``Sensor Manager / Import Sdf Sensors``. The recognized combination
is a ``camera`` sensor containing a plugin with filename
``libgazebo_opticalflow_plugin.so`` (or ``gazebo_opticalflow_plugin``). Import
creates one native optical-flow component. It never loads that library.
Unknown plugins, multiple optical-flow plugins, unsupported fields and invalid
settings produce errors before any configuration is queued.

``update_rate`` controls capture; plugin ``outputRate`` is an integer controlling
integrated publication. Its source default is 20 Hz. Nonpositive values mean
every fresh image, represented natively by the effective capture rate. Output
cannot exceed capture rate. Source-compatible imports require 64x64 L8 (the
SDFormat alias L_INT8 is accepted). Other native image sizes are extensions and
must be configured explicitly after import. Camera HFOV, clips, Gaussian image
noise and rigid FLU mount context use the shared camera/SDF conversion.
Only the pinhole/gnomonical lens is accepted. Explicit calibration is supported
with a warning: the native estimator uses the effective calibration, whereas
the pinned Classic estimator derives its focal length from HFOV alone.

``hasGyro`` defaults to true. ``gyroTopic`` and ``robotNamespace`` survive as
metadata, along with plugin name, filename, classification and declared output
rate. They do not create Gazebo transport subscriptions. The importer warns
that gyro integration uses ideal shared physics and does not include noise from
a separately selected IMU topic. ``always_on`` remains metadata; native
activation follows the import option and subsequent manager controls.

The sample contains its own downward sensor pose. When extracting a sensor from
a model, pass its real parent-link transform in ``ParentMount``; copying only
the sensor's inner pose can lose the model's camera orientation. Rigid named
frames, profile persistence and atomic replacement use the existing importer.

``tests/gazebo/generate_optical_flow_sdf_reference.py`` runs ten authored inputs
through actual SDFormat 16.1.0. The saved DOM outputs compare camera settings,
poses and preserved plugin XML. SDFormat does not interpret arbitrary plugin
configuration; the 20 Hz and gyro-enabled defaults are separately audited from
the pinned Classic source. This test does not execute the Classic plugin.

Blueprint node connections
--------------------------

A Blueprint component derived from ``OpticalFlowSensorComponent`` can inherit
native capture without an Event Graph. Use the manager's existing Add Sensor,
Configure Sensor, Enable Sensor, Reset Sensor and Remove Sensor operations.
Edits are applied between sampling passes; removal during bus callbacks cancels
publication and future captures before destroying the component.

For an external Mono8 image producer, set ``opticalFlow.bExternalImages=true``.
In ``Event On Sample Sensor``:

1. Obtain the image and its original capture metadata. For an image captured
   at the current boundary, call ``Get Optical Flow Capture Info(State)`` before
   dispatching asynchronous work; retain that result with the image.
2. Connect the Mono8 byte array and retained capture info to
   ``Process Mono Frame``. Do not substitute delivery time for capture time.
3. Branch on its Boolean return. True connects the returned measurement to
   ``Publish Optical Flow Measurement``. False means warmup, accumulation or a
   diagnostic; it must not publish a default measurement.

External inputs work with null RHI. Native GPU capture under null RHI reports
that rendering is unavailable. Blueprint authors can supply cumulative gyro
and pose metadata for an external camera; all fields are validated, and gyro
must use the same sensor FRD axes and capture clock. Missing gyro should be
marked unavailable, not replaced by a zero measurement.

In F4, select ``optical_flow`` in the sensor library. Camera JSON controls image
noise and calibration; optical-flow JSON controls ``outputRateHz``, ``features``,
``confidenceMultiplier``, ``bGyroEnabled`` and ``bExternalImages``. Live readings
show units, both timestamps, integration interval, quality and skipped captures.
Profiles preserve all fields and class references; malformed feature counts,
unknown flow options and invalid configurations are rejected transactionally.

Validation evidence
-------------------

``tests/gazebo/generate_optical_flow_reference.py`` compiles the unmodified pinned
PX4/AIT estimator with system OpenCV 4.6.0 in a separate executable. Each case
runs in a fresh process to isolate upstream static state. The fixture contains
256 original Mono8 images and actual source outputs for stationary texture,
blank texture, translation, negative translation, rotation, affine motion,
occlusion/reacquisition and low contrast. Source and executable hashes accompany
it. This comparison does not claim to run a Gazebo world or its transport.

UE automation executes the native tracker with bundled OpenCV 4.5.5. The first
comparison run had exact output/quality equality for all four textured motion
sequences, correct zero quality for blank/low-contrast scenes, and the declared
stationary fix. Reacquisition after occlusion differed by at most 0.000080882
rad (0.021 pixel) because the zero-variance fix retains a feature the source
rejects. Separate tests cover independent instances, 64-bit epochs, phased
20/30 Hz output, duplicate/backward time, invalid edits, reset, Blueprint nodes,
mounted shared-state gyro, profiles, null RHI and native rendered lifecycle.
The full component and rendered test results are recorded in the rollout
validation report when this slice is installed.

The isolated component checkpoint passed 188 full headless tests and 188 full
GPU tests, plus the focused F4 optical-flow test in both modes, all without
warnings. Python tests: 31 passed. Installer build and independent recording
round trips passed (22 measurement families plus configuration and physics).
The rendered translation test measured -0.0496803 rad/s for an expected
-0.05 rad/s, within its 10 percent tolerance. No optical-flow PX4 or installed
rollout is claimed by this component checkpoint.

The subsequent routing increment compares ten actual SDFormat DOM cases, with
17 SDF tests and nine routing tests passing headlessly and rendered. A separate
rendered-to-router test moves a downward camera at 0.5 m/s forward and 0.25 m/s
right above texture at 10 m. All 15 flow outputs were usable: -0.025294114 and
+0.049419990 rad/s versus -0.025 and +0.05 expected, inside the per-axis 15 percent
threshold. This checks translation signs through native capture, bus and routing,
independently of the synthetic subscriber fixtures.

Four live disarmed Cessna/rover scenarios compare actual HIL_OPTICAL_FLOW bytes,
CRC, capture interval, quality and gyro availability against native input traces
and PX4 sensor_optical_flow. They cover 250/1000 Hz physics, 20/30 Hz integrated
output and gyro present/absent. The plain smoke-test ground provides no usable
image features, so those live receiver checks deliberately retain quality zero;
they do not claim flow-based flight control. The original camera streams and
4 ms flight exchange remain active throughout.

The installed rollout passes all 195 automation tests headlessly and with GPU
rendering, matching the isolated full suites. Four additional installed live
receiver scenarios pass, bringing this increment to eight disarmed live runs.
All 94 required artifacts and 53 sensor assets are present. Existing model,
camera, terrain and Xovium-Tech Real GPS files remain preserved. The local
``.build/sensor-validation/optical-flow-routing-rollout-validation.json`` records
hashes and individual results. This checkpoint completes the optical-flow
installation, not the remaining full Gazebo ecosystem comparisons.
