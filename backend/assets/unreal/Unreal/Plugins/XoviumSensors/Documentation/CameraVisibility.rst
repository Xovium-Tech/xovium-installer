Camera visibility masks
=======================

UE 5.6.1; reference: Gazebo Jetty, gz-sensors 10.1.1 and gz-rendering
10.0.2, pinned by gazebo-source-lock.json. This extends the existing sensor
manager and shared surface registry. It does not change main-viewport visibility.

Configuration and Blueprints
----------------------------

Camera.VisibilityMask is an unsigned 32-bit bitset represented by a Blueprint
int64, from 0 to 4294967295. Default: all bits. A primitive is included when
``camera_mask & surface_mask != 0``. Zero excludes every scene primitive,
including primitives without an authored surface. Environment background and
lighting retain their usual camera behavior. This is visual filtering, not a
change to collisions, illumination, shadows, or logical-camera detection.

Add the component displayed as ``Sensor Surface (Camera and LiDAR)`` to an
actor. Its public class remains ULidarSurfaceComponent for compatibility.
Set Configuration.SourceId, VisibilityMask and optional ComponentSelectors
(primitive names or tags), then call ApplySurface. Alternatively call
ConfigureSurface with the complete configuration. Empty selectors select all
current primitives of that actor. Reapply after adding primitives dynamically.
Overlapping registrations and unresolved selectors reject atomically.

For example, give the vehicle mask 1 and the scenery mask 2. Camera mask 2
captures scenery; mask 3 captures both. The separate Camera.bHideOwner control
can still exclude the sensor's owning actor. Unregistered primitives, disabled
surface registrations and removed registrations have the default all-bit mask.

The existing headless API is SensorWorldSubsystem.SetLidarSurface /
RemoveLidarSurface. Registrations commit once per new world physics boundary,
before sampling, and share one snapshot across vehicles at that timestamp.
Edits from callbacks wait until the next boundary. They do not mutate actor
visibility or restart the render target. Runtime sensor edits use the existing
Manager.ConfigureSensor transaction, cancelling obsolete pending captures.

In F4, select a camera and edit its Camera JSON, for example
``{"visibilityMask":2}``, then Apply. Negative, fractional, string and overflowing
values are rejected without partially applying the edit. Profiles retain the
mask and each image's calibration records its capture-time mask. SDF imports
``<camera><visibility_mask>2</visibility_mask></camera>`` with explicit diagnostics
for the source differences below. Existing profiles without the field use all bits.

Rendering behavior and source differences
----------------------------------------

RGB, depth, RGBD, thermal, segmentation and bounding-box captures use the common
capture-local hidden-primitive list. Wide-angle capture applies it to every cube
face. RGBD color, depth and point cloud therefore retain the same visibility
selection. Derived optical flow and optical tactile use the common capture path.
Noise, thermal properties and visual labels operate on the selected geometry.
An excluded foreground reveals whatever visible geometry is behind it.

The actual Ogre2 RGB and wide-angle passes honor camera masks. The pinned
depth/RGBD, thermal, segmentation and bounding-box custom passes ignore camera
masks, despite their gz-sensors wrappers setting them. Xovium intentionally
honors masks in all families; this is a native extension, not exact reproduction
of the ignored-mask behavior. All 32 bits are usable natively. Ogre2 limits
ordinary cameras to 0x3fffffff and strips particle bit 0x00100000 from ordinary
visuals. The reference also captures depth/RGBD and thermal excluding visual
bit 0x20000000 in their custom passes. Nondefault SDF masks disclose the
all-family filtering and reserved-bit differences where applicable.

Visibility does not add GPU LiDAR particle/deformation support and does not
convert camera output into a PX4 flight sensor. Existing camera, Real GPS and
dynamic terrain integrations remain independently configured.

Verification
------------

TestData/gazebo-camera-visibility-reference.json records seven actual Ogre2
camera families, eleven captures each, two occluding boxes with distinct
colors/labels/temperatures, runtime visual edits and reserved bits. Producer:
tests/gazebo/camera_visibility_reference.cpp; generator:
tests/gazebo/generate_camera_visibility_reference.py. Source and producer hashes
are included. This exercises the direct rendering API; wrapper behavior was
audited in the pinned source, not simulated by the reference executable.

CameraVisibilityConfiguration tests strict SDF/runtime validation and profiles.
CameraVisibilityRendered compares visible object identities for RGB/wide-angle,
records the ignored-mask upstream behavior and checks the native extension for
metric depth, labels, detections and physical temperature. It also checks zero
masks, high bits, removed/disabled registrations, immutable timestamps and an
unaffected ordinary camera. Visibility is compared by object identity, with
depth tolerance 1 mm and temperature tolerance 0.02 K; renderer-specific RGB
exposure and background values are not asserted equal. PanelCameraConfiguration
exercises the F4 path. GPU cases require a rendered/offscreen run; null-RHI
execution validates source fixtures and configuration without producing images.
