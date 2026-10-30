Bounding-box camera
===================

Implementation target: Unreal Engine 5.6.1 (CL 44394996), gz-sensors 10.1.1,
gz-rendering 10.0.2 and gz-math 9.3.0. See gazebo-source-lock.json for commits.
Native static/procedural capture and reference comparison are implemented.
The ecosystem integration remains in development; see implementation-status.json
for validation gates and outstanding work. This sensor does not feed PX4.

Contract
--------

``BoundingBoxCamera`` / ``boundingbox_camera`` uses the existing manager, physics
scheduler, visual-label registry, typed bus, profiles and F4 panel. Add Sensor
Label components to world actors. Components on the same labeled actor share
one object identity; component selectors can limit the participating meshes.
The existing camera, Real GPS and dynamic terrain integrations remain separate.

Three modes follow Gazebo's bounding-box sensor:

* ``Visible2D`` (SDF ``visible_2d``, ``visible_box_2d`` or ``2d``): min/max pixel
  indices of the visible portion. Maxima are inclusive; a one-pixel detection
  has zero extent. Occlusion reduces the visible box.
* ``Full2D`` (SDF ``full_2d`` or ``full_box_2d``): project the complete vertices
  of each visible primitive and merge within its object group. Extrema are
  fractional pixels, clamped to [0,width-1] / [0,height-1].
* ``Oriented3D`` (SDF ``3d``): one visible primitive uses its scaled local bounds
  and orientation; several visible primitives use a PCA box over their vertices.

All modes require visible pixels. Fully hidden parts do not enlarge full or 3D
boxes. Class 255 is background; class 0 is valid, unlike a typical segmentation
background convention. The optional class allowlist and minimum-visible-pixel
filter are native extensions. Empty allowlist means all classes except 255.
Object keys, class/instance IDs and vehicle/sensor routing remain separate.

3D output uses sensor-local FRD metres. ``BoxToSensorFrd`` rotates the box's
local axes into the sensor. The reference Ogre view frame is (right,up,back):
FRD = (-z,x,-y). ``OgreBoxRotationToFrd`` also converts local FLU box axes to
FRD. Quaternion signs and PCA axis signs are not unique; compare box corners.
2D output is image pixels, not normalized coordinates. ``VisiblePixels`` is a
pixel count, not an estimated confidence or distance.

A frame contains boxes, effective calibration, capture pose, capture timestamp,
delivery timestamp and skipped-capture count. Optional RGB8 comes from a second
ordinary scene capture at the same boundary, with optional green rectangle or
wireframe overlays. Both readbacks must complete before the frame publishes.
Disable, reset and configuration changes discard pending frames. One in-flight
frame bounds memory; readback delays skip captures instead of growing a queue.
No sensor has its own Tick. Blueprint callbacks remain on the game thread.

Native geometry and differences
-------------------------------

Visible2D uses the same depth-tested label renderer as segmentation and supports
its renderable primitives. Full2D/Oriented3D read static mesh LOD0 positions/indices,
ordinary/hierarchical instanced meshes, bone-skinned meshes and visible
procedural sections. Static meshes in cooked builds need Allow CPU Access;
skinned meshes must retain CPU positions, weights and triangle indices. A
visible unsupported primitive produces a diagnostic and no partial frame.
A hidden unsupported primitive does not invalidate a frame.
Custom providers can supply immutable geometry through the Blueprint builder.
Do not treat unsupported geometry as an axis-aligned substitute.

Immutable local mesh buffers are cached; transforms are snapshotted at capture.
Only visible parts are transformed into camera coordinates after readback.
Procedural sections are copied at capture time so later deformation cannot
change a pending frame. Mesh replacement and render-data/lighting-GUID changes invalidate the cache.
Call Invalidate Geometry Cache after editing a vertex buffer in place.

An instanced component is one labeled compound visual. Its capture snapshots
all instance transforms; vertex expansion occurs after readback only if that
component contributed pixels. Full/3D boxes include all its instances, including
occluded ones, just as one compound source mesh includes all its vertices.
Per-instance labels/detections are not implied: use separately labeled mesh
components for that granularity. A single instance retains its own oriented
mesh box; multiple instances use the compound component-local box. Dynamic
instance edits/removal affect subsequent captures, including HISM tree updates.

Skinned capture samples the component's completed bone matrices and active
skin-weight buffer at the capture boundary, using UE's CPU skinning helper.
Visible sections are copied into immutable geometry. It does not switch the
mesh into CPU rendering or stall for GPU skinning. Applications must complete
pose updates before submitting the sensor boundary; no extra animation Tick
is introduced. Active morph targets, external GPU morph sets, mesh deformers
and cloth simulation produce explicit Full2D/Oriented3D diagnostics because
their final vertex positions are not read by this path. Visible2D continues
using their rendered masks. Custom providers can publish complete deformed
geometry through the existing builder.

The pinned Ogre2 source reads first-LOD position buffers and node transforms
for full/grouped boxes. Those functions do not apply skeletal matrices.
Native bone-skinned geometry follows the current pose. The added actual-source
comparison therefore uses identical final surfaces: source compound/baked
unit cubes and native instances/a bone-translated skeletal cube normalized to
one metre about its imported bounds. This checks equivalent geometric outputs,
not upstream skeletal-animation fidelity. The 18-case fixture covers all
three box modes, instance/component rotations, nonuniform scales and occlusion.
Acceptance is 1e-4 pixels for projected bounds and 2e-4 m for physical box
corners. In the measured 54-frame run, maximum errors were 1.37e-5 pixels
and 1.05e-6 m. Lifecycle tests additionally cover ISM/HISM edits/removal,
changing bone poses during readback and hidden skeletal sections.

The native Full2D projection clips intersecting triangles at the near plane and
retains viewport-spanning objects. This corrects source behavior that can drop
large visible objects or project vertices behind the camera. It bounds both
pixel axes safely. Unreal uses standard image-space intrinsics skew; the pinned
Ogre projection has the opposite skew sign. Effective calibration reports the
actual rendered pinhole, correcting upstream default CameraInfo focal metadata.
The comparison captures give exact visible pixel bounds, projected cube bounds
within 0.000023 pixels (after correcting the source out-of-range final row), and
3D centres/sizes/corners within 0.0002 metres. Different sphere tessellations
produce up to 0.0423 pixels of difference in full projected bounds.
PCA depends on the supplied vertices, including duplicate vertex weighting.
Grouped reference cubes use procedural geometry with the same corner weights;
the UE BasicShapes cube has a different imported vertex-duplication pattern.
Overlay lines include their final endpoint and retain near-crossing 3D edges,
correcting missing source endpoints and skipped near-crossing wireframes.
Underlying scene shading is Unreal rendering, not byte-identical Ogre RGB.

As with segmentation, translucent surfaces are temporarily opaque in label
captures; original materials and stencil settings are restored before returning.
Material-driven vertex displacement is not reproduced by that override. RGB
uses the normal material. Image noise, point clouds and non-RGB8 encoding are
rejected for this source sensor contract. Renderer-free operation reports a GPU
capture diagnostic; it does not invent detections. Pure geometry calculations
remain available without a renderer.

Blueprint use
-------------

The shipped BP_BoundingBoxCamera derives from BoundingBoxSensorComponent, and
DA_GenericBoundingBoxCamera binds that class to the native defaults. Use Sensor
Manager -> Add Sensor with that definition/class and the complete configuration.
The inherited On Sample Sensor implementation captures and publishes. A subclass
that overrides this event must call Parent: On Sample Sensor to keep native
sampling. Do not also publish the same native frame manually.

For a custom geometry provider, override On Sample Sensor instead:

1. Snapshot labeled primitives and camera-relative FRD geometry at State.TimeUs.
   Each primitive has a unique PrimitiveToken. Parts of one object share the
   same ObjectKey, ClassId, InstanceId and registry CaptureToken.
2. Supply row-major visible primitive Tokens (zero background), geometry and
   State.TimeUs to Build Bounding Box Frame. Connect success to the next step;
   report Error and stop on failure. Full2D near clipping requires TriangleIndices.
3. If configured to publish RGB, assign same-boundary RGB8 bytes to Measurement.
   Connect Annotate Bounding Box Image only when bDrawBoxes is enabled.
4. Set CapturePositionNedM and CaptureFrdToNed from the snapshot/mount. Connect
   Measurement to Publish Bounding Box Measurement. The manager stamps routing
   and delivery time and rejects invalid, stale or unscheduled publication.

Subscribe to Sensor World Subsystem -> On Bounding Box Measurement. Select by
VehicleId plus SensorId, not SensorId alone. Native subscribers can use
OnNativeBoundingBoxMeasurement. Remove Sensor during a callback cancels further
publication/capture; destruction occurs between sampling passes.

Runtime configuration
---------------------

F4 -> Add type ``boundingbox_camera`` -> select the sensor. Camera JSON supplies
intrinsics/clip/image settings; Bounding boxes JSON supplies mode, classes,
minimumVisiblePixels, bPublishImage and bDrawBoxes. For detection-only output,
set both bPublishImage and bDrawBoxes false. All edits validate before applying.
Live diagnostics show units, IDs, timestamps, image bytes and skipped captures;
the preview shows the published RGB annotation. Saved/SensorProfiles preserves
the complete configuration and class/definition references without modifying
.xovmodel files. SDF aliases above describe the target schema; the strict SDF
importer is a separate pending work item and is not implied by this native API.

Reference data
--------------

TestData/gazebo-bounding-box-reference.json contains 144 transport frames from
48 actual Ogre/Gazebo cases: all three modes with occlusion, rotated/scaled
meshes, frustum and near/far clipping, background labels, transparency, grouped
visible/hidden parts, a sphere, custom calibration, sensor pose and motion.
Provenance includes source pins and producer hashes. The development executable
and generator live in tests/gazebo. Runtime and release packages include the
fixture but do not depend on Gazebo libraries.
