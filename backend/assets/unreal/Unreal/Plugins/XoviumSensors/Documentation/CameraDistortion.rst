Brown camera distortion
=======================

The native RGB camera supports the Brown / plumb-bob image distortion implemented
by gz-rendering 10.0.2's **Ogre** renderer. The pinned **Ogre2** renderer does not
implement that pass: gz-sensors warns and leaves its image unchanged. This is an
explicit renderer choice within the same Gazebo Jetty release, not a claim that
Ogre2 produces distorted images. Unreal Engine remains 5.6.1.

Configuration
-------------

In F4 select a Camera, edit its Camera JSON and set ``distortion``::

  {
    "bApplyToImage": true,
    "k1": -0.2,
    "k2": 0.01,
    "k3": 0.001,
    "p1": 0.003,
    "p2": -0.004,
    "center": {"x": 0.5, "y": 0.5}
  }

This object is the value of ``camera.distortion``, not the complete sensor
configuration. Preserve other camera fields when editing the JSON. Coefficients
are dimensionless; center coordinates are normalized image coordinates. The
calibration stores named coefficients. ROS / Gazebo plumb-bob array order is
``[k1, k2, p1, p2, k3]``.

``bApplyToImage=false`` retains calibration metadata and produces the ordinary
image. This also reproduces the pinned Ogre2 distinction between published
coefficients and an unwarped image. All coefficients within 1e-6 of zero skip
the GPU pass, matching Ogre's equality tolerance. New cameras default to no
distortion.

SDF ``camera/distortion`` imports all five coefficients and center. Nonzero
coefficients activate the Ogre-compatible pass for ordinary RGB / monochrome /
Bayer cameras, with an import warning naming the renderer difference. Depth,
RGBD, wide-angle and other camera families retain coefficients as metadata with
an explicit warning. Their image application flag must remain false. Optical
flow uses its existing pinhole projection; SDF imports of Classic optical-flow
cameras with nonzero Brown coefficients are rejected explicitly. A Brown pass is not silently applied
to point clouds, labels, boxes, temperature codes, fisheye rays or flow vectors.

An active map supports dimensions up to 2048 by 2048. Coefficients must be finite
and within [-1000, 1000], and center coordinates within [0,1]. The Ogre map's
effective angle must be below pi - 1e-4; some very wide landscape views exceed
this even though their declared HFOV is below pi. Invalid edits are rejected
before changing the active configuration. These resource and numerical bounds
are explicit native limits.

Blueprint and runtime behavior
------------------------------

Use the existing ``BP_RGBCamera`` / native CameraSensorComponent and manager.
Connect ``Get Sensor -> Get Configuration -> Break Sim Sensor Configuration``;
edit its Camera/Distortion fields with ``Set Members in Camera Distortion`` and
``Set Members in Camera Configuration``, then pass the complete configuration
to ``Configure Sensor``. Read its return value and the manager's LastError.
Use ``Get Camera Calibration`` on delivered images to obtain the coefficients
and image-application flag. ``Pixel Ray Frd`` returns the ray through the applied
lookup map, including crop, in sensor-local forward/right/down coordinates.
It returns zero if an active distortion map has not been prepared by the manager.

The reusable ``Build Color Image`` node encodes pixels already captured by the
caller; it does not warp an external image a second time. Native capture applies
the warp on the GPU before its asynchronous readback. The capture texture and
immutable image bytes both contain the warp; subsequent configurable image
noise remains the existing CPU publication stage. The selected noise algorithm
is the documented Ogre2-compatible image noise, so combining that noise with
the Ogre Brown pass is a native combination rather than a single upstream
renderer pipeline.

Configuration changes prepare an immutable inverse map before the sampling
boundary. Rate, seed, name and mount edits reuse it. Coefficient or center edits
replace the map texture and material instance, reusing the scene capture target
when dimensions and capture mode are unchanged. Pending old captures are
cancelled at the boundary. Enable/disable, removal during publication, profile
replacement and teardown use the existing manager lifecycle. Headless sessions
can configure, import, save and inspect calibration without constructing a
widget or fabricating image data. Recording carries the new reflected calibration
fields automatically.

Only the sensor's SceneCapture gets ``M_SensorBrownDistortion``. The player camera
and simulation viewport are not assigned this material. F4 remains the sensor
panel binding; Unreal's conflicting detail-lighting debug binding stays removed.

Reference algorithm and limits
------------------------------

The map matches OgreDistortionPass.cc: square size max(width,height), its float
vertical-FOV/aspect focal convention, forward Brown mapping rounded to map
texels, preference for inputs nearer the distortion center, half-texel offsets,
and eight-neighbor interpolation of holes. Empty isolated holes map to (0,0),
as in Ogre. Negative k1 enables its automatic corner-based crop; an invalid
crop falls back to identity. This reproduces the source map, including its
quantization, rather than replacing it with a continuous inverse lens solve.
Pinhole matrices describe the pre-warp image; distortion and crop must be
considered when interpreting final image coordinates.

The Unreal post-process material performs bilinear map and image sampling after
tonemapping, and accounts for Ogre's black source-image border. Its scoped view
state enables post-process materials for scheduled captures while disabling
eye adaptation, temporal AA and motion blur for that capture; component flags
are restored immediately after queuing it. Different scene
rendering, antialiasing and color pipelines can still change image pixels.
Use the per-pixel calibrated ray for geometric calculations.

``tests/gazebo/brown_camera_reference.cpp`` runs the actual installed, pinned
CameraSensor and Ogre pass, reads its GPU map texture, calls its public forward
distortion method and captures plain/distorted colored geometry. The fixture
``TestData/gazebo-brown-camera-reference.json`` records source and producer hashes.
Cases cover barrel, pincushion, tangential, off-center, portrait and square
images. The ``Xovium.Sensors.CameraBrown`` automation group compares complete
maps and forward coordinates, validates SDF/profile/atomic edits, and exercises
real GPU captures, runtime changes, headless diagnostics and callback removal.
Map tolerance is 1e-6 in normalized UV; forward model tolerance is 1e-12.
Actual Ogre image lookup must average less than 0.2 byte levels of error, with
fewer than 0.1% of channels exceeding eight levels. Native GPU captures must
average less than one byte level, with fewer than 1% exceeding eight levels;
these thresholds allow interpolation and renderer edge differences. Each image
test also requires a visible geometric change, so an ignored pass cannot pass.

Licensing: the adapted map algorithm retains its 2021 Open Source Robotics
Foundation Apache-2.0 notice. See ``ThirdParty/NOTICE`` and
``ThirdParty/Gazebo-Apache-2.0.txt``. Gazebo libraries are reference-test
dependencies, not Unreal runtime dependencies.
