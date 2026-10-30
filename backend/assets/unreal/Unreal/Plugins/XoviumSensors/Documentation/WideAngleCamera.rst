Wide-angle camera: native lens capture
======================================

Target: UE 5.6.1, gz-sensors 10.1.1 and gz-rendering 10.0.2 Ogre2.
Exact source pins and license notices ship with the plugin. This extends the
existing sensor manager, scheduler, image bus and profile format. It does not
embed Gazebo or replace the existing camera or terrain integrations. Output is
simulation-only.

Capture and configuration
-------------------------

UWideAngleSensorComponent renders six square, 90-degree native views at the same
physics snapshot. The six-face GPU readback is asynchronous and bounded to one
pending capture. The cached lens lookup blends sRGB faces in linear light,
applies the source's radial cutoff fade and encodes RGB8, Mono8 or Mono16.
Monochrome uses the linear red channel, matching Ogre2, rather than weighted
luminance. Every frame includes capture and delivery times, capture pose, skipped
capture count and the complete lens calibration. No per-component Tick is used.

WideAngle.Model selects Gnomonic, Stereographic (default), Equidistant,
EquisolidAngle, Orthographic or Custom. The radial map is
``r = C1 * f * fun(theta / C2 + C3)``. Custom functions are Sin, Tan and Identity.
When bScaleToHorizontalFov is enabled, f normalizes the half horizontal FOV to
radius one. CutoffAngleRad is measured from the optical axis; EnvironmentSize
is the resolution of each cube face, independent of output width and height.
Supported face sizes are powers of two from 16 to 2048. Finite, positive,
invertible lens branches are validated before accepting a configuration.

Camera.NoiseMean and NoiseStdDev retain the Gazebo image-shader semantics.
Gaussian perturbation is transformed by signed abs(z)^2.1 in linear light.
Noise is applied to face samples before stitching and intermediate RGBA8
quantization. Three deterministic random offsets are shared across all six faces
per image. Runtime noise/rate/seed edits preserve the random stream; Reset adopts
the configured seed. Changes discard obsolete pending frames. Lens/output edits
rebuild the lookup; only environment-size changes reallocate face targets.

F4 and Blueprint use
-------------------

In F4 choose wide_angle_camera, then Add Sensor. The ordinary image controls
set width, height, FOV, clips, mount, rate and camera noise/format. The wide-angle
JSON control edits the lens; for example::

  {"model":"Equidistant","bScaleToHorizontalFov":true,
   "cutoffAngleRad":1.5707963267948966,"environmentSize":256}

Invalid edits leave the complete active configuration intact. The panel displays
live images and capture/delivery/skipped diagnostics. Save/Load stores the lens,
all camera options and Blueprint/definition references under Saved/SensorProfiles;
model source files remain unchanged. Null RHI can configure, save and evaluate
rays or synthetic frames, but reports native GPU capture as unavailable.
Offscreen GPU sessions support the normal image stream.

BP_WideAngleCamera derives from UWideAngleSensorComponent. DA_GenericWideAngleCamera
selects that class and the default configuration. Blueprint connection examples:

* Sensor Manager -> Add From Definition (DA_GenericWideAngleCamera) -> returned
  stable SensorId. The inherited sampling callback performs native capture.
* Sensor World Subsystem -> Bind Event to On Image Measurement -> Break Image
  Measurement -> filter VehicleId and SensorId -> Pixels / Calibration / TimeUs.
* Wide-angle component -> Get Lens Ray (PixelX + 0.5, PixelY + 0.5) -> success,
  DirectionFrd and EdgeWeight. DirectionFrd is a unit direction in sensor-local
  forward/right/down. False means no valid visible ray. Pixel coordinates here
  are continuous, so supply centres explicitly for integer pixel indices.
* Project Direction (DirectionFrd) -> success, Pixel and normalized Radius.
  This checks lens/image visibility, not scene occlusion. A custom offset can
  map the exact forward direction to a ring; that has no unique pixel and returns
  false. The optical-centre inverse is explicitly defined as forward.
* An authored Blueprint sampling override may supply six FWideAngleFaceImage
  arrays in forward/right/back/left/up/down order -> Build Wide Angle Frame
  (same physics State) -> Branch success -> Publish Image Measurement. Use this
  instead of the inherited capture callback for that override, so each pass
  publishes at most once. Each face contains EnvironmentSize squared sRGB pixels.
* Configure Sensor -> next physics boundary -> new lens configuration; Set Sensor
  Enabled(false) pauses; true resumes with a fresh capture; Reset resets random
  state/counters; Remove Sensor cancels callbacks before releasing resources.

New Blueprint classes are authored in Unreal Editor; runtime creation instantiates
existing compiled classes. Get Camera Calibration marks bWideAngle=true and
supplies Lens. Pinhole Intrinsics/Projection are compatibility metadata and must
not be used to calculate fisheye rays.

Actual-source findings and explicit differences
----------------------------------------------

The fixture generator tests 30 scenarios and records 90 actual transport frames:
five lens presets, custom functions, unscaled lenses, cutoff/environment size,
220/300-degree FOV (including rear/up/down views), translated/rotated mounts, movement and runtime lens/FOV/cutoff
edits, empty scenes, Gaussian noise, mean noise, monochrome formats, odd image
sizes, calibration metadata, distortion, clipping and square images.

* WideAngleCameraSensor ignores SDF scale_to_hfov, cutoff_angle and env_texture_size
  in this pinned release. Their renderer APIs work. The fixture records which
  runs apply renderer overrides, and compares their effective settings. Native
  configuration honors all three fields.
* Default wide-camera K/P metadata remains SDF's fx=fy=277, cx=160, cy=120,
  regardless of image resolution or lens. Custom intrinsic metadata is published
  without changing the fisheye mapping. PopulateInfo omits intrinsic skew.
  Native calibration separates this metadata from the actual lens rays.
* The source publishes plumb-bob distortion metadata, but its wide renderer does
  not apply it. Native custom radial lenses are functional; ordinary plumb-bob
  distortion remains a separate camera work item, not a claimed wide-lens effect.
* The source's first noisy image uses material defaults: PreRender runs before
  the Gaussian material is created. Subsequent frames use the configured values.
  Native noise is configured from the first frame. Distribution comparisons use
  128 source frames after initialization (393216 red-channel samples) and do not
  expect identical RNG samples.
* The source divides by zero at the optical centre and evaluates asin outside
  its domain for some corner pixels. Those undefined shader results can sample
  unrelated cube faces. Native centre rays point forward; invalid lens pixels
  are black. Exact-forward projection with nonzero custom offset is ambiguous.
* Source camera antialiasing and cube rasterization differ from Unreal's six
  captures. Geometry comparisons separately check colored marker locations and
  image-code differences; they do not treat an empty matching background as
  sufficient evidence of camera correctness.

Validation results are recorded in implementation-status.json. This documentation
specifies the implementation and comparison scope; it does not imply completion
of the remaining Gazebo sensor ecosystem.

Unreal's FinalColorLDR already applies its display curve. Face targets therefore
use non-sRGB hardware RGBA8 with explicit TargetGamma=2.2; enabling hardware sRGB
as well applies the curve twice. Reference test scenes disable Unreal film
tonemapping and eye adaptation to compare unlit colors. The 16-bit mono image
comparison reports differences in normalized 8-bit units; the separate synthetic
face test checks the codec bytes directly against Gazebo.

Validated local checkpoint
--------------------------

The native projection matched 629 actual source marker projections within
0.000036 pixels. All 2720 strong marker pixels in 84 rendered comparison frames
matched native geometry within one pixel. At most 3.581 percent of a frame's
pixels differed by more than three normalized 8-bit channel codes; this includes
rasterization edges and display-curve differences. Undefined source asin pixels
are excluded explicitly, rather than treated as valid scene samples. Codec
comparison from identical face bytes agrees within one byte.

The four-camera/two-vehicle benchmark delivered 116 complete 256x192 frames
at 30 Hz over one simulated second with 128-pixel faces and no skipped captures.
Maximum simulation capture-to-delivery latency was 36 ms. The report records
wall time including deterministic test-only GPU waits and excludes vehicle/PX4
advancement. Production readback remains asynchronous. Installed Cessna/rover
smoke tests at 250/1000 Hz each delivered 149 wide-angle images over five seconds
with the original 4 ms PX4 exchange intact. Full-ecosystem work remains open.
