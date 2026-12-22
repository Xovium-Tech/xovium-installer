# Xovium Vision

The offline commands use Python 3.10+ and ship with the installer source tree. Run them from that tree. They leave the installed simulator untouched. Each output path must be new. No extra Python dependencies are required. The optional optics command needs the trusted native camera library built below.

## Inspect an Unreal capture

In XoviumSensors, record a typed session with an enabled RGB8 or RGBD camera. Finish the file in F4 before reading it. Keep the original `.xovrec` for depth, masks, point clouds and other measurements.

```bash
python3 -B tools/vision.py unreal flight.xovrec -o frames
python3 -B tools/vision.py inspect frames
```

`unreal` reads a native recording or the `records.jsonl` directory exported by the existing `XoviumSensors/Tools/xovrec.py`. Use `--sensor-id` and `--vehicle-id` for exact matches. Only color planes from RGB8 and RGBD enter the dataset. Depth metadata points to the source measurement. Mono and Bayer images are skipped. The reader checks the session footer and record counts. Native input also has per-record CRC checks.

## Produce runway references in Unreal

Assign a single semantic class to the **entire runway surface** and a different class to the background. Place an undistorted RGB8 camera and a segmentation camera at the same pose with identical projection and resolution. Trigger them together using the sensor manager. Include both sensors in the typed recording. Use the actual IDs and class from your project in place of `front`, `runway_mask` and `7` below.

```bash
python3 -B tools/vision.py unreal approach.xovrec --sensor-id front -o approach
python3 -B tools/vision.py runway-labels approach.xovrec --sensor-id front --mask-id runway_mask --label 7 -o truth.jsonl
```

The label command requires the native recording. It matches vehicle and capture time, validates the paired cameras and reads `LabelsRgb8` from semantic or panoptic segmentation. Asynchronous delivery is allowed. At row `floor(3 × height / 4)`, the reference is the midpoint between the first and last zero-based column of one contiguous runway segment. Zero coverage is `null`. Gaps or multiple runway instances on the scanline are ambiguous and stop the export. Adjacent instances with one shared semantic label cannot be distinguished without instance IDs. A dataset with no visible runway samples has no positive accuracy estimate.

The tool warns about increases in reported skipped captures. It cannot infer a missing pair when both streams skip silently. An overlay or additional geometric warp may invalidate alignment. Use the clean geometry for visible-centre evaluation. If assessing robustness to camera shake against a fixed *ideal* projection, name that target explicitly.

## Read Gazebo frames

Build the matching `gz-gstreamer-realistic-camera-plugin` development branch with tests enabled. The installed v0.4.0 does not gain these features automatically. For a short run, execute the following from the camera plugin's Git checkout. This example uses Harmonic and a build in `build-harmonic`.

```bash
capture=$(mktemp -d)
python3 examples/airfield.py harmonic --lighting dusk --water-only > "$capture/airfield.sdf"
GZ_SIM_SYSTEM_PLUGIN_PATH="$PWD/build-harmonic${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}" \
  XOVIUM_RGB_DIR="$capture" XOVIUM_RGB_LIMIT=30 XOVIUM_RGB_ONLY=1 \
  gz sim --force-version 8 -s -r "$capture/airfield.sdf"
```

Stop after both cameras reach their capture limits. `day`, `dusk` and `night` vary illumination in this example. `--water-only` isolates droplets from other camera effects. The same commands work with Jetty using `jetty`, `build-jetty` and major `10`. Back in the installer checkout, inspect `"$capture/clean-5604"` and `"$capture/wet-5606"` separately. Data comes from the RGB worker before H.264 encoding. Delivery time is unavailable. Frame drops are possible when storage is slow. Capture times, independent of the GStreamer presentation clock, identify the available images.

## Check the authored camera

In a checkout of the matching Model Editor branch, run the commands below. The profile describes enabled pinhole cameras from the authoring workspace. The example assumes sibling repositories.

```bash
work=$(mktemp -d)
./run.sh --cli import ../xovium-installer/backend/assets/model-library/cessna.xovmodel --workspace "$work/cessna"
./run.sh --cli camera-profile --workspace "$work/cessna" > "$work/profile.json"
```

From the installer, run `python3 -B tools/vision.py check-profile frames "$work/profile.json"` on images from **that same model**. An unrelated example camera will fail. Matches use a stable ID or unique camera name. All recorded streams must match. A subset of the profile is allowed. Width, height and horizontal focal length are checked, with default tolerance 0.5 px for focal length. Actual rate, mounting, distortion and hardware calibration need separate verification.

## Apply one camera model to multiple data sources

Build the standalone native library once with CMake, C++17 and OpenCV 4. Gazebo and GStreamer are optional for this target. From the installer checkout with the camera source next to it, run the commands below.

```bash
cam=../gz-gstreamer-realistic-camera-plugin
cmake -S "$cam" -B "$cam/build-effects" -DXOVIUM_EFFECTS_ONLY=ON
cmake --build "$cam/build-effects" -j2
python3 -B tools/vision.py optics frames --library "$cam/build-effects/libxovium_camera.so" \
  --sigma-px 0.65 --drops 18 --seed 13 -o wet
```

Use only a library you built or trust. Each camera keeps independent state and requires increasing capture times. With `--drops` the layer uses the recorded pinhole focal length, or a provided `--focal-px`. The optional `--shake-px` defaults to zero. The preset has an initial droplet pattern and no added rainfall or measured vehicle motion. It preserves keys and original acquisition timing. These measurements describe the source, excluding offline processing time. Use clean input to avoid stacking treatments. The tool rejects a second offline pass on its own output.

## Score a detector

Give the detector only the RGB inputs. In a separate process, write one prediction for every frame. For example, the following adapter assumes an existing `detect_center` callable that accepts RGB bytes, dimensions and a row number and returns a column or `None`. Put `backend` on `PYTHONPATH`.

```python
from xovium_vision.dataset import read_frames
import json

def predict(folder, output, detect_center):
    with open(output, "x", encoding="utf-8") as stream:
        for frame in read_frames(folder):
            x = detect_center(frame.rgb, frame.width, frame.height, 3 * frame.height // 4)
            row = dict(vehicle_id=frame.vehicle_id, sensor_id=frame.sensor_id,
                       capture_ns=frame.capture_ns, center_x_px=None if x is None else float(x))
            print(json.dumps(row, allow_nan=False), file=stream)
```

Run the following command twice with different prediction files to compare versions on the same input. Ground truth can come from Unreal or external annotations with the same four fields. In JSONL the absence of a detection must be an explicit `null`. Use integer nanoseconds end to end.

```bash
python3 -B tools/vision.py score approach --truth truth.jsonl --predictions predictions.jsonl --tolerance-px 5 --strict
```

The score is per vehicle and camera. Miss and correct rates use visible references as the denominator. False positives use absent references. Mean absolute error and nearest-rank p95 include all matched centres. Recovery runs measure time from a visible miss or outlier to the next within-tolerance result during uninterrupted visibility. A break in visibility ends an unrecovered run. Undefined statistics are `null`. Missing, duplicate or unrelated samples invalidate the input. Exit code 0 indicates successful evaluation, 1 signals a violation when `--strict` is selected, and 2 signals an input or configuration error.

## Capture a FlightGear trajectory

```bash
extra=$(python3 -B tools/vision.py flightgear-args "$PWD/flight.csv" --hz 30) &&
  FG_ARGS_ADD="${FG_ARGS_ADD:-} $extra" "$XOVIUM_PREFIX/scripts/run.sh" flightgear --model cessna
python3 -B tools/vision.py flightgear flight.csv -o trajectory.jsonl
```

This optional Generic Protocol requests a local CSV of vehicle states at 30 Hz. It keeps existing launcher options. Use a new file without commas and finish the flight before converting. Records contain simulation time in nanoseconds, latitude and longitude in degrees, MSL altitude in metres, roll, pitch and heading in degrees. Repeated times are retained. The renderer must provide camera extrinsics and exposure times separately. There is no automatic trajectory playback in Unreal yet.

## Dataset contract and verification

One directory represents one run. Each row of `frames.jsonl` references a local, tightly packed, row-major `.rgb` file. The required fields are `sensor_id`, `capture_ns`, `width`, `height` and `rgb`. Optional fields are `vehicle_id` (default empty), `delivery_ns`, `format` (RGB8), `metadata` and `sha256`. The Python writer includes SHA-256 for each image. The primary key is the vehicle, sensor and capture time within the run. Bounds are 256 MiB per frame and 1 MiB per JSONL line. All readers are streaming. Consume each iterator to completion to check the full recording.

From the installer Git checkout use the following commands. The second test requires a full camera build with tests and a compiled Model Editor CLI. Omit `--recording` if no local Unreal file is available.

```bash
XOVIUM_TEST_CAMERA_LIB="$cam/build-effects/libxovium_camera.so" python3 -B -m unittest discover -s tests -p 'test_vision*.py'
python3 -B tests/vision_cross_repo.py --camera-build "$cam/build-harmonic" \
  --model-tool ../xovium-model-editor/.build/backend/xovium-model-tool --recording flight.xovrec
```
