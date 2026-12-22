"""Derive runway labels from registered UE colour and segmentation cameras."""
from collections.abc import Iterator
import math
import struct
import warnings

from . import unreal
from .core import VisionError, frame_key, json_text, rgb_size


_SEGMENTATION = "/Script/XoviumSensorCore.SegmentationMeasurement"


def _centre(mask, label):
    width, height = mask.get("Width"), mask.get("Height")
    size = rgb_size(width, height)
    pixels = mask.get("LabelsRgb8")
    if not isinstance(pixels, (bytes, memoryview)) or len(pixels) != size:
        raise VisionError("Expected a complete segmentation LabelsRgb8 plane")
    mode, background = mask.get("Mode"), mask.get("BackgroundLabel")
    if mode not in ("Semantic", "Panoptic"):
        raise VisionError("Expected Semantic or Panoptic segmentation")
    if type(background) is not int or not 0 <= background <= 255 or background == label:
        raise VisionError("Runway class must differ from the valid mask background")

    # FSegmentationMeasurement::ReadLabel uses the third channel for class in
    # both layouts. The optional ColoredRgb8 is a display palette, never IDs.
    start = (3 * height // 4) * width * 3
    scan = memoryview(pixels)[start:start + width * 3]
    left = right = instance = None
    for x, (low, high, category) in enumerate(struct.iter_unpack("BBB", scan)):
        if mode == "Semantic" and not low == high == category:
            raise VisionError("Invalid Semantic LabelsRgb8 class triplet")
        current = low + 256 * high if mode == "Panoptic" else None
        if current == 0 and category != background:
            raise VisionError("Foreground Panoptic label has no instance ID")
        if category != label:
            continue
        if left is None:
            left, instance = x, current
        elif x != right + 1 or current != instance:
            raise VisionError("Ambiguous runway: multiple intervals or instances on the scanline")
        right = x
    if left is None:
        return None
    objects = mask.get("VisibleObjects")
    if objects is not None and not any(
            obj.get("ClassId") == label and (instance is None or obj.get("InstanceId") == instance)
            for obj in objects if isinstance(obj, dict)):
        raise VisionError("Runway ID missing from VisibleObjects")
    return (left + right) / 2


def _numbers(mapping, keys):
    if not isinstance(mapping, dict) or any(
            type(mapping.get(k)) not in (int, float) or not math.isfinite(mapping[k]) for k in keys):
        raise VisionError("Missing or non-finite camera projection or capture pose")
    return tuple(mapping[k] for k in keys)


def _geometry(sample):
    calibration = sample.get("Calibration")
    if not isinstance(calibration, dict):
        raise VisionError("Missing camera calibration")
    distortion = calibration.get("Distortion", {})
    if (calibration.get("bWideAngle", False) is not False or not isinstance(distortion, dict)
            or distortion.get("bApplyToImage", False) is not False):
        raise VisionError("Runway masks require undistorted pinhole cameras")
    effective = _numbers(calibration.get("Effective"), ("Fx", "Fy", "Cx", "Cy"))
    if min(effective[:2]) <= 0:
        raise VisionError("Invalid camera focal length")
    # IDs identify two different sensors. All recorded projection and visibility
    # settings must agree. Keep no views into the binary record after matching.
    projection = {k: v for k, v in calibration.items() if k != "OpticalFrameId"}
    json_text(projection)
    position = _numbers(sample.get("CapturePositionNedM"), "XYZ")
    rotation = _numbers(sample.get("CaptureFrdToNed"), "XYZW")
    if not math.isclose(math.hypot(*rotation), 1.0, abs_tol=1e-6):
        raise VisionError("Invalid capture quaternion")
    # q and -q represent the same orientation.
    if next(component for component in rotation if component) < 0:
        rotation = tuple(-n for n in rotation)
    return sample["Width"], sample["Height"], projection, position, rotation


def runway_labels(path, *, sensor_id, mask_id, label, vehicle_id=None) -> Iterator[dict]:
    """Pair RGB8 and mask samples by vehicle and capture time in a native .xovrec.

    At row floor(0.75 * height), the centre is the mean of the first and last
    zero-based pixel indices of one continuous runway-class interval. No such
    pixels gives null. Consume all labels to detect unmatched samples and file
    errors. Different GPU delivery times do not affect correspondence.
    """
    for name in (sensor_id, mask_id):
        frame_key(name, 0, "" if vehicle_id is None else vehicle_id)
    if sensor_id == mask_id:
        raise VisionError("Select distinct RGB and mask sensors")
    if type(label) is not int or not 0 <= label <= 255:
        raise VisionError("Runway label must be an integer from 0 to 255")

    pending, sizes, counters = {}, {}, {}
    paired, warned = set(), set()
    records = unreal._native_records(path)
    try:
        for row in unreal._measurements(records, (unreal._IMAGE, unreal._RGBD, _SEGMENTATION)):
            vehicle, sensor = row["vehicle"], row["sensor_id"]
            if sensor not in (sensor_id, mask_id) or (vehicle_id is not None and vehicle != vehicle_id):
                continue
            mask = sensor == mask_id
            if mask != (row["type"] == _SEGMENTATION):
                raise VisionError(f"Unexpected measurement type for {sensor}")
            data = row["data"]
            capture = row["time_us"] * 1000
            key = frame_key(sensor_id, capture, vehicle)
            if key in paired or (key in pending and pending[key][0] == mask):
                raise VisionError(f"Duplicate runway sample for {key}")
            if mask:
                delivery = data.get("DeliveryTimeUs")
                unreal._check_sample(data, row, delivery)
                if delivery is not None and delivery < row["time_us"]:
                    raise VisionError("Mask delivered before its capture")
                centre = _centre(data, label)
                sample = data
            else:
                if unreal._frame(row, None) is None:
                    raise VisionError(f"Expected RGB8 from {sensor_id}")
                sample = data["Color"] if row["type"] == unreal._RGBD else data
                centre = None
            skipped = data.get("SkippedCaptures")
            if skipped is not None:
                if type(skipped) is not int or skipped < 0:
                    raise VisionError("Invalid SkippedCaptures counter")
                route = (vehicle, sensor)
                if skipped > counters.get(route, skipped) and route not in warned:
                    warnings.warn(f"SkippedCaptures increased for {route}. Labels only cover recorded pairs.",
                                  RuntimeWarning, stacklevel=2)
                    warned.add(route)
                counters[route] = skipped

            geometry = _geometry(sample)
            if sizes.setdefault(vehicle, geometry[:2]) != geometry[:2]:
                raise VisionError(f"Runway image dimensions differ for {vehicle}")
            other = pending.pop(key, None)
            if other is None:
                pending[key] = (mask, geometry, centre)
                continue
            if other[1] != geometry:
                raise VisionError(f"Camera projection or capture pose differs for {key}")
            paired.add(key)
            yield dict(sensor_id=sensor_id, vehicle_id=vehicle, capture_ns=capture,
                       center_x_px=centre if mask else other[2])
    except VisionError:
        raise
    except (OSError, ValueError, TypeError, OverflowError) as exc:
        raise VisionError(f"Cannot read Unreal recording {path}: {exc}") from exc
    finally:
        records.close()
    if pending:
        raise VisionError(f"Missing RGB or mask partner for {next(iter(pending))}")
    if not paired:
        raise VisionError("No matching RGB and mask samples")
