"""Score the runway centre at 75% of image height, independently per camera."""
from itertools import groupby
import math
import sys

from .core import VisionError, frame_key
from .dataset import records


def _centres(path, widths):
    required = {"sensor_id", "capture_ns", "center_x_px"}
    values = {}
    for line, row in enumerate(records(path), 1):
        try:
            if not required <= row.keys() <= required | {"vehicle_id"}:
                raise VisionError("Expected sensor_id, capture_ns, center_x_px and optional vehicle_id")
            key = frame_key(row["sensor_id"], row["capture_ns"], row.get("vehicle_id", ""))
            if key not in widths:
                raise VisionError(f"Unknown capture {key}")
            if key in values:
                raise VisionError(f"Duplicate capture {key}")
            x = row["center_x_px"]
            if x is not None and (type(x) not in (int, float) or not 0 <= x < widths[key]):
                raise VisionError(f"Expected null or 0 <= center_x_px < {widths[key]}")
            values[key] = x
        except VisionError as exc:
            raise VisionError(f"{path}:{line}: {exc}") from exc
    if len(values) != len(widths):
        missing = next(key for key in widths if key not in values)
        raise VisionError(f"{path}: missing capture {missing}. Use null for an absent centre")
    return values


def _score(camera, size, keys, truth, predictions, tolerance):
    absent = missed = false_positives = outside = 0
    errors = []
    first = lost_since = max_recovery = None
    losses = recovered = 0
    for key in keys:
        time = key[2]
        expected, estimate = truth[key], predictions[key]
        reason = error = None
        if expected is None:
            absent += 1
            # Reappearance after leaving the view starts a new observation.
            lost_since = None
            if estimate is not None:
                false_positives += 1
                reason = "false_positive"
        elif estimate is None:
            missed += 1
            reason = "missed"
        else:
            error = abs(expected - estimate)
            errors.append(error)
            if error > tolerance:
                outside += 1
                reason = "outside_tolerance"
            elif lost_since is not None:
                recovered += 1
                max_recovery = max(max_recovery or 0, time - lost_since)
                lost_since = None
        if reason is not None:
            if first is None:
                first = dict(capture_ns=time, reason=reason, truth_x_px=expected,
                             prediction_x_px=estimate, error_px=error)
            if expected is not None and lost_since is None:
                losses += 1
                lost_since = time

    errors.sort()
    matched = len(errors)
    visible = matched + missed
    correct = matched - outside
    return dict(
        vehicle_id=camera[0], sensor_id=camera[1], width=size[0], height=size[1],
        frames=visible + absent, visible=visible, absent=absent, matched=matched,
        missed=missed, false_positives=false_positives, correct_within_tolerance=correct,
        outside_tolerance=outside,
        miss_rate=missed / visible if visible else None,
        false_positive_rate=false_positives / absent if absent else None,
        correct_rate=correct / visible if visible else None,
        mae_px=math.fsum(errors) / matched if matched else None,
        p95_px=errors[math.ceil(0.95 * matched) - 1] if matched else None,
        first_violation=first, recovered_runs=recovered, unrecovered_runs=losses - recovered,
        max_recovery_ns=max_recovery)


def evaluate(frames, truth_path, predictions_path, *, tolerance_px=5.0) -> dict:
    """Join both JSONL files exactly by vehicle, sensor and capture nanoseconds.

    A null centre means absent in truth or undetected in predictions. MAE and
    nearest-rank p95 include all matched centres, even outside the tolerance.
    Recovery requires a correct detection before visibility ends. Undefined
    rates, errors and recovery times are null.
    """
    if type(tolerance_px) not in (int, float) or not 0 <= tolerance_px <= sys.float_info.max:
        raise VisionError("tolerance_px must be a nonnegative finite number")
    widths, sizes = {}, {}
    for frame in frames:
        key = frame.key
        if key in widths:
            raise VisionError(f"Duplicate capture {key}")
        size = (frame.width, frame.height)
        if sizes.setdefault(key[:2], size) != size:
            raise VisionError(f"Resolution changed for camera {key[:2]}")
        widths[key] = frame.width
    if not widths:
        raise VisionError("No runway frames to evaluate")
    truth = _centres(truth_path, widths)
    predictions = _centres(predictions_path, widths)
    cameras = [_score(camera, sizes[camera], keys, truth, predictions, tolerance_px)
               for camera, keys in groupby(sorted(widths), key=lambda k: k[:2])]
    return dict(frames=len(widths), tolerance_px=tolerance_px, row_fraction=0.75, cameras=cameras)
