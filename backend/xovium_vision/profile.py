"""Compare nominal editor cameras with the actual streams in one recording."""
import json
import math
from pathlib import Path

from .core import MAX_LINE_BYTES, VisionError, frame_key, rgb_size
from .dataset import _object


def _camera_index(path):
    with Path(path).open("rb") as stream:
        raw = stream.read(MAX_LINE_BYTES + 1)
    if len(raw) > MAX_LINE_BYTES:
        raise VisionError("Camera profile exceeds 1 MiB")
    try:
        profile = json.loads(raw.decode("utf-8"), object_pairs_hook=_object)
    except (ValueError, RecursionError) as exc:
        raise VisionError(f"Invalid camera profile: {exc}") from exc
    if (not isinstance(profile, dict) or profile.get("ok") is not True
            or profile.get("schema") != "xovium.camera.v1" or profile.get("nominal") is not True
            or not isinstance(profile.get("cameras"), list) or not profile["cameras"]):
        raise VisionError("Expected a non-empty nominal xovium.camera.v1 profile")
    index = {}
    ids = set()
    for camera in profile["cameras"]:
        if not isinstance(camera, dict) or camera.get("format") != "RGB8" or camera.get("projection") != "pinhole":
            raise VisionError("Expected an RGB8 pinhole camera")
        rgb_size(camera.get("width"), camera.get("height"))
        hfov, focal = camera.get("horizontal_fov_rad"), camera.get("focal_px")
        if (type(hfov) not in (int, float) or not 1e-12 < hfov < math.pi
                or type(focal) not in (int, float) or not 0 < focal < math.inf
                or not math.isclose(focal, camera["width"] / (2 * math.tan(hfov / 2)), rel_tol=1e-6)):
            raise VisionError("Inconsistent nominal focal length and horizontal field of view")
        # UE uses stable model IDs. The Gazebo adapter reports the camera name.
        for field in ("sensor_id", "name"):
            alias = camera.get(field)
            frame_key(alias, 0)
            if field == "sensor_id":
                if alias in ids:
                    raise VisionError(f"Duplicate model camera ID {alias!r}")
                ids.add(alias)
            # Names may repeat on separate links. Allow an exact UUID match
            # elsewhere in the profile, but never guess a link from its name.
            index[alias] = camera if index.get(alias, camera) is camera else None
    return index


def check(frames, path, *, focal_tolerance_px=0.5):
    """Check all recorded cameras. A recording may legitimately select a subset."""
    if type(focal_tolerance_px) not in (int, float) or not 0 <= focal_tolerance_px < math.inf:
        raise VisionError("Invalid focal length tolerance")
    index = _camera_index(path)
    checked = {}
    for frame in frames:
        camera = index.get(frame.sensor_id)
        if frame.sensor_id in index and camera is None:
            raise VisionError(f"Ambiguous camera identifier {frame.sensor_id!r}")
        if not camera:
            raise VisionError(f"No matching camera for {frame.key}")
        if (frame.width, frame.height) != (camera["width"], camera["height"]):
            raise VisionError(f"Resolution mismatch at {frame.key}")
        calibration = frame.metadata.get("calibration", {})
        if not isinstance(calibration, dict) or calibration.get("bWideAngle", False):
            raise VisionError(f"Unsupported calibration at {frame.key}")
        effective = calibration.get("Effective", {})
        if not isinstance(effective, dict):
            raise VisionError(f"Invalid camera intrinsics at {frame.key}")
        focal = frame.metadata.get("focal_px", effective.get("Fx"))
        if type(focal) not in (int, float) or not 0 < focal < math.inf:
            raise VisionError(f"No usable recorded focal length at {frame.key}")
        delta = abs(camera["focal_px"] - focal)
        if delta > focal_tolerance_px:
            raise VisionError(f"Focal length mismatch at {frame.key}: {delta:g} px")
        summary = checked.setdefault(frame.key[:2], dict(vehicle_id=frame.vehicle_id,
            sensor_id=frame.sensor_id, model_sensor_id=camera["sensor_id"], frames=0, max_error_px=0))
        summary["frames"] += 1
        summary["max_error_px"] = max(summary["max_error_px"], delta)
    if not checked:
        raise VisionError("No camera frames to compare")
    return {"checked": ["sensor_id_or_name", "width", "height", "focal_px"],
            "focal_tolerance_px": focal_tolerance_px, "cameras": list(checked.values())}
