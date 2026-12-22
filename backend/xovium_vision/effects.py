"""One optional, explicitly loaded instance of the native optics per physical camera."""
import ctypes as ct
from dataclasses import replace
import math
from pathlib import Path

from .core import VisionError


def _load(library):
    # Only the operator chooses native code. No paths from the recording are loaded.
    native = ct.CDLL(str(Path(library).resolve(strict=True)))
    try:
        create = native.xovium_camera_create_v1
        create.argtypes = [ct.c_double, ct.c_double, ct.c_int, ct.c_int]
        create.restype = ct.c_void_p
        apply = native.xovium_camera_apply_v1
        apply.argtypes = [ct.c_void_p, ct.c_void_p, ct.c_size_t, ct.c_int, ct.c_int, ct.c_int64, ct.c_double]
        apply.restype = ct.c_int
        destroy = native.xovium_camera_destroy_v1
        destroy.argtypes = [ct.c_void_p]
        destroy.restype = None
    except AttributeError as exc:
        raise VisionError("Expected libxovium_camera with the v1 camera API") from exc
    return create, apply, destroy


def _number(name, value, low, high):
    if type(value) not in (int, float) or not low <= value <= high or not math.isfinite(value):
        raise VisionError(f"Expected {name} in [{low}, {high}]")
    return value


def _focal(metadata):
    if "focal_px" in metadata:
        return metadata["focal_px"]
    calibration = metadata.get("calibration")
    if isinstance(calibration, dict) and not calibration.get("bWideAngle", False):
        effective = calibration.get("Effective")
        if isinstance(effective, dict):
            return effective.get("Fx")
    return None


def process(frames, library, *, sigma_px=0.0, shake_px=0.0, drops=0, seed=13, focal_px=None):
    """Apply the shared Gazebo effects to recorded RGB8. One state per vehicle and camera."""
    _number("sigma_px", sigma_px, 0, 6)
    _number("shake_px", shake_px, 0, 100)
    if type(drops) is not int or not 0 <= drops <= 512:
        raise VisionError("Expected 0..512 initial droplets")
    if type(seed) is not int or not 1 <= seed <= 2**31 - 1:
        raise VisionError("Expected a positive signed 32-bit seed")
    if focal_px is not None:
        _number("focal_px", focal_px, 1, 1_000_000)
    create, apply, destroy = _load(library)
    cameras = {}
    try:
        for frame in frames:
            if "offline_optics" in frame.metadata:
                raise VisionError("Use the original capture to avoid reapplying offline optics")
            key = frame.key[:2]
            if key not in cameras:
                camera = create(sigma_px, shake_px, drops, seed)
                if not camera:
                    raise VisionError(f"Cannot create camera {key}")
                cameras[key] = camera
            # A wet window needs the actual projection. Never substitute a
            # default field of view when comparing different renderers.
            focal = 0.0
            if drops:
                source = focal_px if focal_px is not None else _focal(frame.metadata)
                focal = _number("focal_px for a wet cover", source, 1, 1_000_000)
            pixels = ct.create_string_buffer(frame.rgb, len(frame.rgb))
            result = apply(cameras[key], pixels, len(frame.rgb), frame.width, frame.height,
                           frame.capture_ns, focal)
            if result:
                raise VisionError(f"Native optics error {result} at {frame.key}. Check dimensions and capture order")
            profile = dict(api=1, sigma_px=sigma_px, shake_px=shake_px, drops=drops, seed=seed,
                           focal_px=focal if drops else None)
            yield replace(frame, rgb=pixels.raw, metadata={**frame.metadata, "offline_optics": profile})
    finally:
        for camera in cameras.values():
            destroy(camera)
