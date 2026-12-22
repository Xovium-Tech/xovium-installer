"""Shared camera contract. No imports from a simulator or an ML framework."""
from dataclasses import dataclass, field
import json


class VisionError(ValueError):
    """The input cannot represent a valid observation in this dataset."""


MAX_RGB_BYTES = 256 * 1024 * 1024
MAX_LINE_BYTES = 1024 * 1024


def _identifier(name, value, *, optional=False):
    if (not isinstance(value, str) or (not value.strip() and not (optional and value == ""))
            or len(value) > 1024 or any(ord(c) < 32 for c in value)):
        raise VisionError(f"Invalid {name}")
    return value


def _time(name, value):
    if type(value) is not int or not 0 <= value < 2**63:
        raise VisionError(f"{name} must be a non-negative int64 nanosecond timestamp")
    return value


def frame_key(sensor_id, capture_ns, vehicle_id=""):
    """Identity is local to one run. Never join separate streams by delivery order."""
    return (_identifier("vehicle_id", vehicle_id, optional=True),
            _identifier("sensor_id", sensor_id), _time("capture_ns", capture_ns))


def rgb_size(width, height):
    if type(width) is not int or type(height) is not int or width < 1 or height < 1:
        raise VisionError("Expected positive integer image dimensions")
    length = width * height * 3
    if length > MAX_RGB_BYTES:
        raise VisionError("RGB frame exceeds 256 MiB")
    return length


def json_text(value):
    try:
        return json.dumps(value, separators=(",", ":"), allow_nan=False)
    except (TypeError, ValueError, RecursionError, OverflowError) as exc:
        raise VisionError(f"Invalid JSON data: {exc}") from exc


@dataclass(frozen=True)
class Frame:
    """One tightly packed, row-major RGB8 image. Times use the simulation clock."""

    sensor_id: str
    capture_ns: int
    width: int
    height: int
    rgb: bytes = field(repr=False)
    delivery_ns: int | None = field(default=None, kw_only=True)
    vehicle_id: str = field(default="", kw_only=True)
    metadata: dict = field(default_factory=dict, kw_only=True, hash=False)

    @property
    def key(self):
        return frame_key(self.sensor_id, self.capture_ns, self.vehicle_id)

    def __post_init__(self):
        frame_key(self.sensor_id, self.capture_ns, self.vehicle_id)
        if self.delivery_ns is not None and _time("delivery_ns", self.delivery_ns) < self.capture_ns:
            raise VisionError("delivery_ns precedes capture_ns")
        if not isinstance(self.rgb, bytes) or len(self.rgb) != rgb_size(self.width, self.height):
            raise VisionError("RGB8 payload does not match image dimensions")
        if not isinstance(self.metadata, dict):
            raise VisionError("Expected a metadata object")
        json_text(self.metadata)
