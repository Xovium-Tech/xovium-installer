"""Lossless RGB interchange, also written by the optional Gazebo recorder."""
from collections import Counter
import hashlib
import json
import os
from pathlib import Path
import stat
from tempfile import TemporaryDirectory

from .core import Frame, MAX_LINE_BYTES, VisionError, json_text, rgb_size


def _object(pairs):
    result = dict(pairs)
    if len(result) != len(pairs):
        raise VisionError("Duplicate JSON key")
    return result


def records(path):
    """Bound each manifest/label record and reject non-standard JSON values."""
    path = Path(path)
    if path.is_symlink() or not path.is_file():
        raise VisionError(f"Expected a regular file: {path}")
    with path.open("rb") as stream:
        index = 0
        while raw := stream.readline(MAX_LINE_BYTES + 1):
            index += 1
            try:
                if len(raw) > MAX_LINE_BYTES:
                    raise VisionError("JSON line exceeds 1 MiB")
                row = json.loads(raw.decode("utf-8"), object_pairs_hook=_object)
                if not isinstance(row, dict):
                    raise VisionError("Expected a JSON object")
                json_text(row)
                yield row
            except (ValueError, RecursionError) as exc:
                raise VisionError(f"{path}:{index}: {exc}") from exc


def _pixels(folder, name, size, digest):
    if (not isinstance(name, str) or not name.endswith(".rgb")
            or Path(name).name != name or "\\" in name or "\x00" in name):
        raise VisionError("Expected a local .rgb filename")
    fd = os.open(folder / name, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    with os.fdopen(fd, "rb") as source:
        info = os.fstat(source.fileno())
        if not stat.S_ISREG(info.st_mode) or info.st_size != size:
            raise VisionError("Wrong size or file type for RGB8 image")
        data = source.read(size + 1)
    if digest is not None and hashlib.sha256(data).hexdigest() != digest:
        raise VisionError("RGB8 checksum mismatch")
    return data


def read_frames(folder):
    """Yield frames from one recording, checking identity independently per camera."""
    folder = Path(folder)
    seen = set()
    for i, row in enumerate(records(folder / "frames.jsonl"), 1):
        try:
            if row.get("format", "RGB8") != "RGB8":
                raise VisionError("Only RGB8 is supported")
            size = rgb_size(row["width"], row["height"])
            frame = Frame(row["sensor_id"], row["capture_ns"], row["width"], row["height"],
                          _pixels(folder, row["rgb"], size, row.get("sha256")),
                          delivery_ns=row.get("delivery_ns"), vehicle_id=row.get("vehicle_id", ""),
                          metadata=row.get("metadata", {}))
            if frame.key in seen:
                raise VisionError(f"Duplicate capture {frame.key}")
            seen.add(frame.key)
        except (KeyError, OSError, ValueError) as exc:
            raise VisionError(f"{folder}/frames.jsonl:{i}: {exc}") from exc
        yield frame
    if not seen:
        raise VisionError("Dataset contains no frames")


def write_frames(frames, output):
    """Publish a new dataset only after the entire source, including its footer, passes."""
    destination = Path(output)
    if destination.exists() or destination.is_symlink():
        raise FileExistsError(f"Choose a new output directory: {destination}")
    seen = set()
    # Reserve an empty destination. On Linux a directory rename over this
    # empty reservation publishes all frames at once, even on a large run.
    destination.mkdir()
    try:
        with TemporaryDirectory(dir=destination.parent) as tmp:
            staged = Path(tmp) / "frames"
            staged.mkdir()
            manifest = staged / "frames.jsonl"
            with manifest.open("x", encoding="utf-8") as stream:
                for i, frame in enumerate(frames, 1):
                    if frame.key in seen:
                        raise VisionError(f"Duplicate capture {frame.key}")
                    seen.add(frame.key)
                    name = f"{i:06d}.rgb"
                    row = dict(sensor_id=frame.sensor_id, vehicle_id=frame.vehicle_id,
                               capture_ns=frame.capture_ns, delivery_ns=frame.delivery_ns,
                               width=frame.width, height=frame.height, format="RGB8",
                               rgb=name, sha256=hashlib.sha256(frame.rgb).hexdigest(),
                               metadata=frame.metadata)
                    line = json_text(row) + "\n"
                    if len(line) > MAX_LINE_BYTES:
                        raise VisionError("Frame metadata exceeds 1 MiB")
                    (staged / name).write_bytes(frame.rgb)
                    stream.write(line)
                if not seen:
                    raise VisionError("No matching frames")
            staged.rename(destination)
    except BaseException:
        # Only remove the newly created directory if it is still empty.
        try:
            destination.rmdir()
        except OSError:
            pass
        raise
    return len(seen)


def inspect_frames(frames):
    """Summarize actual captures. Equal timestamps on different vehicles are valid."""
    cameras = {}
    count = 0
    for frame in frames:
        count += 1
        camera = cameras.setdefault(frame.key[:2], {
            "vehicle_id": frame.vehicle_id, "sensor_id": frame.sensor_id, "frames": 0,
            "first_capture_ns": frame.capture_ns, "last_capture_ns": frame.capture_ns,
            "dimensions": Counter(), "timed_deliveries": 0, "max_delivery_lag_ns": None})
        camera["frames"] += 1
        camera["first_capture_ns"] = min(camera["first_capture_ns"], frame.capture_ns)
        camera["last_capture_ns"] = max(camera["last_capture_ns"], frame.capture_ns)
        camera["dimensions"][f"{frame.width}x{frame.height}"] += 1
        if frame.delivery_ns is not None:
            camera["timed_deliveries"] += 1
            camera["max_delivery_lag_ns"] = max(camera["max_delivery_lag_ns"] or 0,
                                                frame.delivery_ns - frame.capture_ns)
    if not count:
        raise VisionError("No frames to inspect")
    return {"frames": count, "cameras": list(cameras.values())}
