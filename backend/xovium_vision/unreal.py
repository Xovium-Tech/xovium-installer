"""Read RGB8 measurements from XoviumSensors v1 recordings and their exports."""
from __future__ import annotations

from collections.abc import Iterator
import importlib.util
import json
import os
from pathlib import Path
import re
import stat

from .core import Frame, MAX_LINE_BYTES, VisionError, rgb_size


_READER = (Path(__file__).resolve().parents[1] /
           "assets/unreal/Unreal/Plugins/XoviumSensors/Tools/xovrec.py")
_IMAGE = "/Script/XoviumSensorCore.ImageMeasurement"
_RGBD = "/Script/XoviumSensorCore.RgbdMeasurement"


def _native_records(path):
    # Load only the shipped reader, never Python code beside an input recording.
    spec = importlib.util.spec_from_file_location("xovrec", _READER)
    reader = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(reader)
    yield from reader.records(path)


def _object(pairs):
    obj = dict(pairs)
    if len(obj) != len(pairs):
        raise VisionError("Duplicate key in records.jsonl")
    if "$float" in obj:
        # Restore the export's IEEE sentinels. Nonfinite values are fine in
        # other measurements but Frame rejects them in camera metadata.
        if len(obj) != 1 or obj["$float"] not in ("nan", "+inf", "-inf"):
            raise VisionError("Invalid Unreal floating-point sentinel")
        return float(obj["$float"])
    return obj


def _export_records(path):
    if path.is_symlink() or not path.is_file():
        raise VisionError("Expected a regular records.jsonl file")
    with path.open("rb") as stream:
        while line := stream.readline(MAX_LINE_BYTES + 1):
            if len(line) > MAX_LINE_BYTES:
                raise VisionError("Unreal export record exceeds the JSON line limit")
            yield json.loads(line.decode("utf-8"), object_pairs_hook=_object)


def _measurements(records, kinds=(_IMAGE, _RGBD)):
    # xovrec.records validates CRCs and CBOR. Check the same envelope as
    # xovrec.inspect for either representation in one streaming pass.
    count = 0
    complete = False
    header = next(records, None)
    if (not isinstance(header, dict) or header.get("event") != "session"
            or type(header.get("version")) is not int or header["version"] != 1):
        raise VisionError("Missing or unsupported Unreal recording header")
    for row in records:
        if complete:
            raise VisionError("Data follows Unreal recording footer")
        if not isinstance(row, dict):
            raise VisionError("Invalid Unreal record")
        event = row.get("event")
        if event == "session_end":
            expected = dict(version=1, accepted=count, written=count, lost=0, rejected=0)
            if (row.get("complete") is not True or row.get("error") != ""
                    or any(type(row.get(k)) is not int or row[k] != n for k, n in expected.items())):
                raise VisionError("Incomplete Unreal recording or inconsistent footer counts")
            complete = True
            continue
        count += 1
        if (type(row.get("sequence")) is not int or row["sequence"] != count
                or not all(isinstance(row.get(k), str) for k in ("event", "type", "vehicle", "sensor_id"))
                or event == "session" or type(row.get("time_us")) is not int
                or not isinstance(row.get("data"), dict)):
            raise VisionError(f"Invalid typed record or sequence at Unreal record {count}")
        if event == "measurement" and row["type"] in kinds:
            yield row
    if not complete:
        raise VisionError("Missing Unreal recording footer")


def _pixels(value, size, root):
    if root is None:
        if not isinstance(value, (bytes, memoryview)) or len(value) != size:
            raise VisionError("Invalid Unreal RGB8 pixel payload")
        return bytes(value)

    # The exporter writes blobs/{counter:012d}.bin. Keep directory traversal
    # and symlink substitution out of both opens, including during a rename.
    if (not isinstance(value, dict) or not isinstance(value.get("$binary"), str)
            or not re.fullmatch(r"blobs/[0-9]{12}\.bin", value["$binary"])
            or type(value.get("bytes")) is not int or value["bytes"] != size):
        raise VisionError("Invalid Unreal pixel blob reference or size")
    directory = os.open(root / "blobs", os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
    try:
        fd = os.open(Path(value["$binary"]).name, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK,
                     dir_fd=directory)
    finally:
        os.close(directory)
    with os.fdopen(fd, "rb") as stream:
        info = os.fstat(fd)
        if not stat.S_ISREG(info.st_mode) or info.st_size != size:
            raise VisionError("Unexpected Unreal pixel blob type or length")
        return stream.read(size + 1)


def _check_sample(sample, row, delivery):
    # The envelope repeats FGuid as text. UE writes the struct as four
    # signed int32 properties, so compare the underlying bits.
    if "VehicleId" in sample:
        guid = sample["VehicleId"]
        if (not isinstance(guid, dict) or any(type(guid.get(k)) is not int for k in "ABCD")
                or "".join(f"{guid[k] & 0xffffffff:08X}" for k in "ABCD") !=
                row["vehicle"].replace("-", "").upper()):
            raise VisionError("Inconsistent Unreal vehicle identity")
    if sample.get("SensorId", row["sensor_id"]) != row["sensor_id"]:
        raise VisionError("Inconsistent Unreal sensor identity")
    for key, expected in (("TimeUs", row["time_us"]), ("DeliveryTimeUs", delivery)):
        if key in sample and (type(sample[key]) is not int or sample[key] != expected):
            raise VisionError(f"Inconsistent Unreal {key}")


def _frame(row, root):
    data = row["data"]
    rgbd = row["type"] == _RGBD
    image = data.get("Color") if rgbd else data
    if not isinstance(image, dict):
        raise VisionError("Missing Unreal RGBD color image")
    # Depth, mono and Bayer measurements can coexist with RGB cameras.
    if not rgbd and image.get("PixelFormat") in (
            "Depth32f", "Mono8", "Mono16", "BayerRggb8", "BayerBggr8", "BayerGbrg8", "BayerGrbg8"):
        return None
    if image.get("PixelFormat") != "Rgb8" or image.get("bDepth") is not False:
        raise VisionError("Expected an Unreal Rgb8 color image")
    width, height = image.get("Width"), image.get("Height")
    size = rgb_size(width, height)
    if type(image.get("RowStrideBytes")) is not int or image["RowStrideBytes"] != 3 * width:
        raise VisionError("Invalid Unreal RGB8 row stride")

    capture = row["time_us"]
    delivery = image.get("DeliveryTimeUs", data.get("DeliveryTimeUs"))
    _check_sample(data, row, delivery)
    if rgbd:
        _check_sample(image, row, delivery)

    metadata = {"sequence": row["sequence"], "type": row["type"]}
    for source, key in (("Calibration", "calibration"), ("CapturePositionNedM", "capture_position_ned_m"),
                        ("CaptureFrdToNed", "capture_frd_to_ned")):
        if source in image:
            if not isinstance(image[source], dict):
                raise VisionError(f"Invalid Unreal {source}")
            metadata[key] = image[source]
    if "SkippedCaptures" in data:
        metadata["skipped_captures"] = data["SkippedCaptures"]
    depth = data.get("Depth")
    if rgbd and isinstance(depth, dict) and "Pixels" in depth:
        _check_sample(depth, row, delivery)
        if (depth.get("PixelFormat") != "Depth32f" or depth.get("bDepth") is not True
                or depth.get("Width") != width or depth.get("Height") != height):
            raise VisionError("Inconsistent Unreal RGBD depth plane")
        # Identify the corresponding source field without reading a second export blob.
        fields = ("PixelFormat", "Width", "Height", "RowStrideBytes", "DepthScaleToMetres")
        metadata["depth"] = {key: depth[key] for key in fields if key in depth}
        metadata["depth"]["field"] = "Depth.Pixels"
    return Frame(sensor_id=row["sensor_id"], capture_ns=capture * 1000, width=width, height=height,
                 rgb=_pixels(image.get("Pixels"), size, root), vehicle_id=row["vehicle"],
                 delivery_ns=None if delivery is None else delivery * 1000, metadata=metadata)


def frames(path: str | Path, *, sensor_id: str | None = None,
           vehicle_id: str | None = None) -> Iterator[Frame]:
    """Yield RGB8 images in publication order from .xovrec, records.jsonl or its directory.

    IDs are exact, case-sensitive matches. RGBD contributes the color plane only.
    Exhaust the iterator to check the session footer and detect missing selections.
    """
    path = Path(path)
    if path.is_dir():
        path /= "records.jsonl"
    root = path.parent if path.name == "records.jsonl" else None
    records = _native_records(path) if root is None else _export_records(path)
    found = False
    try:
        for row in _measurements(records):
            if sensor_id is not None and row["sensor_id"] != sensor_id:
                continue
            if vehicle_id is not None and row["vehicle"] != vehicle_id:
                continue
            try:
                frame = _frame(row, root)
            except VisionError as exc:
                raise VisionError(f"{path}, record {row['sequence']}: {exc}") from exc
            if frame is not None:
                found = True
                yield frame
    except VisionError:
        raise
    except (OSError, ValueError, TypeError, RecursionError, OverflowError) as exc:
        raise VisionError(f"Cannot read Unreal recording {path}: {exc}") from exc
    finally:
        records.close()
    if not found:
        raise VisionError(f"No matching Unreal RGB8 frames for sensor={sensor_id!r}, vehicle={vehicle_id!r}")
