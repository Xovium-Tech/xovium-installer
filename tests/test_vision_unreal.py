"""Exercise the vision adapter against the shipped v1 codec and its JSONL exporter."""
import json
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "backend"))
sys.path.insert(0, str(ROOT / "tests"))
from test_sensor_recording import frame as encode_record, xovrec
from xovium_vision.core import VisionError
from xovium_vision.unreal import frames


def image_row(sensor="front", vehicle="00000001-0000-0002-0000-000300000004", capture=4000,
              *, rgbd=False):
    # FImageMeasurement and FRgbdMeasurement from XoviumSensorCore/Public/SensorTypes.h.
    sample = {"SensorId": sensor, "TimeUs": capture, "DeliveryTimeUs": capture + 36000,
              "SkippedCaptures": 3}
    color = {**sample, "Width": 2, "Height": 1, "bDepth": False, "PixelFormat": "Rgb8",
             "RowStrideBytes": 6, "Pixels": b"\xff\x00\x00\x00\x00\xff",
             "Calibration": {"Effective": {"Fx": 1.5, "Fy": 1.5, "Cx": 1.0, "Cy": 0.5},
                             "OpticalFrameId": sensor + "_optical"},
             "CapturePositionNedM": {"X": 1.5, "Y": -2.0, "Z": -50.0},
             "CaptureFrdToNed": {"X": 0.0, "Y": 0.0, "Z": 0.0, "W": 1.0}}
    data = color
    if rgbd:
        depth = {**color, "bDepth": True, "PixelFormat": "Depth32f", "RowStrideBytes": 8,
                 "DepthScaleToMetres": 0.01, "Pixels": bytes(8)}
        data = {**sample, "Color": color, "Depth": depth, "bHasPointCloud": False}
    kind = "RgbdMeasurement" if rgbd else "ImageMeasurement"
    return {"event": "measurement", "vehicle": vehicle, "sensor_id": sensor,
            "time_us": capture, "type": "/Script/XoviumSensorCore." + kind, "class": "", "data": data}


class UnrealVisionTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.recording = Path(temp.name) / "sensors.xovrec"
        self.export = Path(temp.name) / "export"

    def write(self, *rows, footer=None):
        entries = [{"event": "session", "version": 1}]
        entries.extend({"sequence": i, **row} for i, row in enumerate(rows, 1))
        entries.append({"event": "session_end", "version": 1, "complete": True,
                        "accepted": len(rows), "written": len(rows), "lost": 0, "rejected": 0,
                        "error": "", **(footer or {})})
        self.recording.write_bytes(xovrec.MAGIC + b"".join(map(encode_record, entries)))

    def test_native_rgb_and_rgbd_match_export_without_reordering(self):
        # A later GPU delivery can carry an earlier capture from another vehicle.
        first = image_row(capture=5000)
        first["data"]["DeliveryTimeUs"] = 36000
        second = image_row(vehicle="00000004-0000-0003-0000-000200000001", rgbd=True)
        self.write(first, second)
        reference = list(frames(self.recording))
        self.assertTrue(xovrec.export(self.recording, self.export)["complete"])
        self.assertEqual(list(frames(self.export)), reference)
        self.assertEqual(list(frames(self.export / "records.jsonl")), reference)
        rgb, rgbd = reference
        self.assertEqual(rgb.key, (first["vehicle"], "front", 5000000))
        self.assertEqual(rgbd.key, (second["vehicle"], "front", 4000000))
        self.assertEqual(rgbd.delivery_ns, 40000000)
        self.assertEqual(rgbd.metadata["sequence"], 2)
        self.assertEqual(rgbd.metadata["depth"]["field"], "Depth.Pixels")
        self.assertEqual(rgbd.metadata["depth"]["PixelFormat"], "Depth32f")
        self.assertNotIn("depth", rgb.metadata)
        for result in reference:
            self.assertIsInstance(result.rgb, bytes)
            self.assertEqual(result.rgb, first["data"]["Pixels"])
            self.assertEqual((result.width, result.height), (2, 1))
            self.assertEqual(result.metadata["calibration"], first["data"]["Calibration"])
            self.assertEqual(result.metadata["capture_position_ned_m"], first["data"]["CapturePositionNedM"])
            self.assertEqual(result.metadata["capture_frd_to_ned"], first["data"]["CaptureFrdToNed"])
            self.assertEqual(result.metadata["skipped_captures"], 3)
            json.dumps(result.metadata, allow_nan=False)
        self.assertEqual(list(frames(self.export, sensor_id="front", vehicle_id=second["vehicle"])), [rgbd])

    def test_integer_timing_and_absent_optional_metadata(self):
        row = image_row(capture=9007199254740993)
        for key in ("DeliveryTimeUs", "CapturePositionNedM", "CaptureFrdToNed", "Calibration"):
            del row["data"][key]
        self.write(row)
        result, = frames(self.recording)
        self.assertEqual(result.capture_ns, 9007199254740993000)
        self.assertIsNone(result.delivery_ns)
        self.assertNotIn("capture_position_ned_m", result.metadata)
        self.assertNotIn("capture_frd_to_ned", result.metadata)
        self.assertNotIn("calibration", result.metadata)

    def test_signed_ue_guid_words_and_rgbd_identity(self):
        row = image_row(vehicle="FFFFFFFF-0000-0002-8000-000000000004", rgbd=True)
        for sample in (row["data"], row["data"]["Color"], row["data"]["Depth"]):
            sample["VehicleId"] = {"A": -1, "B": 2, "C": -2147483648, "D": 4}
        self.write(row)
        frame, = frames(self.recording)
        self.assertEqual(frame.vehicle_id, row["vehicle"])
        row["data"]["Color"]["VehicleId"]["D"] = 5
        self.write(row)
        with self.assertRaisesRegex(VisionError, "vehicle identity"):
            list(frames(self.recording))

    def test_explicit_selection_never_substitutes_another_stream(self):
        depth = image_row("depth")
        depth["data"].update(bDepth=True, PixelFormat="Depth32f", Pixels=bytes(8), RowStrideBytes=8)
        mono = image_row("mono")
        mono["data"].update(PixelFormat="Mono8", Pixels=bytes(2), RowStrideBytes=2)
        self.write(depth, mono, {**image_row("lidar"), "type": "/Script/XoviumSensorCore.LidarMeasurement"},
                   image_row("down"))
        self.assertEqual([frame.sensor_id for frame in frames(self.recording)], ["down"])
        for selection in ({"sensor_id": "depth"}, {"sensor_id": "mono"}, {"sensor_id": "lidar"},
                          {"sensor_id": "Down"}, {"vehicle_id": "absent"}):
            with self.subTest(selection=selection), self.assertRaisesRegex(VisionError, "No matching"):
                list(frames(self.recording, **selection))

    def test_reject_inconsistent_payloads_and_times(self):
        for change in ({"TimeUs": True}, {"TimeUs": 7}, {"DeliveryTimeUs": 1}, {"SensorId": "other"},
                       {"Width": 0}, {"Height": False}, {"Pixels": b"short"}, {"RowStrideBytes": 7},
                       {"PixelFormat": "unknown"}, {"bDepth": True}, {"Calibration": {"Fx": float("inf")}}):
            with self.subTest(change=change), self.assertRaises(VisionError):
                row = image_row()
                row["data"].update(change)
                self.write(row)
                list(frames(self.recording))
        bad = image_row(rgbd=True)
        bad["data"]["Color"]["DeliveryTimeUs"] += 1
        self.write(bad)
        with self.assertRaises(VisionError):
            list(frames(self.recording))

    def test_reject_corruption_truncation_sequence_gaps_and_failed_sessions(self):
        self.write(image_row())
        data = self.recording.read_bytes()
        for bad in (data[:-1], data[:-1] + bytes([data[-1] ^ 1]), data + encode_record(image_row())):
            self.recording.write_bytes(bad)
            with self.assertRaises(VisionError):
                list(frames(self.recording))
        self.write({**image_row(), "sequence": 2})
        with self.assertRaisesRegex(VisionError, "sequence"):
            list(frames(self.recording))
        self.write(image_row(), footer={"complete": False, "rejected": 1, "error": "queue full"})
        xovrec.export(self.recording, self.export)
        for source in (self.recording, self.export):
            with self.assertRaisesRegex(VisionError, "Incomplete"):
                list(frames(source))

    def test_reject_bad_export_references_and_symlinks(self):
        self.write(image_row())
        xovrec.export(self.recording, self.export)
        manifest = self.export / "records.jsonl"
        rows = [json.loads(line) for line in manifest.read_text().splitlines()]
        original = rows[1]["data"]["Pixels"]
        blob = self.export / original["$binary"]
        outside = self.recording.parent / "other.bin"
        outside.write_bytes(blob.read_bytes())
        for change in ({"bytes": 7}, {"$binary": str(outside)}, {"$binary": "blobs/../../other.bin"}):
            rows[1]["data"]["Pixels"] = {**original, **change}
            manifest.write_text("".join(json.dumps(r) + "\n" for r in rows))
            with self.subTest(change=change), self.assertRaises(VisionError):
                list(frames(self.export))
        rows[1]["data"]["Pixels"] = original
        manifest.write_text("".join(json.dumps(r) + "\n" for r in rows))
        blob.write_bytes(b"short")
        with self.assertRaises(VisionError):
            list(frames(self.export))
        blob.unlink()
        blob.symlink_to(outside)
        with self.assertRaises(VisionError):
            list(frames(self.export))
        blob.unlink()
        blob.write_bytes(outside.read_bytes())
        alternate = blob.parent.rename(self.recording.parent / "other-blobs")
        blob.parent.symlink_to(alternate, target_is_directory=True)
        with self.assertRaises(VisionError):
            list(frames(self.export))

    def test_reject_nonfinite_export_metadata_and_missing_footer(self):
        bad = image_row()
        bad["data"]["Calibration"]["Effective"]["Fy"] = float("nan")
        self.write(bad)
        xovrec.export(self.recording, self.export)
        with self.assertRaises(VisionError):
            list(frames(self.export))
        manifest = self.export / "records.jsonl"
        lines = manifest.read_text().splitlines()
        manifest.write_text(lines[0] + "\n")
        with self.assertRaisesRegex(VisionError, "footer"):
            list(frames(self.export))


if __name__ == "__main__":
    unittest.main()
