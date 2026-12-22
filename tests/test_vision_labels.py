"""Paired native camera and segmentation fixtures using the v1 recording codec."""
from copy import deepcopy
import json
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "backend"))
sys.path.insert(0, str(ROOT / "tests"))
from test_sensor_recording import frame as encode_record, xovrec
from test_vision_unreal import image_row
from xovium_vision.core import VisionError
from xovium_vision.labels import runway_labels
from xovium_vision.runway import evaluate
from xovium_vision.unreal import frames


def pair(capture=4000, *, columns=(2, 3, 4, 5), mode="Semantic", rgbd=False, vehicle="one"):
    rgb = image_row(vehicle=vehicle, capture=capture, rgbd=rgbd)
    sample = rgb["data"]
    color = sample["Color"] if rgbd else sample
    color.update(Width=8, Height=5, RowStrideBytes=24, Pixels=bytes(120))
    calibration = color["Calibration"]
    pinhole = dict(Fx=5.0, Fy=5.0, Cx=4.0, Cy=2.5, Skew=0.0)
    calibration.update(Effective=pinhole, Projection=pinhole.copy(), Intrinsics=pinhole.copy(),
                       bWideAngle=False, VisibilityMask=4294967295, Distortion={"bApplyToImage": False})
    if rgbd:
        sample["Depth"].update(Width=8, Height=5, RowStrideBytes=32, Pixels=bytes(160),
                               Calibration=deepcopy(calibration))
    # 75% of height 5 selects row 3. The last row contains only background.
    raw = bytearray(120)
    for col in columns:
        offset = 3 * (3 * 8 + col)
        raw[offset:offset+3] = bytes([1, 2, 42] if mode == "Panoptic" else [42, 42, 42])
    mask = {k: deepcopy(color[k]) for k in ("Width", "Height", "Calibration",
                                          "CapturePositionNedM", "CaptureFrdToNed")}
    mask["Calibration"]["OpticalFrameId"] = "mask_optical"
    mask.update(SensorId="mask", TimeUs=capture, DeliveryTimeUs=capture + 8000, SkippedCaptures=3,
                Mode=mode, BackgroundLabel=0, LabelsRgb8=bytes(raw), ColoredRgb8=bytes([42]) * 120,
                VisibleObjects=[dict(ObjectKey="runway", ClassId=42, InstanceId=513, CaptureToken=1)]
                if columns else [])
    return rgb, {**rgb, "sensor_id": "mask", "type": "/Script/XoviumSensorCore.SegmentationMeasurement",
                 "data": mask}


class RunwayLabelsTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name) / "paired.xovrec"

    def write(self, *rows):
        entries = [dict(event="session", version=1)]
        entries.extend(dict(row, sequence=i) for i, row in enumerate(rows, 1))
        entries.append(dict(event="session_end", version=1, complete=True, accepted=len(rows),
                            written=len(rows), lost=0, rejected=0, error=""))
        self.path.write_bytes(xovrec.MAGIC + b"".join(map(encode_record, entries)))

    def labels(self, **overrides):
        args = dict(sensor_id="front", mask_id="mask", label=42)
        return list(runway_labels(self.path, **{**args, **overrides}))

    def test_native_rgb_and_rgbd_to_evaluation(self):
        a, b = pair()
        c, d = pair(40000, columns=())
        e, f = pair(mode="Panoptic", columns=(0,), rgbd=True, vehicle="two")
        # Equivalent quaternion, different optical name and GPU delivery times.
        b["data"]["CaptureFrdToNed"]["W"] = -1.0
        self.write(f, b, a, e, c, d)
        self.assertTrue(xovrec.inspect(self.path)["complete"])
        rows = self.labels()
        self.assertEqual(rows, [
            dict(sensor_id="front", vehicle_id="one", capture_ns=4000000, center_x_px=3.5),
            dict(sensor_id="front", vehicle_id="two", capture_ns=4000000, center_x_px=0.0),
            dict(sensor_id="front", vehicle_id="one", capture_ns=40000000, center_x_px=None)])
        self.assertEqual(self.labels(vehicle_id="two"), [rows[1]])
        truth, predictions = self.path.with_suffix(".truth.jsonl"), self.path.with_suffix(".pred.jsonl")
        truth.write_text("".join(json.dumps(row) + "\n" for row in rows))
        rows[0]["center_x_px"] = 4.5
        predictions.write_text("".join(json.dumps(row) + "\n" for row in reversed(rows)))
        result = evaluate(frames(self.path), truth, predictions, tolerance_px=0.5)
        self.assertEqual(result["frames"], 3)
        one, two = result["cameras"]
        self.assertEqual((one["visible"], one["absent"], one["mae_px"]), (1, 1, 1.0))
        self.assertEqual(one["first_violation"]["reason"], "outside_tolerance")
        self.assertEqual(two["correct_rate"], 1.0)

    def test_missing_duplicate_unmatched_time_and_vehicle(self):
        rgb, mask = pair()
        _, later = pair(4001)
        _, other = pair(vehicle="two")
        for rows in ((), (rgb,), (mask,), (rgb, mask, rgb), (rgb, mask, mask),
                     (mask, mask, rgb), (rgb, later), (rgb, other)):
            self.write(*rows)
            with self.assertRaises(VisionError):
                self.labels()
        self.write(rgb, mask)
        with self.assertRaises(VisionError):
            self.labels(vehicle_id="unknown")
        self.path.write_bytes(self.path.read_bytes()[:-1])
        with self.assertRaises(VisionError):
            self.labels()

    def test_misaligned_or_missing_geometry_and_invalid_masks(self):
        for keys, value in (
                (("Width",), 5), (("TimeUs",), 4001), (("DeliveryTimeUs",), 3999),
                (("CapturePositionNedM", "Z"), -51), (("CaptureFrdToNed", "W"), 0.1),
                (("Calibration", "Projection", "Fx"), 6), (("Calibration", "Effective", "Cy"), 1),
                (("Calibration", "VisibilityMask"), 1), (("Calibration", "bWideAngle"), True),
                (("Calibration", "Distortion", "bApplyToImage"), True), (("Calibration",), None),
                (("CapturePositionNedM",), None), (("Mode",), "Other"), (("BackgroundLabel",), 42),
                (("LabelsRgb8",), b""), (("LabelsRgb8",), bytes([42, 0, 42]) * 40),
                (("VisibleObjects",), [])):
            rgb, mask = pair()
            obj = mask["data"]
            for name in keys[:-1]:
                obj = obj[name]
            obj[keys[-1]] = value
            self.write(rgb, mask)
            with self.subTest(field=keys), self.assertRaises(VisionError):
                self.labels()
        rgb, mask = pair()
        mask["data"].update(Width=5, Height=8)
        self.write(rgb, mask)
        with self.assertRaisesRegex(VisionError, "dimensions"):
            self.labels()

    def test_reject_two_intervals_and_different_adjacent_instances(self):
        self.write(*pair(columns=(1, 2, 4, 5)))
        with self.assertRaisesRegex(VisionError, "Ambiguous"):
            self.labels()
        rgb, mask = pair(mode="Panoptic")
        data = mask["data"]
        pixels = bytearray(data["LabelsRgb8"])
        pixels[3*(3*8+5)] = 2
        data["LabelsRgb8"] = bytes(pixels)
        data["VisibleObjects"].append(dict(ObjectKey="second", ClassId=42, InstanceId=514, CaptureToken=2))
        self.write(rgb, mask)
        with self.assertRaisesRegex(VisionError, "Ambiguous"):
            self.labels()

    def test_cumulative_skips_are_not_unmatched_pairs(self):
        a, b = pair()
        c, d = pair(40000)
        d["data"]["SkippedCaptures"] += 1
        self.write(a, b, c, d)
        with self.assertWarnsRegex(RuntimeWarning, "SkippedCaptures"):
            self.assertEqual(len(self.labels()), 2)

    def test_invalid_selection(self):
        self.write(*pair())
        for options in (dict(sensor_id="mask"), dict(mask_id=""), dict(label=True), dict(label=-1),
                        dict(label=256), dict(label=0), dict(label=42.0)):
            with self.subTest(options=options), self.assertRaises(VisionError):
                self.labels(**options)


if __name__ == "__main__":
    unittest.main()
