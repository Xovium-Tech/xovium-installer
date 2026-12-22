import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "backend"))
from xovium_vision.core import Frame, VisionError
from xovium_vision.dataset import read_frames, write_frames
from xovium_vision.runway import evaluate


def image(time, vehicle="", sensor="front", width=64, height=4):
    return Frame(sensor, time, width, height, bytes(width * height * 3), vehicle_id=vehicle)


def label(frame, x):
    row = dict(sensor_id=frame.sensor_id, capture_ns=frame.capture_ns, center_x_px=x)
    if frame.vehicle_id:
        row["vehicle_id"] = frame.vehicle_id
    return row


class RunwayTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.truth = Path(temp.name) / "truth.jsonl"
        self.predictions = Path(temp.name) / "predictions.jsonl"

    @staticmethod
    def write(path, rows):
        path.write_text("".join(json.dumps(row) + "\n" for row in rows), encoding="utf-8")

    def test_exact_join_and_recovery_by_simulation_time(self):
        images = [image(t) for t in (0, 20, 50, 100, 160, 230, 260, 300, 330)]
        other = image(0, vehicle="second", width=16)
        down = image(0, sensor="down")
        dataset = self.truth.parent / "frames"
        write_frames([other, *reversed(images), down], dataset)
        truth = list(map(label, images, [25, 25, 25, None, None, 35, 35, None, 35]))
        predicted = list(map(label, images, [None, 36, 30, 10, None, None, 50, None, 41]))
        self.write(self.truth, [*truth, label(other, None), label(down, 0)])
        self.write(self.predictions, [label(down, 0), *reversed(predicted), label(other, 15.9)])
        result = evaluate(read_frames(dataset), self.truth, self.predictions)
        self.assertEqual(result["frames"], 11)
        self.assertEqual(result["row_fraction"], 0.75)
        good, front, absent = result["cameras"]
        self.assertIsNone(good["first_violation"])
        self.assertEqual(good["correct_rate"], 1.0)
        self.assertIsNone(good["false_positive_rate"])
        self.assertEqual(front, dict(
            vehicle_id="", sensor_id="front", width=64, height=4, frames=9,
            visible=6, absent=3, matched=4, missed=2, false_positives=1,
            correct_within_tolerance=1, outside_tolerance=3,
            miss_rate=2/6, false_positive_rate=1/3, correct_rate=1/6, mae_px=9.25, p95_px=15,
            first_violation=dict(capture_ns=0, reason="missed", truth_x_px=25,
                                 prediction_x_px=None, error_px=None),
            recovered_runs=1, unrecovered_runs=2, max_recovery_ns=50))
        self.assertEqual(absent["vehicle_id"], "second")
        self.assertEqual(absent["false_positive_rate"], 1.0)
        self.assertEqual(absent["first_violation"]["reason"], "false_positive")
        self.assertEqual(absent["unrecovered_runs"], 0)
        for field in ("mae_px", "p95_px", "miss_rate", "correct_rate", "max_recovery_ns"):
            self.assertIsNone(absent[field])
        json.dumps(result, allow_nan=False)

    def test_nearest_rank_p95_and_largest_recovery(self):
        images = [image(2**53 + t) for t in range(20)]
        self.write(self.truth, [label(frame, 0.5) for frame in images])
        self.write(self.predictions, [label(frame, 0.5 + i) for i, frame in enumerate(images)])
        score, = evaluate(images, self.truth, self.predictions, tolerance_px=0)["cameras"]
        self.assertEqual(score["p95_px"], 18)
        self.assertEqual(score["mae_px"], 9.5)
        self.assertEqual(score["first_violation"], dict(capture_ns=2**53 + 1, reason="outside_tolerance",
                                                         truth_x_px=0.5, prediction_x_px=1.5, error_px=1))
        self.write(self.predictions, [label(frame, None if i in (0, 1, 3) else 0.5)
                                      for i, frame in enumerate(images)])
        score, = evaluate(images, self.truth, self.predictions)["cameras"]
        self.assertEqual((score["recovered_runs"], score["max_recovery_ns"]), (2, 2))

    def test_require_exact_coverage_and_valid_values_on_both_sides(self):
        frame = image(0)
        valid = label(frame, 23)
        cases = [[], [valid, valid], [label(image(1), 0)], [{**valid, "extra": 1}],
                 [{"sensor_id": "front", "capture_ns": 0}], [{**valid, "sensor_id": ""}],
                 [{**valid, "vehicle_id": None}], [{**valid, "capture_ns": False}]]
        cases.extend([label(frame, x)] for x in (-0.1, 64, True, "2", [], float("nan"), float("inf")))
        for rows in cases:
            for path in (self.truth, self.predictions):
                self.write(self.truth, [valid])
                self.write(self.predictions, [valid])
                self.write(path, rows)
                with self.subTest(path=path.name, rows=rows), self.assertRaises(VisionError):
                    evaluate([frame], self.truth, self.predictions)

    def test_invalid_frame_set_and_tolerance(self):
        for path in (self.truth, self.predictions):
            self.write(path, [label(image(0), 0), label(image(1), 0)])
        for frames in ([], [image(0), image(1), image(1)], [image(0), image(1, width=65)],
                       [image(0), image(1, height=8)]):
            with self.assertRaises(VisionError):
                evaluate(frames, self.truth, self.predictions)
        for tolerance in (-1, float("nan"), float("inf"), 10**400, True, "2"):
            with self.subTest(tolerance=tolerance), self.assertRaises(VisionError):
                evaluate([image(0), image(1)], self.truth, self.predictions, tolerance_px=tolerance)


if __name__ == "__main__":
    unittest.main()
