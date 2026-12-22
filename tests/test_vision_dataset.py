import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "backend"))
from xovium_vision import Frame, VisionError
from xovium_vision.dataset import inspect_frames, read_frames, write_frames


class Dataset(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.out = self.root / "run"
        self.t = 2**53 + 1
        self.first = Frame("front", self.t, 1, 1, b"\1\2\3", delivery_ns=self.t + 40,
                           vehicle_id="A", metadata={"focal_px": 84.1})

    def test_interleaved_and_exact_clock(self):
        rows = [self.first, Frame("front", self.t, 1, 1, b"RGB", vehicle_id="B"),
                Frame("front", self.t - 2, 1, 1, b"RGB", vehicle_id="A")]
        self.assertEqual(write_frames(rows, self.out), 3)
        self.assertEqual(list(read_frames(self.out)), rows)
        summary = inspect_frames(read_frames(self.out))
        self.assertEqual(summary["frames"], 3)
        a, b = summary["cameras"]
        self.assertEqual(a["first_capture_ns"], self.t - 2)
        self.assertEqual(a["max_delivery_lag_ns"], 40)
        self.assertIsNone(b["max_delivery_lag_ns"])
        with self.assertRaises(FileExistsError):
            write_frames([], self.out)
        self.assertEqual(list(read_frames(self.out)), rows)

    def test_partial_or_duplicate_input_is_not_published(self):
        def partial():
            yield self.first
            raise VisionError("bad footer")
        for rows in ([], [self.first, self.first], partial()):
            with self.assertRaises(VisionError):
                write_frames(rows, self.out)
            self.assertFalse(self.out.exists())

    def test_gazebo_worker_schema(self):
        self.out.mkdir()
        (self.out / "000001.rgb").write_bytes(b"RGB")
        row = dict(sensor_id="front", capture_ns=self.t, width=1, height=1, rgb="000001.rgb")
        index = self.out / "frames.jsonl"
        index.write_text(json.dumps(row) + "\n")
        self.assertEqual(list(read_frames(self.out)), [Frame("front", self.t, 1, 1, b"RGB")])
        for bad in [{"rgb": "../000001.rgb"}, {"capture_ns": 10.1}, {"width": 0},
                    {"width": 2**31}, {"format": "BGR8"}, {"capture_ns": True},
                    {"metadata": {"invalid": float("inf")}}, {"delivery_ns": 0}]:
            index.write_text(json.dumps({**row, **bad}))
            with self.subTest(bad=bad), self.assertRaises(VisionError):
                list(read_frames(self.out))
        for bad in ["{}", "", '{"sensor_id":"front","sensor_id":"rear"}',
                    (json.dumps(row) + "\n") * 2]:
            index.write_text(bad)
            with self.assertRaises(VisionError):
                list(read_frames(self.out))

    def test_corrupted_payload_or_symlink(self):
        write_frames([self.first], self.out)
        target = self.out / "000001.rgb"
        for data in [b"XY", b"XYZ", b"ABCD"]:
            target.write_bytes(data)
            with self.assertRaises(VisionError):
                list(read_frames(self.out))
        target.rename(self.root / "outside")
        (self.root / "outside").write_bytes(self.first.rgb)
        target.symlink_to(self.root / "outside")
        with self.assertRaises(VisionError):
            list(read_frames(self.out))
