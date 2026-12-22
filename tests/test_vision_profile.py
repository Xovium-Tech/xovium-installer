import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "backend"))
from xovium_vision import Frame, VisionError
from xovium_vision.profile import check


class Profile(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name) / "profile.json"
        self.camera = dict(name="front", sensor_id="uuid-42", format="RGB8", projection="pinhole",
                           width=4, height=2, focal_px=2.0, horizontal_fov_rad=1.57079632679)
        self.write([self.camera])

    def write(self, cameras):
        profile = dict(ok=True, nominal=True, schema="xovium.camera.v1", cameras=cameras)
        self.path.write_text(json.dumps(profile))

    def test_native_identifiers(self):
        a = Frame("front", 0, 4, 2, bytes(24), metadata={"focal_px": 2.125})
        b = Frame("uuid-42", 0, 4, 2, bytes(24), metadata={"calibration": {"Effective": {"Fx": 2.0}}})
        for frame in (a, b):
            summary = check([frame], self.path)
            self.assertEqual(summary["cameras"][0]["model_sensor_id"], "uuid-42")
        with self.assertRaises(VisionError):
            check([a], self.path, focal_tolerance_px=0.1)

    def test_duplicate_names_on_distinct_links(self):
        self.write([self.camera, {**self.camera, "sensor_id": "uuid-43"}])
        a = Frame("uuid-42", 0, 4, 2, bytes(24), metadata={"focal_px": 2})
        self.assertEqual(check([a], self.path)["cameras"][0]["model_sensor_id"], "uuid-42")
        ambiguous = Frame("front", 0, 4, 2, bytes(24), metadata={"focal_px": 2})
        with self.assertRaisesRegex(VisionError, "Ambiguous"):
            check([ambiguous], self.path)

    def test_missing_or_mismatched_cameras(self):
        for frame in [Frame("front", 0, 4, 2, bytes(24)),
                      Frame("front", 0, 4, 2, bytes(24), metadata={"focal_px": 3.0}),
                      Frame("rear", 0, 4, 2, bytes(24), metadata={"focal_px": 2.0}),
                      Frame("front", 0, 4, 1, bytes(12), metadata={"focal_px": 2.0})]:
            with self.assertRaises(VisionError):
                check([frame], self.path)
        correct = Frame("front", 0, 4, 2, bytes(24), metadata={"focal_px": 2.0})
        for cameras in [[], [self.camera, {**self.camera, "sensor_id": "uuid-43"}],
                        [{**self.camera, "focal_px": 3}]]:
            self.write(cameras)
            with self.assertRaises(VisionError):
                check([correct], self.path)
