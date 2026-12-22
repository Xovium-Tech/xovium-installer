import os
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "backend"))
from xovium_vision import Frame, VisionError
from xovium_vision.effects import process


class Optics(unittest.TestCase):
    def test_bad_args_never_load_a_library(self):
        for params in (dict(sigma_px=-1), dict(drops=513), dict(seed=2**32),
                       dict(shake_px=float("nan")), dict(focal_px=0)):
            with self.assertRaises(VisionError):
                list(process([], "never-loaded", **params))

    @unittest.skipUnless(os.environ.get("XOVIUM_TEST_CAMERA_LIB"), "Set XOVIUM_TEST_CAMERA_LIB to the built camera library")
    def test_native_shared_optics(self):
        lib = os.environ["XOVIUM_TEST_CAMERA_LIB"]
        rgb = bytes(range(256)) * 36
        a = Frame("lens", 7, 64, 48, rgb, vehicle_id="a", metadata={"focal_px": 52})
        b = Frame("lens", 7, 64, 48, rgb, vehicle_id="b",
                  metadata={"calibration": {"Effective": {"Fx": 52}}})
        self.assertEqual(next(process([a], lib)).rgb, rgb)
        changed = list(process([a, b], lib, drops=16))
        self.assertNotEqual(changed[0].rgb, rgb)
        self.assertEqual(changed[0].rgb, changed[1].rgb)
        self.assertEqual(changed, list(process([a, b], lib, drops=16)))
        self.assertEqual(a.rgb, rgb)
        with self.assertRaises(VisionError):
            list(process(changed, lib, drops=10))
        with self.assertRaises(VisionError):
            list(process([Frame("lens", 0, 64, 48, rgb)], lib, drops=10))
        with self.assertRaises(VisionError):
            list(process([a, a], lib))
