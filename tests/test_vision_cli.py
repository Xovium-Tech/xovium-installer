"""Black-box checks of the entry point shipped inside a source archive."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tests"))
from test_vision_unreal import image_row, encode_record, xovrec
from test_vision_labels import pair


class CommandLine(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def invoke(self, *args, status=0):
        result = subprocess.run([sys.executable, "-B", ROOT / "tools/vision.py", *args],
                                text=True, capture_output=True, cwd=self.root, timeout=20)
        self.assertEqual(result.returncode, status, result.stderr)
        self.assertNotIn("Traceback", result.stderr)
        return result.stdout

    def test_records_to_score(self):
        row = image_row(rgbd=True)
        src = self.root / "source.xovrec"
        records = [{"event": "session", "version": 1}, {"sequence": 1, **row},
                   {"event": "session_end", "version": 1, "complete": True, "accepted": 1,
                    "written": 1, "lost": 0, "rejected": 0, "error": ""}]
        src.write_bytes(xovrec.MAGIC + b"".join(map(encode_record, records)))
        self.invoke("unreal", src, "-o", "rgb")
        self.invoke("unreal", src, "-o", "rgb", status=2)
        report = json.loads(self.invoke("inspect", "rgb"))
        self.assertEqual(report["frames"], 1)
        self.assertEqual(report["cameras"][0]["max_delivery_lag_ns"], 36_000_000)
        ident = dict(sensor_id=row["sensor_id"], vehicle_id=row["vehicle"], capture_ns=row["time_us"] * 1000)
        truth, predictions = self.root / "truth.jsonl", self.root / "predictions.jsonl"
        truth.write_text(json.dumps({**ident, "center_x_px": 1.0}))
        cmd = ("score", "rgb", "--truth", truth, "--predictions", predictions)
        self.invoke(*cmd, status=2)
        predictions.write_text(json.dumps({**ident, "center_x_px": None}))
        result = json.loads(self.invoke(*cmd, "--strict", status=1))
        self.assertEqual(result["cameras"][0]["missed"], 1)
        self.invoke(*cmd)
        predictions.write_text(truth.read_text())
        self.invoke(*cmd, "--strict")
        self.invoke("optics", "rgb", "-o", "ignored", "--library", "missing.so", status=2)
        self.assertFalse((self.root / "ignored").exists())

    def test_mask_cli_produces_score_input_and_rejects_an_unpaired_frame(self):
        rgb, mask = pair()
        src = self.root / "approach.xovrec"
        def capture(records):
            entries = [{"event": "session", "version": 1}]
            entries.extend({"sequence": i, **row} for i, row in enumerate(records, 1))
            entries.append({"event": "session_end", "version": 1, "complete": True,
                            "accepted": len(records), "written": len(records),
                            "lost": 0, "rejected": 0, "error": ""})
            src.write_bytes(xovrec.MAGIC + b"".join(map(encode_record, entries)))

        capture([mask, rgb])
        cmd = ("runway-labels", src, "--sensor-id", "front", "--mask-id", "mask", "--label", "42")
        self.invoke("unreal", src, "--sensor-id", "front", "-o", "rgb")
        self.invoke(*cmd, "-o", "reference")
        truth = json.loads((self.root / "reference").read_text())
        self.assertEqual(truth["center_x_px"], 3.5)
        (self.root / "predictions").write_text(json.dumps({**truth, "center_x_px": 4.25}))
        result = self.invoke("score", "rgb", "--truth", "reference", "--predictions", "predictions")
        self.assertEqual(json.loads(result)["cameras"][0]["mae_px"], 0.75)
        capture([rgb, mask, pair(4100)[0]])
        self.invoke(*cmd, "-o", "broken", status=2)
        self.assertFalse((self.root / "broken").exists())

    def test_flightgear_export(self):
        src = self.root / "flight.csv"
        self.assertIn("--generic=file,out,30,", self.invoke("flightgear-args", src))
        src.write_text("0.001000001,47,8,1000,0,0,90\n")
        self.invoke("flightgear-args", src, status=2)
        self.invoke("flightgear", src, "-o", "route.jsonl")
        self.invoke("flightgear", src, "-o", "route.jsonl", status=2)
        row = json.loads((self.root / "route.jsonl").read_text())
        self.assertEqual(row["capture_ns"], 1000001)
        self.assertAlmostEqual(row["altitude_msl_m"], 304.8)
        src.write_text(src.read_text() + "incomplete\n")
        self.invoke("flightgear", src, "-o", "partial.jsonl", status=2)
        self.assertFalse((self.root / "partial.jsonl").exists())
