#!/usr/bin/env python3
"""Read recorded camera data and compare perception results without launching a simulator."""
import argparse
import json
import os
from pathlib import Path
import shlex
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "backend"))
from xovium_vision import effects, flightgear, profile, runway, unreal
from xovium_vision.core import json_text
from xovium_vision.dataset import inspect_frames, read_frames, write_frames


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)

    extract = commands.add_parser("unreal", help="Extract RGB8 from a .xovrec or records.jsonl export")
    extract.add_argument("recording", type=Path)
    extract.add_argument("-o", "--output", required=True, type=Path, help="New dataset directory")
    extract.add_argument("--vehicle-id")
    extract.add_argument("--sensor-id")

    labels = commands.add_parser("runway-labels", help="Derive runway references from synchronized Unreal masks")
    labels.add_argument("recording", type=Path)
    labels.add_argument("--sensor-id", required=True, help="RGB or RGBD camera")
    labels.add_argument("--mask-id", required=True, help="Aligned segmentation camera")
    labels.add_argument("--label", type=int, required=True, help="Class assigned to the runway surface")
    labels.add_argument("--vehicle-id")
    labels.add_argument("-o", "--output", required=True, type=Path, help="New reference JSONL file")

    prepare = commands.add_parser("flightgear-args", help="Print additional FG_ARGS_ADD options")
    prepare.add_argument("csv", type=Path, help="New path for the FlightGear capture")
    prepare.add_argument("--hz", type=int, default=30)
    convert = commands.add_parser("flightgear", help="Convert FlightGear vehicle poses to JSONL")
    convert.add_argument("csv", type=Path)
    convert.add_argument("-o", "--output", required=True, type=Path, help="New trajectory JSONL file")

    inspect = commands.add_parser("inspect", help="Validate a dataset and inspect captures per camera")
    check = commands.add_parser("check-profile", help="Compare captured images with a model camera-profile")
    optics = commands.add_parser("optics", help="Apply shared offline camera effects")
    score = commands.add_parser("score", help="Score runway centres at 75 percent of image height")
    for command in (inspect, check, optics, score):
        command.add_argument("dataset", type=Path, help="Directory containing frames.jsonl and RGB8 files")
    check.add_argument("profile", type=Path, help="Nominal camera-profile JSON from Xovium Model Editor")
    check.add_argument("--focal-tolerance-px", type=float, default=0.5)
    optics.add_argument("--library", required=True, type=Path, help="Trusted local libxovium_camera.so")
    optics.add_argument("-o", "--output", required=True, type=Path, help="New dataset directory")
    optics.add_argument("--sigma-px", type=float, default=0)
    optics.add_argument("--shake-px", type=float, default=0)
    optics.add_argument("--drops", type=int, default=0)
    optics.add_argument("--seed", type=int, default=13)
    optics.add_argument("--focal-px", type=float, help="Override all recorded focal lengths for wet optics")
    score.add_argument("--truth", required=True, type=Path)
    score.add_argument("--predictions", required=True, type=Path)
    score.add_argument("--tolerance-px", type=float, default=5.0)
    score.add_argument("--strict", action="store_true", help="Exit 1 on any miss, false positive or outlier")
    return parser.parse_args()


def write_rows(rows, output, label):
    # Validate the full trace before publishing. link() refuses an existing output.
    with tempfile.TemporaryDirectory(dir=output.parent) as tmp:
        staged = Path(tmp) / "poses.jsonl"
        with staged.open("x", encoding="utf-8") as file:
            count = 0
            for count, row in enumerate(rows, 1):
                file.write(json_text(row) + "\n")
            if not count:
                raise ValueError(f"No {label} to write")
        os.link(staged, output)
    return {label: count, "output": str(output)}


def run(args):
    if args.command == "unreal":
        frames = unreal.frames(args.recording, sensor_id=args.sensor_id, vehicle_id=args.vehicle_id)
    elif args.command == "runway-labels":
        from xovium_vision.labels import runway_labels
        rows = runway_labels(args.recording, sensor_id=args.sensor_id, mask_id=args.mask_id,
                             vehicle_id=args.vehicle_id, label=args.label)
        return write_rows(rows, args.output, "labels")
    elif args.command == "flightgear":
        return write_rows(flightgear.poses(args.csv), args.output, "poses")
    else:
        frames = read_frames(args.dataset)
        if args.command == "inspect":
            return inspect_frames(frames)
        if args.command == "check-profile":
            return profile.check(frames, args.profile, focal_tolerance_px=args.focal_tolerance_px)
        if args.command == "score":
            return runway.evaluate(frames, args.truth, args.predictions, tolerance_px=args.tolerance_px)
        frames = effects.process(frames, args.library, sigma_px=args.sigma_px, shake_px=args.shake_px,
                                 drops=args.drops, seed=args.seed, focal_px=args.focal_px)
    return {"frames": write_frames(frames, args.output), "output": str(args.output)}


def main():
    args = arguments()
    try:
        if args.command == "flightgear-args":
            print(shlex.join(flightgear.capture_args(args.csv, args.hz)))
            return 0
        result = run(args)
        print(json.dumps(result, indent=2, allow_nan=False))
        if args.command == "score" and args.strict:
            return int(any(camera["first_violation"] is not None for camera in result["cameras"]))
        return 0
    except (ValueError, OSError) as exc:
        print(f"vision: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
