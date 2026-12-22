"""Verify the model tool, compiled Gazebo recorder and offline optics together."""
import argparse
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "backend"))
from xovium_vision import effects, profile, unreal
from xovium_vision.dataset import read_frames, write_frames


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera-build", type=Path, required=True, help="Camera CMake build with tests")
    parser.add_argument("--model-tool", type=Path, required=True, help="Path to xovium-model-tool")
    parser.add_argument("--recording", type=Path, help="Optional Unreal RGB8 or RGBD .xovrec")
    args = parser.parse_args()
    tool = args.model_tool.resolve()
    build = args.camera_build.resolve()
    native = build / "libxovium_camera.so"
    with tempfile.TemporaryDirectory() as name:
        tmp = Path(name)
        # Reproduce the worker fixture's known pinhole optics independently in SDF.
        sdf = tmp / "camera.sdf"
        sdf.write_text(f"""<sdf version="1.9"><model name="rig"><link name="body">
            <sensor type="camera" name="camera_front"><update_rate>30</update_rate>
              <camera><horizontal_fov>{2*math.atan(63/(2*43.125))}</horizontal_fov>
                <image><width>63</width><height>32</height><format>R8G8B8</format></image>
              </camera>
            </sensor></link></model></sdf>""")
        workspace = tmp / "workspace"
        subprocess.run([tool, "import", sdf, "--workspace", workspace], check=True,
                       stdout=subprocess.DEVNULL, timeout=30)
        camera = tmp / "profile.json"
        camera.write_bytes(subprocess.check_output([tool, "camera-profile", "--workspace", workspace],
                                                   timeout=30))
        subprocess.run([build / "tests/core/rgb_capture_tests", tmp / "gz"], check=True,
                       stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=30)
        front = tmp / "gz/camera_front-5606"
        checked = profile.check(read_frames(front), camera)
        assert checked["cameras"][0]["frames"] == 2, checked
        assert checked["cameras"][0]["max_error_px"] < 1e-6
        assert next(read_frames(front)).capture_ns == 2**53 + 1
        sources = {"gazebo": tmp / "gz/camera_down-5604"}
        if args.recording:
            sources["unreal"] = tmp / "unreal"
            write_frames(unreal.frames(args.recording), sources["unreal"])
        result = {"profile": checked, "frames": {}}
        for source, folder in sources.items():
            dest = tmp / (source + "-optics")
            count = write_frames(effects.process(read_frames(folder), native, sigma_px=1.2), dest)
            before = read_frames(folder)
            repeat = effects.process(read_frames(folder), native, sigma_px=1.2)
            for original, processed, expected in zip(before, read_frames(dest), repeat, strict=True):
                assert processed == expected
                assert (original.key, original.delivery_ns) == (processed.key, processed.delivery_ns)
            result["frames"][source] = count
        print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
