"""Private LiDAR installation tests run with no GPU, UE or private checkout."""
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "backend"))
from xovium.core import Context, Error
from xovium import ray_lidar as rt
from xovium_installer import parser, ready


class RayLidarInstall(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.source = self.root / "plugin"
        ctx = self.ctx = Context(self.root / "kit", SimpleNamespace(
            prefix=str(self.root / "installed"), dry_run=False, jobs=3, action="install"))
        ctx.save = lambda: None
        ctx.start_log = lambda: None
        self.target = ctx.prefix / rt.PLUGIN
        for name in (*rt.REQUIRED, ".git/config", "Binaries/test", "Source/foreign.log"):
            path = self.source / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text("test")

    def test_opt_in_and_pin(self):
        ctx = self.ctx
        with patch.object(ctx, "clone", return_value=self.source) as clone, patch.object(ctx, "run", return_value=""):
            self.assertEqual(rt.stage(ctx), [])
            ctx.options = parser().parse_args(["--refresh-unreal", "--unreal-rt-lidar"])
            ctx.dry = True
            self.assertEqual(rt.stage(ctx), [])
            self.assertFalse(self.target.exists())
            clone.assert_not_called()
            ctx.dry = False
            artifacts = rt.stage(ctx)
            self.assertRegex(rt.REVISION, r"^[a-f0-9]{40}$")
            clone.assert_called_once_with(rt.URL, rt.REVISION, f"cache/unreal-rt-lidar/{rt.REVISION}")
            self.assertEqual(artifacts, [self.target / rt.DESCRIPTOR, self.target / rt.BINARY])
            ctx.options.unreal_rt_lidar = None
            self.assertEqual(rt.stage(ctx), artifacts)
            clone.assert_called_once()

    def test_local_checkout_preserves_edits(self):
        self.ctx.options.unreal_rt_lidar = str(self.source)
        with patch.object(self.ctx, "clone", side_effect=AssertionError):
            rt.stage(self.ctx)
            rt.stage(self.ctx)
        self.assertEqual({str(p.relative_to(self.target)) for p in self.target.rglob("*") if p.is_file()},
                         set(rt.REQUIRED))
        (self.target / "Shaders/Trace.comp").write_text("local edits")
        (self.source / rt.DESCRIPTOR).write_text("upstream update")
        with self.assertRaisesRegex(Error, "Locally modified"):
            rt.stage(self.ctx)
        self.assertEqual((self.target / rt.DESCRIPTOR).read_text(), "test")

    def test_link_refused(self):
        (self.source / "Source/link.h").symlink_to(self.source / ".git/config")
        self.ctx.options.unreal_rt_lidar = str(self.source)
        with self.assertRaisesRegex(Error, "link"):
            rt.stage(self.ctx)
        self.assertFalse(self.target.exists())

    def test_focused_rebuild(self):
        ctx = self.ctx
        ctx.options.unreal_rt_lidar = str(self.source)
        base = ctx.prefix / "simulation/unreal-engine"
        project = base / "bridge/Unreal/PX4Unreal.uproject"
        for path in (project, base / "engine/Engine/Build/BatchFiles/Linux/Build.sh",
                     ctx.prefix / "scripts/lib/session-model.py", ctx.assets / "unreal/Unreal/Source/project.cpp",
                     ctx.assets / "unreal/Unreal/Plugins/XoviumSensors/Source/sensor.cpp"):
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text("keep")
        (project.parent / "Plugins").symlink_to("../../plugins")
        entry = {"artifacts": [str(project.relative_to(ctx.prefix))], "status": "installed"}
        ctx.state["components"]["unreal-engine"] = entry
        self.assertFalse(ready(ctx, "unreal-engine"))
        def build(*args):
            self.assertIn("PX4UnrealEditor", args)
            self.assertIn("-MaxParallelActions=3", args)
            binary = self.target / rt.BINARY
            binary.parent.mkdir(parents=True, exist_ok=True)
            binary.write_text("binary")
        with patch("xovium.core.assert_idle"), patch.object(ctx, "run", side_effect=build):
            rt.refresh(ctx)
            rt.refresh(ctx)
        self.assertEqual((ctx.prefix / "scripts/lib/session-model.py").read_text(), "keep")
        self.assertTrue((base / "plugins/XoviumSensors/Source/sensor.cpp").is_file())
        self.assertTrue((project.parent / "Source/project.cpp").is_file())
        self.assertEqual(len(entry["artifacts"]), 3)
        ctx.options.unreal_rt_lidar = None
        self.assertTrue(ready(ctx, "unreal-engine"))
