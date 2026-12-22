"""GT camera settings, launch selection and FlightGear-only upgrade without a display."""
import contextlib
import io
import json
import os
from pathlib import Path
import runpy
import shlex
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'backend'))
import xovium_installer as cli
from installers import flightgear_cameras as cameras
from xovium.core import Context, Error
from xovium.layout import LAYOUT_VERSION

ASSETS = ROOT / 'backend/assets'
SCRIPTS = ASSETS / 'runtime/scripts'


class FlightGearCameras(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.prefix = self.root / 'workspace with spaces'
        self.native = self.prefix / 'simulation/flightgear/cameras'
        self.local = self.prefix / 'tools/flightgear/usr'
        self.data = self.local / 'share/games/flightgear'
        self.data.mkdir(parents=True)
        (self.data / 'defaults.xml').touch()
        for binary in (self.local / 'games/fgfs', self.native / 'bin/fgfs'):
            binary.parent.mkdir(parents=True)
            binary.touch(mode=0o755)
        (self.native / 'cameras.xml').touch()
        (self.root / 'sitl_run.sh').write_text(
            'printf "%s\\n" "$FG_BINARY" "${FG_ROOT:-}" "${FG_ARGS_ADD:-}" "$@"\n')

    def launch(self, *args, **env):
        result = subprocess.run(
            ['bash', SCRIPTS / 'lib/flightgear.sh', 'px4', self.prefix / 'px4/source', *args],
            env={'PATH': '/usr/bin:/bin', 'XOVIUM_FG_BRIDGE': str(self.root), **env},
            text=True, capture_output=True, check=True, timeout=5)
        return result.stdout.splitlines()

    def test_air_start_uses_500_hz_without_changing_px4_socket_rates(self):
        aircraft = self.root / 'rascal-electric.json'
        aircraft.write_text(json.dumps({'FgModel': 'Rascal110-Electric-YASim', 'Url': '', 'Controls': []}))
        (self.root / 'px4bridge.xml').write_text('<PropertyList/>')
        env = {'XDG_DATA_HOME': str(self.root), 'FG_ARGS_ADD': '--in-air --altitude=1600 --vc=36'}
        self.enterContext(contextlib.chdir(self.root))
        self.enterContext(contextlib.redirect_stdout(io.StringIO()))
        self.enterContext(patch.dict(os.environ, env, clear=True))
        self.enterContext(patch.object(sys, 'argv', ['FG_run.py', str(aircraft), '0']))
        # Stop at the launch boundary, before the bridge writes the live session PID.
        with patch.object(subprocess, 'Popen', side_effect=ChildProcessError) as launch:
            with self.assertRaises(ChildProcessError):
                runpy.run_path(str(ASSETS / 'flightgear/FG_run.py'))
        command = launch.call_args.args[0]
        self.assertIn('--in-air', command)
        self.assertEqual([arg for arg in command if 'model-hz' in arg], ['--model-hz=500'])
        self.assertIn('--generic=socket,out,100,127.0.0.1,15200,udp,FGtoPX4', command)
        self.assertIn('--generic=socket,in,100,,15300,udp,PX4toFG', command)

    def test_gt_mounts_and_video(self):
        xml = ET.parse(ASSETS / 'flightgear/native-camera/cameras.xml')
        group = xml.find('sim/rendering/camera-group')
        self.assertEqual(len(group.findall('window')), 1)
        main, front, bottom = group.findall('camera')
        self.assertIsNone(main.find('stream'))
        for camera, pitch, near, port in [(front, 0, 0.4, '5606'), (bottom, -90, 0.2, '5604')]:
            self.assertEqual(camera.findtext('view/aircraft-relative'), 'true')
            self.assertEqual(float(camera.findtext('view/pitch-deg', '0')), pitch)
            self.assertEqual(float(camera.findtext('frustum/near')), near)
            for tag in ('texture', 'viewport'):
                self.assertEqual(camera.findtext(tag + '/width'), '1920')
                self.assertEqual(camera.findtext(tag + '/height'), '1080')
            self.assertEqual({e.tag: e.text for e in camera.find('stream')}, {
                'enabled': 'true', 'fps': '30', 'udp-host': '127.0.0.1',
                'udp-port': port, 'bitrate-kbps': '12000'})

    def test_main_view_and_scene_preserved(self):
        for view in ('chase', 'front', 'bottom'):
            lines = self.launch('--camera', view, '--extra', FG_ARGS_ADD='--config="my world.xml"')
            self.assertEqual(lines[1:3], [str(self.native / 'bin/fgfs'), str(self.data)])
            self.assertEqual(shlex.split(lines[3]), ['--config=my world.xml',
                             '--prop:/sim/xovium/camera=' + view, '--config=' + str(self.native / 'cameras.xml')])
            self.assertEqual(lines[-1], '--extra')
            self.assertNotIn('--camera', lines[4:])

    def test_stock_custom_and_cloud_binaries(self):
        packaged = str(self.local / 'games/fgfs')
        lines = self.launch('--no-camera-streams', '--camera', 'front')
        self.assertEqual(lines[:3], [packaged, str(self.data), ' --prop:/sim/xovium/camera=front'])
        self.assertNotIn('--no-camera-streams', lines)
        self.assertEqual(self.launch(FG_BINARY='/custom/fgfs', XOVIUM_CLOUDS='1')[:3],
                         ['/custom/fgfs', '', ''])
        lines = self.launch(FG_BINARY=packaged, XOVIUM_CLOUDS='1', FG_ARGS_EX='--enable-clouds')
        self.assertEqual(lines[1], str(self.native / 'bin/fgfs'))
        self.assertIn('--disable-rembrandt', shlex.split(lines[3]))
        self.native.rename(self.prefix / 'disabled')
        self.assertEqual(self.launch()[0], packaged)

    def test_rover_keeps_packaged_renderer(self):
        (self.root / 'run_rover.py').write_text(
            'import os\nprint(os.environ["FG_BINARY"], os.getenv("FG_ARGS_ADD", ""))\n')
        lines = self.launch(XOVIUM_VEHICLE='r1_rover', XOVIUM_ROVER_BRIDGE=str(self.root))
        self.assertEqual(lines, [str(self.local / 'games/fgfs') + ' '])

    def test_refresh_only_installed_flightgear(self):
        kit = self.root / 'kit'
        kit.mkdir()
        (kit / 'backend').symlink_to(ROOT / 'backend', target_is_directory=True)
        self.enterContext(patch.object(cli, 'ROOT', kit))
        self.enterContext(patch.object(cli, 'preflight'))
        self.enterContext(patch.object(cameras, 'assert_idle'))
        self.enterContext(patch.object(Context, 'start_log', Context.save))
        self.enterContext(patch.object(Context, 'recover_apt'))
        packages = self.enterContext(patch.object(Context, 'ensure_packages'))
        self.enterContext(contextlib.redirect_stdout(io.StringIO()))
        command = ['--refresh-flightgear-cameras']
        with self.assertRaisesRegex(Error, 'Install FlightGear first'):
            cli.main(command + ['--dry-run'])
        ctx = Context(kit, cli.parser().parse_args([]))
        ctx.state['layout_version'] = LAYOUT_VERSION
        other = {'status': 'installed', 'artifacts': ['existing']}
        ctx.state['components'] = {'px4': other, 'flightgear': dict(other), 'isaac': other}
        ctx.save()
        before = ctx.state_file.read_bytes()
        self.assertEqual(cli.main(command + ['--dry-run']), 0)
        self.assertEqual(ctx.state_file.read_bytes(), before)
        packages.assert_not_called()
        with patch.object(cameras, 'build', return_value=Path(sys.executable)):
            for _ in range(2):
                self.assertEqual(cli.main(command), 0)
        state = json.loads(ctx.state_file.read_text())
        self.assertEqual(state['components']['px4'], other)
        self.assertEqual(state['components']['isaac'], other)
        artifacts = state['components']['flightgear']['artifacts']
        self.assertIn('existing', artifacts)
        self.assertEqual(len(set(artifacts)), len(artifacts))
        self.assertIn('simulation/flightgear/cameras/bin/fgfs', artifacts)
        self.assertIn('scripts/flightgear/view-camera.sh', artifacts)
        self.assertTrue(all((ctx.prefix / f).is_file() for f in artifacts if f != 'existing'))
        self.assertIn('gstreamer1.0-plugins-ugly', packages.call_args.args[0])
        self.assertNotIn('flightgear', packages.call_args.args[0])
