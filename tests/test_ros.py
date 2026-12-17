"""Offline coverage for the optional ROS 2 bridge and MAVLink coexistence."""
import argparse
import hashlib
import io
import os
from pathlib import Path
import subprocess
import sys
import tarfile
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'backend'))
import wizard
import xovium_installer as cli
from installers import ros
from xovium import catalog, qgc_link, router_config
from xovium.core import Context, Error


class RosIntegration(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.base = Path(temp.name)
        self.prefix = self.base / 'installed workspace'
        self.kit = self.base / 'kit'
        self.kit.mkdir()
        self.ctx = Context(self.kit, argparse.Namespace(
            prefix=str(self.prefix), dry_run=False, action='install', jobs=1))
        self.ctx.assets = ROOT / 'backend/assets'
        self.ctx.config = self.ctx.state['config'] = dict(
            requested=['mavlink-router', 'ros'], wizard=dict(router=True, router_ports=router_config.DEFAULTS))
        self.ctx.say = lambda message: None

    def test_cli_dependency_and_dry_run(self):
        options = cli.parser().parse_args(['--ros', '--prefix', str(self.prefix), '--dry-run'])
        plan = cli.configure(Context(self.kit, options), cli.selection(options))
        self.assertEqual(plan, ['mavlink-router', 'ros'])
        self.assertIn('ros-jazzy-mavros', catalog.packages_for(plan, 'harmonic'))
        self.assertNotIn('ros', catalog.resolve(['mavlink-router'], 'harmonic'))
        self.assertNotIn('ros-jazzy-ros-base', catalog.packages_for(['mavlink-router'], 'harmonic'))
        self.assertFalse(self.prefix.exists())

    def test_wizard_optional_boolean(self):
        # Reproduce the older wizard wire format independently of current CLI defaults.
        request = dict(schema=5, autopilot='PX4', mode='SITL', prefix=str(self.prefix), unreal_archive='',
                       qgc_version=catalog.QGC_VERSION, router_ports=router_config.DEFAULTS, jobs=2,
                       px4_version='1.16.0', backend='harmonic', jetty=False, harmonic=False, sih=True,
                       flightgear=False, unreal=False, isaac_sih=False, isaac_physx=False, qgc=False,
                       router=False, world='baylands', seed=42, gazebo_model='rc_cessna',
                       flightgear_model='rc_cessna', airspeed=False, lidar=False, camera=False, license=False,
                       shared_selection=dict(world='baylands', model='rc_cessna', model_path='', model_base='rc_cessna'))
        self.assertNotIn('--ros', wizard.arguments(wizard.validate(request, self.kit)))
        validated = wizard.validate(dict(request, ros=True), self.kit)
        self.assertTrue(validated['router'])
        self.assertIn('--ros', wizard.arguments(validated))
        self.assertIn('--mavlink-router', wizard.arguments(validated))
        with self.assertRaises(Error):
            wizard.validate(dict(request, ros='yes'), self.kit)

    def test_ports_preserve_other_clients_and_avoid_collisions(self):
        ports = dict(router_config.DEFAULTS, qgc=14750, primary_app=14751)
        self.ctx.config['wizard']['router_ports'] = ports
        router_config.configure(self.ctx)
        qgc_link.setup(self.ctx)
        folder = self.prefix / 'tools/mavlink-router'
        self.assertEqual(router_config.read(folder / 'main.conf'), ports)
        automatic = router_config.parse((folder / 'ros.conf').read_text())
        self.assertEqual(automatic['General']['TcpServerPort'], '0')
        for section in automatic.sections():
            if section.startswith('UdpEndpoint '):
                self.assertEqual(automatic[section]['Address'], '127.0.0.1')
        self.assertEqual(automatic['UdpEndpoint mavros']['Port'], '14752')
        self.assertEqual(automatic['UdpEndpoint qgc']['Port'], '14750')
        self.assertIn('XOVIUM_ROS_PORT=14752', (self.prefix / 'scripts/network.env').read_text())
        router_config.configure(self.ctx)
        self.assertEqual((folder / 'main.conf').read_text().count('[UdpEndpoint mavros]'), 1)
        self.assertNotIn('mavros', router_config.render('', ports))

    def test_existing_ros_repository_is_reused(self):
        with patch.object(self.ctx, 'installed_packages', return_value={'ros2-apt-source'}), \
                patch.object(self.ctx, 'download') as download, patch.object(self.ctx, 'run') as command:
            ros.repository(self.ctx)
            download.assert_not_called()
            command.assert_not_called()
        self.assertNotIn('apt_pending', self.ctx.state)

    def test_geoid_integrity_and_edited_file_protection(self):
        archive = self.base / 'egm96-5.tar.bz2'
        data = b'fixture'
        with tarfile.open(archive, 'w:bz2') as files:
            item = tarfile.TarInfo('geoids/egm96-5.pgm')
            item.size = len(data)
            files.addfile(item, io.BytesIO(data))
        with patch.object(self.ctx, 'download', return_value=archive):
            with self.assertRaisesRegex(Error, 'checksum mismatch'):
                ros.geoid(self.ctx)
            with patch.object(ros, 'GRID_SHA256', hashlib.sha256(data).hexdigest()):
                path = ros.geoid(self.ctx)
                self.assertEqual(path.read_bytes(), data)
                path.write_bytes(b'user edit')
                with self.assertRaisesRegex(Error, 'Locally modified'):
                    ros.geoid(self.ctx)

    def runtime(self):
        self.ctx.copy_asset('runtime/scripts', 'scripts')
        router_config.configure(self.ctx)
        qgc_link.setup(self.ctx)
        scripts = self.prefix / 'scripts'
        self.ctx.copy_tree(ROOT / 'backend/assets/model-library/cessna.xovmodel',
                           'shared/models/cessna/model.xovmodel')
        self.ctx.copy_asset('shared/transform', 'shared/transform')
        for name in ('ros-router', 'ros', 'sih-px4'):
            self.ctx.launcher(name, ['/bin/true'])
        return scripts / 'run.sh'

    def test_session_switches(self):
        command = [self.runtime(), 'sih', '--headless', '--model', 'cessna', '--dry-run']
        def preview(*args):
            result = subprocess.run([*command, *args], capture_output=True, text=True, env={'PATH': os.environ['PATH']})
            self.assertEqual(result.returncode, 0, result.stderr)
            return [Path(line.split()[-1]).name for line in result.stdout.splitlines()
                    if line.startswith('Start:') and '/ros' in line]
        self.assertEqual(preview(), ['ros-router', 'ros'])
        self.assertEqual(preview('--ros'), ['ros-router', 'ros'])
        self.assertEqual(preview('--no-ros'), ['ros-router'])
        self.assertEqual(preview('--no-router'), [])
        self.assertEqual(preview('--ros', '--router'), ['ros'])
        self.assertEqual(preview('--no-ros', '--router'), [])
        failure = subprocess.run([*command, '--ros', '--no-router'], capture_output=True, text=True)
        self.assertNotEqual(failure.returncode, 0)
        self.assertIn('requires MAVLink Router', failure.stderr)
        self.assertFalse((self.prefix / 'runtime').exists())

    def test_px4_and_ardupilot_mavros_profiles(self):
        root = self.base / 'jazzy'
        node = root / 'lib/mavros/mavros_node'
        node.parent.mkdir(parents=True)
        node.write_text('#!/bin/bash\nprintf "%s\\n" "$@" "$GEOGRAPHICLIB_GEOID_PATH" "$ROS_AUTOMATIC_DISCOVERY_RANGE"\n')
        node.chmod(0o755)
        (root / 'setup.bash').write_text('test -z "$UNSET_HOOK_VALUE"\n')
        for name, profile, system_id in [('sih', 'px4', 3), ('ardupilot', 'apm', 11),
                                         ('ardupilot-gazebo-harmonic', 'apm', 11)]:
            env = dict(PATH=os.environ['PATH'], XOVIUM_SESSION_LOG_DIR=str(self.base), XOVIUM_ROS_PORT='14750',
                       XOVIUM_SESSION_SIMULATOR=name, XOVIUM_AP_SYSID='11', PX4_INSTANCE='2')
            cmd = ['bash', self.ctx.assets / 'runtime/scripts/lib/mavros.sh', root, self.prefix]
            output = subprocess.check_output(cmd, env=env, text=True)
            self.assertIn(f'{profile}_config.yaml', output)
            self.assertIn(f'tgt_system:={system_id}', output)
            if profile == 'apm':
                self.assertIn('system_id:=255', output.splitlines())
                custom = subprocess.check_output(cmd, env=dict(env, XOVIUM_AP_GCS_SYSID='253'), text=True)
                self.assertIn('system_id:=253', custom.splitlines())
                self.assertIn('tgt_system:=11', custom.splitlines())
                for bad in ('0', '256', '1.2', 'invalid'):
                    result = subprocess.run(cmd, env=dict(env, XOVIUM_AP_GCS_SYSID=bad), capture_output=True)
                    self.assertNotEqual(result.returncode, 0)
                    self.assertIn(b'ground station', result.stderr)
            else:
                self.assertNotIn('system_id:=', output)
            self.assertIn('fcu_url:=udp://127.0.0.1:14750@', output)
            self.assertIn(str(self.prefix / 'tools/ros/geoids'), output)
            self.assertIn('LOCALHOST', output)

    def test_sitl_streams_start_without_an_external_ground_station(self):
        rates = self.ctx.assets / 'runtime/scripts/lib/ardupilot-telemetry.parm'
        params = dict(line.split() for line in rates.read_text().splitlines() if line and not line.startswith('#'))
        self.assertEqual(set(params), {'SR0_RAW_SENS', 'SR0_EXT_STAT', 'SR0_RC_CHAN', 'SR0_POSITION',
                                       'SR0_EXTRA1', 'SR0_EXTRA2', 'SR0_EXTRA3'})
        self.assertTrue(all(1 <= int(rate) <= 10 for rate in params.values()))


if __name__ == '__main__':
    unittest.main()
