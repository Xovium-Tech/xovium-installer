"""Offline installer, editor and session checks. See the README for live tests."""
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch
import xml.etree.ElementTree as ET
import zipfile

ROOT = Path(__file__).resolve().parents[1]
ASSETS = ROOT / 'backend/assets'
sys.path.insert(0, str(ROOT / 'backend'))
sys.path.insert(0, str(ASSETS / 'runtime/scripts/lib'))
import ardupilot as runtime
import wizard
import xovium_installer as cli
from installers import ardupilot
from xovium import catalog, model_library, router_config, simulation_profiles
from xovium.core import Context, Error


class ArduPilotIntegration(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.kit = Path(folder.name) / 'kit'
        self.kit.mkdir()
        (self.kit / 'xovium_installer.py').write_bytes((ROOT / 'backend/xovium_installer.py').read_bytes())
        self.prefix = self.kit.parent / 'workspace'
        self.log = []

    def context(self, *args):
        options = cli.parser().parse_args([*args, '--prefix', str(self.prefix)])
        ctx = Context(self.kit, options)
        ctx.assets = ASSETS
        ctx.say = self.log.append
        return ctx

    def test_native_and_gazebo_plans(self):
        for flags, expected in [([], ['ardupilot']),
                                (['--gazebo-jetty', '--gazebo-harmonic', '--ros'],
                                 ['ardupilot', 'ardupilot-gazebo-jetty', 'ardupilot-gazebo-harmonic',
                                  'mavlink-router', 'ros'])]:
            ctx = self.context('--dry-run', '--ardupilot', '--ardupilot-model', 'iris', *flags)
            plan = cli.configure(ctx, cli.selection(ctx.options))
            self.assertEqual(plan, expected)
            self.assertEqual(ctx.config['ardupilot_model'], 'iris')
            self.assertEqual('rapidjson-dev' in catalog.packages_for(plan, 'harmonic'), bool(flags))
            cli.install_plan(ctx, plan)
            self.assertIn('Order: ' + ' -> '.join(expected), self.log)
            self.assertFalse(self.prefix.exists())
        for args in [('--ardupilot', '--sih-core'), ('--ardupilot', '--px4'),
                     ('--ardupilot-model', 'rover'), ('--ardupilot', '--gazebo-backend', 'jetty')]:
            with self.assertRaises(Error):
                cli.selection(self.context(*args).options)

    def test_add_to_existing_workspace(self):
        for flags, order in [(['--ardupilot', '--ros'], 'ardupilot -> mavlink-router -> ros'),
                             (['--ros'], 'mavlink-router -> ros')]:
            ctx = self.context('--dry-run', *flags)
            previous = dict(requested=['px4', 'unreal-engine'], px4_version='1.16.0')
            previous['wizard'] = simulation_profiles.defaults(previous)
            previous['wizard']['shared_selection']['model'] = 'r1_rover'
            ctx.state.update(layout_version=2, components={'px4': {'status': 'installed'}}, config=previous)
            cli.install_plan(ctx, cli.configure(ctx, cli.selection(ctx.options)))
            self.assertIn('Order: ' + order, self.log)
            self.assertIn('unreal-engine', ctx.config['requested'])
            self.assertEqual(ctx.config['wizard']['shared_selection']['model'], 'r1_rover')
            self.assertFalse(self.prefix.exists())

    def test_wizard(self):
        data = dict(schema=1, autopilot='ArduPilot', mode='SITL', ardupilot_model='rover',
                    ardupilot_version=catalog.ARDUPILOT_VERSION, prefix=str(self.prefix), jobs=2,
                    jetty=True, harmonic=False, qgc=False, qgc_version=catalog.QGC_VERSION,
                    router=False, router_ports=router_config.DEFAULTS)
        self.assertNotIn('--ros', wizard.arguments(wizard.validate(data, self.kit)))
        args = wizard.arguments(wizard.validate(dict(data, ros=True), self.kit))
        self.assertIn('--ros', args)
        self.assertIn('--mavlink-router', args)
        self.assertIn('--gazebo-jetty', args)
        self.assertNotIn('--px4', args)
        for invalid in [dict(ros=1), dict(jobs=True), dict(ardupilot_model='unknown'),
                        dict(ardupilot_version='latest'), dict(mode='HITL'), dict(backend='harmonic')]:
            with self.assertRaises(Error):
                wizard.validate(dict(data, **invalid), self.kit)

    def test_world_location_and_heading(self):
        path = self.kit / 'airfield.sdf'
        root = ET.parse(ASSETS / 'ardupilot/world.sdf')
        pose = root.find('world/frame/pose')
        pose.text = '0 0 0 0 0 ' + str(math.pi / 4)
        root.find('world/spherical_coordinates/elevation').text = '62'
        root.write(path)
        _, home, yaw = runtime.world_settings(path)
        self.assertAlmostEqual(yaw, math.pi / 4)
        self.assertEqual(home.split(',')[2:], ['62.000', '45.0000'])
        for invalid in ('nan', '91', '-100'):
            root.find('world/spherical_coordinates/latitude_deg').text = invalid
            root.write(path)
            with self.assertRaises(ValueError):
                runtime.world_settings(path)

    def test_home_declination_uses_bundled_tables_and_handles_grid_edges(self):
        source = self.prefix / 'ardupilot/source'
        module = source / 'modules/mavlink/pymavlink/mavextra.py'
        with self.assertRaisesRegex(ValueError, 'magnetic tables'):
            runtime.home_declination(source, '0,0,0,0')
        module.parent.mkdir(parents=True)
        module.write_text(
            'def get_mag_field_ef(lat, lon):\n'
            '    assert -90 <= lat < 90 and -180 <= lon < 180\n'
            '    return [lat + lon / 2, 0, 0] if lat else None\n')
        for lat, lon in [(37.42, -121.97), (42.36, -71.06), (90, 180), (-90, -180)]:
            angle = runtime.home_declination(source, f'{lat},{lon},62,45')
            self.assertAlmostEqual(angle, math.radians(lat + lon / 2))
        with self.assertRaisesRegex(ValueError, 'declination'):
            runtime.home_declination(source, '0,0,0,0')

    def test_iris_launch_uses_session_defaults(self):
        home = '37.42000000,-121.97000000,62.000,45.0000'
        for simulator in runtime.SIMULATORS:
            session = self.kit / simulator
            session.mkdir()
            (session / 'sitl.json').write_text(json.dumps(dict(home=home, port=14550, sysid=1)))
            storage = self.prefix / 'runtime/ardupilot' / simulator / 'iris/eeprom.bin'
            storage.parent.mkdir(parents=True)
            storage.write_bytes(b'custom settings')
            env = dict(XOVIUM_SESSION_MODEL='iris', XOVIUM_SESSION_SIMULATOR=simulator,
                       XOVIUM_SESSION_LOG_DIR=str(session))
            with patch.dict(os.environ, env), patch.object(runtime, 'PREFIX', self.prefix), \
                    patch.object(sys, 'argv', ['ardupilot.py', 'run', 'ardupilot']), \
                    patch.object(os, 'chdir'), patch.object(os, 'execv') as launch, \
                    patch.object(runtime, 'home_declination', return_value=-.2475) as lookup:
                runtime.main()
            args = launch.call_args.args[1]
            defaults = args[args.index('--defaults') + 1].split(',')
            self.assertEqual(Path(defaults.pop()).name, 'ardupilot-telemetry.parm')
            self.assertEqual(args[args.index('--home') + 1], home)
            self.assertEqual(defaults[-1], str(session / 'iris.parm'))
            self.assertEqual(storage.read_bytes(), b'custom settings')
            params = Path(defaults[-1]).read_text().split()
            if simulator == 'ardupilot':
                lookup.assert_called_once_with(self.prefix / 'ardupilot/source', home)
                self.assertEqual(Path(defaults[-2]).name, 'copter-X.parm')
                self.assertEqual(params, ['COMPASS_DEC', '-0.2475000000'])
            else:
                lookup.assert_not_called()
                self.assertEqual(Path(defaults[-2]).name, 'gazebo-iris.parm')
                self.assertEqual(params, ['PLND_ENABLED', '0', 'SIM_TERRAIN', '0', 'SIM_VIB_MOT_MASK', '15'])

    def test_cessna_flight_storage_and_defaults(self):
        home = '42.36000000,-71.06000000,20.000,73.0000'
        for simulator in runtime.SIMULATORS:
            session = self.kit / simulator
            session.mkdir()
            (session / 'sitl.json').write_text(json.dumps(dict(home=home, port=14550, sysid=11)))
            env = dict(XOVIUM_SESSION_MODEL='rc_cessna', XOVIUM_SESSION_SIMULATOR=simulator,
                       XOVIUM_AP_EPHEMERAL='1', XOVIUM_SESSION_LOG_DIR=str(session))
            with patch.dict(os.environ, env), patch.object(runtime, 'PREFIX', self.prefix), \
                    patch.object(sys, 'argv', ['ardupilot.py', 'run', 'ardupilot']), \
                    patch.object(os, 'chdir') as chdir, patch.object(os, 'execv') as launch, \
                    patch.object(runtime, 'home_declination', return_value=-.2475) as lookup:
                runtime.main()
            args = launch.call_args.args[1]
            chdir.assert_called_once_with(session / 'sitl')
            self.assertTrue((session / 'sitl').is_dir())
            self.assertFalse((self.prefix / 'runtime/ardupilot').exists())
            self.assertEqual(args[args.index('--sysid') + 1], '11')
            defaults = args[args.index('--defaults') + 1].split(',')
            self.assertEqual(Path(defaults.pop()).name, 'ardupilot-telemetry.parm')
            self.assertEqual(Path(defaults[0]).name, 'plane.parm')
            if simulator == 'ardupilot':
                lookup.assert_called_once_with(self.prefix / 'ardupilot/source', home)
                self.assertEqual(Path(defaults[1]).read_text().split(), ['COMPASS_DEC', '-0.2475000000'])
            else:
                lookup.assert_not_called()
                self.assertEqual(Path(defaults[1]).name, 'ardupilot-gazebo-cessna.parm')
                self.assertTrue((ASSETS / 'runtime/scripts/lib' / Path(defaults[1]).name).is_file())

    def test_gazebo_messages_isolate_coinstalled_versions(self):
        protos = self.kit / 'protos'
        protos.mkdir()
        for version in (10, 12):
            (protos / f'gz-msgs{version}.gz_desc').write_text(str(version))
        for distro, version in (('harmonic', 10), ('jetty', 12)):
            session = self.kit / distro
            with patch.dict(os.environ, GZ_MSGS_INSTALL_PREFIX=''):
                runtime.gazebo_messages(session, distro, protos)
                self.assertEqual(os.environ['GZ_MSGS_INSTALL_PREFIX'], str(session))
                found = list((session / 'share/gz/protos').glob('*.gz_desc'))
                self.assertEqual([p.read_text() for p in found], [str(version)])
        with patch.dict(os.environ, GZ_MSGS_INSTALL_PREFIX='/custom'):
            runtime.gazebo_messages(self.kit, 'jetty', protos)
            self.assertEqual(os.environ['GZ_MSGS_INSTALL_PREFIX'], '/custom')

    def test_rover_defaults_keep_gazebo_steering_separate_from_native_compass(self):
        home = '37.42000000,-121.97000000,62.000,45.0000'
        for simulator in runtime.SIMULATORS:
            session = self.kit / simulator
            session.mkdir()
            (session / 'sitl.json').write_text(json.dumps(dict(home=home, port=14550, sysid=1)))
            env = dict(XOVIUM_SESSION_MODEL='r1_rover', XOVIUM_SESSION_SIMULATOR=simulator,
                       XOVIUM_AP_EPHEMERAL='1', XOVIUM_SESSION_LOG_DIR=str(session))
            with patch.dict(os.environ, env), patch.object(runtime, 'PREFIX', self.prefix), \
                    patch.object(sys, 'argv', ['ardupilot.py', 'run', 'ardupilot']), \
                    patch.object(os, 'chdir'), patch.object(os, 'execv') as launch, \
                    patch.object(runtime, 'home_declination', return_value=.2251) as lookup:
                runtime.main()
            args = launch.call_args.args[1]
            defaults = [Path(p) for p in args[args.index('--defaults') + 1].split(',')]
            self.assertEqual(defaults.pop().name, 'ardupilot-telemetry.parm')
            self.assertEqual([p.name for p in defaults[:2]], ['rover.parm', 'rover-skid.parm'])
            if simulator == 'ardupilot':
                lookup.assert_called_once_with(self.prefix / 'ardupilot/source', home)
                self.assertEqual(defaults[2].name, 'ardupilot-rover.parm')
                self.assertEqual(defaults[3].read_text().split(), ['COMPASS_DEC', '0.2251000000'])
            else:
                lookup.assert_not_called()
                self.assertEqual([p.name for p in defaults[2:]], ['ardupilot-gazebo-rover.parm'])
                params = (ASSETS / 'runtime/scripts/lib' / defaults[2].name).read_text().splitlines()
                self.assertEqual({line.split()[0] for line in params if line and not line.startswith('#')},
                                 {'ATC_STR_RAT_FF', 'ATC_STR_RAT_P', 'ATC_STR_RAT_I'})

    def test_bridge_follows_renamed_imu_and_requires_adapter(self):
        for folder, key, channels in [('cessna', 'rc_cessna', ['0', '0', '1', '3', '2']),
                                      ('rover', 'r1_rover', ['0', '0', '2', '2'])]:
            with zipfile.ZipFile(ASSETS / f'model-library/{folder}.xovmodel') as bundle:
                model = ET.fromstring(bundle.read('assets/source.sdf')).find('model')
                doc = json.loads(bundle.read('project.json'))
            imu = next(s for s in doc['sensors'] if s['type'] == 'imu')
            doc['ardupilot'] = dict(system_id=11, imu_id=imu['id'])
            imu['name'] = 'main_imu'
            imu['pose'] = [.12, 0, -.01, .1, -.2, .3]
            link = model.find("link[@name='base_link']")
            selected = link.find("sensor[@type='imu']")
            selected.set('name', 'main_imu')
            other = ET.SubElement(link, 'sensor', type='imu', name='other')
            ET.SubElement(other, 'pose').text = '0 0 0 0 0 0'
            runtime.bridge(model, doc, key)
            self.assertEqual(list(map(float, selected.findtext('pose').split())),
                             [.12, 0, -.01, math.pi + .1, -.2, .3])
            self.assertEqual(imu['pose'][3], .1)
            self.assertEqual(other.findtext('pose'), '0 0 0 0 0 0')
            plugin = model.find("plugin[@name='ArduPilotPlugin']")
            self.assertEqual(plugin.findtext('imuName'), 'base_link::main_imu')
            self.assertEqual([control.get('channel') for control in plugin.findall('control')], channels)
            self.assertEqual(runtime.system_id(doc), 11)
            if key == 'rc_cessna':
                elevator = plugin.find("control[@channel='1']")
                self.assertEqual(elevator.findtext('jointName'), 'servo_2')
                self.assertEqual(elevator.findtext('servo_min'), '1100')
                self.assertEqual(elevator.findtext('servo_max'), '1900')
                self.assertEqual(float(elevator.findtext('multiplier')) / 2, .78)
            else:
                controls = plugin.findall('control')
                self.assertFalse(model.findall('joint/axis/use_parent_model_frame'))
                self.assertEqual([xyz.get('expressed_in') for xyz in model.findall('joint/axis/xyz')],
                                 ['__model__'] * 4)
                self.assertEqual([c.findtext('jointName') for c in controls], [f'motor_{i}' for i in range(4)])
                self.assertEqual([float(c.findtext('multiplier')) for c in controls], [120, 120, -120, -120])
                self.assertTrue(all(float(c.findtext('offset')) == -.5 for c in controls))
            imu['enabled'] = False
            with self.assertRaisesRegex(ValueError, 'enabled IMU'):
                runtime.bridge(model, doc, key)
            imu['enabled'] = True
            selected.set('name', 'missing')
            with self.assertRaisesRegex(ValueError, 'IMU missing'):
                runtime.bridge(model, doc, key)
            selected.set('name', 'main_imu')
            for joint in model.findall('joint'):
                model.remove(joint)
            with self.assertRaisesRegex(ValueError, 'adapter joint'):
                runtime.bridge(model, doc, key)
        for value in (True, '1', 0, 256):
            with self.assertRaises(ValueError):
                runtime.system_id({'ardupilot': {'system_id': value}})

    def test_flight_observer_uses_gazebo_pose_and_wraps_heading(self):
        # CI exercises geometry and landing checks without a live MAVLink endpoint.
        with patch.dict(sys.modules, pymavlink=Mock()):
            from ardupilot_gazebo import error_degrees, gazebo_pose
        yaw = math.radians(91)
        pose = dict(name='rc_cessna', position=dict(x=7, y=12, z=20),
                    orientation=dict(z=math.sin(yaw / 2), w=math.cos(yaw / 2)))
        message = dict(pose=[dict(name='base_link'), pose])
        actual = gazebo_pose(message, 'rc_cessna')
        self.assertEqual(actual[:3], (12, 7, 20))
        self.assertAlmostEqual(actual.heading, 359)
        self.assertAlmostEqual(error_degrees(actual.heading, 1), 2)
        self.assertIsNone(gazebo_pose(message, 'iris_with_ardupilot'))

    def test_rover_reverse_uses_body_heading_and_stop_needs_neutral_motors(self):
        with patch.dict(sys.modules, pymavlink=Mock()):
            from ardupilot_rover_drive import Rover, project
        self.assertAlmostEqual(project(0, -4, 90)[0], -4)
        self.assertAlmostEqual(project(1, -1, 45)[1], -math.sqrt(2))
        rover = Rover(None, None, None, dict(sysid=1, home='37,-121,62,90'), None)
        pos = Mock(vx=0, vy=-188, hdg=9000)
        motors = Mock(servo1_raw=1500, servo3_raw=1500)
        rover.msg.update(GLOBAL_POSITION_INT=pos, SERVO_OUTPUT_RAW=motors, ATTITUDE=Mock(yawspeed=0))
        self.assertAlmostEqual(rover.measurements()['forward'], -1.88)
        self.assertFalse(rover.at_rest())
        pos.vy = 0
        self.assertTrue(rover.at_rest())
        motors.servo3_raw = 1271
        self.assertFalse(rover.at_rest())

    def test_cessna_rejects_bad_landings_even_when_disarmed(self):
        with patch.dict(sys.modules, pymavlink=Mock()):
            from ardupilot_cessna_flight import Cessna
            from ardupilot_gazebo import Pose
        origin = Pose(0, 0, .149, 0, 0, -1.685)
        observer = Mock(pose=origin)
        flight = Cessna(None, None, observer, dict(sysid=11, home='37,-121,62,0'), None)
        flight.origin, flight.contact = origin, True
        flight.cos, flight.sin = 1, 0
        landed = dict(z=.149, pitch=-1.685, roll=0, armed=False)
        flight.check_sample(landed)
        for change in (dict(roll=-180), dict(pitch=-18), dict(z=.5)):
            with self.assertRaises(RuntimeError):
                flight.check_sample(dict(landed, **change))
        observer.pose = origin._replace(east=9)
        with self.assertRaises(RuntimeError):
            flight.check_sample(landed)

    def test_staged_world_and_session_previews(self):
        ctx = self.context('--ardupilot', '--ardupilot-model', 'iris', '--gazebo-harmonic')
        cli.configure(ctx, cli.selection(ctx.options))
        ctx.state['config'] = ctx.config
        ctx.copy_asset('runtime/scripts', 'scripts')
        stage = model_library._stage(self.kit, self.prefix)
        stage.mkdir(parents=True)
        edited = (ASSETS / 'ardupilot/world.sdf').read_text().replace('>38<', '>62<')
        (stage / 'world.sdf').write_text(edited)
        lookup = model_library._baseline
        with patch.object(ardupilot.model_tool, 'install'), patch.object(ctx, 'run'), \
             patch.object(model_library, '_baseline', side_effect=lambda root, key: lookup(ROOT, key)):
            ardupilot.refresh(ctx)
            world = self.prefix / ardupilot.WORLD
            self.assertEqual(world.read_text(), edited)
            world.write_text(edited.replace('>62<', '>72<'))
            ardupilot.refresh(ctx)
            self.assertIn('>72<', world.read_text())
        def preview(*args):
            result = subprocess.run([self.prefix / 'scripts/run.sh', *args], input='', text=True,
                                    capture_output=True, env={'PATH': os.environ['PATH']})
            self.assertEqual(result.returncode, 0, result.stderr)
            return result.stdout + result.stderr
        self.assertIn('iris) [default]', preview('ardupilot', '--list-models'))
        self.assertIn('arducopter | x', preview('ardupilot', '--dry-run'))
        self.assertIn('arduplane | JSON', preview('ardupilot-gazebo-harmonic', '--model', 'cessna', '--dry-run'))
        self.assertIn('ardurover | rover-skid', preview('ardupilot', '--model', 'rover', '--dry-run'))
        self.assertFalse((self.prefix / 'runtime').exists())

    def test_mavlink_destination(self):
        self.assertEqual(runtime.telemetry_port({}), 14550)
        self.assertEqual(runtime.telemetry_port(dict(XOVIUM_AP_GCS_PORT='16666')), 16666)
        self.assertEqual(runtime.telemetry_port(dict(PX4_MAVLINK_ROUTER='1', XOVIUM_ROUTER_PX4_PORT='15321',
                                                     XOVIUM_AP_GCS_PORT='16666')), 15321)
        with self.assertRaises(ValueError):
            runtime.telemetry_port(dict(XOVIUM_AP_GCS_PORT='70000'))


if __name__ == '__main__':
    unittest.main()
