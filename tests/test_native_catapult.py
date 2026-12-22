"""Launch timing, installer source hooks, and per-session aircraft selection."""
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
ASSETS = ROOT / 'backend/assets'
RUNTIME = ASSETS / 'runtime/scripts/lib'
sys.path.insert(0, str(ROOT / 'backend'))
from installers import catapult, px4
from xovium import profiles, simulation_profiles
from xovium.core import Context, Error

with patch.object(sys, 'path', [str(RUNTIME), str(ASSETS / 'shared/transform'), *sys.path]):
    import ardupilot as ardupilot_runtime
    import model_adapters
    spec = importlib.util.spec_from_file_location('catapult_session', RUNTIME / 'session-model.py')
    session = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(session)


class NativeCatapult(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        root = Path(temp.name)
        self.ctx = Context(root / 'kit', SimpleNamespace(prefix=str(root / 'prefix'), dry_run=False,
                                                        action='install', jobs=1))
        self.ctx.assets = ASSETS
        self.ctx.save = lambda: None
        self.prefix = self.ctx.prefix

    def test_native_force_and_timing(self):
        binary = self.prefix.parent / 'test-launch'
        subprocess.run(['c++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-I', ASSETS / 'shared/catapult',
                        ROOT / 'tests/catapult.cpp', '-o', binary], check=True)
        subprocess.run([binary], check=True)

    def test_sih_supported_releases_and_repeat_install(self):
        folder = self.prefix / 'px4/source/src/modules/simulation/simulator_sih'
        folder.mkdir(parents=True)
        for variant in ('FW', 'FixedWing'):
            with self.subTest(variant=variant):
                header, source = folder / 'sih.hpp', folder / 'sih.cpp'
                header.write_text('#include <uORB/Subscription.hpp>\n\tvoid parameters_updated();\n')
                source.write_text(f'case VehicleType::{variant}:\n\tequations_of_motion(dt);\n')
                installed = catapult.sih(self.ctx)
                self.assertEqual(installed.read_bytes(), (ASSETS / catapult.HEADER).read_bytes())
                catapult.sih(self.ctx)
                self.assertEqual(header.read_text().count('ORB_ID(actuator_armed)'), 1)
                self.assertEqual(source.read_text().count('_xovium_catapult.forward'), 1)
                self.assertIn(f'_vehicle == VehicleType::{variant}', source.read_text())
                self.assertLess(source.read_text().index('_T_B +='), source.read_text().index('equations_of_motion'))

    def test_plane_source_validation_precedes_edits(self):
        folder = self.prefix / 'ardupilot/source/libraries/SITL'
        folder.mkdir(parents=True)
        header, source = folder / 'SIM_Plane.h', folder / 'SIM_Plane.cpp'
        original = '#include "SIM_Aircraft.h"\n    bool have_launcher;\n'
        header.write_text(original)
        source.write_text('// unknown source layout\n')
        with self.assertRaises(Error):
            catapult.ardupilot(self.ctx)
        self.assertEqual(header.read_text(), original)
        self.assertFalse((folder / 'xovium_catapult.hpp').exists())
        source.write_text('    if (have_launcher) {\n')
        catapult.ardupilot(self.ctx)
        catapult.ardupilot(self.ctx)
        self.assertEqual(header.read_text().count('xovium::Catapult'), 1)
        self.assertEqual(source.read_text().count('get_soft_armed()'), 1)

    def test_final_session_adapter_controls_launch(self):
        entries = {'my_plane': dict(adapter='rc_cessna', portable=False),
                   'r1_rover': dict(adapter='r1_rover', portable=False)}
        for name in ('isaac', 'unreal', 'sih-px4', 'sih-view', 'flightgear'):
            for key, saved, expected in [('my_plane', 'r1_rover', '1'), ('r1_rover', 'rc_cessna', '0')]:
                env = dict(XOVIUM_SESSION_MODEL=key, XOVIUM_SESSION_SIMULATOR=session.LAUNCHERS[name],
                           XOVIUM_VEHICLE=saved, XOVIUM_CATAPULT='1')
                with self.subTest(name=name, key=key), patch.dict(os.environ, env, clear=True), \
                        patch.object(session, 'inventory', return_value=entries), patch.object(os, 'execvpe') as run:
                    session.launch(self.prefix, name, 1, ['start'])
                    self.assertEqual(run.call_args.args[2]['XOVIUM_CATAPULT'], expected)

    def test_regenerate_installed_native_launchers(self):
        self.ctx.config = dict(requested=['sih-core', 'sih', 'flightgear', 'isaac', 'unreal-engine'],
                               backend='harmonic', px4_version='1.16.0')
        data = self.ctx.config['wizard'] = simulation_profiles.defaults(self.ctx.config)
        for path in ('sih/bridge/run_px4.sh', 'sih/bridge/run_view.sh', 'isaac/bridge/run_isaac.sh'):
            script = self.prefix / 'simulation' / path
            script.parent.mkdir(parents=True, exist_ok=True)
            script.touch()
        for enabled in (True, False):
            data['catapult'] = enabled
            profiles.apply(self.ctx, data)
            for name in ('sih-px4', 'sih-view', 'flightgear', 'isaac', 'unreal'):
                launcher = (self.prefix / 'scripts/.commands' / name).read_text()
                self.assertIn(f'export XOVIUM_CATAPULT={int(enabled)}\n', launcher)
                self.assertIn('session-model.py launch ' + name, launcher)
                self.assertNotIn('XOVIUM_GAZEBO_CATAPULT', launcher)

    def test_flightgear_shared_origin_and_explicit_start(self):
        env = dict(XOVIUM_WORLD='dynamic', SIM_LAT='35.7', SIM_LON='-120.76', SIM_ALT='304.8',
                   FG_ARGS_ADD='--disable-sound')
        session.flightgear_origin(env)
        self.assertEqual(env['FG_ARGS_ADD'], '--disable-sound --lat=35.7 --lon=-120.76 --altitude=1000.0')
        for flag in ('--airport=KSFO', '--lat=38 --lon=-120'):
            env['FG_ARGS_ADD'] = flag
            session.flightgear_origin(env)
            self.assertEqual(env['FG_ARGS_ADD'], flag)
        env['FG_ARGS_ADD'] = '--altitude=1200'
        session.flightgear_origin(env)
        self.assertEqual(env['FG_ARGS_ADD'].count('--altitude='), 1)

    def test_workspace_flightgear_does_not_depend_on_clouds(self):
        fg = self.prefix / 'tools/flightgear/usr'
        binary = fg / 'games/fgfs'
        binary.parent.mkdir(parents=True)
        binary.write_text('#!/bin/bash\nexit 0\n')
        binary.chmod(0o755)
        self.assertFalse(px4.local_flightgear(self.ctx))
        data = fg / 'share/games/flightgear'
        data.mkdir(parents=True)
        (data / 'defaults.xml').write_text('<PropertyList/>')
        self.assertTrue(px4.local_flightgear(self.ctx))
        bridge = self.prefix / 'simulation/flightgear/bridge'
        bridge.mkdir(parents=True)
        (bridge / 'sitl_run.sh').write_text('echo "$FG_BINARY|$FG_ROOT|$FG_SCENERY"\n')
        env = dict(PATH='/bin:/usr/bin', XOVIUM_BUILD_ROOT=str(self.prefix), XOVIUM_FG_BRIDGE=str(bridge),
                   FG_SCENERY='local:/usr/share/games/flightgear/Scenery')
        def launch():
            return subprocess.check_output(['bash', RUNTIME / 'flightgear.sh', 'px4', self.prefix / 'px4/source'],
                                           env=env, text=True).strip()
        self.assertEqual(launch(), f'{binary}|{data}|local:{data}/Scenery')
        env.update(FG_BINARY='custom', FG_ROOT='custom-root')
        self.assertEqual(launch(), 'custom|custom-root|local:/usr/share/games/flightgear/Scenery')

    def test_ardupilot_uses_exactly_one_launch_mechanism(self):
        folder = self.prefix / 'session'
        folder.mkdir(parents=True)
        config = dict(home='0,0,0,0', sysid=43, port=14550, catapult=True, catapult_port=18760)
        (folder / 'sitl.json').write_text(json.dumps(config))
        for simulator, model, native, serial1 in [
                ('ardupilot', 'rc_cessna', '1', 'none'),
                ('ardupilot-gazebo-jetty', 'rc_cessna', '0', 'udpclient:127.0.0.1:18760'),
                ('ardupilot-gazebo-harmonic', 'iris', '0', 'none'),
                ('ardupilot', 'r1_rover', '0', 'none')]:
            env = dict(XOVIUM_SESSION_MODEL=model, XOVIUM_SESSION_SIMULATOR=simulator, XOVIUM_CLOUDS='1',
                       XOVIUM_SESSION_LOG_DIR=str(folder))
            with self.subTest(simulator=simulator, model=model), patch.dict(os.environ, env, clear=True), \
                    patch.object(ardupilot_runtime, 'home_declination', return_value=0.), \
                    patch.object(ardupilot_runtime, 'PREFIX', self.prefix), patch.object(os, 'chdir'), \
                    patch.object(sys, 'argv', ['ardupilot.py', 'run', 'ardupilot']), patch.object(os, 'execv') as run:
                ardupilot_runtime.main()
                args = run.call_args.args[1]
                self.assertEqual(args[args.index('--serial0') + 1], 'udpclient:127.0.0.1:14550')
                self.assertEqual(args[args.index('--serial1') + 1], serial1)
                self.assertEqual(os.environ['XOVIUM_CATAPULT'], native)

    def test_flightgear_export_preserves_original_aircraft(self):
        self.prefix.mkdir(parents=True, exist_ok=True)
        source = self.prefix / 'Cessna.xml'
        original = '<airplane mass-kg="5.4"><propeller/></airplane>'
        source.write_text(original)
        model_adapters._flightgear_catapult(self.prefix)
        model_adapters._flightgear_catapult(self.prefix)
        self.assertEqual(source.read_text(), original)
        aircraft = ET.parse(self.prefix / 'Cessna-catapult.xml')
        self.assertIsNotNone(aircraft.find('propeller'))
        self.assertEqual(len(aircraft.findall('thruster')), 1)
        launch = aircraft.find('thruster')
        self.assertEqual(launch.find('control-input').get('axis'), '/sim/xovium/catapult')
        self.assertAlmostEqual(float(launch.get('thrust')) * 4.4482216152605, 180.0)

    def test_ardupilot_session_uses_its_own_system_id_and_port(self):
        for distro in ('harmonic', 'jetty'):
            target = f'ardupilot/gazebo-{distro}/bridge/catapult-plugin.sdf'
            snippet = self.ctx.copy_asset('gazebo/catapult-plugin.sdf', target)
            plugin = ardupilot_runtime.catapult_plugin(self.prefix, 'ardupilot-gazebo-' + distro, 43, 18760)
            self.assertEqual(plugin.findtext('mavlink_system_id'), '43')
            self.assertEqual(plugin.findtext('mavlink_udp_port'), '18760')
            self.assertEqual(ET.parse(snippet).findtext('mavlink_system_id'), '1')


if __name__ == '__main__':
    unittest.main()
