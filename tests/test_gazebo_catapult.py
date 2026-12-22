"""Exercise the optional catapult from wizard selection through simulator startup."""
from copy import deepcopy
import importlib.util
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'backend'))
from installers import gazebo
from xovium import catalog, profiles, router_config, simulation_profiles as sp
from xovium.core import Context, Error
from xovium.layout import LAYOUT_VERSION
import wizard
import xovium_installer as cli

RUNTIME = ROOT / 'backend/assets/runtime/scripts/lib'
spec = importlib.util.spec_from_file_location('catapult_test_gazebo_model', RUNTIME / 'gazebo_model.py')
runtime_model = importlib.util.module_from_spec(spec)
spec.loader.exec_module(runtime_model)


class CatapultInstallation(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.ctx = Context(self.root / 'installer', SimpleNamespace(
            prefix=str(self.root / 'installed'), dry_run=False, action='install', jobs=1))
        self.ctx.assets = ROOT / 'backend/assets'
        self.ctx.save = lambda: None
        self.ctx.state['layout_version'] = LAYOUT_VERSION
        self.ctx.config = dict(requested=['gazebo-harmonic'], backend='harmonic', plugins=False, px4_version='1.16.0')
        self.ctx.config['wizard'] = sp.defaults(self.ctx.config)

    def request(self, **changes):
        data = deepcopy(self.ctx.config['wizard'])
        data.update(schema=6, autopilot='PX4', mode='SITL', prefix=str(self.ctx.prefix),
                    unreal_archive='', jobs=1, qgc_version=catalog.QGC_VERSION,
                    router_ports=dict(router_config.DEFAULTS))
        data.update(changes)
        return data

    def test_wizard_default_opt_in_and_previous_schema(self):
        for enabled in (False, True):
            data = wizard.validate(self.request(catapult=enabled), self.ctx.root)
            args = wizard.arguments(data)
            self.assertEqual('--gazebo-catapult' in args, enabled)
            options = cli.parser().parse_args(args)
            self.ctx.options = options
            config = cli.configure(self.ctx, cli.selection(options))
            self.assertEqual('gazebo-catapult' in config, enabled)
        old = self.request(schema=5)
        old.pop('catapult')
        self.assertNotIn('--gazebo-catapult', wizard.arguments(wizard.validate(old, self.ctx.root)))
        with self.assertRaisesRegex(Error, 'booleans'):
            wizard.validate(self.request(catapult=1), self.ctx.root)

    def test_shared_selection_and_disabled_selection_retains_library(self):
        old = self.request(catapult=True)
        merged = profiles.merge_selection(old, self.request(catapult=False, harmonic=False, sih=True))
        self.assertFalse(merged['catapult'])
        legacy = self.request(schema=5, harmonic=False, sih=True)
        del legacy['catapult']
        self.assertTrue(profiles.merge_selection(old, legacy)['catapult'])
        merged = profiles.merge_selection(old, self.request(catapult=False))
        self.assertFalse(merged['catapult'])
        config = dict(self.ctx.config, requested=['gazebo-harmonic', 'gazebo-catapult'], wizard=merged)
        self.assertIn('gazebo-catapult', sp.configure_shared(config))

    def test_each_non_gazebo_wizard_plan_and_runtime(self):
        archive = self.root / 'UE.zip'
        archive.touch()
        for field, component, name in [('sih', 'sih-core', 'sih'), ('isaac_sih', 'sih', 'sih'),
                                       ('isaac_physx', 'isaac', 'isaac'), ('flightgear', 'flightgear', 'flightgear'),
                                       ('unreal', 'unreal-engine', 'unreal-engine')]:
            with self.subTest(field=field):
                request = self.request(harmonic=False, catapult=True, license=True, unreal_archive=str(archive),
                                       **{field: True})
                options = cli.parser().parse_args(wizard.arguments(wizard.validate(request, self.ctx.root)))
                self.ctx.options = options
                plan = cli.configure(self.ctx, cli.selection(options))
                self.assertIn(component, plan)
                self.assertTrue(options.catapult)
                self.assertFalse(self.ctx.config['gazebo_enabled'])
                self.assertFalse(any(c.startswith('gazebo-') for c in plan))
                self.assertFalse(any('gz-' in p for p in catalog.packages_for(plan, 'harmonic')))
                self.assertEqual(sp.launch_options(self.ctx, name)[1]['XOVIUM_CATAPULT'], '1')

    def test_cli_retained_native_then_gazebo_and_disable(self):
        def configure(*args):
            self.ctx.options = cli.parser().parse_args(args)
            plan = cli.configure(self.ctx, cli.selection(self.ctx.options))
            self.ctx.state.update(config=self.ctx.config, components={n: {'status': 'installed'} for n in plan})
            return plan
        self.assertNotIn('gazebo-catapult', configure('--sih-core'))
        self.assertEqual(sp.launch_options(self.ctx, 'sih')[1]['XOVIUM_CATAPULT'], '0')
        self.assertNotIn('gazebo-catapult', configure('--catapult'))
        self.assertIn('gazebo-catapult', configure('--gazebo-jetty'))
        self.assertEqual(sp.launch_options(self.ctx, 'sih')[1]['XOVIUM_CATAPULT'], '1')
        self.assertIn('gazebo-catapult', configure('--no-catapult'))
        self.assertEqual(sp.launch_options(self.ctx, 'sih')[1]['XOVIUM_CATAPULT'], '0')
        self.assertEqual(gazebo.catapult_environment(self.ctx)['XOVIUM_GAZEBO_CATAPULT'], '0')
        with self.assertRaises(Error):
            configure('--gazebo-catapult', '--no-catapult')
        self.assertNotIn('gazebo-catapult', cli.selection(cli.parser().parse_args(['--all'])))

    def test_cli_retained_profile_can_enable_again_and_builds_both_abis(self):
        self.ctx.state.update(config=self.ctx.config, components={'gazebo-harmonic': {'status': 'installed'}})
        args = cli.parser().parse_args(['--gazebo-catapult', '--gazebo-jetty'])
        self.ctx.options = args
        plan = cli.configure(self.ctx, cli.selection(args))
        self.assertTrue(self.ctx.config['wizard']['catapult'])
        self.assertEqual(gazebo.catapult_backends(self.ctx), ['harmonic', 'jetty'])
        self.assertLess(plan.index('gazebo-harmonic'), plan.index('gazebo-catapult'))
        self.assertIn('libgz-plugin2-dev', catalog.packages_for(plan, 'harmonic'))
        self.assertIn('libgz-plugin4-dev', catalog.packages_for(plan, 'harmonic'))
        calls = []
        self.ctx.run = lambda *args, **kwargs: calls.append(args)
        with patch.object(self.ctx, 'clone', return_value=self.root / 'source') as clone:
            outputs = gazebo.catapult(self.ctx)
        self.assertEqual(clone.call_count, 2)
        self.assertEqual(clone.call_args.args[1], 'v0.1.0')
        self.assertEqual(len(clone.call_args.args[3]), 40)
        self.assertEqual(len(outputs), 4)
        for distro in ('harmonic', 'jetty'):
            self.assertTrue(any(f'-DGZ_DISTRO={distro}' in call for call in calls))
            self.assertIn(f'gazebo-{distro}/plugins/catapult/build', gazebo.gazebo_environment(self.ctx, distro)['GZ_SIM_SYSTEM_PLUGIN_PATH'])

    def test_ardupilot_switch_is_independent_and_supports_both_gazebos(self):
        data = dict(schema=1, autopilot='ArduPilot', mode='SITL', prefix=str(self.ctx.prefix),
                    ardupilot_version=catalog.ARDUPILOT_VERSION, ardupilot_model='cessna', jobs=1,
                    jetty=False, harmonic=False, qgc=False, router=False, qgc_version=catalog.QGC_VERSION,
                    router_ports=dict(router_config.DEFAULTS))
        def configure(*args):
            self.ctx.options = cli.parser().parse_args(args)
            plan = cli.configure(self.ctx, cli.selection(self.ctx.options))
            self.ctx.state.update(config=self.ctx.config, components={n: {'status': 'installed'} for n in plan})
            return plan
        self.assertNotIn('--catapult', wizard.arguments(wizard.validate(data, self.ctx.root)))
        with self.assertRaisesRegex(Error, 'booleans'):
            wizard.validate(dict(data, catapult=1), self.ctx.root)
        enabled = wizard.validate(dict(data, catapult=True), self.ctx.root)
        self.assertEqual(configure(*wizard.arguments(enabled)), ['ardupilot'])
        self.assertTrue(self.ctx.config['ardupilot_catapult'])
        self.assertFalse(self.ctx.config['wizard'].get('catapult', False))
        plan = configure('--ardupilot', '--gazebo-jetty', '--gazebo-harmonic')
        self.assertTrue(self.ctx.config['ardupilot_catapult'])
        self.assertNotIn('px4', plan)
        self.assertNotIn('gazebo-catapult', plan)
        self.assertIn('ardupilot-gazebo-harmonic', plan)
        self.assertIn('ardupilot-gazebo-jetty', plan)
        configure('--sih-core', '--catapult')
        configure(*wizard.arguments(dict(enabled, catapult=False)))
        self.assertFalse(self.ctx.config['ardupilot_catapult'])
        self.assertTrue(self.ctx.config['wizard']['catapult'])

    def test_router_port_conflicts_use_matching_alternatives(self):
        self.ctx.config['wizard'].update(catapult=True, router=True,
                                        router_ports=dict(router_config.DEFAULTS, primary_app=14560, primary_app_commands=14660))
        env = gazebo.catapult_environment(self.ctx)
        self.assertEqual(env['XOVIUM_CATAPULT_PORT'], '14561')
        self.assertEqual(env['XOVIUM_CATAPULT_SOURCE_PORT'], '14661')
        self.assertEqual(gazebo.catapult_environment(self.ctx), env)

    def setup_models(self):
        self.ctx.config['wizard']['catapult'] = True
        for distro in ('harmonic', 'jetty'):
            base = self.ctx.prefix / ('simulation/gazebo-' + distro)
            for key in ('x500', 'rc_cessna', 'r1_rover'):
                folder = base / 'models' / key
                folder.mkdir(parents=True)
                (folder / 'model.sdf').write_text(f'<sdf version="1.9"><model name="{key}"><link name="base_link"/></model></sdf>')
            (base / 'bridge').mkdir()
            shutil.copyfile(self.ctx.assets / 'gazebo/catapult-plugin.sdf', base / 'bridge/catapult-plugin.sdf')
            (base / 'bridge/server.config').write_text('<server_config><plugins/></server_config>')
        directory = self.ctx.prefix / 'px4/source/build/px4_sitl_default/etc/init.d-posix/airframes'
        directory.mkdir(parents=True)
        for key, number in (('rc_cessna', 4003), ('r1_rover', 4009), ('x500', 4001)):
            (directory / f'{number}_gz_{key}').write_text('param set-default SENS_EN_ARSPDSIM 1\n')
            upstream = self.ctx.prefix / 'px4/source/Tools/simulation/gz/models' / key
            upstream.mkdir(parents=True)
            shutil.copyfile(self.ctx.prefix / 'simulation/gazebo-harmonic/models' / key / 'model.sdf', upstream / 'model.sdf')
        log = self.ctx.prefix / 'runtime/sessions/test'
        log.mkdir(parents=True)
        return {**gazebo.catapult_environment(self.ctx), 'XOVIUM_SESSION_LOG_DIR': str(log), 'PX4_GZ_WORLD': 'baylands'}

    def test_profiles_and_session_models_scope_and_toggle(self):
        env = self.setup_models()
        for distro in ('harmonic', 'jetty'):
            base = self.ctx.prefix / ('simulation/gazebo-' + distro)
            data = self.ctx.config['wizard']
            profiles.gazebo_profile(self.ctx, data, distro)
            wrapper = base / 'models/xovium_rc_cessna/model.sdf'
            plugin = ET.parse(wrapper).find("model/plugin[@name='custom::CatapultSystem']")
            self.assertEqual(plugin.findtext('mavlink_udp_port'), env['XOVIUM_CATAPULT_PORT'])
            self.assertIsNone(ET.parse(base / 'bridge/wizard-server.config').find(".//plugin[@name='custom::CatapultSystem']"))
            for key in ('rc_cessna', 'r1_rover', 'x500'):
                result = runtime_model.prepare(self.ctx.prefix, 'gazebo-' + distro, key, key, env)
                active = key == 'rc_cessna'
                self.assertEqual(result['XOVIUM_GAZEBO_CATAPULT'], '1' if active else '0')
                sdf = Path(result['PX4_GZ_MODELS']) / ('xovium_session_' + key) / 'model.sdf'
                self.assertEqual(len(ET.parse(sdf).findall("model/plugin[@name='custom::CatapultSystem']")), int(active))
            profiles.gazebo_profile(self.ctx, dict(data, catapult=False), distro)
            self.assertIsNone(ET.parse(wrapper).find("model/plugin[@name='custom::CatapultSystem']"))
            result = runtime_model.prepare(self.ctx.prefix, 'gazebo-' + distro, 'rc_cessna', 'rc_cessna', dict(env, XOVIUM_GAZEBO_CATAPULT='0'))
            self.assertEqual(result['XOVIUM_GAZEBO_CATAPULT'], '0')

    def test_px4_startup_with_and_without_router(self):
        build = self.root / 'build'
        startup = build / 'etc/init.d-posix'
        startup.mkdir(parents=True)
        (build / 'bin').mkdir()
        binary = build / 'bin/px4'
        binary.write_text('#!/bin/sh\nprintf "%s\\n" "$@"\n')
        binary.chmod(0o755)
        rcs = '#!/bin/sh\n. px4-rc.mavlink\n'
        mavlink = ('mavlink start -x -u $udp_gcs_port_local -r 4000000 -f\n'
                   'mavlink start -x -u $udp_offboard_port_local -r 4000000 -f -m onboard -o $udp_offboard_port_remote\n')
        (startup / 'rcS').write_text(rcs)
        (startup / 'px4-rc.mavlink').write_text(mavlink)
        for router, catapult in ((False, False), (False, True), (True, False), (True, True)):
            with self.subTest(router=router, catapult=catapult):
                env = {**os.environ, 'PX4_MAVLINK_ROUTER': str(int(router)), 'XOVIUM_GAZEBO_CATAPULT': str(int(catapult)),
                       'XOVIUM_CATAPULT_PORT': '14561', 'XOVIUM_CATAPULT_SOURCE_PORT': '14661'}
                env.pop('XOVIUM_PX4_LOG', None)
                result = subprocess.run(['bash', str(RUNTIME / 'px4-console.sh'), str(binary), str(build / 'etc')],
                                        env=env, capture_output=True, text=True)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertEqual('-s\n' in result.stdout, router or catapult)
                if router or catapult:
                    generated = (build / 'rootfs/xovium-router/px4-rc.mavlink').read_text()
                    self.assertEqual('mavlink stream -u 14661 -s HEARTBEAT -r 10' in generated, catapult)
                    self.assertEqual('mavlink start -u 14661 -o 14561 -t 127.0.0.1' in generated, catapult)
                    self.assertEqual('mavlink start -x -u $udp_offboard_port_local' in generated, not router)
                self.assertEqual((startup / 'rcS').read_text(), rcs)
                self.assertEqual((startup / 'px4-rc.mavlink').read_text(), mavlink)


if __name__ == '__main__': unittest.main()
