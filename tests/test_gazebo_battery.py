"""Gazebo pack selection, per-model scoping and temporary PX4 startup."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'backend'))
from assets.runtime.scripts.lib import gazebo_model
from installers import gazebo
from xovium import battery, catalog, profiles, router_config, simulation_profiles as sp
from xovium.core import Context, Error
from xovium.layout import LAYOUT_VERSION
import wizard
import xovium_installer as cli

MOTOR = '<plugin name="gz::sim::systems::MulticopterMotorModel"><motorType>velocity</motorType></plugin>'
PACK = dict(enabled=True, chemistry='li_ion', cells=6, capacity_mah=2400, initial_soc=.62,
            resistance_ohm=.03, avionics_w=65, max_current_a=2, overcurrent_delay_s=9,
            ocv_curve='0 2.8, 0.5 3.7, 1 4.2')


class BatteryInstallation(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        opts = cli.parser().parse_args(['--prefix', str(self.root / 'installed')])
        self.ctx = Context(self.root / 'kit', opts)
        self.ctx.save = lambda: None
        self.ctx.assets = ROOT / 'backend/assets'
        self.ctx.state['layout_version'] = LAYOUT_VERSION
        self.configure('--gazebo-harmonic')

    def configure(self, *args):
        self.ctx.options = cli.parser().parse_args(args)
        return cli.configure(self.ctx, cli.selection(self.ctx.options))

    def request(self, **values):
        data = dict(self.ctx.config['wizard'], schema=5, autopilot='PX4', mode='SITL',
                    prefix=str(self.ctx.prefix), unreal_archive='', jobs=1,
                    battery=PACK.copy(), router_ports=dict(router_config.DEFAULTS), qgc_version=catalog.QGC_VERSION)
        data.update(values)
        return data

    def test_wizard_opt_in_and_legacy_requests(self):
        self.assertNotIn('battery', self.ctx.config['wizard'])
        self.assertNotIn('gazebo-battery', cli.selection(cli.parser().parse_args(['--all'])))
        request = wizard.validate(self.request(gazebo_camera='realistic'), self.ctx.root)
        args = wizard.arguments(request)
        self.assertIn('--gazebo-battery', args)
        self.assertIn('realistic', args)
        self.assertEqual(request['battery']['cutoff_cell_v'], 2.8)
        old = self.request()
        del old['battery']
        self.assertNotIn('--gazebo-battery', wizard.arguments(wizard.validate(old, self.ctx.root)))
        self.assertEqual(profiles.merge_selection(request, old)['battery'], request['battery'])
        other = self.request(harmonic=False, sih=True, battery={'enabled': False})
        self.assertTrue(profiles.merge_selection(request, other)['battery']['enabled'])
        with self.assertRaisesRegex(Error, 'requires a Gazebo'):
            wizard.validate(self.request(harmonic=False, sih=True), self.ctx.root)

    def test_config_persists_and_can_be_disabled_offline(self):
        path = self.root / 'pack.json'
        path.write_text(json.dumps(PACK))
        plan = self.configure('--gazebo-jetty', '--gazebo-harmonic', '--battery-config', str(path))
        self.assertIn('gazebo-battery', plan)
        self.assertLess(plan.index('px4'), plan.index('gazebo-battery'))
        self.assertEqual(gazebo.plugin_backends(self.ctx), ['harmonic', 'jetty'])
        packages = catalog.packages_for(plan, self.ctx.config['backend'])
        for name in ('python3-gz-transport13', 'python3-gz-transport15', 'python3-gz-msgs10', 'python3-gz-msgs12'):
            self.assertIn(name, packages)
        self.ctx.state.update(config=self.ctx.config, components={'gazebo-battery': {'status': 'installed'}})
        off = self.configure('--no-gazebo-battery')
        self.assertNotIn('gazebo-battery', off)
        self.assertEqual(gazebo.battery_environment(self.ctx, 'jetty'), {'XOVIUM_GAZEBO_BATTERY': '0'})
        self.ctx.state['config'] = self.ctx.config
        self.configure('--gazebo-battery')
        self.assertEqual(self.ctx.config['wizard']['battery'], battery.validate(PACK))
        with self.assertRaises(Error):
            self.configure('--gazebo-battery', '--no-gazebo-battery')

    def test_reject_invalid_settings_before_install(self):
        for name, value in [('cells', 0), ('cells', 11), ('cells', True), ('enabled', 1),
                            ('chemistry', 'NiMH'), ('initial_soc', 1.01), ('cutoff_cell_v', 4.2),
                            ('cutoff_delay_s', -1), ('avionics_w', float('nan')), ('capacity_mah', 0),
                            ('max_current_a', float('inf')), ('motor_efficiency', 0), ('resistance_ohm', -1),
                            ('ocv_curve', '0 3.0, 0.5 4, 1 3.8'), ('ocv_curve', '0 3.0, 0.7 3.9'),
                            ('ocv_curve', '0 3, 0 3, 1 4'), ('ocv_curve', '0 3, 1 4\n'), ('wrong_key', 1)]:
            with self.subTest(field=name, value=value), self.assertRaises(Error):
                wizard.validate(self.request(battery={name: value}), self.ctx.root)

    def test_existing_installation_reuses_px4_only_when_the_pack_is_the_only_change(self):
        ctx = self.ctx
        ctx.state['config'] = ctx.config
        ctx.prefix.mkdir(parents=True, exist_ok=True)
        for component in ('px4', 'gazebo-harmonic'):
            (ctx.prefix / component).write_text('built')
            ctx.state['components'][component] = dict(status='installed', artifacts=[component], backend='harmonic')
        ctx.dry = True
        ctx.say = lambda text: messages.append(text)
        for args, expected in [(('--gazebo-battery',), 'Order: gazebo-battery'),
                               (('--gazebo-battery', '--gazebo-jetty'), 'Order: px4'),
                               (('--gazebo-battery', '--gazebo-camera', 'realistic'), 'Order: px4')]:
            with self.subTest(args=args), patch.object(cli, 'recipe_hash', return_value='new recipe'):
                messages = []
                cli.install_plan(ctx, self.configure(*args))
                self.assertTrue(any(line.startswith(expected) for line in messages), messages)
        ctx.state['components']['px4']['status'] = 'failed'
        messages = []
        with patch.object(cli, 'recipe_hash', return_value='new recipe'):
            cli.install_plan(ctx, self.configure('--gazebo-battery'))
        self.assertTrue(any(line.startswith('Order: px4') for line in messages))

    def test_source_pinned_and_built_for_both_abis(self):
        plan = self.configure('--gazebo-jetty', '--gazebo-harmonic', '--gazebo-battery')
        ctx = self.ctx
        ctx.copy_tree = lambda src, rel: ctx.prefix / rel
        with patch.object(ctx, 'run', return_value='wrong refs/tags/v0.2.0') as run, \
                patch.object(ctx, 'clone', return_value=self.root / 'src') as clone:
            with self.assertRaisesRegex(Error, 'pinned commit'):
                gazebo.check_battery_access(ctx, plan)
            run.return_value = gazebo.BATTERY_REVISION + ' refs/tags/v0.2.0'
            gazebo.check_battery_access(ctx, plan)
            outputs = gazebo.battery(ctx)
            self.assertEqual(clone.call_count, 1)
            self.assertEqual(clone.call_args.args[1:], ('v0.2.0', gazebo.BATTERY_CACHE, gazebo.BATTERY_REVISION))
            for distro, msgs in (('jetty', 12), ('harmonic', 10)):
                self.assertTrue(any(f'-DGZ_DISTRO={distro}' in call.args for call in run.call_args_list))
                base = ctx.prefix / f'simulation/gazebo-{distro}'
                self.assertIn(base / 'plugins/battery/build/libDroneBatterySystem.so', outputs)
                self.assertIn(base / 'bridge/px4_battery.py', outputs)
                self.assertIn(base / f'plugins/battery/build/share/gz/protos/gz-msgs{msgs}.gz_desc', outputs)

    def test_saved_and_session_models_use_one_pack_only_for_velocity_motors(self):
        self.configure('--gazebo-battery', '--gazebo-harmonic')
        ctx = self.ctx
        ctx.config['wizard']['battery'] = battery.validate(PACK)
        base = ctx.prefix / 'simulation/gazebo-harmonic'
        log = ctx.prefix / 'runtime/sessions/test'
        log.mkdir(parents=True)
        (base / 'bridge').mkdir(parents=True)
        (base / 'bridge/server.config').write_text('<server_config><plugins/></server_config>')
        frames = ctx.prefix / 'px4/source/build/px4_sitl_default/etc/init.d-posix/airframes'
        frames.mkdir(parents=True)
        for number, (key, body) in enumerate([('rc_cessna', MOTOR), ('r1_rover', ''),
                ('x500', '<include merge="true"><uri>model://rc_cessna</uri></include>')], 4001):
            (frames / f'{number}_gz_{key}').write_text('')
            for folder in (base / 'models', ctx.prefix / 'px4/source/Tools/simulation/gz/models'):
                (folder / key).mkdir(parents=True)
                (folder / key / 'model.sdf').write_text(f'<sdf><model name="{key}">{body}</model></sdf>')
        profiles.gazebo_profile(ctx, ctx.config['wizard'], 'harmonic')
        saved = base / 'models/xovium_rc_cessna/model.sdf'
        selector = f"model/plugin[@name='{gazebo_model.BATTERY_SYSTEM}']"
        pack = ET.parse(saved).find(selector)
        self.assertEqual(pack.findtext('capacity_mah'), '2400')
        self.assertEqual(len(pack.findall('ocv_curve/point')), 3)
        env = dict(gazebo.battery_environment(ctx, 'harmonic'), XOVIUM_SESSION_LOG_DIR=str(log))
        for key in ('rc_cessna', 'x500', 'r1_rover'):
            overrides = gazebo_model.prepare(ctx.prefix, 'gazebo-harmonic', key, key, env)
            active = int(key != 'r1_rover')
            self.assertEqual(overrides['XOVIUM_GAZEBO_BATTERY'], str(active))
            wrapper = Path(overrides['PX4_GZ_MODELS']) / f'xovium_session_{key}/model.sdf'
            self.assertEqual(len(ET.parse(wrapper).findall(selector)), active)
        with self.assertRaisesRegex(ValueError, 'already has a battery'):
            gazebo_model.supports_battery(saved, [base / 'models'])
        profiles.gazebo_profile(ctx, dict(ctx.config['wizard'], battery={'enabled': False}), 'harmonic')
        self.assertIsNone(ET.parse(saved).find(selector))

    def test_scoped_px4_startup_and_dedicated_link(self):
        ctx = self.ctx
        ctx.config['wizard'].update(battery=PACK, router=True,
                                    router_ports=dict(router_config.DEFAULTS, primary_app=14760, primary_app_commands=14761))
        build = self.root / 'build'
        startup = build / 'etc/init.d-posix'
        startup.mkdir(parents=True)
        (build / 'bin').mkdir()
        for name in ('px4', 'python'):
            path = build / 'bin' / name
            path.write_text('#!/bin/sh\necho "$@"\n')
            path.chmod(0o755)
        source = 'if param compare SIM_BAT_ENABLE 1\nthen\n\tbattery_simulator start\nfi\n. px4-rc.mavlink\n'
        (startup / 'rcS').write_text(source)
        (startup / 'px4-rc.mavlink').write_text(
            'mavlink start -x -u $udp_gcs_port_local -r 4000000 -f\n'
            'mavlink start -x -u $udp_offboard_port_local -r 4000000 -f -m onboard -o $udp_offboard_port_remote\n')
        env = dict(PATH=os.environ['PATH'], PX4_VENV=str(build), PX4_MAVLINK_ROUTER='1',
                   **{k: str(v) for k, v in gazebo.battery_environment(ctx, 'harmonic').items()})
        command = ['bash', str(ctx.assets / 'runtime/scripts/lib/px4-console.sh'), str(build / 'bin/px4')]
        result = subprocess.run(command, env=env, capture_output=True, text=True, check=True)
        self.assertIn('battery-session.py', result.stdout)
        generated = build / 'rootfs/xovium-router'
        links = (generated / 'px4-rc.mavlink').read_text()
        self.assertIn('mavlink start -u 14762 -o 14763 -t 127.0.0.1', links)
        self.assertIn('XOVIUM_ROUTER_PX4_PORT', links)
        self.assertNotIn('mavlink start -x -u $udp_offboard_port_local', links)
        self.assertNotIn('battery_simulator start', (generated / 'rcS').read_text())
        self.assertEqual((startup / 'rcS').read_text(), source)
        env['XOVIUM_GAZEBO_BATTERY'] = '0'
        result = subprocess.run(command, env=env, capture_output=True, text=True, check=True)
        self.assertNotIn('battery-session.py', result.stdout)
        self.assertIn('battery_simulator start', (generated / 'rcS').read_text())
        env['XOVIUM_GAZEBO_BATTERY'] = '1'
        (startup / 'rcS').write_text('. px4-rc.mavlink\n')
        result = subprocess.run(command, env=env, capture_output=True, text=True)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('Unsupported PX4 battery startup', result.stderr)


if __name__ == '__main__':
    unittest.main()
