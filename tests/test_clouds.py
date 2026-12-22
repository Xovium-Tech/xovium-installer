"""Cloud selection and installation, without credentials or a simulator download."""
from contextlib import redirect_stdout
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'backend'))
import wizard
import xovium_installer as cli
from xovium import catalog, clouds, router_config, simulation_profiles
from xovium.core import Context, Error, digest
from xovium.layout import LAYOUT_VERSION


class CloudInstallation(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name) / 'kit'
        self.root.mkdir()
        (self.root / 'backend').symlink_to(ROOT / 'backend')
        self.ctx = Context(self.root, cli.parser().parse_args([]))
        self.ctx.state['layout_version'] = LAYOUT_VERSION
        self.ctx.say = lambda msg: None
        self.addCleanup(lambda: self.ctx.log and self.ctx.log.close())
        self.prefix = self.ctx.prefix

    def select(self, *args):
        ctx = self.ctx
        ctx.options = cli.parser().parse_args(args)
        return clouds.CloudPlan(ctx, cli.configure(ctx, cli.selection(ctx.options)))

    def existing(self, *simulators):
        ctx = self.ctx
        ctx.copy_asset('runtime/scripts', 'scripts', omit=('__pycache__',))
        ctx.state['components'] = {name: dict(status='installed', artifacts=['scripts/run.sh'],
                                             fingerprint='retained') for name in simulators}
        ctx.state['config'] = dict(requested=list(simulators), backend='jetty', px4_version='1.16.0')
        ctx.save()

    def update(self, *args):
        self.ctx.options = cli.parser().parse_args(args)
        clouds.update(self.ctx)

    def private_fixture(self):
        # A tiny local Git origin exercises the pin and offline cache. Its only
        # adapter records which command would receive the cloud settings.
        source = self.root.parent / 'xovium-clouds-plugin'
        (source / 'tools').mkdir(parents=True)
        (source / 'tools/run-clouds.sh').write_text('#!/bin/sh\nexit 0\n')
        adapter = source / 'tools/xovium_clouds.py'
        adapter.write_text("def configure(prefix, name, command, user, env):\n    env['TEST_CLOUDS'] = name\n")
        (source / 'CMakeLists.txt').write_text('# fixture\n')

        def git(*args):
            return subprocess.check_output(['git', '-C', source, *args], text=True).strip()

        git('init', '-q')
        git('add', '.')
        git('-c', 'user.name=Test', '-c', 'user.email=test@example.invalid',
            'commit', '--no-gpg-sign', '-qm', 'Fixture')
        pin = git('rev-parse', 'HEAD')
        adapter.write_text('raise RuntimeError("uncommitted code")\n')
        self.enterContext(patch.object(clouds, 'REVISION', pin))
        self.enterContext(patch.dict(os.environ, XOVIUM_CLOUDS_SOURCE=str(source)))
        return source

    def test_opt_in_and_targets(self):
        plan = self.select('--all')
        self.assertFalse(plan.enabled)
        self.assertFalse(plan.packages)
        with patch.object(clouds, 'checkout') as checkout:
            plan.prepare()
            plan.stage()
            plan.finish()
            checkout.assert_not_called()
        plan = self.select('--all', '--clouds')
        self.assertEqual(plan.targets, ['flightgear', 'gazebo-harmonic', 'gazebo-jetty', 'isaac', 'unreal-engine'])
        self.assertTrue({'qtdeclarative5-dev', 'qt6-declarative-dev', 'python3-pil'} <= plan.packages)
        self.assertEqual(self.select('--ardupilot', '--gazebo-harmonic', '--clouds').build, ['gazebo-harmonic'])
        self.assertEqual(self.select('--sih', '--isaac', '--clouds').build, ['isaac'])
        for args in [('--ardupilot',), ('--sih-core',), ('--qgc',)]:
            with self.assertRaisesRegex(Error, 'Clouds require'):
                self.select(*args, '--clouds')

    def test_settings_validate_and_survive_later_selections(self):
        for invalid in [None, dict(enabled=1), dict(base_m=0), dict(base_m=30001), dict(thickness_m=19),
                        dict(thickness_m=5001), dict(base_m=True), dict(quality='lite\nexit'), dict(extra=42)]:
            with self.assertRaises(Error):
                clouds.validate(invalid)
        self.select('--gazebo-jetty', '--cloud-base', '840', '--cloud-height', '175', '--cloud-quality', 'lite')
        self.ctx.state.update(config=self.ctx.config, components={'gazebo-jetty': {'status': 'installed'}})
        plan = self.select('--flightgear')
        self.assertEqual(plan.settings, dict(enabled=True, base_m=840, thickness_m=175, quality='lite'))
        self.assertEqual(plan.targets, ['flightgear', 'gazebo-jetty'])
        self.assertFalse(self.select('--flightgear', '--no-clouds').enabled)

    def test_wizard_round_trip_and_legacy_requests(self):
        self.select('--gazebo-harmonic')
        shared = dict(mode='SITL', prefix=str(self.prefix), jobs=2, qgc_version=catalog.QGC_VERSION,
                      router_ports=dict(router_config.DEFAULTS))
        px4 = dict(simulation_profiles.defaults(self.ctx.config), schema=8, autopilot='PX4',
                   unreal_archive='', unreal_scene='off', battery={}, **shared)
        ap = dict(schema=1, autopilot='ArduPilot', ardupilot_version=catalog.ARDUPILOT_VERSION,
                  ardupilot_model='cessna', jetty=True, harmonic=False, qgc=False, router=False, **shared)
        values = dict(enabled=True, quality='lite', base_m=780, thickness_m=450)
        for profile in (px4, ap):
            self.assertNotIn('--clouds', wizard.arguments(wizard.validate(profile, self.root)))
            data = wizard.validate(dict(profile, clouds=values), self.root)
            self.assertEqual(self.select(*wizard.arguments(data)).settings, values)
            with self.assertRaises(Error):
                wizard.validate(dict(profile, clouds={'quality': 'other'}), self.root)

    def test_dry_run_never_accesses_private_source_or_writes(self):
        with patch.object(cli, 'ROOT', self.root), patch.object(clouds, 'checkout') as checkout, \
                redirect_stdout(io.StringIO()) as text:
            self.assertEqual(cli.main(['--dry-run', '--gazebo-jetty', '--clouds']), 0)
            self.assertIn('gazebo-jetty', text.getvalue())
            self.assertIn(clouds.REVISION[:12], text.getvalue())
            self.assertFalse(self.prefix.exists())
            checkout.assert_not_called()

    def test_fresh_install_records_clouds_and_preserves_simulator_selection(self):
        self.private_fixture()
        ctx = self.ctx
        ctx.options = cli.parser().parse_args(['--flightgear', '--clouds', '--cloud-base', '480'])
        plan = cli.configure(ctx, cli.selection(ctx.options))
        # Exercise the normal layout, private fetch and install state. Stand in
        # only for the host package manager, simulator builds and world exports.
        for name in ('preflight', 'px4.install', 'px4.flightgear'):
            self.enterContext(patch('xovium_installer.' + name, return_value=[self.prefix / 'scripts/run.sh']))
        for name in ('shared_assets.ensure', 'shared_assets.refresh', 'qgc_link.setup',
                     'router_config.configure', 'profiles.apply'):
            self.enterContext(patch('xovium.' + name))
        self.enterContext(patch.object(ctx, 'ensure_packages'))
        cli.install_plan(ctx, plan)
        saved = json.loads(ctx.state_file.read_text())
        self.assertEqual(saved['config']['requested'], ['flightgear'])
        self.assertEqual(saved['config']['clouds']['base_m'], 480)
        self.assertEqual(saved['components']['clouds']['targets'], ['flightgear'])
        self.assertTrue(cli.ready(ctx, 'clouds'))
        self.assertIn('scripts/clouds.env', (self.prefix / 'scripts/lib/common.sh').read_text())
        self.assertIn(clouds.HOOK + clouds.EXEC, (self.prefix / clouds.SESSION).read_text())

    def test_focused_install_reuse_override_disable_and_repair(self):
        self.existing('flightgear')
        source = self.private_fixture()
        self.ctx.state['config']['requested'].append('unreal-engine')  # incomplete unrelated install
        with patch.object(self.ctx, 'ensure_packages') as apt:
            self.update('--clouds')
            apt.assert_not_called()
        self.assertTrue(cli.ready(self.ctx, 'clouds'))
        self.assertEqual(self.ctx.state['components']['clouds']['targets'], ['flightgear'])
        self.assertEqual(self.ctx.state['components']['flightgear']['fingerprint'], 'retained')
        self.assertNotIn('uncommitted', (self.prefix / clouds.ADAPTER).read_text())

        def launch(**overrides):
            script = '''
source scripts/lib/common.sh
xovium_configure
python3 -B scripts/lib/session-model.py launch flightgear 3 bash -c 'echo "${TEST_CLOUDS:-off} $XOVIUM_CLOUD_BASE $XOVIUM_CLOUD_QUALITY"'
'''
            return subprocess.check_output(['bash', '-ec', script], text=True, cwd=self.prefix,
                                           env=dict(PATH=os.environ['PATH'], **overrides)).strip()

        self.assertEqual(launch(), 'flightgear 320 balanced')
        with patch.object(clouds, 'checkout', side_effect=AssertionError('unexpected fetch')):
            self.update('--cloud-base', '525', '--cloud-quality', 'lite')
            self.assertEqual(launch(), 'flightgear 525 lite')
            self.assertEqual(launch(XOVIUM_CLOUDS='0', XOVIUM_CLOUD_BASE='160'), 'off 160 lite')
            self.update('--no-clouds')
            self.assertEqual(launch(), 'off 525 lite')
            self.assertEqual(launch(XOVIUM_CLOUDS='1'), 'flightgear 525 lite')
        (self.prefix / clouds.ADAPTER).unlink()
        source.rename(source.with_name('offline'))
        os.environ.pop('XOVIUM_CLOUDS_SOURCE')
        self.update('--clouds')
        self.assertEqual(launch(), 'flightgear 525 lite')
        self.assertTrue(cli.ready(self.ctx, 'clouds'))

    def test_standalone_hook_adoption_preserves_unrelated_changes(self):
        self.existing('flightgear')
        path = self.prefix / clouds.SESSION
        original = path.read_text()
        self.assertEqual(original.count(clouds.HOOK + clouds.EXEC), 1)
        path.write_text(original.replace(clouds.HOOK, ''))
        self.ctx.state['copied_assets'][clouds.SESSION] = digest(path)
        path.write_text(original + '# local edit\n')
        with self.assertRaisesRegex(Error, 'Locally modified'):
            clouds.update_launchers(self.ctx, {'flightgear'})
        self.assertIn('# local edit', path.read_text())
        path.write_text(original)
        clouds.update_launchers(self.ctx, {'flightgear'})
        self.assertEqual(self.ctx.state['copied_assets'][clouds.SESSION], digest(path))
        self.assertEqual(path.read_text().count(clouds.HOOK), 1)

    def test_access_failure_leaves_previous_configuration_unchanged(self):
        self.existing('gazebo-jetty')
        before = json.loads(self.ctx.state_file.read_text())['config']
        with patch.dict(os.environ, XOVIUM_CLOUDS_SOURCE=str(self.root / 'absent')), \
                self.assertRaisesRegex(Error, 'local Git checkout'):
            self.update('--clouds')
        self.assertEqual(json.loads(self.ctx.state_file.read_text())['config'], before)
        self.assertFalse((self.prefix / 'scripts/clouds.env').exists())

    def test_unreal_module_is_staged_before_project_build_and_repaired_once(self):
        self.existing('unreal-engine')
        ctx = self.ctx
        ctx.config = dict(ctx.state['config'], clouds=dict(clouds.DEFAULTS, enabled=True))
        source = self.root.parent / 'source'
        (source / 'tools').mkdir(parents=True)
        for script in ('run-clouds.sh', 'xovium_clouds.py'):
            (source / 'tools' / script).write_text('# test fixture\n')
        for rel in set(clouds.artifacts('unreal-engine')) - set(clouds.UE_OUTPUTS):
            path = source / 'unreal/XoviumClouds' / Path(rel).relative_to(clouds.UE_PLUGIN)
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text('module source')
        binary, manifest = (self.prefix / name for name in clouds.UE_OUTPUTS)
        with patch.object(clouds, 'checkout', return_value=source), patch.object(ctx, 'run') as run:
            plan = clouds.CloudPlan(ctx, ['unreal-engine'])
            plan.prepare()
            plan.stage()
            self.assertTrue((self.prefix / clouds.UE_PLUGIN / 'XoviumClouds.uplugin').is_file())
            binary.parent.mkdir(parents=True)
            binary.write_bytes(b'project build')
            manifest.write_text('{}')
            plan.finish({'unreal-engine'})
            self.assertTrue(cli.ready(ctx, 'clouds'))
            self.update('--cloud-quality', 'lite')
            run.assert_not_called()
            binary.unlink()
            self.assertFalse(cli.ready(ctx, 'clouds'))
            run.side_effect = lambda *args: binary.write_bytes(b'clouds-only build')
            self.update('--clouds')
            run.assert_called_once()
            self.assertIn('PX4UnrealEditor', run.call_args.args)
            self.assertTrue(cli.ready(ctx, 'clouds'))

    def test_ardupilot_gazebo_uses_session_world_and_preserves_bridge_paths(self):
        from assets.runtime.scripts.lib import ardupilot
        session = self.prefix / 'session'
        session.mkdir(parents=True)

        def configure(prefix, name, command, user, env):
            self.assertEqual(name, 'px4-gazebo')
            self.assertEqual(env['XOVIUM_SESSION_SIMULATOR'], 'gazebo-harmonic')
            self.assertEqual(env['PX4_GZ_WORLDS'], str(session))
            env.update(PX4_GZ_WORLDS=str(session / 'clouds'), GZ_GUI_PLUGIN_PATH='cloud-gui')
            env['GZ_SIM_SYSTEM_PLUGIN_PATH'] = 'cloud-system:' + env['GZ_SIM_SYSTEM_PLUGIN_PATH']

        simulator = 'ardupilot-gazebo-harmonic'
        env = dict(XOVIUM_SESSION_LOG_DIR=str(session), XOVIUM_SESSION_MODEL='iris',
                   XOVIUM_SESSION_SIMULATOR=simulator, XOVIUM_CLOUDS='1')
        with patch.dict(os.environ, env, clear=True), patch.object(ardupilot, 'PREFIX', self.prefix), \
                patch.object(ardupilot, 'gazebo_messages'), patch.object(sys, 'argv', ['ap', 'run', simulator]), \
                patch.dict(sys.modules, xovium_clouds=type('Adapter', (), {'configure': configure})), \
                patch.object(os, 'execvp', side_effect=SystemExit) as execute:
            with self.assertRaises(SystemExit):
                ardupilot.main()
            self.assertEqual(execute.call_args.args[1][-1], str(session / 'clouds/world.sdf'))
            self.assertEqual(os.environ['XOVIUM_SESSION_SIMULATOR'], simulator)
            self.assertEqual(os.environ['GZ_GUI_PLUGIN_PATH'], 'cloud-gui')
            paths = os.environ['GZ_SIM_SYSTEM_PLUGIN_PATH']
            self.assertTrue(paths.startswith('cloud-system:'))
            self.assertIn('ardupilot/build-harmonic', paths)


if __name__ == '__main__':
    unittest.main()
