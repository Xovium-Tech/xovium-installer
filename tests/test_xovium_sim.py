"""Offline installer and session tests. No running autopilot, apt or UE required."""
import contextlib
import io
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'backend'))
import xovium_installer as cli
from installers import xovium_sim as sim
from xovium.core import Context, Error
from xovium.layout import LAYOUT_VERSION


class XoviumSim(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.kit = Path(tmp.name) / 'kit'
        self.manifest = self.kit / 'backend/assets/xovium-sim/sources.json'
        self.manifest.parent.mkdir(parents=True)
        shutil.copyfile(ROOT / self.manifest.relative_to(self.kit), self.manifest)
        for path in ('xovium_installer.py', 'xovium', 'installers', 'assets/runtime', 'assets/shared'):
            (self.kit / 'backend' / path).symlink_to(ROOT / 'backend' / path)
        self.prefix = self.kit.parent / 'xovium'
        self.remote = self.kit.parent / 'remotes'
        self.enterContext(patch.dict(os.environ, {
            'GIT_CONFIG_GLOBAL': os.devnull, 'GIT_CONFIG_NOSYSTEM': '1', 'GIT_ALLOW_PROTOCOL': 'file',
            'GIT_CONFIG_COUNT': '1', 'GIT_CONFIG_KEY_0': f'url.{self.remote.as_uri()}/.insteadOf',
            'GIT_CONFIG_VALUE_0': 'https://github.com/Xovium-Tech/',
        }))
        self.enterContext(patch.object(cli, 'ROOT', self.kit))
        self.enterContext(patch.object(cli, 'preflight'))
        self.enterContext(patch('xovium.core.assert_idle'))
        self.enterContext(patch.object(Context, 'ensure_packages'))
        self.enterContext(patch.object(Context, 'start_log', Context.save))
        self.px4 = self.enterContext(patch.object(cli.px4, 'install', side_effect=self.build_px4))
        self.build = Mock(side_effect=self.build_project)
        run = Context.run

        def run_or_build(ctx, tool, *args, **kwargs):
            if tool == 'git':
                return run(ctx, tool, *args, capture=True)
            return self.build(tool, *args, **kwargs)

        self.enterContext(patch.object(Context, 'run', run_or_build))

    def commit(self, name):
        git = ['git', '-C', self.remote / (name + '.git')]
        subprocess.run([*git, 'add', '.'], check=True)
        subprocess.run([*git, '-c', 'user.name=Tests', '-c', 'user.email=test@example.org',
                        'commit', '-qm', 'Test sources'], check=True)
        return subprocess.check_output([*git, 'rev-parse', 'HEAD'], text=True).strip()

    def git_sources(self):
        # Exercise the actual Git fetch and export using two local repositories.
        pins = json.loads(self.manifest.read_text())
        files = {
            sim.CORE: ('LICENSE', 'THIRD_PARTY.md', 'include/core.hpp', 'models/cessna.xovmodel', 'px4/airframe.sh',
                       'src/px4.cpp', 'tools/run.py', 'tools/model.py', 'tools/build-view.sh',
                       'viewer/XoviumView.uproject', 'viewer/Content/M_Terrain.uasset'),
            sim.TERRAIN: ('LICENSE', 'include/terrain.hpp', 'src/stream.cpp', 'vendor/cache.cpp'),
        }
        for name, paths in files.items():
            repo = self.remote / (name + '.git')
            subprocess.run(['git', 'init', '-q', '-b', 'main', repo], check=True)
            for path in ('CMakeLists.txt', 'tests/skipped.cpp', *paths):
                (repo / path).parent.mkdir(parents=True, exist_ok=True)
                (repo / path).write_text('tracked')
            pins[name]['commit'] = self.commit(name)
        self.manifest.write_text(json.dumps(pins))
        return pins

    def put(self, name, data='test', executable=False):
        path = self.prefix / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(data)
        if executable:
            path.chmod(0o755)
        return path

    def build_px4(self, ctx):
        return [self.put(sim.PX4 + '/' + name, executable=True) for name in
                ('bin/px4', 'mavlink/common/mavlink.h', 'etc/init.d-posix/rcS',
                 'etc/init.d-posix/airframes/1030_gazebo-classic_plane')]

    def build_project(self, tool, *args, **kwargs):
        if tool == 'cmake' and args[0] == '-S':
            self.assertIn('-DXOVIUM_TERRAIN=ON', args)
            self.assertIn('-DXOVIUM_PX4=ON', args)
            self.assertTrue((args[1] / 'src/px4.cpp').is_file())
            self.assertTrue((args[1].parent / 'dynamic-terrain-headless/src/stream.cpp').is_file())
        elif tool == 'cmake' and args[0] == '--build':
            self.put(sim.BASE + '/core/build/xovium-sim', executable=True)
        elif tool == 'bash' and args[0].name == 'build-view.sh':
            self.assertEqual(kwargs['env']['UE_ROOT'], self.prefix / sim.ENGINE)
            for name in ('Content/Cessna.json', 'Binaries/Linux/UnrealEditor.modules',
                         'Binaries/Linux/libUnrealEditor-XoviumView.so'):
                self.put(sim.BASE + '/core/viewer/' + name)
        else:
            self.fail(f'Unexpected build {tool} {args}')

    def install(self, *args):
        with contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertEqual(cli.main(list(args)), 0)
        return output.getvalue()

    def launch(self, *args, ok=True):
        result = subprocess.run([self.prefix / 'scripts/run.sh', *args], stdin=subprocess.DEVNULL,
                                capture_output=True, text=True, timeout=5,
                                env=dict(os.environ, PX4_INSTANCE='37'))
        self.assertEqual(result.returncode == 0, ok, result)
        return result.stdout + result.stderr

    def state(self):
        return json.loads((self.prefix / 'state.json').read_text())

    def test_preview_fresh_headless_and_validation(self):
        preview = self.install('--xovium-sim', '--dry-run')
        self.assertIn('install/repair: px4', preview)
        self.assertIn('install/repair: xovium-sim', preview)
        for name, pin in json.loads(self.manifest.read_text()).items():
            self.assertIn(f"https://github.com/Xovium-Tech/{name}.git @ {pin['commit']}", preview)
        for word in ('unreal-engine', 'libvulkan', 'libx11-dev', 'gazebo-', 'isaac'):
            self.assertNotIn(word, preview)
        with self.assertRaisesRegex(Error, 'UE 5.6 ZIP'):
            self.install('--xovium-sim-unreal', '--dry-run')
        with self.assertRaisesRegex(Error, '1.16'):
            self.install('--xovium-sim', '--px4', '1.17.0')
        with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
            self.install('--xovium-sim', '--gazebo-jetty')
        self.assertFalse(self.prefix.exists())
        self.build.assert_not_called()

    def test_fresh_core_session_and_repair(self):
        pins = self.git_sources()
        self.install('--xovium-sim')
        self.assertEqual(set(self.state()['components']), {'px4', sim.CORE})
        self.assertEqual(self.state()['components'][sim.CORE]['sources'], pins)
        self.assertFalse((self.prefix / sim.BASE / 'core/.git').exists())
        self.assertFalse((self.prefix / sim.BASE / 'core/tests').exists())
        license_file = self.prefix / sim.BASE / 'core/LICENSE'
        self.assertEqual(license_file.read_text(), 'tracked')
        self.assertTrue(json.loads((self.prefix / sim.WORLD).read_text())['elevation_url'])
        self.assertFalse((self.prefix / sim.ENGINE).exists())
        command = (self.prefix / 'scripts/.commands/xovium-sim').read_text()
        self.assertIn('--px4 --terrain ', command)
        self.assertIn(sim.WORLD, command)
        self.assertIn('--terrain-cache ' + str(self.prefix / 'cache/xovium-sim/terrain'), command)
        self.put('scripts/network.env', 'export XOVIUM_ROS=1 PX4_MAVLINK_ROUTER=1 XOVIUM_ROS_PORT=14750\n')
        menu = self.launch('--list')
        self.assertIn('  6) unreal-engine', menu)
        self.assertIn('  10) xovium-sim', menu)
        self.assertIn('rc_cessna', self.launch('10', '--list-models'))
        self.assertIn('cessna.xovmodel', self.launch(sim.CORE, '--models'))
        plan = self.launch('10', '--dry-run', '--model', 'cessna', '--takeoff', '--seconds', '75',
                           '--', '--terrain-offline', '--wind', '0', '-1', '0')
        self.assertIn('--headless --instance 37 --takeoff --seconds 75 --terrain-offline --wind 0 -1 0', plan)
        self.assertEqual(plan.count('Start: '), 1)
        self.assertNotIn('--qgc', plan)
        self.assertIn('--xovium-sim-unreal', self.launch(sim.CORE, '--unreal', '--dry-run', ok=False))
        for bad in (('--model', 'rover'), ('--ros',), ('--headless', '--unreal'), ('--', '--demo'),
                    ('--', '--instance', '11')):
            self.launch(sim.CORE, '--dry-run', *bad, ok=False)
        self.remote.rename(self.kit.parent / 'offline')
        self.assertIn('[reuse] xovium-sim', self.install('--xovium-sim'))
        self.assertEqual(self.build.call_count, 2)
        license_file.unlink()
        self.install('--xovium-sim')
        self.assertEqual(license_file.read_text(), 'tracked')
        self.assertEqual(self.build.call_count, 2)
        cache = self.prefix / 'cache/xovium-sim/sources' / (sim.CORE + '-' + pins[sim.CORE]['commit'])
        (cache / 'src/px4.cpp').write_text('changed in cache')
        (cache / 'src/extra.cpp').write_text('untracked')
        (self.prefix / 'scripts/.commands/xovium-sim').unlink()
        self.assertIn('[install] xovium-sim', self.install('--xovium-sim'))
        self.assertEqual((self.prefix / sim.BASE / 'core/src/px4.cpp').read_text(), 'tracked')
        self.assertFalse((self.prefix / sim.BASE / 'core/src/extra.cpp').exists())
        self.px4.assert_called_once()

    def test_existing_workspace_and_optional_viewer(self):
        self.git_sources()
        ctx = Context(self.kit, cli.parser().parse_args([]))
        paths = self.build_px4(ctx)
        config = dict(px4_version='1.16.0', backend='jetty', requested=['px4', 'gazebo-jetty', 'unreal-engine'],
                      wizard=dict(shared_selection=dict(world='baylands', model='r1_rover')))
        components = {'px4': dict(status='installed', artifacts=[str(p.relative_to(ctx.prefix)) for p in paths]),
                      'gazebo-jetty': {'status': 'installed'}, 'unreal-engine': {'status': 'installed'}}
        ctx.state.update(layout_version=LAYOUT_VERSION, components=components, config=config)
        ctx.save()
        world = self.put(sim.WORLD, '{"origin":"custom"}')
        self.put(sim.EDITOR, executable=True)
        self.put('scripts/.commands/qgc', executable=True)
        self.install('--xovium-sim-unreal')
        state = self.state()
        self.assertEqual(state['config'], config)
        self.assertEqual({k: state['components'][k] for k in components}, components)
        self.px4.assert_not_called()
        self.assertEqual(world.read_text(), '{"origin":"custom"}')
        self.assertIn('--unreal --instance 37 --qgc', self.launch(sim.CORE, '--unreal', '--qgc', '--dry-run'))
        self.assertNotIn('--qgc', self.launch(sim.CORE, '--headless', '--dry-run'))
        self.install('--xovium-sim', '--xovium-sim-unreal')
        self.assertEqual(self.build.call_count, 3)

    def test_local_edit_blocks_launcher_update(self):
        Context(self.kit, cli.parser().parse_args([])).save()
        path = self.put('scripts/models.sh', 'my local command')
        with self.assertRaisesRegex(Error, 'Locally modified'):
            self.install('--xovium-sim')
        self.assertEqual(path.read_text(), 'my local command')
        self.assertFalse((self.prefix / 'scripts/run.sh').exists())

    def test_invalid_source_manifest(self):
        pins = json.loads(self.manifest.read_text())
        for invalid in ({sim.CORE: pins[sim.CORE]},
                        {**pins, sim.CORE: dict(pins[sim.CORE], commit='main')},
                        {**pins, sim.TERRAIN: dict(pins[sim.TERRAIN], repository='https://example.org/repo')}):
            self.manifest.write_text(json.dumps(invalid))
            with self.assertRaisesRegex(Error, 'sources.json'):
                self.install('--xovium-sim', '--dry-run')
        self.assertFalse(self.prefix.exists())

    def test_pin_update_and_failed_fetch_preserve_installed_pair(self):
        pins = self.git_sources()
        self.install('--xovium-sim')
        before = self.state()['components']
        source = self.prefix / sim.BASE / 'core/src/px4.cpp'
        (self.remote / 'xovium-sim.git/src/px4.cpp').write_text('new')
        pins[sim.CORE]['commit'] = self.commit(sim.CORE)
        broken = {**pins, sim.TERRAIN: dict(pins[sim.TERRAIN], commit='0' * 40)}
        self.manifest.write_text(json.dumps(broken))
        with self.assertRaisesRegex(Error, 'fetch'):
            self.install('--xovium-sim')
        self.assertEqual(self.state()['components'], before)
        self.assertEqual(source.read_text(), 'tracked')
        self.manifest.write_text(json.dumps(pins))
        self.assertIn('[install] xovium-sim', self.install('--xovium-sim'))
        self.assertEqual(source.read_text(), 'new')
        self.assertEqual(self.state()['components'][sim.CORE]['sources'], pins)
        self.px4.assert_called_once()

    def test_update_pins_from_both_main_branches(self):
        pins = self.git_sources()
        script = self.kit / 'tools/sync_xovium_sim.py'
        script.parent.mkdir()
        shutil.copyfile(ROOT / 'tools' / script.name, script)
        command = [sys.executable, '-B', script]
        subprocess.run([*command, '--check'], capture_output=True, check=True)
        (self.remote / 'dynamic-terrain-headless.git/src/stream.cpp').write_text('new')
        commit = self.commit(sim.TERRAIN)
        self.assertNotEqual(subprocess.run([*command, '--check'], capture_output=True).returncode, 0)
        self.assertEqual(json.loads(self.manifest.read_text()), pins)
        subprocess.run(command, capture_output=True, check=True)
        pins[sim.TERRAIN]['commit'] = commit
        self.assertEqual(json.loads(self.manifest.read_text()), pins)

    def test_refuse_source_symlink_and_keep_local_edits(self):
        pins = self.git_sources()
        self.install('--xovium-sim')
        terrain = self.remote / 'dynamic-terrain-headless.git'
        link = terrain / 'src/extra.cpp'
        link.symlink_to('stream.cpp')
        pins[sim.TERRAIN]['commit'] = self.commit(sim.TERRAIN)
        self.manifest.write_text(json.dumps(pins))
        with self.assertRaisesRegex(Error, 'symbolic link'):
            self.install('--xovium-sim')
        link.unlink()
        (terrain / 'src/stream.cpp').write_text('updated')
        pins[sim.TERRAIN]['commit'] = self.commit(sim.TERRAIN)
        self.manifest.write_text(json.dumps(pins))
        source = self.put(sim.BASE + '/core/src/px4.cpp', 'local edit')
        with self.assertRaisesRegex(Error, 'Locally modified'):
            self.install('--xovium-sim')
        self.assertEqual(source.read_text(), 'local edit')
        self.assertEqual((self.prefix / sim.BASE / sim.TERRAIN / 'src/stream.cpp').read_text(), 'tracked')


if __name__ == '__main__':
    unittest.main()
