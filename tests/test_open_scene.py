"""Offline tests for the optional Unreal world setting and launchers."""
from copy import deepcopy
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'backend'))
from installers import apps
from xovium import catalog, open_scene, profiles, router_config, simulation_profiles as sp
from xovium.core import Context, Error
import wizard
import xovium_installer


class SceneInstallation(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        root = Path(temp.name)
        self.ctx = Context(root / 'kit', SimpleNamespace(prefix=str(root / 'installed'), action='install',
                                                        jobs=1, dry_run=False))
        self.ctx.assets = ROOT / 'backend/assets'
        self.ctx.save = lambda: None
        self.ctx.say = lambda text: None
        self.ctx.config = dict(requested=['unreal-engine'], backend='harmonic', px4_version='1.16.0')
        self.data = sp.defaults(self.ctx.config)
        self.data.update(schema=7, autopilot='PX4', mode='SITL', prefix=str(self.ctx.prefix),
                         unreal_archive='', jobs=1, qgc_version=catalog.QGC_VERSION,
                         router_ports=dict(router_config.DEFAULTS), world='dynamic', unreal_scene='zurich')
        self.data['shared_selection']['world'] = 'dynamic'
        self.ctx.config['wizard'] = self.data
        self.editor = self.ctx.prefix / open_scene.BASE / 'engine/Engine/Binaries/Linux/UnrealEditor'
        self.editor.parent.mkdir(parents=True)
        self.editor.write_bytes(b'editor')
        plugin = self.ctx.prefix / open_scene.PLUGIN
        plugin.parent.mkdir(parents=True)
        plugin.write_bytes(b'plugin')

    def test_wizard(self):
        for mode in ('off', 'worldwide', 'zurich', 'swiss'):
            data = wizard.validate(dict(self.data, unreal_scene=mode), self.ctx.root)
            self.assertEqual(data['unreal_scene'], mode)
            self.assertIn('--unreal-engine', wizard.arguments(data))
        current = wizard.validate(dict(self.data, schema=8, battery={'enabled': False}), self.ctx.root)
        self.assertEqual(current['unreal_scene'], 'zurich')
        for fields in [dict(unreal_scene='auto'), dict(unreal_scene=True), dict(unreal=False, sih=True),
                       dict(shared_selection=dict(self.data['shared_selection'], world='baylands'))]:
            with self.assertRaises(Error):
                wizard.validate({**self.data, **fields}, self.ctx.root)
        legacy = dict(self.data, schema=6)
        legacy.pop('unreal_scene')
        self.assertNotIn('unreal_scene', wizard.validate(legacy, self.ctx.root))
        self.editor.unlink()
        with self.assertRaisesRegex(Error, 'ZIP'):
            wizard.validate(self.data, self.ctx.root)

    def test_retain_disable_and_switch_world(self):
        unrelated = dict(self.data, unreal=False, sih=True, unreal_scene='off')
        self.assertEqual(profiles.merge_selection(self.data, unrelated)['unreal_scene'], 'zurich')
        self.assertEqual(profiles.merge_selection(self.data, dict(self.data, unreal_scene='off'))['unreal_scene'], 'off')
        unrelated['shared_selection'] = dict(self.data['shared_selection'], world='baylands')
        self.assertEqual(profiles.merge_selection(self.data, unrelated)['unreal_scene'], 'off')

    def test_unreal_only_refresh(self):
        ctx = self.ctx
        self.data.pop('unreal_scene')
        self.data['schema'] = 6
        ctx.state.update(config=ctx.config, components={'unreal-engine': {'status': 'installed'}})
        ctx.options = xovium_installer.parser().parse_args(['--refresh-unreal', '--unreal-scene', 'zurich'])
        helper = ctx.prefix / 'scripts/lib/session-model.py'
        helper.parent.mkdir(parents=True)
        helper.write_text('custom launcher')
        ctx.dry = True
        with patch('xovium.layout.check_layout'), patch.object(apps, 'unreal') as rebuild, \
                patch('xovium.core.assert_idle'), patch.object(ctx, 'start_log'), patch('xovium.shared_assets.seed'):
            apps.refresh_unreal(ctx)
            rebuild.assert_not_called()
            self.assertNotIn('unreal_scene', ctx.state['config']['wizard'])
            self.assertEqual(open_scene.selection(ctx)[0], 'zurich')
            ctx.dry = False
            rebuild.side_effect = Error('import failed')
            with self.assertRaisesRegex(Error, 'import failed'):
                apps.refresh_unreal(ctx)
            self.assertNotIn('unreal_scene', ctx.state['config']['wizard'])
            rebuild.side_effect = None
            rebuild.return_value = [self.editor]
            for mode in ('zurich', 'off'):
                ctx.options.unreal_scene = mode
                apps.refresh_unreal(ctx)
                profile = json.loads((ctx.prefix / 'config/installer-profile.json').read_text())
                self.assertEqual(profile, ctx.state['config']['wizard'])
                self.assertEqual(profile['unreal_scene'], mode)
                self.assertEqual(helper.read_text(), 'custom launcher')
            ctx.state['config']['wizard']['shared_selection']['world'] = 'baylands'
            ctx.options.unreal_scene = 'worldwide'
            with self.assertRaisesRegex(Error, 'Dynamic terrain'):
                apps.refresh_unreal(ctx)

    def test_launch_guard_for_stale_terrain(self):
        terrain = open_scene.selection(self.ctx)[1]
        manifest = self.ctx.prefix / 'scene.json'
        config = self.ctx.prefix / 'terrain.json'
        manifest.write_text(json.dumps(terrain))
        def verify(settings):
            config.write_text(json.dumps(settings))
            return subprocess.run(['bash', '-ec', 'source "$1"; check_open_scene', 'verify',
                                   self.ctx.assets / 'unreal/scripts/common.sh'],
                                  env={'XOVIUM_TERRAIN_CONFIG': str(config), 'XOVIUM_UE_SCENE_MANIFEST': str(manifest)},
                                  capture_output=True, text=True)
        match = verify(terrain)
        self.assertEqual(match.returncode, 0, match.stderr)
        for stale in (dict(terrain, zoom=12), dict(terrain, elevation_url='other'),
                      dict(terrain, origin=dict(terrain['origin'], latitude=40))):
            result = verify(stale)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn('--refresh-assets', result.stderr)

    def test_no_download_for_preview_or_disabled(self):
        with patch.object(open_scene, 'prepare') as prepare:
            self.ctx.dry = True
            open_scene.configure(self.ctx, {})
            self.ctx.dry = False
            self.data['unreal_scene'] = 'off'
            launcher, editor, _ = apps.unreal_launchers(self.ctx)
            for path in (launcher, editor):
                self.assertNotIn('XOVIUM_UE_SURVEY', path.read_text())
                self.assertIn('shared/worlds/dynamic_terrain/terrain.json', path.read_text())
            prepare.assert_not_called()
        self.assertFalse((self.ctx.prefix / 'cache/open-scene').exists())

    def test_swiss_origin_and_isolation(self):
        self.fake_material()
        _, other = sp.launch_options(self.ctx, 'isaac')
        with patch.object(open_scene, 'scene_folder', return_value='scene_zurich'), \
                patch.object(open_scene, 'scene_python', return_value='python3'), patch.object(self.ctx, 'run') as run:
            launchers = apps.unreal_launchers(self.ctx)
            self.assertIn('--seed', run.call_args.args)
        for launcher in launchers:
            text = launcher.read_text()
            self.assertIn('XOVIUM_UE_SURVEY=/Game/OpenScene/scene_zurich/PointCloudView', text)
            self.assertIn('XOVIUM_UE_WORLD=/Game/OpenScene/scene_zurich/Simulation', text)
            self.assertIn('M_OrthoTerrain.M_OrthoTerrain', text)
            self.assertIn('XOVIUM_UE_BUILDING_MATERIAL=/Game/OpenScene/Materials/M_Buildings_', text)
            self.assertIn('XOVIUM_UE_LOD_MATERIAL=/Game/OpenScene/Materials/M_Distant_', text)
            script = Path(next(line.split('=', 1)[1] for line in text.splitlines()
                               if line.startswith('export XOVIUM_SCENE_SCRIPT=')))
            for worker in ('lod_tiles.py', 'satellite.py', 'roads.py'):
                self.assertTrue((script.parent / worker).is_file())
            self.assertIn('XOVIUM_SCENE_SCRIPT=', text)
            self.assertIn('XOVIUM_SCENE_CACHE=', text)
            self.assertIn('/streaming/', text)
            self.assertIn('PX4_HOME_LAT=47.397742', text)
            self.assertIn('SIM_LON=8.545594', text)
            self.assertIn('/open_scene/scene_zurich/terrain.json', text)
        self.assertEqual(sp.launch_options(self.ctx, 'isaac')[1], other)
        self.assertNotIn('XOVIUM_UE_SURVEY', other)
        self.data['unreal_scene'] = 'swiss'
        with self.assertRaisesRegex(Error, 'outside Switzerland'):
            open_scene.preview(self.ctx)

    def test_swiss_shared_origin(self):
        source = self.ctx.prefix / 'shared/worlds/dynamic_terrain/terrain.json'
        source.parent.mkdir(parents=True)
        config = sp.shared_terrain(self.ctx)
        config['origin'] = dict(latitude=46.95, longitude=7.44, altitude=540.0)
        source.write_text(json.dumps(config))
        self.data['unreal_scene'] = 'swiss'
        mode, swiss = open_scene.selection(self.ctx)
        self.assertEqual(mode, 'swiss')
        self.assertEqual(swiss['origin'], config['origin'])
        self.assertIn('swissimage', swiss['imagery_url'])
        self.assertEqual(json.loads(source.read_text()), config)

    def test_partial_swiss_seed_uses_streaming_survey(self):
        root = self.ctx.assets / 'open_scene'
        scene = self.ctx.prefix / 'partial'
        scene.mkdir(parents=True)
        (scene / 'scene.json').write_text('{"solids":1}')
        with patch.object(open_scene, 'scene_python', return_value='python3'), \
                patch.object(self.ctx, 'run', return_value='stream\n') as run:
            open_scene.prepare(self.ctx, root, scene, 'swiss', sp.shared_terrain(self.ctx))
        self.assertTrue(json.loads((scene / 'scene.json').read_text())['swiss_stream'])
        self.assertIn('--sample-buildings',run.call_args_list[1].args)
        self.assertNotIn('--swiss-lidar',run.call_args_list[1].args)

    def test_worldwide_preserves_config_and_omits_swiss(self):
        self.fake_material()
        self.data['unreal_scene'] = 'worldwide'
        _, env = sp.launch_options(self.ctx, 'unreal-engine')
        original = deepcopy(env)
        with patch.object(open_scene, 'scene_folder', return_value='scene_worldwide'), \
                patch.object(open_scene, 'scene_python', return_value='python3'), patch.object(self.ctx, 'run'):
            open_scene.configure(self.ctx, env)
        self.assertTrue(Path(env['XOVIUM_SCENE_SCRIPT']).is_file())
        self.assertTrue((Path(env['XOVIUM_SCENE_SCRIPT']).parent / 'stream_tiles.py').is_file())
        self.assertTrue((Path(env['XOVIUM_SCENE_SCRIPT']).parent / 'roof_tiles.py').is_file())
        for name in ('roads.py','satellite.py'):
            self.assertTrue((Path(env['XOVIUM_SCENE_SCRIPT']).parent / name).is_file())
        self.assertIn('/Game/OpenScene/Materials/M_Buildings_', env['XOVIUM_UE_BUILDING_MATERIAL'])
        self.assertEqual({key: env[key] for key in original}, original)
        self.assertNotIn('XOVIUM_UE_TERRAIN_MATERIAL', env)
        self.assertTrue(env['XOVIUM_UE_WORLD'].endswith('/Simulation'))

    def fake_material(self):
        script = self.ctx.assets / 'open_scene/building_material.py'
        name = subprocess.check_output([sys.executable, '-B', script, '--asset-name'], text=True).strip()
        folder = self.ctx.prefix / open_scene.BASE / 'bridge/Unreal/Content/OpenScene/Materials'
        folder.mkdir(parents=True, exist_ok=True)
        (folder / (name + '.uasset')).write_bytes(b'test material')
        (folder / (name.replace('M_Buildings_', 'M_Ground_') + '.uasset')).write_bytes(b'ground material')
        (folder / (name.replace('M_Buildings_', 'M_Distant_') + '.uasset')).write_bytes(b'distant material')
        return name

    def test_separate_material_reuse_and_missing_output(self):
        with patch.object(self.ctx, 'run') as run:
            with self.assertRaisesRegex(Error, 'material'):
                open_scene.install_material(self.ctx)
            self.assertIn('building_material.py', str(run.call_args.args[-1]))
            name = self.fake_material()
            ground = name.replace('M_Buildings_', 'M_Ground_')
            distant = name.replace('M_Buildings_', 'M_Distant_')
            self.assertEqual(open_scene.install_material(self.ctx), tuple(
                f'/Game/OpenScene/Materials/{n}.{n}' for n in (name, ground, distant)))
            self.assertEqual(run.call_count, 1)

    def test_reuse_missing_and_edited_packages(self):
        def fake_prepare(ctx, tools, directory, mode, terrain):
            folder = ctx.prefix / open_scene.BASE / 'bridge/Unreal/Content/OpenScene' / directory.name
            folder.mkdir(parents=True)
            for path in (directory / 'scene.json', directory / 'terrain.json', folder / 'Simulation.umap',
                         folder / 'PointCloudView.umap', folder / 'M_OrthoTerrain.uasset', folder / 'M_StreamBuildings.uasset'):
                path.write_bytes(b'generated')

        with patch.object(open_scene, 'prepare', side_effect=fake_prepare) as prepare:
            choice = open_scene.selection(self.ctx)
            name = open_scene.scene_folder(self.ctx, *choice)
            self.assertEqual(open_scene.scene_folder(self.ctx, *choice), name)
            self.assertEqual(prepare.call_count, 1)
            folder = self.ctx.prefix / open_scene.BASE / 'open_scene'
            (folder / name / 'scene.json').unlink()
            replacement = open_scene.scene_folder(self.ctx, *choice)
            self.assertNotEqual(name, replacement)
            (folder / replacement / 'scene.json').write_text('my edits')
            with self.assertRaisesRegex(Error, 'locally modified'):
                open_scene.scene_folder(self.ctx, *choice)
            self.assertEqual(prepare.call_count, 2)

    def test_empty_worldwide_origin_still_streams(self):
        self.data['unreal_scene'] = 'worldwide'
        mode, terrain = open_scene.selection(self.ctx)
        with tempfile.TemporaryDirectory() as tmp:
            directory = Path(tmp)
            (directory / 'scene.json').write_text(json.dumps({'solids': 0}))
            with patch.object(open_scene, 'scene_python', return_value='python3'), patch.object(self.ctx, 'run') as run:
                open_scene.prepare(self.ctx, self.ctx.assets / 'open_scene', directory, mode, terrain)
                self.assertIn('--sample-buildings', run.call_args_list[0].args)
                self.assertNotIn('--swiss-lidar', run.call_args_list[0].args)
                self.assertIn('-run=pythonscript', run.call_args.args)


if __name__ == '__main__':
    unittest.main()
