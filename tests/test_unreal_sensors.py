import importlib.util
import hashlib
import io
import json
import os
import shutil
import subprocess
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
import zipfile
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'backend'))
from installers import apps
from xovium.core import Context, Error
from xovium.simulation_profiles import launch_options
from xovium_installer import ready


class SensorInstallation(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.ctx = Context(self.root / 'installer', SimpleNamespace(
            prefix=str(self.root / 'installed'), dry_run=False, action='install', jobs=1))
        self.ctx.assets = ROOT / 'backend/assets'
        self.ctx.save = lambda: None

    def test_supported_physics_rates_and_rejection(self):
        common = ROOT / 'backend/assets/unreal/scripts/common.sh'
        for hz in ('250', '500', '1000', '0', '251', '1001', 'nan'):
            with self.subTest(hz=hz):
                result = subprocess.run(
                    ['bash', '-c', 'source "$1"; load_config; validate_sim_settings', 'validate', str(common)],
                    env={**os.environ, 'PX4_UNREAL_CONFIG': '/dev/null', 'SIM_HZ': hz,
                         'SIM_SPEED': '1', 'PX4_INSTANCE': '0', 'PX4_TIMEOUT': '30',
                         'PX4_STARTUP_TIMEOUT': '120', 'XOVIUM_VEHICLE': 'rc_cessna'},
                    capture_output=True, text=True)
                self.assertEqual(result.returncode == 0, hz in ('250', '500', '1000'), result.stderr)

    def test_fresh_install_and_repeat_keep_plugins_link(self):
        project = apps.unreal_source(self.ctx)
        link = project / 'Unreal/Plugins'
        self.assertTrue(link.is_symlink())
        self.assertEqual(link.resolve(), self.ctx.prefix / 'simulation/unreal-engine/plugins')
        descriptor = link / 'XoviumSensors/XoviumSensors.uplugin'
        self.assertEqual({m['Name'] for m in json.loads(descriptor.read_text())['Modules']}, {'XoviumSensorCore', 'XoviumSensorRendering', 'XoviumSensorUI'})
        apps.unreal_source(self.ctx)
        self.assertTrue(link.is_symlink())
        self.assertIn('simulation/unreal-engine/plugins/XoviumSensors/XoviumSensors.uplugin', self.ctx.state['copied_assets'])

    def test_existing_installation_with_empty_plugins_link_upgrades(self):
        from xovium.layout import internal_link
        internal_link(self.ctx, 'simulation/unreal-engine/bridge/Unreal/Plugins', 'simulation/unreal-engine/plugins')
        apps.unreal_source(self.ctx)
        self.assertTrue((self.ctx.prefix / 'simulation/unreal-engine/plugins/XoviumSensors/Source/XoviumSensorCore/XoviumSensorCore.Build.cs').is_file())

    def test_current_bridge_patches_apply_on_install_and_repeat(self):
        from xovium.layout import adapt_assets
        for _ in range(2):
            project = apps.unreal_source(self.ctx)
            adapt_assets(self.ctx, 'unreal-assets', project)
            adapt_assets(self.ctx, 'unreal-output', project)
            launcher = (project / 'scripts/run_px4.sh').read_text()
            self.assertIn('validate_sim_settings', launcher)
            self.assertIn('@XOVIUM_PX4_COMMIT@', launcher)
            self.assertIn('XOVIUM_ROUTER_PX4_PORT', launcher)

    def test_stale_bridge_patch_fails_before_copying_source(self):
        project = apps.unreal_source(self.ctx)
        tracked = project / 'Unreal/Source/PX4Unreal/Private/PX4Plane.cpp'
        before = tracked.stat().st_mtime_ns
        assets = self.root / 'broken-assets'
        (assets / 'patches').mkdir(parents=True)
        (assets / 'unreal/scripts').mkdir(parents=True)
        (assets / 'unreal/scripts/run_px4.sh').write_text('current launcher')
        (assets / 'patches/unreal-assets.json').write_text(json.dumps(
            {'scripts/run_px4.sh': [['removed launcher text', 'replacement']]}))
        self.ctx.assets = assets
        with self.assertRaisesRegex(Error, 'Unsupported bundled Unreal source layout'):
            apps.unreal_source(self.ctx)
        self.assertEqual(tracked.stat().st_mtime_ns, before)

    def test_edited_plugin_blocks_before_project_replacement(self):
        project = apps.unreal_source(self.ctx)
        descriptor = project / 'Unreal/Plugins/XoviumSensors/XoviumSensors.uplugin'
        descriptor.write_text('{"my": "edit"}')
        tracked = project / 'Unreal/Source/PX4Unreal/Private/PX4Plane.cpp'
        before = tracked.stat().st_mtime_ns
        with self.assertRaisesRegex(Error, 'Locally modified'):
            apps.unreal_source(self.ctx)
        self.assertEqual(tracked.stat().st_mtime_ns, before)
        self.assertEqual(descriptor.read_text(), '{"my": "edit"}')

    def test_missing_library_requires_repair(self):
        artifact = 'simulation/unreal-engine/plugins/XoviumSensors/Binaries/Linux/libUnrealEditor-XoviumSensorCore.so'
        self.ctx.state['components']['unreal-engine'] = {'status': 'installed', 'artifacts': [artifact]}
        self.assertFalse(ready(self.ctx, 'unreal-engine'))
        path = self.ctx.prefix / artifact
        path.parent.mkdir(parents=True)
        path.write_bytes(b'library')
        self.assertTrue(ready(self.ctx, 'unreal-engine'))
        path.write_bytes(b'')
        self.assertFalse(ready(self.ctx, 'unreal-engine'))

    def test_template_manifest_is_complete_and_missing_asset_requires_repair(self):
        source = self.ctx.assets / 'unreal/Unreal/Plugins/XoviumSensors'
        required = apps.unreal_sensor_artifacts(self.ctx)
        relative = [p.relative_to(self.ctx.prefix) for p in required]
        assets = [p for p in required if p.suffix == '.uasset']
        self.assertEqual(len(assets), 54)
        for path in assets:
            self.assertGreater((source / 'Content' / path.name).stat().st_size, 0)
        self.ctx.state['components']['unreal-engine'] = {'status': 'installed', 'artifacts': list(map(str, relative))}
        for path in required:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(b'artifact')
        self.assertTrue(ready(self.ctx, 'unreal-engine'))
        material = next(p for p in assets if p.name == 'M_SensorSegmentationStencil.uasset')
        material.unlink()
        self.assertFalse(ready(self.ctx, 'unreal-engine'))
        material.write_bytes(b'artifact')
        brown = next(p for p in assets if p.name == 'M_SensorBrownDistortion.uasset')
        brown.unlink()
        self.assertFalse(ready(self.ctx, 'unreal-engine'))
        brown.write_bytes(b'artifact')
        dataset = next(p for p in assets if p.name == 'DA_ExampleEnvironment.uasset')
        dataset.unlink()
        self.assertFalse(ready(self.ctx, 'unreal-engine'))
        dataset.write_bytes(b'artifact')
        self.assertTrue(ready(self.ctx, 'unreal-engine'))
        next(p for p in assets if p.name == 'BP_AltimeterSensor.uasset').unlink()
        self.assertFalse(ready(self.ctx, 'unreal-engine'))

    def test_archive_installation_does_not_require_development_files(self):
        archive = subprocess.check_output([
            'git', 'archive', '--format=zip', '--worktree-attributes', 'HEAD',
            'backend/assets/unreal', 'backend/assets/patches', 'backend/assets/shared'], cwd=ROOT)
        source = self.root / 'source-archive'
        with zipfile.ZipFile(io.BytesIO(archive)) as zipped:
            self.assertFalse(any({'Documentation', 'TestData', 'Tests'}.intersection(Path(name).parts)
                                 for name in zipped.namelist()))
            self.assertFalse(any(Path(name).name in ('create_sensor_templates.py', 'create_sensor_materials.py')
                                 for name in zipped.namelist()))
            zipped.extractall(source)
        # Stage the shared runtime headers alongside the Unreal archive fixture.
        for header in apps.NATIVE_HEADERS:
            target = source / 'backend/assets' / header
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(ROOT / 'backend/assets' / header, target)
        self.ctx.assets = source / 'backend/assets'
        apps.unreal_source(self.ctx)
        required = apps.unreal_sensor_artifacts(self.ctx)
        plugin = self.ctx.prefix / 'simulation/unreal-engine/plugins/XoviumSensors'
        for path in required:
            if path.is_relative_to(plugin) and 'Binaries' not in path.parts:
                self.assertTrue(path.is_file(), str(path))
        self.assertEqual(len(list((plugin / 'Content').rglob('*.uasset'))), 54)
        self.assertFalse((plugin / 'TestData').exists())
        self.assertFalse((plugin / 'Documentation').exists())
        self.ctx.state['components']['unreal-engine'] = {
            'status': 'installed', 'artifacts': [str(p.relative_to(self.ctx.prefix)) for p in required]}
        for path in required:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(b'artifact')
        self.assertTrue(ready(self.ctx, 'unreal-engine'))

    def test_recording_reader_and_readme_are_required_artifacts(self):
        required = apps.unreal_sensor_artifacts(self.ctx)
        self.ctx.state['components']['unreal-engine'] = {
            'status': 'installed', 'artifacts': [str(p.relative_to(self.ctx.prefix)) for p in required]}
        for path in required:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(b'artifact')
        for suffix in ('Tools/xovrec.py', 'README.rst'):
            source = self.ctx.assets / 'unreal/Unreal/Plugins/XoviumSensors' / suffix
            self.assertGreater(source.stat().st_size, 0)
            artifact = next(p for p in required if p.as_posix().endswith(suffix))
            artifact.unlink()
            self.assertFalse(ready(self.ctx, 'unreal-engine'))
            artifact.write_bytes(b'artifact')
            self.assertTrue(ready(self.ctx, 'unreal-engine'))

    def test_optical_flow_engine_dependencies_require_repair_when_missing(self):
        required = apps.unreal_sensor_artifacts(self.ctx)
        dependencies = [p for p in required if '/Engine/Plugins/Runtime/OpenCV/' in p.as_posix()]
        self.assertEqual(len(dependencies), 4)
        self.ctx.state['components']['unreal-engine'] = {
            'status': 'installed', 'artifacts': [str(p.relative_to(self.ctx.prefix)) for p in dependencies]}
        for path in dependencies:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(b'artifact')
        for path in dependencies:
            path.unlink()
            self.assertFalse(ready(self.ctx, 'unreal-engine'))
            path.write_bytes(b'artifact')
            self.assertTrue(ready(self.ctx, 'unreal-engine'))

    def test_missing_recording_engine_dependency_requires_repair(self):
        required = apps.unreal_sensor_artifacts(self.ctx)
        cbor = next(p for p in required if p.name == 'libUnrealEditor-Cbor.so')
        self.ctx.state['components']['unreal-engine'] = {
            'status': 'installed', 'artifacts': [str(cbor.relative_to(self.ctx.prefix))]}
        self.assertFalse(ready(self.ctx, 'unreal-engine'))
        cbor.parent.mkdir(parents=True, exist_ok=True)
        cbor.write_bytes(b'artifact')
        self.assertTrue(ready(self.ctx, 'unreal-engine'))

    def test_changed_plugin_link_blocks_before_copy(self):
        project = apps.unreal_source(self.ctx)
        link = project / 'Unreal/Plugins'
        tracked = project / 'Unreal/Source/PX4Unreal/Private/PX4Plane.cpp'
        before = tracked.stat().st_mtime_ns
        link.unlink()
        link.symlink_to(self.ctx.prefix / 'my-plugins')
        with self.assertRaisesRegex(Error, 'link changed'):
            apps.unreal_source(self.ctx)
        self.assertEqual(tracked.stat().st_mtime_ns, before)

    def test_saved_model_passes_sensor_definition(self):
        self.ctx.config = {'wizard': {'shared_selection': {'model': 'r1_rover', 'world': 'baylands',
            'model_path': '', 'model_base': 'r1_rover', 'world_path': ''}}}
        _, env = launch_options(self.ctx, 'unreal-engine')
        self.assertEqual(env['XOVIUM_UE_SENSOR_MODEL'], str(self.ctx.prefix / 'simulation/unreal-engine/models/r1_rover/project.json'))

    def test_dry_refresh_does_not_create_installation(self):
        self.ctx.state['layout_version'] = 2
        self.ctx.state['components']['unreal-engine'] = {'status': 'installed'}
        self.ctx.dry = True
        apps.refresh_unreal(self.ctx)
        self.assertFalse(self.ctx.prefix.exists())

    def test_refresh_uses_shared_seed_ownership_for_adapter(self):
        self.ctx.state['layout_version'] = 2
        self.ctx.state['components']['unreal-engine'] = {'status': 'installed'}
        self.ctx.start_log = lambda: None
        relative = 'shared/transform/model_adapters.py'
        adapter = self.ctx.prefix / relative
        adapter.parent.mkdir(parents=True)
        adapter.write_bytes(b'previous managed version')
        self.ctx.state['shared_seeds'] = {relative: hashlib.sha256(adapter.read_bytes()).hexdigest()}
        with patch('xovium.core.assert_idle'), patch.object(apps, 'unreal', return_value=[adapter]):
            apps.refresh_unreal(self.ctx)
        self.assertEqual(adapter.read_bytes(), (self.ctx.assets / relative).read_bytes())
        self.assertNotIn(relative, self.ctx.state.get('copied_assets', {}))
        self.assertEqual(self.ctx.state['shared_seeds'][relative], hashlib.sha256(adapter.read_bytes()).hexdigest())


class SensorSessionSelection(unittest.TestCase):
    def test_session_override_updates_sensor_path_together_with_mesh(self):
        directory = ROOT / 'backend/assets/runtime/scripts/lib'
        sys.path.insert(0, str(directory))
        self.addCleanup(sys.path.remove, str(directory))
        spec = importlib.util.spec_from_file_location('sensor_session_test', directory / 'session-model.py')
        session = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(session)
        prefix = Path('/tmp/sensor-session-test')
        entries = {'custom': {'adapter': 'rc_cessna', 'portable': False}}
        with patch.object(session, 'inventory', return_value=entries), patch.object(session.os, 'execvpe') as execute, patch.dict(os.environ, {
            'XOVIUM_SESSION_MODEL': 'custom', 'XOVIUM_SESSION_SIMULATOR': 'unreal-engine',
            'XOVIUM_UE_SENSOR_MODEL': 'old-model/project.json'}):
            session.launch(prefix, 'unreal', 2, ['bash', 'run_sim.sh', '--headless'])
        env = execute.call_args.args[2]
        self.assertEqual(env['XOVIUM_UE_SENSOR_MODEL'], str(prefix / 'simulation/unreal-engine/models/custom/project.json'))
        self.assertEqual(env['XOVIUM_UE_MODEL'], '/Game/Models/custom/custom.custom')
        self.assertEqual(execute.call_args.args[1][-1], '--headless')


if __name__ == '__main__':
    unittest.main()
