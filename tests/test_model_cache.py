"""Model ownership across installer repair and runtime conversion."""
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'backend'))
sys.path.insert(0, str(ROOT / 'backend/assets/shared/transform'))
import model_cache as cache
from installers import gazebo
from xovium import model_tool
from xovium.core import Context


class ModelCacheOwnership(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.models = self.root / 'models'
        self.payload = self.root / 'payload'
        self.backup = self.root / 'backup'
        for folder in (self.models, self.payload):
            (folder / 'rc_cessna').mkdir(parents=True)
        self.output = self.models / 'rc_cessna/model.sdf'
        (self.payload / 'rc_cessna/model.sdf').write_text('new conversion')

    def test_each_recorded_producer_is_an_acceptable_baseline(self):
        name = 'rc_cessna/model.sdf'
        hashes = {}
        for text in ('installer copy', 'legacy export', 'runtime export'):
            self.output.write_text(text)
            hashes[text] = cache.digest(self.output)
        for text in hashes:
            with self.subTest(producer=text):
                self.output.write_text(text)
                # Both installer manifests deliberately disagree with the cache.
                installed = [{name: hashes['installer copy']}, {name: hashes['legacy export']}]
                record = {'files': {name: hashes['runtime export']}}
                committed = []
                cache.publish(self.payload, self.models, record, installed, self.backup, committed.append)
                self.assertEqual(self.output.read_text(), 'new conversion')
                self.assertEqual(committed, [cache.inventory(self.models)])
                # Reset staging for the next producer case.
                self.payload.joinpath('rc_cessna').mkdir()
                self.output.replace(self.payload / name)
                self.backup.joinpath(name).unlink()
                self.backup.joinpath('rc_cessna').rmdir()
                self.backup.rmdir()

    def test_unknown_edits_and_extra_files_remain_protected(self):
        self.output.write_text('installer copy')
        installed = [{'rc_cessna/model.sdf': cache.digest(self.output)}]
        for extra in (False, True):
            with self.subTest(extra=extra):
                self.output.write_text('installer copy' if extra else 'my hand-edited model')
                if extra: (self.models / 'rc_cessna/custom.txt').write_text('my notes')
                before = cache.inventory(self.models)
                with self.assertRaisesRegex(ValueError, 'locally edited'):
                    cache.publish(self.payload, self.models, {}, installed, self.backup, lambda files: self.fail('committed'))
                self.assertEqual(cache.inventory(self.models), before)
                self.assertFalse(self.backup.exists())

    def test_failed_cache_commit_restores_previous_model(self):
        self.output.write_text('runtime export')
        record = {'files': cache.inventory(self.models)}
        with self.assertRaisesRegex(OSError, 'disk full'):
            cache.publish(self.payload, self.models, record, [], self.backup,
                          lambda files: (_ for _ in ()).throw(OSError('disk full')))
        self.assertEqual(self.output.read_text(), 'runtime export')

    def test_symlink_still_rejected_even_when_its_content_is_owned(self):
        outside = self.root / 'outside'
        outside.write_text('installer copy')
        self.output.symlink_to(outside)
        with self.assertRaisesRegex(ValueError, 'symlink'):
            cache.publish(self.payload, self.models, {}, [{'rc_cessna/model.sdf': cache.digest(outside)}],
                          self.backup, lambda files: self.fail('committed'))
        self.assertTrue(self.output.is_symlink())

    def test_gazebo_repair_preserves_portable_models_and_updates_native_models(self):
        ctx = Context(self.root / 'installer', SimpleNamespace(
            prefix=str(self.root / 'installed'), dry_run=False, action='install', jobs=1))
        ctx.assets = ROOT / 'backend/assets'
        ctx.config = dict(backend='jetty', px4_version='1.16.0')
        ctx.save = lambda: None
        source = ctx.managed('px4/source')
        server = source / 'src/modules/simulation/gz_bridge/server.config'
        server.parent.mkdir(parents=True)
        server.write_text('<server_config><plugins/></server_config>')
        world = source / 'Tools/simulation/gz/worlds/default.sdf'
        world.parent.mkdir(parents=True)
        world.write_text('<sdf version="1.9"><world name="default"/></sdf>')
        for key in ('rc_cessna', 'r1_rover', 'x500'):
            file = source / 'Tools/simulation/gz/models' / key / 'model.sdf'
            file.parent.mkdir(parents=True)
            file.write_text(f'<sdf version="1.9"><model name="{key}"><link name="base_link"/></model></sdf>')
        with patch.object(model_tool, 'runtime_module', return_value=cache):
            base = gazebo.resources(ctx, 'jetty')
            self.assertTrue((base / 'models/rc_cessna/model.sdf').is_file())
            # Runtime exports share names with upstream PX4 assets.
            records = ctx.managed('shared/transform/cache/model-exports/gazebo-jetty')
            records.mkdir(parents=True)
            snapshots = {}
            for key, folder in (('rc_cessna', 'cessna'), ('r1_rover', 'rover')):
                bundle = ctx.managed(f'shared/models/{folder}/model.xovmodel')
                bundle.parent.mkdir(parents=True)
                bundle.write_bytes(b'portable bundle marker')
                model = base / 'models' / key
                (model / 'model.sdf').write_text(f'<sdf version="1.9"><model name="{key}"><link name="edited_body"/></model></sdf>')
                (model / 'mesh.obj').write_text('my converted mesh')
                snapshots[key] = cache.inventory(model)
                (records / (key + '.json')).write_text(json.dumps(dict(simulator='gazebo-jetty',
                    files={key + '/' + name: value for name, value in snapshots[key].items()})))
            native = source / 'Tools/simulation/gz/models/x500/model.sdf'
            native.write_text('<sdf version="1.9"><model name="x500"><link name="updated"/></model></sdf>')
            gazebo.resources(ctx, 'jetty')
            for key, before in snapshots.items():
                self.assertEqual(cache.inventory(base / 'models' / key), before)
            self.assertEqual((base / 'models/x500/model.sdf').read_bytes(), native.read_bytes())


if __name__ == '__main__': unittest.main()
