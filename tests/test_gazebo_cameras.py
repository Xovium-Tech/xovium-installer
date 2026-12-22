"""Camera selection through the installer, Gazebo profiles and runtime exports."""
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'backend'))
sys.path.insert(0, str(ROOT / 'backend/assets/shared/transform'))
import model_cache
from installers import gazebo
from xovium import catalog, gazebo_cameras, profiles, router_config, shared_assets, simulation_profiles
from xovium.core import Context, Error
from xovium.layout import LAYOUT_VERSION
import wizard
import xovium_installer as cli


SENSOR = """<sdf><model name="plane"><link name="body">
  <sensor type="camera" name="camera_front"><update_rate>30</update_rate></sensor>
  <sensor type="camera" name="camera_down"><plugin name="custom::GstPlaneCameraSystem">
    <udp_host>127.0.0.1</udp_host><udp_port>5701</udp_port><rate>24</rate>
  </plugin></sensor>
</link></model></sdf>"""
DOCUMENT = {'sensors': [dict(type='camera', parent='body', name=name)
                        for name in ('camera_front', 'camera_down')]}


class GazeboCameraTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name) / 'kit'
        self.root.mkdir()
        self.ctx = Context(self.root, cli.parser().parse_args([]))
        self.ctx.assets = ROOT / 'backend/assets'
        self.ctx.state['layout_version'] = LAYOUT_VERSION
        self.configure('--gazebo-jetty', '--gazebo-harmonic')

    def configure(self, *args):
        self.ctx.options = cli.parser().parse_args(args)
        return cli.configure(self.ctx, cli.selection(self.ctx.options))

    def test_wizard_round_trip_and_legacy_requests(self):
        data = simulation_profiles.defaults(self.ctx.config)
        data.update(schema=7, autopilot='PX4', mode='SITL', prefix=str(self.ctx.prefix),
                    unreal_archive='', unreal_scene='off', jobs=1, qgc_version=catalog.QGC_VERSION,
                    router_ports=dict(router_config.DEFAULTS))
        old = wizard.validate(data, self.root)
        self.assertNotIn('--gazebo-camera', wizard.arguments(old))
        for mode in ('enhanced', 'realistic', 'realistic-rain'):
            selection = wizard.validate(dict(data, schema=8, battery={}, gazebo_camera=mode), self.root)
            self.configure(*wizard.arguments(selection))
            previous = self.ctx.config['wizard']
            self.assertEqual(previous['gazebo_camera'], mode)
            self.assertEqual(profiles.merge_selection(previous, old)['gazebo_camera'], mode)
            other = dict(selection, jetty=False, harmonic=False, sih=True, gazebo_camera='enhanced')
            self.assertEqual(profiles.merge_selection(previous, other)['gazebo_camera'], mode)
        for invalid in ('unknown', 0, None, ['enhanced']):
            with self.assertRaisesRegex(Error, 'camera'):
                wizard.validate(dict(data, gazebo_camera=invalid), self.root)
        with self.assertRaisesRegex(Error, 'Gazebo'):
            wizard.validate(dict(data, jetty=False, harmonic=False, sih=True, gazebo_camera='realistic'), self.root)

    def test_repair_remembers_selection_and_invalidates_only_gazebo(self):
        self.assertEqual(gazebo.gazebo_camera(self.ctx.config), 'enhanced')
        with self.assertRaisesRegex(Error, 'gazebo-jetty'):
            self.configure('--gazebo-camera', 'realistic')
        plan = self.configure('--gazebo-jetty', '--gazebo-harmonic')
        self.ctx.state.update(config=self.ctx.config, components={'gazebo-jetty': {}})
        with patch.object(cli, 'recipe_hash', return_value='same-recipe'):
            before = cli.fingerprints(self.ctx, plan)
            self.configure('--gazebo-camera', 'realistic-rain')
            after = cli.fingerprints(self.ctx, plan)
        self.assertEqual(before['px4'], after['px4'])
        for name in ('gazebo-jetty', 'gazebo-harmonic'):
            self.assertNotEqual(before[name], after[name])
        self.ctx.state['config'] = self.ctx.config
        self.configure('--gazebo-jetty')
        self.assertEqual(gazebo.gazebo_camera(self.ctx.config), 'realistic-rain')

    def test_private_source_optional_and_checked_before_install(self):
        plan = ['gazebo-jetty']
        with patch.object(self.ctx, 'run', side_effect=Error('access denied')) as run:
            gazebo.check_camera_access(self.ctx, plan)
            run.assert_not_called()
            self.ctx.config['wizard']['gazebo_camera'] = 'realistic'
            with self.assertRaisesRegex(Error, 'private'):
                gazebo.check_camera_access(self.ctx, plan)
        with patch.object(self.ctx, 'run', return_value='bad refs/tags/v0.4.0'):
            with self.assertRaisesRegex(Error, 'pinned commit'):
                gazebo.check_camera_access(self.ctx, plan)
        self.assertFalse(self.ctx.state_file.exists())
        sibling = self.root.parent / gazebo.REALISTIC[0]
        (sibling / '.git').mkdir(parents=True)
        self.assertEqual(gazebo.camera_source(self.ctx)[0], sibling.as_uri())

    def test_build_paths_and_launchers_match_each_selection(self):
        for distro in ('harmonic', 'jetty'):
            for mode in ('enhanced', 'realistic-rain', 'realistic', 'enhanced'):
                self.ctx.config['wizard']['gazebo_camera'] = mode
                enhanced = mode == 'enhanced'
                source = gazebo.ENHANCED if enhanced else gazebo.REALISTIC
                library = 'libGstPlaneCameraSystem.so' if enhanced else 'libGstRealisticCameraSystem.so'
                with patch.object(self.ctx, 'clone') as clone, patch.object(self.ctx, 'run') as run:
                    artifact, = gazebo.camera_for(self.ctx, distro)
                    self.assertEqual(clone.call_args.args[1::2], source[1:])
                    self.assertIn('-DGZ_DISTRO=' + distro, run.call_args_list[0].args)
                self.assertEqual(artifact.name, library)
                env = gazebo.gazebo_environment(self.ctx, distro)
                paths = env['GZ_SIM_SYSTEM_PLUGIN_PATH'].split(':')
                self.assertEqual([p for p in paths if '/plugins/camera' in p], [str(artifact.parent)])

    def test_switch_preserves_portable_model_and_updates_native_camera(self):
        ctx = self.ctx
        shared_assets.ensure(ctx)
        source = ctx.managed('px4/source')
        server = source / 'src/modules/simulation/gz_bridge/server.config'
        server.parent.mkdir(parents=True)
        server.write_text('<server_config><plugins/></server_config>')
        gz = source / 'Tools/simulation/gz'
        (gz / 'worlds').mkdir(parents=True)
        (gz / 'worlds/default.sdf').write_text('<sdf><world name="default"/></sdf>')
        for key in ('rc_cessna', 'x500'):
            model = gz / 'models' / key
            model.mkdir(parents=True)
            (model / 'model.sdf').write_text(SENSOR)
        base = gazebo.resources(ctx, 'jetty')
        # A shared bundle takes over the Cessna directory after first install.
        ctx.managed('shared/models/cessna/model.xovmodel').write_bytes(b'local bundle')
        portable = base / 'models/rc_cessna'
        (portable / 'model.sdf').write_text('<sdf><model name="edited"/></sdf>')
        (portable / 'mesh.obj').write_text('converted mesh')
        before = model_cache.inventory(portable)
        for mode in ('realistic-rain', 'enhanced'):
            ctx.config['wizard']['gazebo_camera'] = mode
            gazebo.resources(ctx, 'jetty')
            self.assertEqual(model_cache.inventory(portable), before)
            sensors = ET.parse(base / 'models/x500/model.sdf').findall('.//sensor/plugin')
            self.assertEqual(len(sensors), 2)
            for plugin in sensors:
                self.assertEqual('Realistic' in plugin.get('filename'), mode == 'realistic-rain')
                self.assertEqual(plugin.findtext('rain_drops'), '64' if mode == 'realistic-rain' else None)

    def test_one_streamer_after_sensors_on_each_profile_refresh(self):
        for server in (False, True):
            parent = ET.fromstring("""<plugins>
                <plugin name="custom::GstPlaneCameraSystem"/>
                <plugin filename="libGstRealisticCameraSystem.so"/>
                <plugin name="custom::GstCameraSystem"/>
                <plugin name="gz::sim::systems::Sensors"/>
                <plugin name="custom::DynamicTerrainSystem"/>
            </plugins>""")
            for mode in ('realistic', 'realistic-rain', 'enhanced'):
                gazebo_cameras.configure_systems(parent, server_config=server, mode=mode)
                system = 'GstPlaneCameraSystem' if mode == 'enhanced' else 'GstRealisticCameraSystem'
                self.assertEqual([node.get('name') for node in parent], [
                    'gz::sim::systems::Sensors', 'custom::DynamicTerrainSystem', 'custom::' + system])
                self.assertEqual(parent[-1].get('filename'), 'lib' + system + '.so')
                self.assertEqual(parent[-1].get('entity_type'), 'world' if server else None)
        conflict = ET.fromstring('<world><plugin name="custom::GstCameraSystem"><rtmp/></plugin></world>')
        with self.assertRaisesRegex(ValueError, 'explicit settings'):
            gazebo_cameras.configure_systems(conflict, mode='realistic')

    def test_generated_terrain_world_and_server_follow_camera_changes(self):
        data = self.ctx.config['wizard']
        data['shared_selection']['world'] = 'dynamic'
        for distro in ('harmonic', 'jetty'):
            base = self.ctx.prefix / ('simulation/gazebo-' + distro)
            for name, text in {
                'models/x500/model.sdf': '<sdf/>',
                'bridge/server.config': '<server_config><plugins/></server_config>',
                'worlds/dynamic_terrain.sdf': '<sdf><world name="terrain">'
                    '<plugin name="custom::GstPlaneCameraSystem"/></world></sdf>',
            }.items():
                profiles.write_owned(self.ctx, (base / name).relative_to(self.ctx.prefix), text)
            for mode in ('realistic-rain', 'enhanced'):
                data['gazebo_camera'] = mode
                gazebo_cameras.configure_file(self.ctx, base / 'bridge/server.config')
                profiles.gazebo_profile(self.ctx, data, distro)
                for name in ('bridge/server.config', 'bridge/wizard-server.config', 'worlds/xovium_terrain.sdf'):
                    tree = ET.parse(base / name)
                    names = [p.get('name') for p in tree.findall('.//plugin')]
                    camera, = [name for name in names if 'Gst' in name]
                    self.assertEqual('Realistic' in camera, mode == 'realistic-rain')
                    self.assertLess(names.index('gz::sim::systems::Sensors'), names.index(camera))
                self.assertEqual(names.count('custom::DynamicTerrainSystem'), 1)

    def test_native_model_preserves_ports_hosts_and_authored_rates(self):
        self.ctx.config['wizard']['gazebo_camera'] = 'realistic-rain'
        path = profiles.write_owned(self.ctx, 'simulation/gazebo-jetty/models/native/model.sdf', SENSOR)
        for _ in range(2):
            gazebo_cameras.configure_model_file(self.ctx, path)
        front, down = ET.parse(path).findall('.//sensor/plugin')
        self.assertEqual(front.findtext('udp_port'), '5600')
        self.assertEqual(down.findtext('udp_port'), '5701')
        self.assertEqual(down.findtext('udp_host'), '127.0.0.1')
        self.assertEqual(down.findtext('rate'), '24')
        for plugin in (front, down):
            self.assertEqual(plugin.get('name'), 'custom::GstRealisticCameraSystem')
            self.assertEqual(plugin.findtext('rain_drops'), '64')
            self.assertEqual(plugin.findtext('rain_rate_mm_h'), '12')
        # Launcher refresh can revisit the annotated SDF without a new export.
        self.ctx.config['wizard']['gazebo_camera'] = 'realistic'
        gazebo_cameras.configure_model_file(self.ctx, path)
        for plugin in ET.parse(path).findall('.//sensor/plugin'):
            self.assertIsNone(plugin.find('rain_drops'))
            self.assertIsNone(plugin.find('rain_rate_mm_h'))

    def test_portable_model_cache_switches_wet_dry_and_enhanced(self):
        shared = self.ctx.prefix / 'shared'
        bundle = shared / 'models/cessna/model.xovmodel'
        bundle.parent.mkdir(parents=True)
        bundle.write_bytes(b'unchanged')
        def convert(shared, action, *args):
            if action == 'import':
                workspace = args[args.index('--workspace') + 1]
                workspace.mkdir()
                (workspace / 'project.json').write_text(json.dumps(DOCUMENT))
        def prepare(shared, simulator, key, adapter, exported, payload):
            (payload / key).mkdir()
            (payload / key / 'model.sdf').write_text(SENSOR)
        self.ctx.state['config'] = self.ctx.config
        sim = 'gazebo-jetty'
        with patch.object(model_cache, 'converter_signature', return_value='fixed'), \
             patch.object(model_cache, 'tool_paths', return_value=(None, None, None)), \
             patch.object(model_cache, 'command', side_effect=convert), \
             patch.object(model_cache, 'prepare', side_effect=prepare):
            for mode in ('realistic-rain', 'realistic', 'enhanced'):
                self.ctx.config['wizard']['gazebo_camera'] = mode
                self.ctx.save()
                for expected in (True, False):
                    entry, = model_cache.prepare_all(shared, sim, say=lambda _: None)
                    self.assertEqual(entry['changed'], expected)
                path = self.ctx.prefix / 'simulation' / sim / 'models/rc_cessna/model.sdf'
                for plugin in ET.parse(path).findall('.//sensor/plugin'):
                    self.assertEqual(plugin.findtext('rain_drops'), '64' if mode == 'realistic-rain' else None)
                    self.assertEqual('Realistic' in plugin.get('filename'), mode != 'enhanced')


if __name__ == '__main__':
    unittest.main()
