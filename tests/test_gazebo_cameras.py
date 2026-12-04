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
