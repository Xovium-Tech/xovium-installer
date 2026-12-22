"""Offline Real GPS selection, repair and launch checks."""
from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'backend'))
from assets.runtime.scripts.lib import ardupilot, gazebo_model as model
from installers import gazebo, real_gps
from xovium import catalog, profiles, router_config
from xovium.core import Context, Error
from xovium.layout import LAYOUT_VERSION
import wizard
import xovium_installer as cli

VEHICLE = """<sdf><model name="aircraft"><link name="base_link">
<sensor name="navsat_sensor" type="navsat"/><sensor name="imu" type="imu"/>
</link></model></sdf>"""


class RealGPS(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        (self.root / 'kit').mkdir()
        (self.root / 'kit/backend').symlink_to(ROOT / 'backend')
        self.ctx = Context(self.root / 'kit', cli.parser().parse_args([]))
        self.ctx.state['layout_version'] = LAYOUT_VERSION
        self.ctx.assets = ROOT / 'backend/assets'

    def configure(self, *args):
        self.ctx.options = cli.parser().parse_args(args)
        return cli.configure(self.ctx, cli.selection(self.ctx.options))

    def test_optical_flow_uses_px4_build_opencv_only_if_present(self):
        prefix = self.ctx.prefix
        cache = prefix / 'px4/source/build/px4_sitl_default/CMakeCache.txt'
        cache.parent.mkdir(parents=True)
        libs = self.root / 'custom opencv/lib'
        libs.mkdir(parents=True)
        cache.write_text(f'OpenCV_DIR:PATH={libs}/cmake/opencv4\n')
        env = {'LD_LIBRARY_PATH': '/existing'}
        self.assertEqual(model.optical_flow_libraries(prefix, env), {})
        (libs / 'libopencv_video.so').touch()
        found = model.optical_flow_libraries(prefix, env)
        self.assertEqual(found, {'LD_LIBRARY_PATH': f'/existing:{libs}'})
        self.assertEqual(model.optical_flow_libraries(prefix, found), found)
        self.assertEqual(env, {'LD_LIBRARY_PATH': '/existing'})

    def test_select_independent_receivers_and_return_to_stock(self):
        self.assertNotIn('gazebo-real-gps', self.configure('--gazebo-jetty'))
        plan = self.configure('--gazebo-harmonic', '--gazebo-jetty', '--gazebo-real-gps')
        self.assertLess(plan.index('px4'), plan.index('gazebo-real-gps'))
        self.assertEqual(gazebo.plugin_backends(self.ctx), ['harmonic', 'jetty'])
        self.assertEqual(real_gps.mode(self.ctx.config), 'normal')
        self.ctx.state.update(config=self.ctx.config, components={'px4': {'status': 'installed'}})
        self.configure('--ardupilot', '--gazebo-jetty', '--gazebo-real-gps', 'denied')
        self.assertEqual(real_gps.mode(self.ctx.config), 'normal')
        self.assertEqual(real_gps.mode(self.ctx.config, ardupilot=True), 'denied')
        self.ctx.state['config'] = self.ctx.config
        self.assertNotIn('gazebo-real-gps', self.configure('--no-gazebo-real-gps'))
        self.assertEqual(real_gps.mode(self.ctx.config, ardupilot=True), 'denied')

    def test_wizard_round_trip_and_old_profiles(self):
        self.configure('--gazebo-harmonic')
        shared = dict(mode='SITL', prefix=str(self.ctx.prefix), jobs=1, qgc=False, router=False,
                      jetty=False, harmonic=True, router_ports=router_config.DEFAULTS,
                      qgc_version=catalog.QGC_VERSION)
        px = dict(self.ctx.config['wizard'], schema=7, autopilot='PX4', unreal_archive='',
                  unreal_scene='off', **shared)
        ap = dict(shared, schema=1, autopilot='ArduPilot', ardupilot_model='cessna',
                  ardupilot_version=catalog.ARDUPILOT_VERSION, catapult=True, ros=True)
        for data in (px, ap):
            with self.subTest(data['autopilot']):
                old = wizard.validate(data, self.ctx.root)
                self.assertNotIn('--gazebo-real-gps', wizard.arguments(old))
                request = wizard.validate(dict(data, gazebo_real_gps='poor'), self.ctx.root)
                args = wizard.arguments(request)
                self.assertEqual(args[args.index('--gazebo-real-gps') + 1], 'poor')
                if data is px:
                    self.assertEqual(profiles.merge_selection(request, old)['gazebo_real_gps'], 'poor')
                with self.assertRaisesRegex(Error, 'Unknown Gazebo Real GPS'):
                    wizard.validate(dict(data, gazebo_real_gps='invalid'), self.ctx.root)

    def test_require_compatible_simulator(self):
        for args in [('--ardupilot',), ('--sih-core',),
                     ('--px4', '1.17.0', '--gazebo-jetty'), ('--px4', '1.15.4', '--gazebo-harmonic')]:
            with self.subTest(args), self.assertRaises(Error):
                self.configure(*args, '--gazebo-real-gps')
        with self.assertRaises(Error):
            real_gps.validate('normal', True, 116)

    def test_update_only_uses_installed_simulators(self):
        self.configure('--gazebo-harmonic')
        self.ctx.prefix.mkdir()
        self.ctx.state['config'] = self.ctx.config
        for name in ('px4', 'gazebo-harmonic'):
            (self.ctx.prefix / name).write_text('built')
            self.ctx.state['components'][name] = dict(status='installed', artifacts=[name], backend='harmonic')
        messages = []
        self.ctx.dry = True
        self.ctx.say = messages.append
        cli.install_plan(self.ctx, self.configure('--gazebo-real-gps', 'excellent'))
        self.assertIn('Order: gazebo-real-gps', messages)
        self.assertFalse(self.ctx.state_file.exists())

    def test_direct_and_duplicate_receivers(self):
        doc = ET.fromstring(VEHICLE)
        original = ET.tostring(doc)
        model.add_real_gps(doc, 'off')
        self.assertEqual(ET.tostring(doc), original)
        model.add_real_gps(doc, 'denied')
        self.assertEqual([s.get('name') for s in doc.iter('sensor')], ['imu'])
        self.assertEqual(doc.findtext('model/plugin/quality'), 'denied')
        with self.assertRaisesRegex(ValueError, 'already contains'):
            model.add_real_gps(doc, 'normal')
        with self.assertRaisesRegex(ValueError, 'Conflicting'):
            model.add_real_gps(ET.fromstring(VEHICLE.replace('type="navsat"', 'type="camera"')), 'normal')
        with self.assertRaisesRegex(ValueError, 'base_link'):
            model.add_real_gps(ET.fromstring('<sdf><model/></sdf>'), 'normal')

    def test_px4_nested_merged_sensor_replaced_only_in_wrapper(self):
        base = self.root / 'x500_base/model.sdf'
        source = self.root / 'x500/model.sdf'
        for path in (base, source):
            path.parent.mkdir()
        base.write_text(VEHICLE)
        source.write_text('<sdf><model><include merge="true"><uri>model://x500_base</uri></include></model></sdf>')
        data = dict(gazebo_model='x500', gazebo_real_gps='poor', camera=False, lidar=False, airspeed=False)
        wrapper = ET.fromstring(profiles.model_profile(self.root, 'test', data))
        sensor = wrapper.find('model/include/{*}params/sensor')
        self.assertEqual(sensor.attrib, dict(element_id='base_link::navsat_sensor', action='remove'))
        self.assertEqual(wrapper.findtext('model/plugin/quality'), 'poor')
        self.assertEqual(base.read_text(), VEHICLE)

    def test_iris_receiver_stays_on_inner_vehicle(self):
        models = self.root / 'ardupilot/gazebo/models'
        for name, xml in [('iris_with_standoffs', VEHICLE), ('iris_with_ardupilot',
                          '<sdf><model><include><uri>model://iris_with_standoffs</uri></include></model></sdf>')]:
            folder = models / name
            folder.mkdir(parents=True)
            (folder / 'model.sdf').write_text(xml)
        session = self.root / 'session'
        session.mkdir()
        ardupilot.prepare_world(self.root, session, ET.fromstring('<sdf><world/></sdf>'),
                                'iris', None, {}, 0, real_gps='normal')
        self.assertEqual(ET.parse(session / 'controller.sdf').findtext('model/include/uri'),
                         (session / 'iris.sdf').as_uri())
        self.assertEqual(ET.parse(session / 'iris.sdf').findtext('model/plugin/quality'), 'normal')
        self.assertEqual((models / 'iris_with_standoffs/model.sdf').read_text(), VEHICLE)

    def test_native_inventory_handles_custom_gazebo_attributes_and_remote_stubs(self):
        prefix = self.ctx.prefix
        directory = model._airframe_directory(prefix)
        directory.mkdir(parents=True)
        local = prefix / 'simulation/gazebo-jetty/models'
        upstream = prefix / 'px4/source/Tools/simulation/gz/models'
        flow = VEHICLE.replace('type="imu"', 'type="custom" gz:type="optical_flow"')
        stub = '<sdf><include><uri>https://example.invalid/vehicle</uri></include></sdf>'
        for i, (name, xml) in enumerate([('x500_flow', flow), ('remote', stub), ('broken', '<sdf/>')]):
            (directory / f'{4000+i}_gz_{name}').touch()
            for root in (local, upstream):
                (root / name).mkdir(parents=True)
                (root / name / 'model.sdf').write_text(xml)
        self.assertEqual(model.native_models(prefix, 'gazebo-jetty'), {'x500_flow': '4000'})
        self.assertEqual((local / 'x500_flow/model.sdf').read_text(), flow)
