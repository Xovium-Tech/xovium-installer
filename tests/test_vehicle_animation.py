import copy
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import zipfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'backend/assets/shared/transform'))
from model_animation import definitions, unreal_parts, usd_overrides


class VehicleAnimation(unittest.TestCase):
    def setUp(self):
        with zipfile.ZipFile(ROOT / 'backend/assets/model-library/cessna.xovmodel') as bundle:
            self.document = json.loads(bundle.read('project.json'))

    def test_gazebo_driven_joints_and_hil_allocation(self):
        joints = {a['joint']: a for a in definitions(self.document, 'rc_cessna')}
        self.assertEqual(set(joints), {'rotor_puller_joint', 'servo_0', 'servo_1', 'servo_2'})
        motor = joints['rotor_puller_joint']
        self.assertEqual(motor['control'], 3)
        self.assertEqual(motor['gain'], -100)  # CW, 1000 rad/s / 10 visual slowdown
        self.assertEqual(motor['pivot'], [.22, 0, 0])
        self.assertAlmostEqual(motor['axis'][0], 1)
        self.assertAlmostEqual(motor['axis'][2], 0)
        self.assertEqual((motor['time_up'], motor['time_down']), (.0125, .025))
        self.assertLess(joints['servo_0']['gain'], 0)
        self.assertEqual(joints['servo_0']['gain'], -joints['servo_1']['gain'])
        self.assertEqual(joints['servo_0']['pivot'], [-.07, .4, .08])
        self.assertEqual(joints['servo_1']['pivot'], [-.07, -.4, .08])
        self.assertEqual(joints['servo_2']['control'], 1)
        self.assertEqual(joints['servo_2']['pivot'], [-.5, 0, 0])
        self.assertEqual(joints['servo_2']['lower'], -.78)
        self.assertEqual(joints['servo_2']['upper'], .78)
        self.assertEqual(definitions(self.document, 'r1_rover'), [])

    def test_model_edits_and_disabled_controllers_are_respected(self):
        document = copy.deepcopy(self.document)
        motor = next(p for p in document['plugins'] if 'MulticopterMotorModel' in p['name'])
        motor['xml'] = motor['xml'].replace('<turningDirection>cw', '<turningDirection>ccw').replace(
            '<rotorVelocitySlowdownSim>10', '<rotorVelocitySlowdownSim>20')
        joint = next(j for j in document['joints'] if j['name'] == 'servo_2')
        joint['pose'] = [-.7, 0, .1, 0, 0, 0]
        joints = {a['joint']: a for a in definitions(document, 'rc_cessna')}
        self.assertEqual(joints['rotor_puller_joint']['gain'], 50)
        self.assertEqual(joints['servo_2']['pivot'], [-.7, 0, .1])
        document['plugins'] = []
        self.assertEqual(definitions(document, 'rc_cessna'), [])

    def test_usd_metadata_round_trips(self):
        expected = definitions(self.document, 'rc_cessna')
        text = usd_overrides(expected)
        actual = [json.loads(json.loads(line.split(' = ', 1)[1])) for line in text if 'custom string' in line]
        self.assertEqual(actual, expected)

    def test_isaac_installation_adaptations_still_apply(self):
        root = ROOT / 'backend/assets'
        for relative, replacements in json.loads((root / 'patches/isaac-assets.json').read_text()).items():
            text = (root / 'isaac/Isaac sim' / relative).read_text()
            for old, new in replacements:
                self.assertIn(old, text, relative)
                text = text.replace(old, new)
            if relative == 'native/src/flight_plugin.cpp':
                self.assertLess(text.index('SetReferences({SdfReference(modelFile)})'),
                                text.index('initialize_animations(body)'))

    def test_unreal_parts_keep_local_geometry_and_material_paths(self):
        with tempfile.TemporaryDirectory() as temp:
            target = Path(temp)
            (target / 'meshes').mkdir()
            (target / 'meshes/visual_0.obj').write_text(
                'mtllib visual_0.mtl\no part_0\nv 100 -200 300\nv 0 0 0\nv 0 100 0\n'
                'vn 0 -1 0\nusemtl part_0\nf 3//1 2//1 1//1\n')
            material = 'newmtl part_0\nmap_Kd textures/paint.png\n'
            (target / 'meshes/visual_0.mtl').write_text(material)
            scene = {'meshes': [dict(file='meshes/visual_0.obj', position=[5, 6, 7],
                                    quaternion_wxyz=[1, 0, 0, 0], scale=[.1, .2, .3])], 'cameras': []}
            (target / 'scene.json').write_text(json.dumps(scene))
            unreal_parts(target, {'visuals': [{'link': 'rotor'}]}, [{'link': 'rotor'}])
            text = (target / 'meshes/animated_0.obj').read_text()
            self.assertIn('v 1 2 3\n', text)
            self.assertIn('vn 0 1 0\n', text)
            self.assertIn('f 1//1 2//1 3//1\n', text)
            self.assertEqual((target / 'meshes/animated_0.mtl').read_text(), material)
            actual = json.loads((target / 'scene.json').read_text())
            for field in ('position', 'quaternion_wxyz', 'scale'):
                self.assertEqual(actual['meshes'][0][field], scene['meshes'][0][field])

    def test_native_animation_state(self):
        with tempfile.TemporaryDirectory() as temp:
            binary = Path(temp) / 'animation'
            subprocess.run(['c++', '-std=c++17', '-Wall', '-Wextra', '-Werror',
                            '-I', str(ROOT / 'backend/assets/shared/animation'),
                            str(ROOT / 'tests/vehicle_animation.cpp'), '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)


if __name__ == '__main__':
    unittest.main()
