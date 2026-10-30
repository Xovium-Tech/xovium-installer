"""Use the pinned actual SDFormat DOM to validate authored Classic flow inputs.

The runtime Classic plugin is not loaded. Its source/header provide the separately
identified output-rate and gyro defaults; unknown plugin XML stays untyped in SDF.
"""
import hashlib
import json
import os
from pathlib import Path
import subprocess
from loaded_libraries import loaded_libraries

ROOT = Path(__file__).resolve().parents[2]
PLUGIN = ROOT / 'backend/assets/unreal/Unreal/Plugins/XoviumSensors'
CACHE = ROOT / '.build/gazebo-reference'
CLASSIC = ROOT.parent / 'xovium/px4/source/Tools/simulation/gazebo-classic/sitl_gazebo-classic'


def main():
    assert subprocess.check_output(['git', '-C', str(CLASSIC), 'rev-parse', 'HEAD'], text=True).strip() == '70683dc759cbd3ebccfa78429b564f8b1fb5d149'
    sources = ['src/gazebo_opticalflow_plugin.cpp', 'include/gazebo_opticalflow_plugin.h',
               'models/px4flow/px4flow.sdf.jinja', 'package.xml']
    subprocess.run(['git', '-C', str(CLASSIC), 'diff', '--exit-code', 'HEAD', '--', *sources], check=True)
    sample = (PLUGIN / 'TestData/sdf-optical-flow-example.sdf').read_text()
    cases = [('example', sample),
             ('default_output', sample.replace('<outputRate>20</outputRate>', '')),
             ('gyro_disabled', sample.replace('<hasGyro>true</hasGyro>', '<hasGyro>false</hasGyro>')),
             ('default_gyro', sample.replace('<hasGyro>true</hasGyro>', '').replace('<gyroTopic>/px4flow/imu</gyroTopic>', '')),
             ('unlimited_zero', sample.replace('<outputRate>20</outputRate>', '<outputRate>0</outputRate>')),
             ('unlimited_negative', sample.replace('<outputRate>20</outputRate>', '<outputRate>-1</outputRate>')),
             ('nondivisor', sample.replace('<outputRate>20</outputRate>', '<outputRate>30</outputRate>')),
             ('equal_rate', sample.replace('<outputRate>20</outputRate>', '<outputRate>100</outputRate>')),
             ('camera_noise', sample.replace('<mean>0</mean>', '<mean>0.01</mean>').replace('<stddev>0.001</stddev>', '<stddev>0.02</stddev>')),
             ('rotated_mount', sample.replace('0.12 0 -0.08 0 1.5707963267948966 0', '0.2 -0.3 0.4 0.2 0.5 -0.7'))]
    directory = CACHE / 'optical-flow-sdf'; directory.mkdir(parents=True, exist_ok=True)
    exe = CACHE / 'runner/xovium-sdf-sensor-reference'
    results = []; libraries = {}
    for name, fragment in cases:
        path = directory / (name + '.sdf')
        path.write_text('<sdf version="1.12"><model name="vehicle"><link name="body">' + fragment + '</link></model></sdf>\n')
        run = subprocess.run([str(exe), str(path)], capture_output=True, text=True, check=True,
                             timeout=30, env={**os.environ, 'LD_DEBUG': 'files'})
        (directory / (name + '.log')).write_text(run.stderr)
        data = json.loads(run.stdout)
        assert data['sdformat_version'] == '16.1.0' and data['parsed'] and len(data['sensors']) == 1
        assert not data['parse_errors'] and not data['sensors'][0]['load_errors']
        libraries.update(loaded_libraries(run.stderr, 'libsdformat', '16.1.0'))
        results.append({'name': name, 'fragment': fragment, **data})
    digest = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
    payload = {'cases': results, 'provenance': {
        'classic_commit': '70683dc759cbd3ebccfa78429b564f8b1fb5d149',
        'classic_source_sha256': {name: digest(CLASSIC / name) for name in sources},
        'producer': 'tests/gazebo/sdf_sensor_reference.cpp',
        'producer_sha256': digest(ROOT / 'tests/gazebo/sdf_sensor_reference.cpp'),
        'generator_sha256': digest(Path(__file__)), 'executable_sha256': digest(exe),
        'loaded_libraries': libraries, 'sdformat_version': '16.1.0',
        'scope': 'Actual SDFormat readStringWithoutConversion and Sensor DOM. Classic plugin is a source reference, not loaded. Authored sensor fragments use factual model settings; source model meshes, prose and geometry are not copied.',
        'licenses_reviewed': 'Classic plugin: OSRF Apache-2.0; package.xml declares BSD; OpticalFlow/AIT notices and SDFormat Apache-2.0 reviewed separately.'}}
    path = PLUGIN / 'TestData/px4-optical-flow-sdf-reference.json'
    path.write_text(json.dumps(payload, indent=2) + '\n')
    print(json.dumps({'scenarios': len(results), 'path': str(path), 'loaded_libraries': libraries}))


if __name__ == '__main__':
    main()
