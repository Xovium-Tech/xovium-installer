"""Run the pinned Gazebo DVL with an independent Ogre2 process per scene."""
import hashlib
import json
import os
from pathlib import Path
import subprocess

root = Path(__file__).resolve().parents[2]
runner = root / '.build/gazebo-reference/runner/xovium-dvl-reference'
scenarios = []
for index in range(20):
    output = root / f'.build/gazebo-reference/dvl-case-{index}.json'
    result = subprocess.run([str(runner), str(output), str(index)], capture_output=True,
                            text=True, timeout=60,
                            env={**os.environ, 'GZ_PARTITION': f'xovium-dvl-reference-{index}'})
    (output.with_suffix('.log')).write_text(result.stdout + result.stderr)
    result.check_returncode()
    data = json.loads(output.read_text())
    if data['gz_sensors_version'] != '10.1.1' or len(data['scenarios']) != 1:
        raise RuntimeError('Expected one pinned DVL scenario per process')
    scenarios.extend(data['scenarios'])
    print('Captured actual DVL:', scenarios[-1]['name'], flush=True)
producer = root / 'tests/gazebo/dvl_reference.cpp'
fixture = {'gz_sensors_version': '10.1.1', 'scenarios': scenarios, 'provenance': {
    'producer': str(producer.relative_to(root)), 'sha256': hashlib.sha256(producer.read_bytes()).hexdigest(),
    'source_lock': 'Documentation/gazebo-source-lock.json', 'render_engine': 'gz-rendering 10.0.2 Ogre2, headless EGL',
    'scenario': 'Actual rendered DVL transport messages: plane/patch targets, target kinematics, constant or linear space/time water field. All input vectors/world poses are Gazebo ENU; output reference frame FLU.',
    'cleanup': 'Fresh process per scene avoids an Ogre2 2.3.1 compositor assertion when recreating a scene; each process explicitly destroys sensors and unloads renderer normally.',
    'noise': 'Bottom cases with nonzero stddev compare covariance and distribution bounds, not identical RNG samples. Jetty discards water noise results; fixture verifies its actual behavior.'}}
path = root / 'backend/assets/unreal/Unreal/Plugins/XoviumSensors/TestData/gazebo-dvl-reference.json'
path.write_text(json.dumps(fixture, indent=2) + '\n')
print('Generated', len(scenarios), 'DVL cases:', path)
