"""Generate pressure / airspeed fixtures by executing pinned Gazebo sensors."""
import hashlib
import json
import os
from pathlib import Path
import subprocess

root = Path(__file__).resolve().parents[2]
result = subprocess.run([str(root / '.build/gazebo-reference/runner/xovium-atmosphere-reference')],
                        capture_output=True, text=True, check=True,
                        env={**os.environ, 'GZ_PARTITION': 'xovium-atmosphere-reference'})
data = json.loads(result.stdout)
if data['gz_sensors_version'] != '10.1.1':
    raise RuntimeError('Expected pinned gz-sensors 10.1.1')
producer = root / 'tests/gazebo/atmosphere_reference.cpp'
data['provenance'] = {
    'producer': str(producer.relative_to(root)),
    'sha256': hashlib.sha256(producer.read_bytes()).hexdigest(),
    'source_lock': 'Documentation/gazebo-source-lock.json',
    'scenario': 'Actual AirPressureSensor and AirSpeedSensor transport messages, equivalent rigid-body states and FLU mounts; world-up altitude, wind in ENU.',
    'noise': '6000 actual updates per sensor; white mean 3 Pa / deviation 4 Pa. Airspeed configuration .03/.04 hPa. Dynamic bias is configured but native sensor Apply omits dt.',
    'pressure_variance': 'Native Jetty reports sqrt(stddev), not Pa squared. Nonzero-deviation case compares metadata, not a particular random pressure.',
    'sdf_reference': 'Jetty Load ignores SDF reference_altitude; explicit SetReferenceAltitude works. The fixture records both.'}
path = root / 'backend/assets/unreal/Unreal/Plugins/XoviumSensors/TestData/gazebo-atmosphere-reference.json'
path.write_text(json.dumps(data, indent=2) + '\n')
(root / '.build/gazebo-reference/atmosphere-reference-stderr.log').write_text(result.stderr)
print('Generated', len(data['pressure']), 'pressure and', len(data['airspeed']), 'airspeed cases, plus 12000 noisy messages:', path)
