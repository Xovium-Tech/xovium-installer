"""Execute the pinned IMU sensor; local Gazebo transport is required for message covariances."""
import hashlib
import json
import os
from pathlib import Path
import subprocess

root = Path(__file__).resolve().parents[2]
result = subprocess.run([str(root / '.build/gazebo-reference/runner/xovium-imu-reference')],
                        capture_output=True, text=True, check=True,
                        env={**os.environ, 'GZ_PARTITION': 'xovium-imu-reference'})
data = json.loads(result.stdout)
if data['gz_sensors_version'] != '10.1.1':
    raise RuntimeError('Expected pinned gz-sensors 10.1.1')
producer = root / 'tests/gazebo/imu_reference.cpp'
data['provenance'] = {
    'producer': str(producer.relative_to(root)),
    'sha256': hashlib.sha256(producer.read_bytes()).hexdigest(),
    'source_lock': 'Documentation/gazebo-source-lock.json',
    'scenario': 'Prescribed rigid-body state in NED; mount in FLU. Actual ImuSensor gravity/reference/noise processing and transport message covariance.',
    'reference_modes': ['NED', 'ENU', 'NWU', 'initial', 'CUSTOM (world NED)'],
    'case_order': ['stationary', 'freefall', 'constant_acceleration', 'rotated_mount', 'offset_rotation', 'angular_acceleration', 'orientation_disabled', 'covariance'],
    'covariance': 'Case 7 has nonzero white noise. Compare covariance, not random measurement samples.'}
path = root / 'backend/assets/unreal/Unreal/Plugins/XoviumSensors/TestData/gazebo-imu-reference.json'
path.write_text(json.dumps(data, indent=2) + '\n')
(root / '.build/gazebo-reference/imu-reference-stderr.log').write_text(result.stderr)
print('Generated', len(data['scenarios']), 'actual Gazebo IMU cases:', path)
