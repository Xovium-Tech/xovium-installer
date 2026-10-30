"""Execute the pinned logical sensor, preserving its actual point-frustum results."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
root = Path(__file__).resolve().parents[2]
result = subprocess.run([str(root / '.build/gazebo-reference/runner/xovium-logical-camera-reference')], capture_output=True, text=True, check=True, env={**os.environ, 'GZ_PARTITION': 'xovium-logical-reference'})
data = json.loads(result.stdout)
assert data['gz_sensors_version'] == '10.1.1'
producer = root / 'tests/gazebo/logical_camera_reference.cpp'
data['provenance'] = {'producer': str(producer.relative_to(root)), 'sha256': hashlib.sha256(producer.read_bytes()).hexdigest(), 'source_lock': 'Documentation/gazebo-source-lock.json', 'scenario': 'Actual LogicalCameraSensor model-origin inclusion and relative transforms; source world/local FLU positions and quaternions mapped by (x,-y,-z) into native NED/FRD. Includes clipping, aspect/FOV, translated/rotated poses, moving/removed models, collinear and zero-near degeneracy.'}
path = root / 'backend/assets/unreal/Unreal/Plugins/XoviumSensors/TestData/gazebo-logical-camera-reference.json'
path.write_text(json.dumps(data, indent=2) + '\n')
(root / '.build/gazebo-reference/logical-reference-stderr.log').write_text(result.stderr)
print('Generated', len(data['cases']), 'actual Gazebo logical camera cases:', path)
for case in data['cases']:
    print(case['name'], len(case['models']), 'inputs', len(case['detections']), 'detections')
