"""Execute the pinned CPU lidar, real transport, and DART/Bullet raycasts."""
from pathlib import Path
import hashlib
import json
import os
import subprocess
root = Path(__file__).resolve().parents[2]
raw = root / '.build/gazebo-reference/cpu-lidar-reference.json'
run = subprocess.run([str(root / '.build/gazebo-reference/runner/xovium-cpu-lidar-reference'), str(raw)], capture_output=True, text=True, timeout=240, env={**os.environ, 'GZ_PARTITION': 'xovium-cpu-lidar-reference'})
raw.with_suffix('.log').write_text(run.stdout + run.stderr)
run.check_returncode()
data = json.loads(raw.read_text())
assert data['gz_sensors_version'] == '10.1.1'
cases = {case['name']: case for case in data['cases']}
assert len(cases) == 21
assert sum(case['physics'] for case in data['cases']) == 10
assert all(isinstance(x, (int, float)) for x in cases['world_wall']['ranges'])
assert all(x == 'inf' for x in cases['world_miss']['ranges'])
# The lidar SDF schema uses a child <type>, unlike ordinary sensor noise.
# Assert unsupported quantization really was ignored, not defaulted to Gaussian.
assert len(set(cases['unsupported_quantized']['noise_samples'])) == 1
assert len(set(cases['gaussian']['noise_samples'])) > 9000
assert len(set(cases['bias_stddev_only']['noise_samples'])) == 1
assert len(set(cases['dynamic_zero_dt']['noise_samples'])) == 1
producer = root / 'tests/gazebo/cpu_lidar_reference.cpp'
data['provenance'] = {'producer': str(producer.relative_to(root)), 'sha256': hashlib.sha256(producer.read_bytes()).hexdigest(), 'source_lock': 'Documentation/gazebo-source-lock.json', 'scope': 'Actual CpuLidarSensor scan/cloud transport and noise; ten actual gz-sim Physics RaycastData worlds with DART Bullet collision detector. Source FLU world/local values reflected to native NED/FRD. Nonfinite numeric values encoded as strings.'}
path = root / 'backend/assets/unreal/Unreal/Plugins/XoviumSensors/TestData/gazebo-cpu-lidar-reference.json'
path.write_text(json.dumps(data, indent=2) + '\n')
print('Captured', len(data['cases']), 'actual CPU lidar cases:', path)
for case in data['cases']:
    print(case['name'], len(case['ranges']), 'rays', sum(isinstance(x, (int, float)) for x in case['ranges']), 'finite returns')
