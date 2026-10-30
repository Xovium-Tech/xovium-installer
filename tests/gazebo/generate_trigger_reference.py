"""Generate trigger evidence from the pinned Gazebo RGB camera and real transport."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
root = Path(__file__).resolve().parents[2]
output = root / '.build/gazebo-reference/trigger-reference.json'
result = subprocess.run([str(root / '.build/gazebo-reference/runner/xovium-trigger-reference'), str(output)], capture_output=True, text=True, check=True, env={**os.environ, 'GZ_PARTITION': 'xovium-trigger-reference'})
data = json.loads(output.read_text())
assert data['gz_sensors_version'] == '10.1.1'
source = root / 'tests/gazebo/trigger_reference.cpp'
data['provenance'] = {'producer': str(source.relative_to(root)), 'sha256': hashlib.sha256(source.read_bytes()).hexdigest(), 'source_lock': 'Documentation/gazebo-source-lock.json', 'scenario': 'Actual CameraSensor with SDF triggered mode, gz-transport Boolean requests and complete rendered RGB image callbacks. Both Boolean payloads, burst coalescing, forced rate bypass, inactive behavior, disable/re-enable and explicit force.'}
path = root / 'backend/assets/unreal/Unreal/Plugins/XoviumSensors/TestData/gazebo-trigger-reference.json'
path.write_text(json.dumps(data, indent=2) + '\n')
(root / '.build/gazebo-reference/trigger-reference-stderr.log').write_text(result.stdout + result.stderr)
print('Generated', len(data['cases']), 'actual Gazebo camera trigger cases:', path)
