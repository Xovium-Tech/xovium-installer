"""Record the actual gz-common unit-box mesh used by the thermal fixture."""
from pathlib import Path
import hashlib
import json
import subprocess

root = Path(__file__).resolve().parents[2]
runner = root / '.build/gazebo-reference/runner/xovium-thermal-mesh-reference'
version = subprocess.check_output(['pkg-config', '--modversion', 'gz-common-graphics'], text=True).strip()
if version != '7.4.0':
    raise RuntimeError('Thermal geometry fixture requires gz-common-graphics 7.4.0')
fixture = json.loads(subprocess.check_output([str(runner)], text=True))
producer = root / 'tests/gazebo/thermal_mesh_reference.cpp'
fixture['provenance'] = {
    'repository': 'https://github.com/gazebosim/gz-common',
    'version': version,
    'producer': str(producer.relative_to(root)),
    'producer_sha256': hashlib.sha256(producer.read_bytes()).hexdigest(),
    'runner_sha256': hashlib.sha256(runner.read_bytes()).hexdigest(),
    'license': 'Apache-2.0; see ThirdParty/NOTICE',
    'scope': 'Actual MeshManager unit_box vertices, normals, UV0 and triangle indices; reference data only.'}
output = root / 'backend/assets/unreal/Unreal/Plugins/XoviumSensors/TestData/gazebo-thermal-box-mesh.json'
output.write_text(json.dumps(fixture, indent=2) + '\n')
print(output)
