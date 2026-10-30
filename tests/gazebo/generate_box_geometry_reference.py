"""Record actual pinned Gazebo bounding-box transport output and provenance."""
from pathlib import Path
import hashlib
import json
import os
import subprocess

root = Path(__file__).resolve().parents[2]
runner = root / '.build/gazebo-reference/runner/xovium-box-geometry-reference'
cases = []
for kind in ('visible_2d', 'full_2d', '3d'):
    for mode in ('instances', 'instances_rotated', 'instances_scaled', 'component_rotated', 'instances_occlusion', 'bone_shift'):
        name = kind + '-' + mode
        output = root / ('.build/gazebo-reference/box-geometry-' + name + '.json')
        run = subprocess.run([str(runner), kind, mode, str(output)], capture_output=True,
                             text=True, timeout=120,
                             env={**os.environ, 'GZ_PARTITION': 'xovium-box-geometry-' + name})
        output.with_suffix('.log').write_text(run.stdout + run.stderr)
        run.check_returncode()
        cases.append(json.loads(output.read_text()))
        print('Captured actual bounding boxes:', name, flush=True)
producer = root / 'tests/gazebo/box_geometry_reference.cpp'
fixture = {'cases': cases, 'provenance': {
    'producer': str(producer.relative_to(root)),
    'sha256': hashlib.sha256(producer.read_bytes()).hexdigest(),
    'source_lock': 'Documentation/gazebo-source-lock.json',
    'scope': 'Actual gz-sensors 10.1.1 BoundingBoxCameraSensor and Ogre2 10.0.2 transport boxes, annotated RGB and calibration. Three supported modes with compound instance transforms, component rotation, occlusion and baked bone displacement. The baked-bone case uses the same final unit-box surface as the native skeletal fixture, not Gazebo skeletal animation.'}}
path = root / 'backend/assets/unreal/Unreal/Plugins/XoviumSensors/TestData/gazebo-box-geometry-reference.json'
path.write_text(json.dumps(fixture, indent=2) + '\n')
print('Saved', path, flush=True)
