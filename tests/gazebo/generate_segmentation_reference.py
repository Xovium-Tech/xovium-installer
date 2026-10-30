"""Capture actual pinned Gazebo semantic/panoptic masks and colored maps."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
root = Path(__file__).resolve().parents[2]
runner = root / '.build/gazebo-reference/runner/xovium-segmentation-reference'
cases = []
for mode in ('semantic', 'panoptic', 'semantic_unlabeled', 'semantic_limits',
             'semantic_near', 'semantic_far', 'semantic_transparent',
             'panoptic_multilink', 'semantic_intrinsics', 'semantic_projection',
             'semantic_background', 'panoptic_motion', 'panoptic_remove',
             'panoptic_multilink_named'):
    output = root / f'.build/gazebo-reference/segmentation-{mode}.json'
    run = subprocess.run([str(runner), mode, str(output)], capture_output=True,
                         text=True, timeout=120,
                         env={**os.environ, 'GZ_PARTITION': 'xovium-segmentation-' + mode})
    output.with_suffix('.log').write_text(run.stdout + run.stderr)
    run.check_returncode()
    cases.append(json.loads(output.read_text()))
    print('Captured actual segmentation:', mode, flush=True)
producer = root / 'tests/gazebo/segmentation_reference.cpp'
fixture = {'cases': cases, 'provenance': {
    'producer': str(producer.relative_to(root)),
    'sha256': hashlib.sha256(producer.read_bytes()).hexdigest(),
    'source_lock': 'Documentation/gazebo-source-lock.json',
    'scope': 'Actual gz-sensors 10.1.1 SegmentationCameraSensor and Ogre2 10.0.2 transport label/color/calibration messages. Semantic, panoptic, occlusion, multi-link, motion, calibration and range behavior.'}}
path = root / 'backend/assets/unreal/Unreal/Plugins/XoviumSensors/TestData/gazebo-segmentation-reference.json'
path.write_text(json.dumps(fixture, indent=2) + '\n')
print('Saved', path, flush=True)
