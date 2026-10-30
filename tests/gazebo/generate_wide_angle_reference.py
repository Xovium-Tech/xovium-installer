"""Capture actual pinned Ogre2 wide-angle images, lens settings and projected points."""
from pathlib import Path
import hashlib
import json
import os
import subprocess

root = Path(__file__).resolve().parents[2]
runner = root / '.build/gazebo-reference/runner/xovium-wide-angle-reference'
modes = ('stereographic', 'gnomonic', 'equidistant', 'equisolid_angle', 'orthographic',
         'custom_tan', 'custom_sin', 'custom_identity', 'scale_off', 'ignored_sdf',
         'cutoff', 'env64', 'fov220', 'fov300', 'pose', 'motion', 'lens_change', 'fov_change',
         'cutoff_change', 'empty', 'noise', 'mean', 'mono8', 'mono16', 'odd',
         'intrinsics', 'distortion', 'near', 'far', 'square')
cases = []
for mode in modes:
    output = root / ('.build/gazebo-reference/wide-' + mode + '.json')
    run = subprocess.run([str(runner), mode, str(output)], capture_output=True,
                         text=True, timeout=120,
                         env={**os.environ, 'GZ_PARTITION': 'xovium-wide-' + mode})
    output.with_suffix('.log').write_text(run.stdout + run.stderr)
    run.check_returncode()
    cases.append(json.loads(output.read_text()))
    print('Captured actual wide-angle scene:', mode, flush=True)
producer = root / 'tests/gazebo/wide_angle_reference.cpp'
fixture = {'cases': cases, 'provenance': {
    'producer': str(producer.relative_to(root)),
    'producer_sha256': hashlib.sha256(producer.read_bytes()).hexdigest(),
    'source_lock': 'Documentation/gazebo-source-lock.json',
    'scope': 'Actual gz-sensors 10.1.1 WideAngleCameraSensor + Ogre2 10.0.2. Explicit renderer overrides are recorded because source sensor ignores SDF cutoff/scale/environment settings.'}}
path = root / 'backend/assets/unreal/Unreal/Plugins/XoviumSensors/TestData/gazebo-wide-angle-reference.json'
path.write_text(json.dumps(fixture, indent=2) + '\n')
print('Saved', path, flush=True)
