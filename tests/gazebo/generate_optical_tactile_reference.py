"""Run the pinned, unmodified OpticalTactilePlugin algorithm on known clouds."""
import hashlib
import json
import os
from pathlib import Path
import subprocess

root = Path(__file__).resolve().parents[2]
runner = root / '.build/gazebo-reference/runner/xovium-optical-tactile-reference'
cases = []
for mode in ('flat', 'tilted', 'curved', 'sparse', 'outside', 'edge', 'hole',
             'rendered_flat', 'rendered_tilted', 'rendered_moved', 'rendered_rotated', 'rendered_empty'):
    run = subprocess.run([str(runner), mode], capture_output=True, text=True,
                         timeout=60, env={**os.environ, 'GZ_PARTITION': 'xovium-tactile-' + mode})
    (root / f'.build/gazebo-reference/tactile-{mode}.log').write_text(run.stdout + run.stderr)
    run.check_returncode()
    cases.append(json.loads(run.stdout[run.stdout.index('{'):]))
    print('Captured actual optical tactile publication:', mode, flush=True)
producer = root / 'tests/gazebo/optical_tactile_reference.cpp'
upstream = root / '.build/gazebo-reference/gz-sim/src/systems/optical_tactile_plugin/OpticalTactilePlugin.cc'
fixture = {'cases': cases, 'provenance': {
    'producer': str(producer.relative_to(root)), 'sha256': hashlib.sha256(producer.read_bytes()).hexdigest(),
    'upstream_sha256': hashlib.sha256(upstream.read_bytes()).hexdigest(),
    'source_lock': 'Documentation/gazebo-source-lock.json',
    'scope': 'Actual unmodified gz-sim 10.5.0 OpticalTactilePlugin::ComputeNormalForces and transport image publications, seven prescribed FLU clouds and five actual Ogre2 depth-rendered plane scenes.'}}
p = root / 'backend/assets/unreal/Unreal/Plugins/XoviumSensors/TestData/gazebo-optical-tactile-reference.json'
p.write_text(json.dumps(fixture, indent=2) + '\n')
print('Saved', p)
