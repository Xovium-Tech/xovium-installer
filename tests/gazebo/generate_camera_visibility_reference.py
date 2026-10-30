"""Execute the pinned Ogre2 renderers; keep ignored-mask behavior observable."""
import hashlib
import json
import os
from pathlib import Path
import subprocess

root = Path(__file__).resolve().parents[2]
producer = root / 'tests/gazebo/camera_visibility_reference.cpp'
runner = root / '.build/gazebo-reference/runner/xovium-camera-visibility-reference'
cases = []
for family in ('rgb', 'depth', 'rgbd', 'thermal', 'segmentation', 'boxes', 'wide'):
    output = root / f'.build/gazebo-reference/camera-visibility-{family}.json'
    run = subprocess.run([str(runner), family, str(output)], capture_output=True,
                         text=True, timeout=60,
                         env={**os.environ, 'GZ_PARTITION': 'xovium-visibility-' + family})
    output.with_suffix('.log').write_text(run.stdout + run.stderr)
    run.check_returncode()
    cases.append(json.loads(output.read_text()))
    print('Captured actual Ogre2 visibility:', family, flush=True)
sources = ['gz-rendering/ogre2/src/' + f for f in (
    'Ogre2Camera.cc', 'Ogre2RenderTarget.cc', 'Ogre2Visual.cc',
    'Ogre2DepthCamera.cc', 'Ogre2ThermalCamera.cc',
    'Ogre2SegmentationCamera.cc', 'Ogre2BoundingBoxCamera.cc',
    'Ogre2WideAngleCamera.cc', 'Ogre2ParticleEmitter.cc')]
fixture = {'cases': cases, 'provenance': {
    'producer': str(producer.relative_to(root)),
    'producer_sha256': hashlib.sha256(producer.read_bytes()).hexdigest(),
    'reference_sha256': {p: hashlib.sha256((root / '.build/gazebo-reference' / p).read_bytes()).hexdigest() for p in sources},
    'source_lock': 'Documentation/gazebo-source-lock.json',
    'scope': 'Actual gz-rendering 10.0.2 Ogre2 camera implementations. Direct rendering API, not gz-sensors wrappers. RGBD uses the DepthCamera RGB point-cloud callback. Two occluding boxes, mask changes, then changed visual flags.'}}
target = root / 'backend/assets/unreal/Unreal/Plugins/XoviumSensors/TestData/gazebo-camera-visibility-reference.json'
target.write_text(json.dumps(fixture, indent=2) + '\n')
print('Saved', target)
