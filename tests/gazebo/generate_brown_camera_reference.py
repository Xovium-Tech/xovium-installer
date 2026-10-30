"""Actual Ogre 10.0.2 Brown distortion GPU maps, rays and rendered images."""
import hashlib
import json
import os
from pathlib import Path
import subprocess

root = Path(__file__).resolve().parents[2]
producer = root / 'tests/gazebo/brown_camera_reference.cpp'
runner = root / '.build/gazebo-reference/runner/xovium-brown-camera-reference'
cases = []
for mode in ('barrel', 'pincushion', 'tangential', 'offcenter', 'portrait', 'square'):
    output = root / f'.build/gazebo-reference/brown-camera-{mode}.json'
    run = subprocess.run([str(runner), mode, str(output)], capture_output=True, text=True,
                         timeout=60, env={**os.environ, 'GZ_PARTITION': 'xovium-brown-' + mode})
    output.with_suffix('.log').write_text(run.stdout + run.stderr)
    run.check_returncode()
    cases.append(json.loads(output.read_text()))
    print('Captured actual Ogre Brown distortion:', mode, flush=True)
source = root / '.build/gazebo-reference/gz-rendering/ogre/src/OgreDistortionPass.cc'
fixture = {'cases': cases, 'provenance': {
    'producer': str(producer.relative_to(root)),
    'producer_sha256': hashlib.sha256(producer.read_bytes()).hexdigest(),
    'reference_sha256': hashlib.sha256(source.read_bytes()).hexdigest(),
    'source_lock': 'Documentation/gazebo-source-lock.json',
    'scope': 'Actual gz-sensors 10.1.1 CameraSensor, gz-rendering 10.0.2 Ogre. GPU distortion texture readback, public forward distortion, unwarped and warped images of colored geometry. Ogre2 in this same release does not implement the Brown pass.'}}
target = root / 'backend/assets/unreal/Unreal/Plugins/XoviumSensors/TestData/gazebo-brown-camera-reference.json'
target.write_text(json.dumps(fixture, separators=(',', ':')) + '\n')
print('Saved', target)
