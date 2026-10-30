"""Capture actual pinned RGB/depth camera images and calibration from Ogre2."""
import hashlib
import json
import os
from pathlib import Path
import subprocess

root = Path(__file__).resolve().parents[2]
runner = root / '.build/gazebo-reference/runner/xovium-camera-reference'
cases = []
for mode in ('rgb', 'mono8', 'mono16', 'BAYER_RGGB8', 'BAYER_BGGR8',
             'BAYER_GBRG8', 'BAYER_GRBG8', 'rgb_intrinsics', 'rgb_projection',
             'rgb_intrinsics_projection', 'rgb_distortion', 'rgb_positive',
             'rgb_negative', 'rgb_noise', 'depth', 'depth_near', 'depth_near_edge', 'depth_far', 'depth_far_edge', 'depth_positive_far_edge', 'depth_negative_clip',
             'depth_empty', 'depth_intrinsics', 'depth_projection',
             'depth_distortion', 'depth_positive', 'depth_noise'):
    output = root / f'.build/gazebo-reference/camera-{mode}.json'
    run = subprocess.run([str(runner), mode, str(output)], capture_output=True,
                         text=True, timeout=60,
                         env={**os.environ, 'GZ_PARTITION': 'xovium-camera-' + mode})
    output.with_suffix('.log').write_text(run.stdout + run.stderr)
    run.check_returncode()
    cases.append(json.loads(output.read_text()))
    print('Captured actual camera:', mode, flush=True)
producer = root / 'tests/gazebo/camera_reference.cpp'
fixture = {'cases': cases, 'provenance': {
    'producer': str(producer.relative_to(root)), 'sha256': hashlib.sha256(producer.read_bytes()).hexdigest(),
    'source_lock': 'Documentation/gazebo-source-lock.json',
    'scope': 'Actual gz-sensors 10.1.1 CameraSensor/DepthCameraSensor images and transport CameraInfo, gz-rendering 10.0.2 Ogre2. Uniform RGB background and actual plane geometry; includes shader noise, pixel formats, clipping and calibration.'}}
p = root / 'backend/assets/unreal/Unreal/Plugins/XoviumSensors/TestData/gazebo-camera-reference.json'
p.write_text(json.dumps(fixture, indent=2) + '\n')
print('Saved', p)
