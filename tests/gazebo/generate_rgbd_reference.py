"""Capture real pinned Gazebo RGBD/depth images, point clouds and calibration."""
import hashlib
import json
import os
from pathlib import Path
import subprocess

root=Path(__file__).resolve().parents[2]
runner=root/'.build/gazebo-reference/runner/xovium-rgbd-reference'
modes=('rgbd','rgbd_tilted','rgbd_intrinsics','rgbd_projection','rgbd_moved',
       'rgbd_rotated','rgbd_empty','rgbd_near','rgbd_far','rgbd_far_edge',
       'rgbd_depth_near','rgbd_depth_far','rgbd_depth_far_only_points',
       'rgbd_positive','rgbd_negative_clip','rgbd_noise','depth_cloud',
       'depth_cloud_positive','depth_cloud_noise','rgbd_mono_ignored')
cases=[]
for mode in modes:
    output=root/f'.build/gazebo-reference/rgbd-{mode}.json'
    run=subprocess.run([str(runner),mode,str(output)],capture_output=True,text=True,
                       timeout=120,env={**os.environ,'GZ_PARTITION':'xovium-rgbd-'+mode})
    output.with_suffix('.log').write_text(run.stdout+run.stderr)
    run.check_returncode()
    cases.append(json.loads(output.read_text()))
    print('Captured actual RGBD:',mode,flush=True)
producer=root/'tests/gazebo/rgbd_reference.cpp'
fixture={'cases':cases,'provenance':{'producer':str(producer.relative_to(root)),
 'sha256':hashlib.sha256(producer.read_bytes()).hexdigest(),
 'source_lock':'Documentation/gazebo-source-lock.json',
 'scope':'Actual gz-sensors 10.1.1 RgbdCameraSensor/DepthCameraSensor, gz-rendering 10.0.2 Ogre2, transport images/organized point clouds/CameraInfo with shared timestamps. Geometry, intrinsic/projection calibration, clips, noise and subscription behavior.'}}
path=root/'backend/assets/unreal/Unreal/Plugins/XoviumSensors/TestData/gazebo-rgbd-reference.json'
path.write_text(json.dumps(fixture,indent=2)+'\n')
print('Saved',path,flush=True)
