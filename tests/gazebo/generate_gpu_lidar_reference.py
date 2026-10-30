"""Capture pinned GPU LiDAR rendering/transport, including unsafe source resolutions."""
from pathlib import Path
import hashlib
import json
import os
import signal
import subprocess

root = Path(__file__).resolve().parents[2]
runner = root / '.build/gazebo-reference/runner/xovium-gpu-lidar-reference'
modes = ('wall', 'empty', 'box', 'occlusion', 'rotated_mount', 'moved_mount', 'inside',
         'near_occluder', 'near_small', 'near_straddle', 'near_tilt', 'far', 'far_boundary',
         'far_wall', 'panorama', 'full_sphere', 'seams', 'single', 'one_row_bounds',
         'one_column_bounds', 'zero_span', 'dense', 'resolution_half',
         'resolution_vertical_half', 'resolution_double', 'resolution_vertical_double',
         'retro_zero', 'retro_negative', 'retro_fractional', 'retro_saturated',
         'retro_occlusion', 'visibility', 'sensor_motion', 'target_motion',
         'retro_change', 'visibility_change', 'gaussian', 'noise_empty', 'clamped_noise',
         'bias', 'bias_stddev_only', 'dynamic_zero_dt', 'unsupported_quantized')
unsafe = {'resolution_double', 'resolution_vertical_double'}
cases, failures = [], []
for mode in modes:
    output = root / ('.build/gazebo-reference/gpu-lidar-' + mode + '.json')
    run = subprocess.run([str(runner), mode, str(output)], capture_output=True,
                         text=True, timeout=120,
                         env={**os.environ, 'GZ_PARTITION': 'xovium-gpu-lidar-' + mode})
    log = output.with_suffix('.log')
    log.write_text(run.stdout + run.stderr)
    if run.returncode:
        if (mode not in unsafe or run.returncode != -signal.SIGABRT
                or not any(message in run.stderr for message in
                           ('malloc():', 'corrupted', 'CHECK failed:'))):
            run.check_returncode()
        failures.append({'mode': mode, 'return_code': run.returncode,
                         'log': str(log.relative_to(root)),
                         'stderr_tail': run.stderr[-4000:],
                         'scope': 'Actual source resolution > 1 requests scan entries beyond the allocated ray buffer; isolated process, core dumps disabled.'})
        print('Captured source failure:', mode, run.returncode, flush=True)
        continue
    case = json.loads(output.read_text())
    assert case['gz_sensors_version'] == '10.1.1'
    assert len(case['frames']) == 3
    assert len(case['cube_uv']) == case['h'] * case['v']
    assert case['sampler_address_u'] == case['sampler_address_v'] == 0  # Ogre TAM_WRAP
    assert len(case['face_sizes']) == 6
    for u, v, face in case['cube_uv']:
        assert 0 <= u <= 1 and 0 <= v <= 1 and face in range(6)
        assert case['face_sizes'][int(face)] in (128, 256, 512, 1024)
    for frame in case['frames']:
        assert frame['time_us'] == frame['cloud_time_us']
        assert frame['point_step'] == 18 and frame['row_step'] == 18*frame['cloud_width']
        assert len(frame['raw']) == frame['raw_width']*frame['raw_height']*frame['raw_channels']
        assert len(frame['points_frd']) == frame['cloud_width']*frame['cloud_height']
    cases.append(case)
    print('Captured actual GPU LiDAR scene:', mode, flush=True)
producer = root / 'tests/gazebo/gpu_lidar_reference.cpp'
fixture = {'cases': cases, 'source_failures': failures, 'provenance': {
    'producer': str(producer.relative_to(root)),
    'sha256': hashlib.sha256(producer.read_bytes()).hexdigest(),
    'executable_sha256': hashlib.sha256(runner.read_bytes()).hexdigest(),
    'source_lock': 'Documentation/gazebo-source-lock.json',
    'scope': 'Actual GpuLidarSensor 10.1.1 / Ogre2 10.0.2, scan/cloud transport and pre-noise GPU frame callback. Source FLU converted to NED/FRD for poses/points. Nonfinite values encoded as strings. Unsafe resolution cases run in isolated processes.'}}
path = root / 'backend/assets/unreal/Unreal/Plugins/XoviumSensors/TestData/gazebo-gpu-lidar-reference.json'
path.write_text(json.dumps(fixture, indent=2) + '\n')
print('Saved', len(cases), 'scenes and', len(failures), 'source failures:', path, flush=True)
