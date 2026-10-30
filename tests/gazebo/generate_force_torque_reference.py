"""Capture actual pinned ForceTorqueSensor and gz-sim/DART measurements."""
import hashlib
import json
import os
from pathlib import Path
import subprocess

root = Path(__file__).resolve().parents[2]
runner = root / '.build/gazebo-reference/runner/xovium-force-torque-reference'

def run(label, args):
    result = subprocess.run([str(runner), *args], capture_output=True, text=True, timeout=90,
                            env={**os.environ, 'GZ_PARTITION': 'xovium-force-reference-' + label})
    (root / ('.build/gazebo-reference/force-' + label + '.log')).write_text(result.stdout + result.stderr)
    result.check_returncode()
    value = json.loads(result.stdout[result.stdout.index('{'):])
    print('Captured actual force-torque:', label, flush=True)
    return value

fixture = run('numeric', [])
fixture['physics'] = [run(f'physics-{dt}-{offset}', ['physics', str(dt), str(offset)])
                      for dt in (.004, .001) for offset in (0, 1)]
fixture['rotated_offset_system'] = run('rotated-offset', ['physics', '.004', '1', 'rotated'])
source = root / 'tests/gazebo/force_torque_reference.cpp'
fixture['provenance'] = {'producer': str(source.relative_to(root)),
    'sha256': hashlib.sha256(source.read_bytes()).hexdigest(),
    'source_lock': 'Documentation/gazebo-source-lock.json',
    'numeric': 'Actual ForceTorqueSensor transport messages; input vectors/world rotations ENU, local mounts and measurement output FLU.',
    'physics': 'gz-sim 10.5.0 with gz-physics 9.5.1 DART: 2 kg fixed-joint suspended body, gravity 9.80665 m/s^2, COM offset 0/1 m, 250/1000 Hz. Includes a rotated/translated sensor case to inspect system-level wrench transport.'}
p = root / 'backend/assets/unreal/Unreal/Plugins/XoviumSensors/TestData/gazebo-force-torque-reference.json'
p.write_text(json.dumps(fixture, indent=2) + '\n')
print('Saved', p)
