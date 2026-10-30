"""Capture real Gazebo Jetty contact manifolds and publication behavior."""
import hashlib
import json
import os
from pathlib import Path
import subprocess

root = Path(__file__).resolve().parents[2]
runner = root / '.build/gazebo-reference/runner/xovium-contact-reference'
cases = []
for dt, mass, mode, rate in [(.004, 2, 'flat', 0), (.001, 2, 'flat', 0),
                            (.004, 5, 'flat', 0), (.004, 2, 'multiple', 0),
                            (.004, 2, 'separate', 0), (.004, 2, 'missing', 0),
                            (.004, 2, 'flat', 10)]:
    label = f'{dt}-{mass}-{mode}-{rate}'
    run = subprocess.run([str(runner), str(dt), str(mass), mode, str(rate)],
        capture_output=True, text=True, timeout=60,
        env={**os.environ, 'GZ_PARTITION': 'xovium-contact-' + label})
    (root / f'.build/gazebo-reference/contact-{label}.log').write_text(run.stdout + run.stderr)
    run.check_returncode()
    value = json.loads(run.stdout[run.stdout.index('{'):])
    if mode not in ('separate', 'missing') and value['body']['messages'] == 0:
        raise RuntimeError('Missing actual contact publications: ' + label)
    cases.append(value)
    print('Captured actual contact:', label, flush=True)
source = root / 'tests/gazebo/contact_reference.cpp'
fixture = {'cases': cases, 'provenance': {'producer': str(source.relative_to(root)),
    'sha256': hashlib.sha256(source.read_bytes()).hexdigest(),
    'source_lock': 'Documentation/gazebo-source-lock.json',
    'scope': 'Actual gz-sim 10.5.0 Contact system, gz-physics 9.5.1 DART; world ENU SI, messages from body and floor sensors.'}}
p = root / 'backend/assets/unreal/Unreal/Plugins/XoviumSensors/TestData/gazebo-contact-reference.json'
p.write_text(json.dumps(fixture, indent=2) + '\n')
print('Saved', p)
