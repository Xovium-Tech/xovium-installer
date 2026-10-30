"""Capture actual pinned Gazebo TouchPlugin transport events, never copied expected logic."""
import hashlib
import json
import os
import re
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[2]
CACHE = ROOT / '.build/gazebo-reference'
PLUGIN = ROOT / 'backend/assets/unreal/Unreal/Plugins/XoviumSensors'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    exe = CACHE / 'runner/xovium-touch-reference'
    raw = CACHE / 'touch-reference-raw.json'
    with (CACHE / 'touch-reference.log').open('w') as log:
        subprocess.run([str(exe), str(raw)], stdout=log, stderr=subprocess.STDOUT, check=True, timeout=90, env={**os.environ, "LD_DEBUG": "files"})
    data = json.loads(raw.read_text())
    assert data['actual_plugin'] == 'gz-sim-touchplugin-system 10.5.0'
    assert len(data['cases']) == 19
    sources = ['gz-sim/src/systems/touch_plugin/TouchPlugin.cc',
               'gz-sim/src/systems/touch_plugin/TouchPlugin.hh',
               'gz-sim/test/integration/touch_plugin.cc']
    loaded = {Path(name).resolve() for name in re.findall(r'file=([^\s]+touchplugin-system\.so(?:\.[0-9]+)*) \[0\];  dynamically loaded', (CACHE / 'touch-reference.log').read_text())}
    assert len(loaded) == 1, loaded
    library = loaded.pop()
    assert library.name == 'libgz-sim-touchplugin-system.so.10.5.0' and library.is_file()
    data.update(gz_sim_version='10.5.0', provenance={
        'producer': 'tests/gazebo/touch_reference.cpp',
        'producer_sha256': digest(ROOT / 'tests/gazebo/touch_reference.cpp'),
        'executable_sha256': digest(exe),
        'source_sha256': {name: digest(CACHE / name) for name in sources},
        'library': str(library), 'library_sha256': digest(library),
        'library_resolution': 'Actual ld.so LD_DEBUG=files dynamically loaded path, canonicalized; not inferred from a duplicate installed library name.',
        'source_lock_sha256': digest(PLUGIN / 'Documentation/gazebo-source-lock.json'),
        'license': 'Apache-2.0; TouchPlugin Copyright 2019 Open Source Robotics Foundation',
        'scope': 'Actual dynamically loaded system, ECM contacts and Boolean transport events. Native rejects negative durations; no Gazebo expected-value algorithm is duplicated.'})
    (PLUGIN / 'TestData/gazebo-touch-reference.json').write_text(json.dumps(data, indent=2) + '\n')
    print(json.dumps({'cases': len(data['cases']), 'steps': sum(len(c['steps']) for c in data['cases']),
                      'events': sum(len(s['events']) for c in data['cases'] for s in c['steps'])}))


if __name__ == '__main__':
    main()
