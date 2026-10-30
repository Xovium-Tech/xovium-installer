"""Run the pinned, installed Gazebo logical-audio library and actual system plugin."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
from loaded_libraries import loaded_libraries

ROOT = Path(__file__).resolve().parents[2]
CACHE = ROOT / '.build/gazebo-reference'
EXECUTABLE = CACHE / 'runner/xovium-logical-audio-reference'
LIBRARY = Path('/usr/lib/x86_64-linux-gnu/libgz-sim-logicalaudiosensorplugin-system.so.10.5.0')


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    raw = CACHE / 'logical-audio-reference-raw.json'
    result = subprocess.run([str(EXECUTABLE), str(raw)], capture_output=True, text=True,
                            env={**os.environ, 'LD_DEBUG': 'files', 'GZ_PARTITION': 'xovium-logical-audio-reference'}, check=True)
    (CACHE / 'logical-audio-reference.log').write_text(result.stdout + result.stderr)
    data = json.loads(raw.read_text())
    assert data['gz_sim_version'] == '10.5.0'
    assert len(data['numeric']) == 2700 and len(data['timeline']) == 12
    source_dir = CACHE / 'gz-sim/src/systems/logical_audio_sensor_plugin'
    producer = ROOT / 'tests/gazebo/logical_audio_reference.cpp'
    data['provenance'] = {
        'producer': str(producer.relative_to(ROOT)), 'producer_sha256': digest(producer),
        'executable_sha256': digest(EXECUTABLE), 'library': str(LIBRARY),
        'library_sha256': digest(LIBRARY),
        'loaded_libraries': loaded_libraries(result.stderr, 'libgz-sim-logicalaudiosensorplugin-system.so', '10.5.0'),
        'library_resolution': 'Actual ld.so init paths include linked numeric-helper and dynamically loaded system libraries when distinct.', 'source_lock': 'Documentation/gazebo-source-lock.json',
        'source_sha256': {p.name: digest(p) for p in sorted(source_dir.glob('LogicalAudio*')) if p.is_file()},
        'scenario': 'Actual gz-sim numeric helpers plus the loaded LogicalAudioSensorPlugin with real transport play/stop services and Double detection messages. Source/target positions map FLU (x,y,z) to NED (x,-y,-z). Paused frame intentionally records the upstream duplicate timestamp behavior.',
    }
    path = ROOT / 'backend/assets/unreal/Unreal/Plugins/XoviumSensors/TestData/gazebo-logical-audio-reference.json'
    path.write_text(json.dumps(data, indent=2) + '\n')
    print(f'Generated {len(data["numeric"])} numeric cases and {len(data["timeline"])} actual system frames: {path}')


if __name__ == '__main__':
    main()
