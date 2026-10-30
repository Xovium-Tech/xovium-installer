"""Regenerate fixtures by executing pinned Gazebo libraries, never Python formulas.

cmake -S tests/gazebo -B .build/gazebo-reference/runner -DCMAKE_BUILD_TYPE=Release
cmake --build .build/gazebo-reference/runner -j4
python3 tests/gazebo/generate_reference.py .build/gazebo-reference/runner/xovium-gazebo-reference
"""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys


def main():
    root = Path(__file__).resolve().parents[2]
    result = subprocess.run([str(Path(sys.argv[1]).resolve())], check=True,
                            capture_output=True, text=True,
                            env={**os.environ, 'GZ_PARTITION': 'xovium-jetty-reference'})
    data = json.loads(result.stdout)
    if data['gz_sensors_version'] != '10.1.1':
        raise RuntimeError('Reference fixture requires gz-sensors 10.1.1')
    producer = root / 'tests/gazebo/numeric_reference.cpp'
    data['provenance'] = {
        'producer': str(producer.relative_to(root)),
        'producer_sha256': hashlib.sha256(producer.read_bytes()).hexdigest(),
        'source_lock': 'Documentation/gazebo-source-lock.json',
        'scenario_columns': ['world_height_m', 'vertical_velocity_mps', 'reference_m',
                             'position_noise_mean', 'velocity_noise_mean',
                             'measured_position_m', 'measured_velocity_mps'],
        'noise_comparison': 'Different RNGs: compare distributions, not sample sequences.'}
    destination = root / 'backend/assets/unreal/Unreal/Plugins/XoviumSensors/TestData/gazebo-jetty-numeric.json'
    destination.write_text(json.dumps(data, indent=2) + '\n')
    print('Regenerated actual Gazebo readings:', destination)
    if result.stderr:
        log = root / '.build/gazebo-reference/fixture-stderr.log'
        log.parent.mkdir(parents=True, exist_ok=True)
        log.write_text(result.stderr)
        print('Gazebo diagnostics:', log)


if __name__ == '__main__':
    main()
