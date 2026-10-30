"""Execute the unmodified pinned receiver and Gazebo Math adapter to save fixtures.

cmake -S tests/gazebo -B .build/gazebo-reference/runner -DCMAKE_BUILD_TYPE=Release \
  -DXOVIUM_REAL_GPS_REFERENCE="$PWD/.build/gazebo-reference/real-gps"
cmake --build .build/gazebo-reference/runner -j4
python3 tests/gazebo/generate_real_gps_reference.py
"""
import hashlib
import json
from pathlib import Path
import subprocess


def main():
    root = Path(__file__).resolve().parents[2]
    plugin = root / 'backend/assets/unreal/Unreal/Plugins/XoviumSensors'
    lock = json.loads((plugin / 'ThirdParty/RealGps/upstream.json').read_text())
    for name, expected in lock['original_sha256'].items():
        source = root / '.build/gazebo-reference/real-gps' / name
        if hashlib.sha256(source.read_bytes()).hexdigest() != expected:
            raise RuntimeError('Reference source must be unmodified: ' + name)
    result = subprocess.run([
        str(root / '.build/gazebo-reference/runner/xovium-real-gps-reference'),
        str(plugin / 'TestData/real-gps-synthetic.yuma')], check=True,
        capture_output=True, text=True)
    data = json.loads(result.stdout)
    producer = root / 'tests/gazebo/real_gps_reference.cpp'
    data['provenance'] = {
        'producer': str(producer.relative_to(root)),
        'sha256': hashlib.sha256(producer.read_bytes()).hexdigest(),
        'reference_sources': 'Unmodified pinned Receiver/Almanac/Geometry plus Gazebo Math 9.3.0 Coordinates adapter',
        'statistics': '12000 independent seeds; ENU position errors metres, ENU velocity errors m/s; compare distributions across standard libraries.'}
    (plugin / 'TestData/real-gps-reference.json').write_text(json.dumps(data, indent=2) + '\n')
    print('Reference:', len(data['geographic']), 'geographic scenarios,',
          len(data['receiver']), 'receiver scenarios;', data['statistics_count'], 'seeds')


if __name__ == '__main__':
    main()
