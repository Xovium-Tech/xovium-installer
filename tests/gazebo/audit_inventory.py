"""Verify the coverage inventory against the pinned downloaded source tree."""
import hashlib
import json
from pathlib import Path
import re
import sys


def main():
    root = Path(__file__).resolve().parents[2]
    reference = Path(sys.argv[1]) if len(sys.argv) > 1 else root / '.build/gazebo-reference'
    document = root / 'backend/assets/unreal/Unreal/Plugins/XoviumSensors/Documentation/gazebo-sensor-inventory.json'
    inventory = json.loads(document.read_text())
    concrete = set()
    for header in (reference / 'gz-sensors/include/gz/sensors').glob('*.hh'):
        for name, base in re.findall(r'class\s+GZ_SENSORS_[A-Z_]+\s+(\w+)\s*:\s*public\s+([\w:]+)', header.read_text()):
            if base.split('::')[-1] in {'Sensor', 'RenderingSensor', 'CameraSensor', 'DepthCameraSensor', 'Lidar'} and name not in {'RenderingSensor', 'Lidar'}:
                concrete.add(name)
    listed = {item['implementation'] for item in inventory if item['category'] == 'native-modern'}
    if not concrete or concrete != listed:
        raise RuntimeError(f'Native inventory mismatch: missing={concrete-listed}, extra={listed-concrete}')
    for item in inventory:
        if item.get('source_sha256') and item['repository'] in {'gz-sensors', 'gz-sim', 'gazebo-classic', 'Xovium-Tech/gz-real-gps-plugin'}:
            directory = 'real-gps' if item['repository'] == 'Xovium-Tech/gz-real-gps-plugin' else item['repository']
            source = reference / directory / item['source']
            if hashlib.sha256(source.read_bytes()).hexdigest() != item['source_sha256']:
                raise RuntimeError('Source drift: ' + item['sensor'])
    print(f'All {len(concrete)} concrete Gazebo sensor classes inventoried; pinned source hashes verified.')


if __name__ == '__main__':
    main()
