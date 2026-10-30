"""Execute pinned gz-math grids and the installed gz-sim environmental system."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
from loaded_libraries import loaded_libraries

ROOT = Path(__file__).resolve().parents[2]
CACHE = ROOT / '.build/gazebo-reference'
EXECUTABLE = CACHE / 'runner/xovium-environmental-reference'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    raw = CACHE / 'environmental-reference-raw.json'
    result = subprocess.run([str(EXECUTABLE), str(raw)], capture_output=True, text=True,
                            env={**os.environ, 'LD_DEBUG': 'files', 'GZ_PARTITION': 'xovium-environmental-reference'}, check=True)
    (CACHE / 'environmental-reference.log').write_text(result.stdout + result.stderr)
    data = json.loads(raw.read_text())
    assert data['gz_sim_version'] == '10.5.0' and data['gz_math_version'] == '9.3.0'
    assert len(data['grids']) == 14 and len(data['systems']) == 9
    assert len(data['transforms']) == 24 and len(data['coordinates']) == 480
    producer = ROOT / 'tests/gazebo/environmental_reference.cpp'
    sources = [
        'gz-sim/src/systems/environmental_sensor_system/EnvironmentalSensorSystem.cc',
        'gz-sim/src/systems/environmental_sensor_system/TransformTypes.hh',
        'gz-sim/src/Util.cc',
        'gz-sim/include/gz/sim/components/Environment.hh',
        'gz-math/include/gz/math/TimeVaryingVolumetricGrid.hh',
        'gz-math/include/gz/math/TimeVaryingVolumetricGridLookupField.hh',
        'gz-math/include/gz/math/VolumetricGridLookupField.hh',
        'gz-math/include/gz/math/detail/AxisIndex.hh',
        'gz-math/include/gz/math/detail/InterpolationPoint.hh',
        'gz-math/src/SphericalCoordinates.cc',
    ]
    libraries = loaded_libraries(result.stderr, 'libgz-sim-environmental-sensor-system.so', '10.5.0')
    assert len(libraries) == 1, libraries
    library = Path(next(iter(libraries)))
    data['provenance'] = {
        'producer': str(producer.relative_to(ROOT)), 'producer_sha256': digest(producer),
        'executable_sha256': digest(EXECUTABLE), 'library': str(library),
        'library_sha256': digest(library),
        'loaded_libraries': libraries,
        'library_resolution': 'Actual ld.so init paths include linked numeric-helper and dynamically loaded system libraries when distinct.', 'source_lock': 'Documentation/gazebo-source-lock.json',
        'source_sha256': {p: digest(CACHE / p) for p in sources},
        'scenario': 'Actual gz-math rectilinear sparse grids, time cursors and frame transforms; '
                    'actual gz-sim getGridFieldCoordinates and loaded EnvironmentalSensorSystem '
                    'with SDF definitions and real Double/Vector3d transport messages. '
                    'All positions, attitudes and vectors are raw Gazebo XYZ, without frame conversion.',
    }
    path = ROOT / 'backend/assets/unreal/Unreal/Plugins/XoviumSensors/TestData/gazebo-environmental-reference.json'
    path.write_text(json.dumps(data, indent=2) + '\n')
    queries = sum(len(g['queries']) for g in data['grids'])
    print(f'Generated {queries} grid queries, 480 coordinate cases and 9 actual system timelines: {path}')


if __name__ == '__main__':
    main()
