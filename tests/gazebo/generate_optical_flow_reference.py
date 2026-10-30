"""Compile/run the pinned actual PX4/AIT estimator independently of native UE code."""
import base64
import hashlib
import json
from pathlib import Path
import shlex
import subprocess

ROOT = Path(__file__).resolve().parents[2]
PLUGIN = ROOT / 'backend/assets/unreal/Unreal/Plugins/XoviumSensors'
CLASSIC = ROOT.parent / 'xovium/px4/source/Tools/simulation/gazebo-classic/sitl_gazebo-classic'
FLOW = CLASSIC / 'external/OpticalFlow'
KLT = FLOW / 'external/klt_feature_tracker'
BUILD = ROOT / '.build/gazebo-reference/optical-flow'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    commits = {CLASSIC: '70683dc759cbd3ebccfa78429b564f8b1fb5d149',
               FLOW: '28ef45c1fcb532b2bfd54c16b059c6a545143b2f',
               KLT: '9b5b567ae77f93d1ef4d36151529ba2506a46e7a'}
    for path, expected in commits.items():
        actual = subprocess.check_output(['git', '-C', str(path), 'rev-parse', 'HEAD'], text=True).strip()
        assert actual == expected, (str(path), actual)
    subprocess.run(['git', '-C', str(FLOW), 'diff', '--exit-code', 'HEAD', '--',
                    'src/flow_opencv.cpp', 'src/optical_flow.cpp', 'include/flow_opencv.hpp',
                    'include/optical_flow.hpp'], check=True)
    subprocess.run(['git', '-C', str(KLT), 'diff', '--exit-code', 'HEAD', '--',
                    'src/trackFeatures.cpp', 'include/trackFeatures.h'], check=True)
    BUILD.mkdir(parents=True, exist_ok=True)
    sources = [ROOT / 'tests/gazebo/optical_flow_reference.cpp', FLOW / 'src/flow_opencv.cpp',
               FLOW / 'src/optical_flow.cpp', KLT / 'src/trackFeatures.cpp']
    provenance_sources = sources + [FLOW / 'include/flow_opencv.hpp', FLOW / 'include/optical_flow.hpp',
                                    KLT / 'include/trackFeatures.h', KLT / 'LICENSE']
    exe = BUILD / 'reference'
    flags = shlex.split(subprocess.check_output(['pkg-config', '--cflags', '--libs', 'opencv4'], text=True))
    subprocess.run(['g++', '-std=c++17', '-O2', '-I' + str(FLOW / 'include'), '-I' + str(KLT / 'include'),
                    *map(str, sources), *flags, '-o', str(exe)], check=True)
    cases = []
    for name in ('stationary', 'blank', 'translation', 'negative', 'rotation', 'affine', 'occlusion', 'lowcontrast'):
        output, images = BUILD / (name + '.json'), BUILD / (name + '.bin')
        # Each actual upstream instance has its own process: source uses static
        # tracking and publication state, which must not leak between scenarios.
        subprocess.run([str(exe), name, str(output), str(images)], check=True)
        case = json.loads(output.read_text())
        pixels = images.read_bytes()
        assert len(pixels) == len(case['frames']) * 4096
        for n, frame in enumerate(case['frames']):
            frame['mono8_base64'] = base64.b64encode(pixels[n * 4096:(n + 1) * 4096]).decode('ascii')
        cases.append(case)
    data = {'provenance': {
        'classification': 'PX4 / Gazebo Classic extension; not a native Gazebo Jetty sensor',
        'classic_commit': commits[CLASSIC], 'optical_flow_commit': commits[FLOW], 'klt_commit': commits[KLT],
        'sources_sha256': {str(p.relative_to(ROOT) if p.is_relative_to(ROOT) else p.relative_to(CLASSIC)): digest(p) for p in provenance_sources},
        'executable_sha256': digest(exe), 'opencv_version': cases[0]['opencv'],
        'license': 'PX4 Development Team 2017 / AIT ETH Zurich 2016, BSD-3-Clause',
        'scope': 'Unmodified image tracker, per-frame mode; synthetic affine Mono8 scenes. Rendering, IMU and Gazebo transport are not exercised by this fixture.'},
        'cases': cases}
    destination = PLUGIN / 'TestData/px4-optical-flow-reference.json'
    destination.write_text(json.dumps(data, separators=(',', ':')) + '\n')
    print(json.dumps({'cases': len(cases), 'frames': sum(len(c['frames']) for c in cases), 'fixture': str(destination), 'bytes': destination.stat().st_size}))


if __name__ == '__main__':
    main()
