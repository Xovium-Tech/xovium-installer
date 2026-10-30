"""Capture pinned DVL table behavior without reimplementing its estimator.

One Ogre2 process per scene. Caught upstream optional-access failures are evidence,
not successful sensor measurements. Output remains development evidence until UE
comparison tests consume it.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess

from loaded_libraries import loaded_libraries


def main():
    root = Path(__file__).resolve().parents[2]
    evidence = root / '.build/gazebo-reference'
    parser = argparse.ArgumentParser()
    parser.add_argument('--cases', nargs='+', type=int, default=list(range(27)))
    parser.add_argument('--output', type=Path, default=evidence / 'dvl-environment-reference.json')
    parser.add_argument('--evidence-dir', type=Path, default=evidence / 'dvl-environment-cases')
    args = parser.parse_args()
    args.evidence_dir = args.evidence_dir.resolve()
    args.output = args.output.resolve()
    args.evidence_dir.mkdir(parents=True, exist_ok=True)
    runner = evidence / 'runner/xovium-dvl-environment-reference'
    scenarios = []
    libraries = {}
    for index in args.cases:
        output = args.evidence_dir / f'dvl-environment-case-{index}.json'
        if output.exists():
            output.unlink()  # Never accept a stale result after a failed process.
        result = subprocess.run(
            [str(runner), str(output), str(index)], capture_output=True, text=True,
            timeout=60, env={**os.environ, 'GZ_PARTITION': f'xovium-dvl-environment-{index}',
                            'LD_DEBUG': 'files'})
        log = result.stdout + result.stderr
        output.with_suffix('.log').write_text(log)
        if result.returncode == -signal.SIGSEGV and index == 25:
            # A foreign Y-grid iterator is used by the source's Z lookup. Only
            # this dedicated hazardous case may yield a captured process failure.
            prefix, steps = output.read_text().split(',"steps":[', 1)
            scenario = json.loads(prefix + ',"steps":[]}')
            scenario['config_accepted'] = True  # Completed Update calls precede PostUpdate failure.
            decoder = json.JSONDecoder()
            while steps:
                try:
                    step, end = decoder.raw_decode(steps)
                except json.JSONDecodeError:
                    attempted = json.loads(steps + '}')
                    scenario['process_failure'] = {
                        'signal': 'SIGSEGV', 'attempted_boundary': attempted,
                        'completed_steps': len(scenario['steps'])}
                    break
                scenario['steps'].append(step)
                steps = steps[end:].removeprefix(',')
            if 'process_failure' not in scenario:
                raise RuntimeError('Missing exact boundary for the source crash')
            if scenario['process_failure']['attempted_boundary']['time'] != 2 or len(scenario['steps']) != 2:
                raise RuntimeError('Unexpected source crash boundary')
        else:
            result.check_returncode()
            scenario = json.loads(output.read_text())
        if scenario['gz_sensors_version'] != '10.1.1':
            raise RuntimeError('Reference release differs from source lock')
        if scenario['config_accepted'] != (index != 23):
            raise RuntimeError('Unexpected DVL initialization outcome')
        scenario['capture'] = {
            'case_index': index, 'returncode': result.returncode,
            'log': str(output.with_suffix('.log').relative_to(root)),
            'log_sha256': hashlib.sha256(output.with_suffix('.log').read_bytes()).hexdigest(),
            'raw_output': str(output.relative_to(root)),
            'raw_output_sha256': hashlib.sha256(output.read_bytes()).hexdigest()}
        for prefix, version in [('libgz-sensors', '10.1.1'), ('libgz-math', '9.3.0')]:
            found = loaded_libraries(log, prefix, version)
            for path, digest in found.items():
                if path in libraries and libraries[path] != digest:
                    raise RuntimeError(f'Library changed during reference capture: {path}')
            libraries.update(found)
        if scenario['config_accepted']:
            libraries.update(loaded_libraries(log, 'libgz-rendering', '10.0.2'))
        scenarios.append(scenario)
        failures = [step['exception'] for step in scenario['steps'] if step['exception']]
        print(f"Captured {index}: {scenario['name']}; {len(scenario['steps'])} steps; "
              f"config={scenario['config_accepted']}; exceptions={failures}", flush=True)
    files = [root / 'tests/gazebo/dvl_environment_reference.cpp',
             root / 'tests/gazebo/generate_dvl_environment_reference.py',
             evidence / 'gz-sensors/src/DopplerVelocityLog.cc',
             evidence / 'gz-sensors/include/gz/sensors/DopplerVelocityLog.hh',
             evidence / 'gz-sim/src/systems/dvl/DopplerVelocityLogSystem.cc']
    fixture = {'gz_sensors_version': '10.1.1', 'scenarios': scenarios, 'provenance': {
        'source_sha256': {str(p.relative_to(root)): hashlib.sha256(p.read_bytes()).hexdigest()
                          for p in files},
        'executable_sha256': hashlib.sha256(runner.read_bytes()).hexdigest(),
        'loaded_libraries': libraries,
        'source_lock': 'Documentation/gazebo-source-lock.json',
        'license': 'DopplerVelocityLog: Copyright 2022 Open Source Robotics Foundation, Apache-2.0.',
        'scope': 'Actual rendered DVL transport outputs, exact dataset inputs and ordered calls. '
                 'Caught bad_optional_access is a source failure, not a native target behavior. '
                 'Dataset replacements use the sensor API directly; system ECM replacement '
                 'notification behavior is a separate concern.',
        'frames': 'Inputs use Gazebo GLOBAL/ENU; outputs use sensor FLU. Field coordinates '
                  'follow the recorded dataset reference, independently of vector values.'}}
    args.output.write_text(json.dumps(fixture, indent=2) + '\n')
    print('Saved', args.output, flush=True)


if __name__ == '__main__':
    main()
