#!/usr/bin/env python3
"""Independently verify native UE recording fixtures, including every typed field."""
from __future__ import annotations
import argparse
import importlib.util
import json
import math
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location('xovrec', ROOT / 'backend/assets/unreal/Unreal/Plugins/XoviumSensors/Tools/xovrec.py')
xovrec = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(xovrec)


def canonical(value):
    if type(value) is int:
        return {'$integer': str(value)}
    if isinstance(value, float):
        if math.isnan(value):
            return {'$float': 'nan'}
        if math.isinf(value):
            return {'$float': '+inf' if value > 0 else '-inf'}
        if value == 0 and math.copysign(1, value) < 0:
            return {'$float': '-0'}
    if isinstance(value, (bytes, memoryview)):
        return [canonical(v) for v in value]
    if isinstance(value, dict):
        if '$array' in value:
            rows = list(xovrec.unpack_array(value))
            if value['$array'] in ('f64x3-le', 'f64x4-le'):
                return [{key: canonical(v) for key, v in zip('XYZW', row)} for row in rows]
            return [canonical(v) for v in rows]
        return {key: canonical(v) for key, v in value.items()}
    if isinstance(value, list):
        return [canonical(v) for v in value]
    return value


def read_ue_json(path):
    data = Path(path).read_bytes()
    return json.loads(data.decode('utf-16' if data[:2] in (b'\xff\xfe', b'\xfe\xff') else 'utf-8-sig'))


def verify(directory):
    directory = Path(directory)
    result = {}
    def fixture(name):
        manifest = read_ue_json(directory / (name + '.json'))
        status = xovrec.inspect(manifest['path'])
        assert status['complete'], status
        result[name] = {k: status[k] for k in ('path', 'records', 'measurements', 'types')}
        return manifest, list(xovrec.records(manifest['path']))[1:-1]

    manifest, records = fixture('all-payloads')
    assert len(records) == len(manifest['expected']) == 24
    for row, expected in zip(records, manifest['expected']):
        assert row['time_us'] == 9007199254740993
        assert row['type'] == expected['type']
        assert canonical(row['data']) == expected['data'], expected['type']
        assert 'Texture' not in row['data']

    manifest, records = fixture('lifecycle')
    imu = [v for v in records if v['event'] == 'measurement' and v['type'].endswith('.ImuMeasurement')]
    assert len(imu) == 12
    assert [canonical(v['data']) for v in imu] == manifest['imu']
    assert {v['vehicle'] for v in imu} == {manifest['vehicle'], manifest['other']}
    assert [v['time_us'] for v in imu if v['vehicle'] == manifest['vehicle']] == [8000, 16000, 20000, 24000, 28000]
    assert len([v for v in records if v['event'] == 'physics']) == 16
    assert len([v for v in records if v['event'] == 'measurement']) == 13
    assert len([v for v in records if v['event'] == 'initial']) == 2
    assert len([v for v in records if v['event'] == 'configured']) == 3
    assert len([v for v in records if v['event'] == 'reset']) == 1
    assert len([v for v in records if v['event'] == 'removed']) == 2
    assert len([v for v in records if v['event'] == 'created']) == 1
    for v in records:
        if v['event'] in ('initial', 'configured', 'reset', 'removed', 'created'):
            assert v['class'].startswith('/Script/XoviumSensorCore.')
            assert v['data']['SensorId'] == v['sensor_id']

    manifest, records = fixture('filtered')
    assert len(records) == 2 and [v['event'] for v in records] == ['initial', 'measurement']
    assert all(v['vehicle'] == manifest['vehicle'] and v['sensor_id'] == 'same-model-id' for v in records)
    fixture('teardown')
    if (directory / 'throughput.json').is_file():
        manifest = read_ue_json(directory / 'throughput.json')
        stats = xovrec.inspect(manifest['path'])
        assert stats['complete'] and stats['measurements'] == 24000 and len(stats['routes']) == 24
        assert len(stats['types']) == 6 and stats['records'] == 24024
        result['throughput'] = manifest
    if (directory / 'rendered.json').is_file():
        manifest = read_ue_json(directory / 'rendered.json')
        stats = xovrec.inspect(manifest['path'])
        assert stats['complete']
        expected = {(v['vehicle'], v['sensor_id'], v['time_us'], v['type']): v for v in manifest['frames']}
        matched = set()
        for row in xovrec.records(manifest['path']):
            if row['event'] != 'measurement':
                continue
            key = (row['vehicle'], row['sensor_id'], row['time_us'], row['type'].split('.')[-1])
            if key not in expected:
                continue
            assert key not in matched
            matched.add(key)
            for field, ref in expected[key].items():
                if not isinstance(ref, dict):
                    continue
                data = row['data']
                for part in field.split('.'):
                    data = data[part]
                assert len(data) == ref['size'] and zlib.crc32(data) == ref['crc32'], (key, field)
        assert matched == set(expected) and len(matched) >= 8
        assert {v[3] for v in matched} == {"RgbdMeasurement", "LidarMeasurement"}
        assert len({v[0] for v in matched}) == 2
        result['rendered'] = {'path': manifest['path'], 'verified_frames': len(matched), 'types': stats['types'],
                              'wall_seconds': manifest['wall_seconds'], 'peak_queue_bytes': manifest['peak_queue_bytes']}
    limits = read_ue_json(directory / 'limits.json')
    result['limits'] = []
    for case in limits['cases']:
        status = xovrec.inspect(case['path'])
        assert not status['complete'] and status['error'] == case['error']
        assert status['footer']['lost'] + status['footer']['rejected'] == 1
        result['limits'].append({'mode': case['mode'], 'error': status['error']})
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    args = parser.parse_args()
    print(json.dumps(verify(args.directory), indent=2, ensure_ascii=False))
