#!/usr/bin/env python3
"""Inspect/export Xovium typed recordings using only Python's standard library.

The file is an eight-byte magic followed by length/CRC32 framed standard CBOR.
Raw byte arrays stay bytes; homogeneous numeric arrays have a $array descriptor.
No Unreal installation or third-party Python packages are needed to read it.
"""
from __future__ import annotations
import argparse
import json
import math
from pathlib import Path
import struct
import sys
import zlib

MAGIC = b'XOVREC1\n'
FORMATS = {'i8': 'b', 'u8': 'B', 'i16': 'h', 'u16': 'H', 'i32': 'i', 'u32': 'I',
           'i64': 'q', 'u64': 'Q', 'f32': 'f', 'f64': 'd', 'f64x3': 'ddd', 'f64x4': 'dddd'}


class RecordingError(ValueError):
    pass


class Cbor:
    def __init__(self, data):
        self.data = memoryview(data)
        self.pos = 0
        self.nodes = 0

    def take(self, n):
        if n < 0 or n > len(self.data) - self.pos:
            raise RecordingError('Truncated CBOR value')
        result = self.data[self.pos:self.pos + n]
        self.pos += n
        return result

    def value(self, depth=0):
        self.nodes += 1
        if depth > 64 or self.nodes > 16_777_216:
            raise RecordingError('CBOR nesting/item limit exceeded')
        head = self.take(1)[0]
        major, info = head >> 5, head & 31
        if major == 7:
            if info in (20, 21):
                return info == 21
            if info == 22:
                return None
            if info in (25, 26, 27):
                return struct.unpack({25: '>e', 26: '>f', 27: '>d'}[info], self.take({25: 2, 26: 4, 27: 8}[info]))[0]
            raise RecordingError('Unsupported CBOR simple value')
        # UE 5.6 emits explicitly closed empty containers to work around its
        # finite-empty writer context bug. Other indefinite forms are unused.
        if info == 31 and major in (4, 5):
            if self.take(1)[0] != 0xff:
                raise RecordingError('Only empty indefinite containers are supported')
            return [] if major == 4 else {}
        if info < 24:
            n = info
        elif info in (24, 25, 26, 27):
            n = int.from_bytes(self.take(1 << (info - 24)), 'big')
        else:
            raise RecordingError('Unsupported indefinite/reserved CBOR value')
        if major == 0:
            return n
        if major == 1:
            return -1 - n
        if major == 2:
            return self.take(n)
        if major == 3:
            try:
                return self.take(n).tobytes().decode('utf-8')
            except UnicodeError as error:
                raise RecordingError('Invalid UTF-8 in CBOR text') from error
        if major in (4, 5):
            if n > 16_777_216 or n > len(self.data) - self.pos:
                raise RecordingError('CBOR container exceeds remaining data/item limit')
            if major == 4:
                return [self.value(depth + 1) for _ in range(n)]
            result = {}
            for _ in range(n):
                key = self.value(depth + 1)
                if not isinstance(key, str) or key in result:
                    raise RecordingError('CBOR map requires unique text keys')
                result[key] = self.value(depth + 1)
            if '$array' in result:
                array_layout(result)
            return result
        raise RecordingError('Unsupported CBOR major type')


def array_layout(value):
    name = value.get('$array', '')
    if not isinstance(name, str) or not name.endswith('-le') or name[:-3] not in FORMATS:
        raise RecordingError('Unknown typed array encoding')
    count, data = value.get('count'), value.get('data')
    fmt = struct.Struct('<' + FORMATS[name[:-3]])
    if type(count) is not int or count < 0 or not isinstance(data, (bytes, memoryview)) or count * fmt.size != len(data):
        raise RecordingError('Typed array size does not match its descriptor')
    return fmt, data


def unpack_array(value):
    """Lazily yield scalar values or XYZ/XYZW tuples, preserving IEEE sentinels."""
    fmt, data = array_layout(value)
    for row in fmt.iter_unpack(data):
        yield row[0] if len(row) == 1 else row


def records(path, *, max_record_mib=256):
    """Yield complete verified records. An incomplete/corrupt suffix raises."""
    if type(max_record_mib) is not int or not 1 <= max_record_mib <= 1024:
        raise RecordingError('max_record_mib must be an integer from 1 to 1024')
    with Path(path).open('rb') as stream:
        if stream.read(8) != MAGIC:
            raise RecordingError('Not a Xovium recording version 1')
        while True:
            offset = stream.tell()
            header = stream.read(8)
            if not header:
                return
            if len(header) != 8:
                raise RecordingError(f'Incomplete record header at byte {offset}')
            size, expected = struct.unpack('<II', header)
            if not size or size > max_record_mib * 1024 * 1024:
                raise RecordingError(f'Record length outside limit at byte {offset}')
            data = stream.read(size)
            if len(data) != size:
                raise RecordingError(f'Incomplete record payload at byte {offset}')
            if zlib.crc32(data) != expected:
                raise RecordingError(f'Record CRC mismatch at byte {offset}')
            parser = Cbor(data)
            value = parser.value()
            if parser.pos != size or not isinstance(value, dict):
                raise RecordingError(f'Invalid record envelope at byte {offset}')
            yield value


def inspect(path, *, recover=False, max_record_mib=256, consume=None):
    result = {'path': str(path), 'complete': False, 'records': 0, 'measurements': 0,
              'types': {}, 'routes': {}, 'error': '', 'session': None, 'footer': None}
    sequence = 0
    try:
        for record in records(path, max_record_mib=max_record_mib):
            event = record.get('event')
            if result['footer'] is not None:
                raise RecordingError('Data follows the final session record')
            if result['session'] is None:
                if event != 'session' or type(record.get('version')) is not int or record['version'] != 1:
                    raise RecordingError('Missing or unsupported session header')
                result['session'] = record
            elif event == 'session_end':
                if type(record.get('version')) is not int or record['version'] != 1 or type(record.get('complete')) is not bool:
                    raise RecordingError('Invalid completion record')
                if any(type(record.get(key)) is not int or record[key] < 0 for key in ('accepted', 'written', 'rejected', 'lost')) or not isinstance(record.get('error'), str):
                    raise RecordingError('Invalid completion counters or error')
                if record['accepted'] != record['written'] + record['lost']:
                    raise RecordingError('Completion counters do not balance')
                if record.get('written') != sequence:
                    raise RecordingError('Completion count does not match stored records')
                if record['complete'] and (record.get('accepted') != sequence or record.get('rejected') != 0 or record.get('lost') != 0 or record.get('error')):
                    raise RecordingError('Completion record contradicts loss/error counters')
                result['footer'] = record
                result['complete'] = record['complete']
                result['error'] = record.get('error', '')
            else:
                sequence += 1
                if type(record.get('sequence')) is not int or record['sequence'] != sequence or not isinstance(event, str) or event == 'session':
                    raise RecordingError('Record sequence/event is invalid')
                if not isinstance(record.get('type'), str) or not isinstance(record.get('vehicle'), str) or not isinstance(record.get('sensor_id'), str) or type(record.get('time_us')) is not int or not isinstance(record.get('data'), dict):
                    raise RecordingError('Invalid typed record metadata')
                result['records'] += 1
                if event == 'measurement':
                    result['measurements'] += 1
                    name = record['type']
                    result['types'][name] = result['types'].get(name, 0) + 1
                    route = record['vehicle'] + '/' + record['sensor_id']
                    result['routes'][route] = result['routes'].get(route, 0) + 1
            if consume:
                consume(record)
        if result['footer'] is None:
            raise RecordingError('Recording has no final completion record')
    except RecordingError as error:
        result['complete'] = False
        result['error'] = str(error)
        if not recover:
            raise
    return result


def export(path, directory, *, recover=False, max_record_mib=256):
    """Write JSONL metadata and lossless binary arrays into a NEW directory."""
    output = Path(directory)
    output.mkdir(parents=True, exist_ok=False)
    (output / 'blobs').mkdir()
    counter = 0

    def portable(value):
        nonlocal counter
        if isinstance(value, (bytes, memoryview)):
            counter += 1
            name = f'blobs/{counter:012d}.bin'
            with (output / name).open('xb') as file:
                file.write(value)
            return {'$binary': name, 'bytes': len(value)}
        if isinstance(value, float) and not math.isfinite(value):
            return {'$float': 'nan' if math.isnan(value) else '+inf' if value > 0 else '-inf'}
        if isinstance(value, dict):
            return {key: portable(item) for key, item in value.items()}
        if isinstance(value, list):
            return [portable(item) for item in value]
        return value

    with (output / 'records.jsonl').open('x', encoding='utf-8') as stream:
        result = inspect(path, recover=recover, max_record_mib=max_record_mib,
                         consume=lambda value: stream.write(json.dumps(portable(value), ensure_ascii=False, allow_nan=False) + '\n'))
    with (output / 'summary.json').open('x', encoding='utf-8') as stream:
        json.dump(portable(result), stream, ensure_ascii=False, allow_nan=False, indent=2)
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command', choices=['inspect', 'export'])
    parser.add_argument('recording', type=Path)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--recover', action='store_true', help='Read a verified prefix and report incomplete data explicitly')
    parser.add_argument('--max-record-mib', type=int, default=256)
    args = parser.parse_args(argv)
    if not 1 <= args.max_record_mib <= 1024:
        parser.error('--max-record-mib must be 1–1024')
    if args.command == 'export' and args.output is None:
        parser.error('export requires --output NEW_DIRECTORY')
    try:
        if args.command == 'inspect':
            result = inspect(args.recording, recover=args.recover, max_record_mib=args.max_record_mib)
        else:
            result = export(args.recording, args.output, recover=args.recover, max_record_mib=args.max_record_mib)
        print(json.dumps(result, ensure_ascii=False, allow_nan=False, indent=2))
        return 0 if result['complete'] else 2
    except (OSError, RecordingError) as error:
        print(str(error), file=sys.stderr)
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
