"""File integrity/recovery tests for the shipped standalone recording reader."""
import importlib.util
import json
import math
from pathlib import Path
import struct
import tempfile
import unittest
import zlib

ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location('xovrec', ROOT / 'backend/assets/unreal/Unreal/Plugins/XoviumSensors/Tools/xovrec.py')
xovrec = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(xovrec)


def encode(value):
    def head(major, n):
        if n < 24:
            return bytes([major * 32 + n])
        size = next(s for s in (1, 2, 4, 8) if n < 1 << (8 * s))
        return bytes([major * 32 + {1: 24, 2: 25, 4: 26, 8: 27}[size]]) + n.to_bytes(size, 'big')
    if value is None:
        return b'\xf6'
    if isinstance(value, bool):
        return b'\xf5' if value else b'\xf4'
    if isinstance(value, int):
        return head(0 if value >= 0 else 1, value if value >= 0 else -1 - value)
    if isinstance(value, float):
        return b'\xfb' + struct.pack('>d', value)
    if isinstance(value, str):
        data = value.encode('utf8')
        return head(3, len(data)) + data
    if isinstance(value, bytes):
        return head(2, len(value)) + value
    if isinstance(value, list):
        return head(4, len(value)) + b''.join(encode(v) for v in value)
    if isinstance(value, dict):
        return head(5, len(value)) + b''.join(encode(k) + encode(v) for k, v in value.items())
    raise TypeError(value)


def frame(value):
    data = encode(value)
    return struct.pack('<II', len(data), zlib.crc32(data)) + data


class RecordingReaderTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.path = Path(self.temp.name) / 'sensors.xovrec'
        self.session = {'event': 'session', 'version': 1}
        self.row = {'event': 'measurement', 'sequence': 1, 'vehicle': 'one', 'sensor_id': 'imu', 'time_us': 9007199254740993,
                    'type': '/Script/XoviumSensorCore.ImuMeasurement', 'data': {'TimeUs': 9007199254740993, 'sentinel': float('inf')}}
        self.footer = {'event': 'session_end', 'version': 1, 'complete': True, 'accepted': 1, 'written': 1, 'lost': 0, 'rejected': 0, 'error': ''}
        self.write()

    def write(self, records=None):
        self.path.write_bytes(xovrec.MAGIC + b''.join(frame(v) for v in (records or [self.session, self.row, self.footer])))

    def test_exact_large_integers_and_ieee_arrays(self):
        self.row['data']['ranges'] = {'$array': 'f64-le', 'count': 6, 'data': struct.pack('<6d', -0., float('nan'), float('inf'), -float('inf'), 1e-200, 1e200)}
        self.row['data']['u64'] = 2**64-1
        self.row['data']['i64'] = -2**63
        self.write()
        result = xovrec.inspect(self.path)
        self.assertTrue(result['complete'])
        data = list(xovrec.records(self.path))[1]['data']
        self.assertEqual(data['TimeUs'], 9007199254740993)
        self.assertEqual(data['u64'], 2**64-1)
        self.assertEqual(data['i64'], -2**63)
        values = list(xovrec.unpack_array(data['ranges']))
        self.assertEqual(math.copysign(1, values[0]), -1)
        self.assertTrue(math.isnan(values[1]))
        self.assertEqual(values[2:], [float('inf'), -float('inf'), 1e-200, 1e200])

    def test_truncation_and_crc_recover_verified_prefix(self):
        data = self.path.read_bytes()
        for cut in (1, 5, len(frame(self.footer))):
            self.path.write_bytes(data[:-cut])
            with self.assertRaises(xovrec.RecordingError):
                xovrec.inspect(self.path)
            result = xovrec.inspect(self.path, recover=True)
            self.assertFalse(result['complete'])
            self.assertEqual(result['measurements'], 1)
        corrupted = bytearray(data)
        corrupted[len(xovrec.MAGIC) + len(frame(self.session)) + 12] ^= 1
        self.path.write_bytes(corrupted)
        result = xovrec.inspect(self.path, recover=True)
        self.assertEqual(result['records'], 0)
        self.assertIn('CRC', result['error'])

    def test_invalid_structure_and_completion_counters(self):
        for records in ([self.row, self.footer], [self.session, self.row], [self.session, self.row, self.footer, self.row],
                        [self.session, {**self.row, 'sequence': 2}, self.footer],
                        [self.session, self.row, {**self.footer, 'written': 3}],
                        [self.session, self.row, {**self.footer, 'lost': 1}],
                        [self.session, {**self.row, 'sequence': True}, self.footer],
                        [self.session, self.row, {**self.footer, 'complete': False, 'lost': -1}],
                        [{**self.session, 'version': True}, self.row, self.footer]):
            self.write(records)
            with self.assertRaises(xovrec.RecordingError):
                xovrec.inspect(self.path)

    def test_empty_native_containers(self):
        self.assertEqual(xovrec.Cbor(b'\x9f\xff').value(), [])
        self.assertEqual(xovrec.Cbor(b'\xbf\xff').value(), {})

    def test_decoder_bounds_and_duplicate_keys(self):
        for data in (b'\xa2\x61a\x01\x61a\x02', b'\x9b'+b'\xff'*8, b'\x61\xff', b'\x9f\x00\xff', b'\x81'*66+b'\x00'):
            with self.assertRaises(xovrec.RecordingError):
                xovrec.Cbor(data).value()
        for packed in ({'$array': 'f32-le', 'count': 2, 'data': b'1234'}, {'$array': 'bad', 'count': 0, 'data': b''}, {'$array': 'i64-le', 'count': True, 'data': b'12345678'}):
            with self.assertRaises(xovrec.RecordingError):
                xovrec.Cbor(encode(packed)).value()
        self.path.write_bytes(xovrec.MAGIC + struct.pack('<II', 0xffffffff, 0))
        with self.assertRaises(xovrec.RecordingError):
            xovrec.inspect(self.path)

    def test_export_lossless_blobs_and_no_overwrite(self):
        payload = bytes(range(256)) * 7
        self.row['data']['Pixels'] = payload
        self.write()
        output = Path(self.temp.name) / 'export'
        self.assertTrue(xovrec.export(self.path, output)['complete'])
        rows = [json.loads(v) for v in (output/'records.jsonl').read_text().splitlines()]
        ref = rows[1]['data']['Pixels']
        self.assertEqual((output/ref['$binary']).read_bytes(), payload)
        self.assertEqual(rows[1]['data']['sentinel'], {'$float': '+inf'})
        with self.assertRaises(FileExistsError):
            xovrec.export(self.path, output)
        self.assertEqual((output/ref['$binary']).read_bytes(), payload)

    def test_failed_footer_is_explicit(self):
        self.footer.update(complete=False, rejected=1, error='queue full')
        self.write()
        result = xovrec.inspect(self.path)
        self.assertFalse(result['complete'])
        self.assertEqual(result['error'], 'queue full')


if __name__ == '__main__':
    unittest.main()
