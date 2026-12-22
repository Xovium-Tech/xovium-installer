"""Offline FlightGear Generic Protocol checks. No simulator or network required."""
import os
from pathlib import Path
import runpy
import shlex
import sys
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

BACKEND = Path(__file__).resolve().parents[1] / 'backend'
sys.path.insert(0, str(BACKEND))
from xovium_vision.core import MAX_LINE_BYTES, VisionError
from xovium_vision.flightgear import capture_args, poses


class FlightGearVisionTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name)
        self.path = self.folder / 'flight one.csv'

    def test_recording_protocol_and_units(self):
        data, generic = capture_args(self.path)
        self.assertEqual(generic, f'--generic=file,out,30,{self.path},flightgear-vision')
        root = Path(data.removeprefix('--data='))
        self.assertTrue(root.is_absolute())
        xml = ET.parse(root / 'Protocol/flightgear-vision.xml')
        output = xml.find('generic/output')
        self.assertEqual(output.findtext('binary_mode'), 'false')
        self.assertEqual(output.findtext('line_separator'), 'newline')
        self.assertEqual(output.findtext('var_separator'), ',')
        values = {
            '/sim/time/elapsed-sec': 120.000000017,
            '/position/latitude-deg': 47.397742123456,
            '/position/longitude-deg': -122.332211123456,
            '/position/altitude-ft': 1250,
            '/orientation/roll-deg': -18.25,
            '/orientation/pitch-deg': 3.125,
            '/orientation/heading-deg': 359.999999999,
        }
        chunks = output.findall('chunk')
        self.assertEqual([c.findtext('node') for c in chunks], list(values))
        self.assertTrue(all(c.findtext('type') == 'double' for c in chunks))
        fields = [c.findtext('format') % values[c.findtext('node')] for c in chunks]
        self.path.write_text(','.join(fields) + '\n', encoding='ascii')
        self.assertEqual(list(poses(self.path)), [
            dict(capture_ns=120000000017, latitude_deg=47.397742123456,
                 longitude_deg=-122.332211123456, altitude_msl_m=381.0,
                 roll_deg=-18.25, pitch_deg=3.125, heading_deg=359.999999999)])

    def test_pause_wrap_negative_altitude_and_exact_sim_time(self):
        self.path.write_bytes(b'0,-90,180,-10,180,90,360\r\n'
                              b'0.000000000,90,-180,-10,-180,-90,0\r\n'
                              b'9223372036.854775807,0,0,0,0,0,0\n')
        rows = list(poses(str(self.path)))
        self.assertEqual([row['capture_ns'] for row in rows], [0, 0, 2**63 - 1])
        self.assertEqual(rows[0]['heading_deg'], 0)
        self.assertAlmostEqual(rows[0]['altitude_msl_m'], -3.048)

    def test_session_restart_cannot_silently_splice_runs(self):
        self.path.write_text('1.000000001,0,0,0,0,0,0\n1,0,0,0,0,0,0\n', encoding='ascii')
        stream = poses(self.path)
        self.assertEqual(next(stream)['capture_ns'], 1000000001)
        with self.assertRaisesRegex(VisionError, r'csv:2: .*backwards'):
            next(stream)

    def test_malformed_input_and_invalid_ranges(self):
        for data in (b'', b'\n', b'\xff', b'1,2,3\n', b'0,0,0,0,0,0,0,0\n',
                     b'1' * (MAX_LINE_BYTES + 1)):
            with self.subTest(length=len(data)):
                self.path.write_bytes(data)
                with self.assertRaises(VisionError):
                    list(poses(self.path))
        for idx, token in enumerate(('-1', '90.1', '-180.1', '1e500', '-181', '91', '360.1')):
            for value in (token, '', 'nan', 'inf', '-inf', 'bad'):
                with self.subTest(column=idx, value=value):
                    fields = ['0'] * 7
                    fields[idx] = value
                    self.path.write_text(','.join(fields) + '\n', encoding='ascii')
                    with self.assertRaisesRegex(VisionError, 'csv:1:'):
                        list(poses(self.path))
        for time in ('9223372036.854775808', '1.0000000001'):
            self.path.write_text(time + ',0,0,0,0,0,0\n', encoding='ascii')
            with self.assertRaises(VisionError):
                list(poses(self.path))

    def test_flightgear_args_add_preserves_bridge_and_other_flags(self):
        # Build the actual launcher's argv against a temporary aircraft, without
        # executing FlightGear. The rover has a separate data root and protocol.
        aircraft = self.folder / 'R1-set.xml'
        aircraft.write_text('<PropertyList/>', encoding='ascii')
        extra = capture_args(self.path, 20)
        env = dict(FG_HOME=str(self.folder), XOVIUM_FG_AIRCRAFT=str(aircraft),
                   FG_ARGS_EX='--disable-sound', FG_ARGS_ADD='--visibility=4200 ' + shlex.join(extra))
        with patch.dict(os.environ, env, clear=True):
            command = runpy.run_path(str(BACKEND / 'assets/flightgear/FG_rover.py'))['command']()
        self.assertEqual(command[-4:], ['--disable-sound', '--visibility=4200', *extra])
        self.assertIn(f'--data={self.folder}/rover-0', command)
        self.assertIn('--generic=socket,in,50,127.0.0.1,15500,udp,XoviumRover', command)
        self.assertFalse(self.path.exists())

    def test_capture_arg_guards(self):
        for hz in (0, -1, True, 2.5):
            with self.assertRaises(VisionError):
                capture_args(self.path, hz)
        self.path.write_bytes(b'keep')
        for path in (self.path, self.folder / 'a,b.csv', self.folder / 'missing/capture.csv'):
            with self.assertRaises(VisionError):
                capture_args(path)
        self.assertEqual(self.path.read_bytes(), b'keep')


if __name__ == '__main__':
    unittest.main()
