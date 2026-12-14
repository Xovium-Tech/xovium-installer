"""Xovium's managed QGC layout and the external battery SITL upgrade."""
from pathlib import Path
import runpy
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'backend'))
import xovium_installer as cli
from installers import gazebo, px4
from xovium.core import Context, Error

QGC = runpy.run_path(str(ROOT / 'backend/assets/runtime/scripts/lib/qgc-link.py'))


class FlyView(unittest.TestCase):
    def test_default_grids_and_link_changes(self):
        text = QGC['configured_text']('', False)
        for vehicle, width in [(1, 4), (2, 3), (10, 3), (20, 4)]:
            group = f'TelemetryBarUserSettings-{vehicle}'
            grid = QGC['values'](text, group)
            self.assertEqual(grid['rowCount'], '3')
            self.assertEqual(grid[r'columns\size'], str(width))
            for col, field in enumerate(('Voltage', 'Current', 'PercentRemaining'), 1):
                prefix = rf'columns\{col}\rows\3' + '\\'
                self.assertEqual(grid[prefix + 'factGroupName'], 'Battery0')
                self.assertEqual(grid[prefix + 'factName'], field)
                self.assertEqual(grid[prefix + 'showUnits'], 'true')
            self.assertEqual(grid[r'columns\1\rows\1\factName'], 'AltitudeRelative')
            if width == 4:
                self.assertEqual(grid[r'columns\3\rows\1\factName'], 'AirSpeed')
                self.assertEqual(grid[r'columns\3\rows\2\factName'], 'ThrottlePct')
        router = QGC['configured_text'](text, True, 14750)
        self.assertIn(r'Link0\port=14750', router)
        self.assertEqual(QGC['configured_text'](router, False), text)

    def test_keep_saved_grid_even_when_user_removes_battery_row(self):
        with tempfile.TemporaryDirectory() as root:
            path = Path(root) / 'QGroundControl.ini'
            custom = b'[TelemetryBarUserSettings-2]\r\nrowCount=1\r\ncolumns\\1\\rows\\1\\factName=Roll\r\n'
            path.write_bytes(custom + b'[General]\r\nappFontPointSize=12\r\n')
            self.assertTrue(QGC['configure'](path, True))
            content = path.read_bytes()
            self.assertTrue(content.startswith(custom + b'[General]\r\nappFontPointSize=12\r\n'))
            self.assertEqual(content.count(b'[TelemetryBarUserSettings-2]'), 1)
            self.assertIn(b'[TelemetryBarUserSettings-1]', content)
            self.assertNotIn(b'\n', content.replace(b'\r\n', b''))
            self.assertFalse(QGC['configure'](path, True))


if __name__ == '__main__':
    unittest.main()
