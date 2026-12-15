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


class BatteryUpgrade(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        base = Path(folder.name)
        (base / 'kit').mkdir()
        opts = cli.parser().parse_args(['--prefix', str(base / 'sim'), '--gazebo-jetty', '--gazebo-battery'])
        self.ctx = Context(base / 'kit', opts)
        self.ctx.assets = ROOT / 'backend/assets'
        self.ctx.say = lambda msg: None
        self.plan = cli.configure(self.ctx, cli.selection(opts))

    def test_only_mark_upgrade_after_successful_rebuild(self):
        ctx = self.ctx
        ctx.state['components']['px4'] = {'status': 'installed'}
        with patch.object(px4, 'apply_patch') as apply, patch.object(px4, 'build_sitl') as build:
            build.side_effect = Error('incomplete')
            with self.assertRaisesRegex(Error, 'incomplete'):
                px4.update_battery(ctx)
            self.assertTrue(px4.needs_battery_update(ctx))
            build.side_effect = None
            px4.update_battery(ctx)
            px4.update_battery(ctx)
            self.assertEqual(build.call_count, 2)
            self.assertEqual([c.args[2] for c in apply.call_args_list[-2:]],
                             ['px4-sitl-battery.patch', 'px4-sitl-battery-current.patch'])
            self.assertFalse(px4.needs_battery_update(ctx))

    def test_disabled_pack_leaves_old_binary_alone(self):
        self.ctx.state['components']['px4'] = {'status': 'installed'}
        self.ctx.config['wizard']['battery']['enabled'] = False
        with patch.object(px4, 'build_sitl') as build:
            px4.update_battery(self.ctx)
            build.assert_not_called()

    def test_gazebo_repository_only_if_packages_missing(self):
        ctx = self.ctx
        with patch.object(cli, 'recipe_hash', return_value='test'), patch.object(cli, 'preflight'), \
                patch.object(cli, 'ensure_layout'), \
                patch.object(gazebo, 'check_battery_access'), patch.object(ctx, 'start_log'), \
                patch.object(cli, 'packages_for', return_value=['gz-jetty', 'libgz-sim10-dev']), \
                patch.object(ctx, 'installed_packages') as installed, patch.object(ctx, 'gazebo_repository') as repo, \
                patch.object(ctx, 'ensure_packages') as packages, \
                patch.object(px4, 'install', side_effect=Error('reached build')):
            installed.return_value = {'gz-jetty', 'libgz-sim10-dev:amd64'}
            with self.assertRaisesRegex(Error, 'reached build'):
                cli.install_plan(ctx, self.plan)
            repo.assert_not_called()
            packages.assert_not_called()
            installed.return_value = {'gz-jetty'}
            with self.assertRaisesRegex(Error, 'reached build'):
                cli.install_plan(ctx, self.plan)
            repo.assert_called_once()
            packages.assert_called_with(['libgz-sim10-dev'])


if __name__ == '__main__':
    unittest.main()
