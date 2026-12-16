"""Offline checks for QGroundControl session links and AppImage launch."""
import os
from pathlib import Path
import runpy
import subprocess
import tempfile
import unittest

LIB = Path(__file__).resolve().parents[1] / 'backend/assets/runtime/scripts/lib'
QGC = runpy.run_path(str(LIB / 'qgc-link.py'))


class QGroundControl(unittest.TestCase):
    def test_select_direct_port(self):
        for simulator in ('ardupilot', 'ardupilot-gazebo-harmonic', 'ardupilot-gazebo-jetty'):
            env = dict(XOVIUM_SESSION_SIMULATOR=simulator, XOVIUM_AP_GCS_PORT='14660')
            self.assertEqual(QGC['session_direct_port'](False, env), 14660)
            self.assertEqual(QGC['session_direct_port'](True, env), 14550)
        self.assertEqual(QGC['session_direct_port'](False, {}), 14550)
        px4 = dict(XOVIUM_SESSION_SIMULATOR='gazebo-jetty', XOVIUM_AP_GCS_PORT='14660')
        self.assertEqual(QGC['session_direct_port'](False, px4), 14550)

    def test_switch_direct_and_router(self):
        with tempfile.TemporaryDirectory() as root:
            path = Path(root) / 'QGroundControl.ini'
            path.write_text('[LinkManager]\nudpListenPort=14550\n')
            for router, direct in [(False, 14660), (True, 14550), (False, 14550)]:
                QGC['configure'](path, router, 14662, direct)
                text = path.read_text()
                for group in ('AutoConnect', 'LinkManager'):
                    settings = QGC['values'](text, group)
                    self.assertEqual(settings['udpListenPort'], str(direct))
                    self.assertEqual(settings['autoConnectUDP'], str(not router).lower())
                links = QGC['values'](text, 'LinkConfigurations')
                self.assertEqual(links[r'Link0\auto'], str(router).lower())
                self.assertEqual(links[r'Link0\port'], '14662')
                self.assertEqual(links['count'], '1')
            for port in (1023, 65536, '14660'):
                with self.assertRaisesRegex(ValueError, 'Direct QGC port'):
                    QGC['configure'](path, False, direct_port=port)
                self.assertEqual(path.read_text(), text)
