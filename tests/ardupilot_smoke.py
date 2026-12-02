"""Opt-in live SITL test. Run with pymavlink installed and a managed prefix."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time

from pymavlink import mavutil


def smoke(prefix, simulator, model, port, timeout):
    link = mavutil.mavlink_connection(f'udpin:127.0.0.1:{port}')
    env = dict(os.environ, XOVIUM_AP_GCS_PORT=str(port))
    proc = subprocess.Popen([prefix / 'scripts/run.sh', simulator, '--model', model, '--headless',
                             '--no-qgc', '--no-router', '--output', 'files'], env=env)
    try:
        until = time.monotonic() + timeout
        heartbeat, position, version, first, last = None, None, None, None, None
        request = 0
        fix = False
        while time.monotonic() < until:
            if proc.poll() is not None:
                raise RuntimeError(f'{model} session exited with status {proc.returncode}')
            message = link.recv_match(blocking=True, timeout=.5)
            if not message:
                continue
            kind = message.get_type()
            if kind == 'HEARTBEAT' and message.autopilot == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA:
                heartbeat = message
                assert not message.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                assert message.type == {'cessna': 1, 'rover': 10, 'iris': 2}[model], message
            if heartbeat and time.monotonic() >= request:
                link.mav.command_long_send(heartbeat.get_srcSystem(), 1, mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE,
                                           0, mavutil.mavlink.MAVLINK_MSG_ID_AUTOPILOT_VERSION, 0, 0, 0, 0, 0, 0)
                link.mav.request_data_stream_send(heartbeat.get_srcSystem(), 1, mavutil.mavlink.MAV_DATA_STREAM_ALL, 5, 1)
                request = time.monotonic() + 2
            if kind == 'AUTOPILOT_VERSION':
                version = tuple((message.flight_sw_version >> n) & 255 for n in (24, 16, 8))
            if kind == 'ATTITUDE':
                last = message.time_boot_ms
                if first is None: first = last
            if kind == 'GPS_RAW_INT':
                fix = message.fix_type >= 3
            if kind == 'GLOBAL_POSITION_INT' and fix:
                position = message
            if heartbeat and position and version and first is not None and last - first >= 2000:
                log = max((prefix / 'runtime/sessions' / (simulator + '-0')).glob('*/sitl.json'),
                          key=lambda p: p.stat().st_mtime_ns)
                config = json.loads(log.read_text())
                lat, lon, alt, heading = map(float, config['home'].split(','))
                assert version == (4, 6, 3), version
                assert heartbeat.get_srcSystem() == config['sysid']
                if (abs(position.lat / 1e7 - lat) >= .0002 or abs(position.lon / 1e7 - lon) >= .0002
                        or abs(position.alt / 1000 - alt) >= 5 or abs(position.relative_alt) >= 5000
                        or position.hdg == 65535 or abs((position.hdg / 100 - heading + 180) % 360 - 180) > 20):
                    continue  # GPS can acquire a fix before the EKF initializes its origin.
                print(f'PASS {simulator} {model} | {version} | SYSID {config["sysid"]} | '
                      f'{last - first} ms of attitude | {position}', flush=True)
                return
        raise RuntimeError(f'{simulator} {model} timed out: {heartbeat}, {version}, {position}, {first}..{last}')
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=15)
        link.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('prefix', type=Path)
    parser.add_argument('--simulator', default='ardupilot')
    parser.add_argument('--models', nargs='+', default=['cessna', 'rover', 'iris'])
    parser.add_argument('--port', type=int, default=16558)
    parser.add_argument('--timeout', type=int, default=45)
    args = parser.parse_args()
    for name in args.models:
        smoke(args.prefix.resolve(), args.simulator, name, args.port, args.timeout)
