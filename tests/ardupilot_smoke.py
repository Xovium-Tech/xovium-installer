"""Opt-in live SITL test. Run with pymavlink installed and a managed prefix."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

from pymavlink import mavutil


def heading_error(a, b):
    return abs((a - b + 180) % 360 - 180)


def smoke(prefix, simulator, model, port, timeout):
    link = mavutil.mavlink_connection(f'udpin:127.0.0.1:{port}')
    env = dict(os.environ, XOVIUM_AP_GCS_PORT=str(port))
    proc = subprocess.Popen([prefix / 'scripts/run.sh', simulator, '--model', model, '--headless',
                             '--no-qgc', '--no-router', '--no-ros', '--output', 'files'], env=env)
    try:
        until = time.monotonic() + timeout
        heartbeat, position, version, first, last = None, None, None, None, None
        request = 0
        fix = False
        check_yaw = simulator == 'ardupilot'
        true_heading = None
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
                if check_yaw and true_heading is None:
                    link.mav.command_long_send(heartbeat.get_srcSystem(), 1, mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                                               0, mavutil.mavlink.MAVLINK_MSG_ID_SIMSTATE, 100000, 0, 0, 0, 0, 0)
                request = time.monotonic() + 2
            if kind == 'SIMSTATE':
                true_heading = math.degrees(message.yaw) % 360
            if kind == 'AUTOPILOT_VERSION':
                version = tuple((message.flight_sw_version >> n) & 255 for n in (24, 16, 8))
            if kind == 'ATTITUDE':
                last = message.time_boot_ms
                if first is None: first = last
            if kind == 'GPS_RAW_INT':
                fix = message.fix_type >= 3
            if kind == 'GLOBAL_POSITION_INT' and fix:
                position = message
                # Rover's uncorrected compass can settle by 25 s, hiding a startup offset.
                if (check_yaw and model == 'rover' and true_heading is not None
                        and 8000 <= position.time_boot_ms < 11000
                        and (position.hdg == 65535 or heading_error(position.hdg / 100, true_heading) > 2)):
                    raise RuntimeError(f'Rover initial heading mismatch at {position.time_boot_ms} ms. '
                                       f'SIMSTATE {true_heading}, estimate {position.hdg / 100}')
            # Sample after the GPS update that used to disturb initial EKF yaw.
            if check_yaw and (not position or position.time_boot_ms < 25000 or true_heading is None):
                continue
            if heartbeat and position and version and first is not None and last - first >= 2000:
                log = next((prefix / 'runtime/sessions' / (simulator + '-0')).glob(f'*-{proc.pid}/sitl.json'))
                config = json.loads(log.read_text())
                lat, lon, alt, heading = map(float, config['home'].split(','))
                assert version == (4, 6, 3), version
                assert heartbeat.get_srcSystem() == config['sysid']
                if check_yaw and not (heading_error(true_heading, heading) <= .5 and position.hdg != 65535
                                      and heading_error(position.hdg / 100, true_heading) <= 1):
                    raise RuntimeError(f'{model} heading mismatch at {position.time_boot_ms} ms. '
                                       f'World {heading}, SIMSTATE {true_heading}, estimate {position.hdg / 100}')
                if (abs(position.lat / 1e7 - lat) >= .0002 or abs(position.lon / 1e7 - lon) >= .0002
                        or abs(position.alt / 1000 - alt) >= 5 or abs(position.relative_alt) >= 5000
                        or position.hdg == 65535 or heading_error(position.hdg / 100, heading) > 20):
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
