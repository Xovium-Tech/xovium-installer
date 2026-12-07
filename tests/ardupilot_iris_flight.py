#!/usr/bin/env python3
"""Fly the installed Iris in an isolated Gazebo SITL session. Requires pymavlink."""
import argparse
import contextlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import threading
import time
import xml.etree.ElementTree as ET

from pymavlink import mavutil

M = mavutil.mavlink
MODES = mavutil.mode_mapping_byname(M.MAV_TYPE_QUADROTOR)
TRANSPORT = {'ardupilot-gazebo-harmonic': '13', 'ardupilot-gazebo-jetty': '15'}


def error_degrees(a, b):
    return abs((a - b + 180) % 360 - 180)


def gazebo_pose(message):
    """Return north, east, height and true heading from the outer model's ENU pose."""
    for pose in message['pose']:
        if pose['name'] != 'iris_with_ardupilot':
            continue
        p, q = pose['position'], pose['orientation']
        x, y, z, w = (q.get(k, 0) for k in 'xyzw')
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        return (p.get('y', 0), p.get('x', 0), p.get('z', 0), (90 - math.degrees(yaw)) % 360)


class Gazebo:
    """Observe the physics engine independently of the autopilot estimator."""
    def __init__(self, simulator, partition, world):
        self.pose = None
        self.last = 0
        self.error = None
        self.process = subprocess.Popen(
            ['gz', 'topic', '--force-version', TRANSPORT[simulator], '-e', '--json-output',
             '-t', f'/world/{world}/dynamic_pose/info'],
            env=dict(os.environ, GZ_PARTITION=partition, GZ_IP='127.0.0.1'),
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
        self.thread = threading.Thread(target=self.read, daemon=True)
        self.thread.start()

    def read(self):
        try:
            for line in self.process.stdout:
                pose = gazebo_pose(json.loads(line))
                if pose is not None:
                    self.pose, self.last = pose, time.monotonic()
        except (ValueError, KeyError, TypeError) as error:
            self.error = error

    def close(self):
        self.process.terminate()
        self.process.wait(timeout=8)
        self.thread.join(timeout=2)
        self.process.stdout.close()


class Flight:
    def __init__(self, session, link, gz, heading, trace):
        self.session, self.link, self.gz, self.heading = session, link, gz, heading
        self.trace = trace
        self.msg = {}
        self.last_heartbeat = self.last_sample = 0
        self.stage = 'boot'
        self.boot = 0

    def command(self, cmd, *args):
        self.link.mav.command_long_send(1, 1, cmd, 0, *args, *([0] * (7 - len(args))))

    def poll(self):
        if self.gz.error:
            raise RuntimeError('Invalid Gazebo dynamic pose') from self.gz.error
        if self.session.poll() is not None or self.gz.process.poll() is not None:
            raise RuntimeError('Simulator or Gazebo observer exited early')
        m = self.link.recv_match(blocking=True, timeout=.2)
        if not m:
            return
        if len(self.link.clients) != 1 or next(iter(self.link.clients))[0] != '127.0.0.1':
            raise RuntimeError('Expected exactly one local SITL endpoint')
        if m.get_srcSystem() != 1 or m.get_srcComponent() != 1:
            return
        kind = m.get_type()
        if kind == 'HEARTBEAT':
            if m.type != M.MAV_TYPE_QUADROTOR or m.autopilot != M.MAV_AUTOPILOT_ARDUPILOTMEGA:
                raise RuntimeError('Expected ArduCopter Iris')
            if 'HEARTBEAT' not in self.msg:
                if m.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED:
                    raise RuntimeError('Expected a disarmed simulation')
                self.link.mav.request_data_stream_send(1, 1, M.MAV_DATA_STREAM_ALL, 5, 1)
                for name in ('SIMSTATE', 'LOCAL_POSITION_NED', 'GLOBAL_POSITION_INT', 'EXTENDED_SYS_STATE'):
                    self.command(M.MAV_CMD_SET_MESSAGE_INTERVAL, getattr(M, 'MAVLINK_MSG_ID_' + name), 100000)
        if kind == 'STATUSTEXT':
            print(f'  {m.text}', flush=True)
            if m.text.startswith('PrecLand: Failsafe'):
                raise RuntimeError('Unexpected precision-landing fallback in the stock Iris world')
        if kind == 'COMMAND_ACK' and m.command in (M.MAV_CMD_COMPONENT_ARM_DISARM, M.MAV_CMD_NAV_TAKEOFF,
                                                  M.MAV_CMD_DO_SET_MODE):
            if m.result not in (M.MAV_RESULT_ACCEPTED, M.MAV_RESULT_IN_PROGRESS):
                raise RuntimeError(f'ArduCopter rejected command {m.command} with result {m.result}')
        self.msg[kind] = m
        if time.monotonic() - self.last_heartbeat >= 1:
            self.link.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, M.MAV_STATE_ACTIVE)
            self.last_heartbeat = time.monotonic()
        if kind == 'GLOBAL_POSITION_INT':
            self.boot = m.time_boot_ms / 1000
            if 'HEARTBEAT' in self.msg and self.gz.pose and self.boot - self.last_sample >= .19:
                self.sample()
                self.last_sample = self.boot

    @property
    def armed(self):
        return bool(self.msg['HEARTBEAT'].base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)

    def sample(self):
        n, e, z, heading = self.gz.pose
        pos = self.msg['GLOBAL_POSITION_INT']
        data = dict(stage=self.stage, time=self.boot, armed=self.armed, mode=self.msg['HEARTBEAT'].custom_mode,
                    north=round(n, 3), east=round(e, 3), z=round(z, 3), yaw=round(heading, 3),
                    heading=pos.hdg / 100, relative_alt=pos.relative_alt / 1000)
        print(json.dumps(data), file=self.trace, flush=True)
        return data

    def wait(self, stage, condition, timeout=90, hold=0):
        self.stage = stage
        until = time.monotonic() + timeout
        since = None
        while time.monotonic() < until:
            self.poll()
            if time.monotonic() - self.gz.last > 2 or not {'HEARTBEAT', 'GLOBAL_POSITION_INT'} <= self.msg.keys():
                since = None
                continue
            if not condition():
                since = None
                continue
            if since is None:
                since = self.boot
            if self.boot - since >= hold:
                print(self.sample(), flush=True)
                return
        raise RuntimeError(f'{stage} timed out. Gazebo pose {self.gz.pose}, telemetry {sorted(self.msg)}')

    def mode(self, name):
        self.command(M.MAV_CMD_DO_SET_MODE, M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, MODES[name])
        self.wait(name, lambda: self.msg['HEARTBEAT'].custom_mode == MODES[name], timeout=10)

    def fly(self):
        def ready():
            needed = {'SIMSTATE', 'LOCAL_POSITION_NED', 'EXTENDED_SYS_STATE', 'GPS_RAW_INT', 'SYS_STATUS'}
            return (needed <= self.msg.keys() and self.boot >= 25 and self.msg['GPS_RAW_INT'].fix_type >= 3
                    and self.msg['EXTENDED_SYS_STATE'].landed_state == M.MAV_LANDED_STATE_ON_GROUND
                    and self.msg['SYS_STATUS'].onboard_control_sensors_health & M.MAV_SYS_STATUS_PREARM_CHECK)

        self.wait('ready', ready, timeout=180)
        north, east, ground, true_heading = self.gz.pose
        estimate = self.msg['GLOBAL_POSITION_INT'].hdg / 100
        if not (error_degrees(true_heading, self.heading) <= .5 and error_degrees(estimate, true_heading) <= 1):
            raise RuntimeError(f'Heading mismatch: requested {self.heading}, Gazebo {true_heading}, autopilot {estimate}')
        origin = self.msg['LOCAL_POSITION_NED']
        self.mode('GUIDED')
        self.command(M.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        self.wait('armed', lambda: self.armed, timeout=12)
        self.command(M.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 5)

        def airborne():
            return (self.armed and self.msg['HEARTBEAT'].custom_mode == MODES['GUIDED']
                    and self.msg['EXTENDED_SYS_STATE'].landed_state == M.MAV_LANDED_STATE_IN_AIR
                    and abs(self.gz.pose[2] - ground - 5) < .7
                    and abs(self.msg['GLOBAL_POSITION_INT'].relative_alt / 1000 - 5) < .7)

        self.wait('takeoff', airborne, hold=1)
        for stage, dn, de in [('outbound', 8, 4), ('return', 0, 0)]:
            # Position only, relative to the measured local origin before takeoff.
            self.link.mav.set_position_target_local_ned_send(
                0, 1, 1, M.MAV_FRAME_LOCAL_NED, 0x0DF8, origin.x + dn, origin.y + de, origin.z - 5,
                0, 0, 0, 0, 0, 0, 0, 0)
            self.wait(stage, lambda: airborne() and math.hypot(self.gz.pose[0] - north - dn,
                                                              self.gz.pose[1] - east - de) < 1, hold=1)
        self.mode('LAND')

        def landed():
            return (self.msg['HEARTBEAT'].custom_mode == MODES['LAND']
                    and self.msg['EXTENDED_SYS_STATE'].landed_state == M.MAV_LANDED_STATE_ON_GROUND
                    and abs(self.gz.pose[2] - ground) < .15
                    and math.hypot(self.gz.pose[0] - north, self.gz.pose[1] - east) < 1.5)

        self.wait('touchdown', landed)
        self.wait('auto-disarmed', lambda: landed() and not self.armed, timeout=30)


def run(prefix, simulator):
    with contextlib.ExitStack() as stack:
        # Bind a fresh loopback port. No external FCU connection or manual arming override.
        link = stack.enter_context(contextlib.closing(mavutil.mavlink_connection('udpin:127.0.0.1:0')))
        env = dict(os.environ, XOVIUM_AP_GCS_PORT=str(link.port.getsockname()[1]), GZ_IP='127.0.0.1')
        session = subprocess.Popen([prefix / 'scripts/run.sh', simulator, '--model', 'iris', '--headless',
                                    '--no-router', '--no-ros', '--no-qgc', '--output', 'files'], env=env)

        def stop():
            if session.poll() is None:
                session.send_signal(signal.SIGINT)
            session.wait(timeout=20)

        stack.callback(stop)
        folder = prefix / 'runtime/sessions' / (simulator + '-0')
        deadline = time.monotonic() + 15
        while True:
            config = next(folder.glob(f'*-{session.pid}/sitl.json'), None)
            if config:
                break
            if session.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError('No SITL session configuration from the launcher')
            time.sleep(.1)
        settings = json.loads(config.read_text())
        if settings['port'] != link.port.getsockname()[1] or settings['sysid'] != 1:
            raise RuntimeError('Expected the dedicated telemetry port and Iris system ID 1')
        world = ET.parse(config.parent / 'world.sdf').find('world')
        partition = f'xovium-ardupilot-{os.getuid()}-{session.pid}'
        gz = stack.enter_context(contextlib.closing(Gazebo(simulator, partition, world.get('name'))))
        trace = stack.enter_context((config.parent / 'flight.jsonl').open('x'))
        Flight(session, link, gz, float(settings['home'].split(',')[-1]), trace).fly()
        print(f'PASS {simulator} Iris | trace {trace.name}', flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('prefix', type=Path)
    parser.add_argument('--simulator', choices=TRANSPORT, default='ardupilot-gazebo-harmonic')
    args = parser.parse_args()
    run(args.prefix.resolve(), args.simulator)
