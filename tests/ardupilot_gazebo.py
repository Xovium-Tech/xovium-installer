#!/usr/bin/env python3
"""Shared loopback-only harness for opt-in Gazebo vehicle tests. Requires pymavlink."""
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
from typing import NamedTuple
import xml.etree.ElementTree as ET

from pymavlink import mavutil

M = mavutil.mavlink
TRANSPORT = {'ardupilot-gazebo-harmonic': '13', 'ardupilot-gazebo-jetty': '15'}


def error_degrees(a, b):
    return abs((a - b + 180) % 360 - 180)


class Pose(NamedTuple):
    north: float
    east: float
    z: float
    heading: float
    roll: float
    pitch: float


def gazebo_pose(message, model):
    """Convert the outer model from ENU / FLU to compass heading and aircraft attitude."""
    for pose in message['pose']:
        if pose['name'] != model:
            continue
        p, q = pose['position'], pose['orientation']
        x, y, z, w = (q.get(k, 0) for k in 'xyzw')
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
        pitch = -math.asin(max(-1, min(1, 2 * (w * y - z * x))))
        return Pose(p.get('y', 0), p.get('x', 0), p.get('z', 0), (90 - math.degrees(yaw)) % 360,
                    math.degrees(roll), math.degrees(pitch))


class Gazebo:
    """Observe the physics engine independently of the autopilot estimator."""
    def __init__(self, simulator, partition, world, model):
        self.model = model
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
                pose = gazebo_pose(json.loads(line), self.model)
                if pose is not None:
                    self.pose, self.last = pose, time.monotonic()
        except (ValueError, KeyError, TypeError) as error:
            self.error = error

    def close(self):
        self.process.terminate()
        self.process.wait(timeout=8)
        self.thread.join(timeout=2)
        self.process.stdout.close()


class VehicleTest:
    extra_messages = ()
    ros = None

    def __init__(self, session, link, gz, settings, trace):
        self.session, self.link, self.gz = session, link, gz
        self.system = settings['sysid']
        self.lat, self.lon, self.alt, self.heading = map(float, settings['home'].split(','))
        self.modes = mavutil.mode_mapping_byname(self.vehicle_type)
        self.trace = trace
        self.msg = {}
        self.last_heartbeat = self.last_sample = 0
        self.stage = 'boot'
        self.boot = 0

    def command(self, cmd, *args, link=None):
        output = self.link if link is None else link
        output.mav.command_long_send(self.system, 1, cmd, 0, *args, *([0] * (7 - len(args))))

    def request_intervals(self):
        streams = ('SIMSTATE', 'LOCAL_POSITION_NED', 'GLOBAL_POSITION_INT', 'EXTENDED_SYS_STATE')
        for name in streams + self.extra_messages:
            self.command(M.MAV_CMD_SET_MESSAGE_INTERVAL, getattr(M, 'MAVLINK_MSG_ID_' + name), 100000)

    def poll(self):
        if self.gz.error:
            raise RuntimeError('Invalid Gazebo dynamic pose') from self.gz.error
        if self.session.poll() is not None or self.gz.process.poll() is not None:
            raise RuntimeError('Simulator or Gazebo observer exited early')
        if self.ros:
            self.ros.poll(self.system)
        m = self.link.recv_match(blocking=True, timeout=.2)
        if not m:
            return
        if len(self.link.clients) != 1 or next(iter(self.link.clients))[0] != '127.0.0.1':
            raise RuntimeError('Expected exactly one local SITL endpoint')
        if m.get_srcSystem() != self.system or m.get_srcComponent() != 1:
            return
        kind = m.get_type()
        if kind == 'HEARTBEAT':
            if m.type != self.vehicle_type or m.autopilot != M.MAV_AUTOPILOT_ARDUPILOTMEGA:
                raise RuntimeError(f'Expected ArduPilot {self.model}')
            if 'HEARTBEAT' not in self.msg:
                if m.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED:
                    raise RuntimeError('Expected a disarmed simulation')
                if not self.ros:
                    self.link.mav.request_data_stream_send(self.system, 1, M.MAV_DATA_STREAM_ALL, 5, 1)
                    self.request_intervals()
        if kind == 'STATUSTEXT':
            print(f'  {m.text}', flush=True)
            if self.model == 'iris' and m.text.startswith('PrecLand: Failsafe'):
                raise RuntimeError('Unexpected precision-landing fallback in the stock Iris world')
        if kind == 'COMMAND_ACK' and m.command in (M.MAV_CMD_COMPONENT_ARM_DISARM, M.MAV_CMD_NAV_TAKEOFF,
                                                  M.MAV_CMD_DO_SET_MODE):
            if m.result not in (M.MAV_RESULT_ACCEPTED, M.MAV_RESULT_IN_PROGRESS):
                raise RuntimeError(f'ArduPilot rejected command {m.command} with result {m.result}')
        self.msg[kind] = m
        self.on_message(kind, m)
        if time.monotonic() - self.last_heartbeat >= 1:
            self.link.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, M.MAV_STATE_ACTIVE)
            self.last_heartbeat = time.monotonic()
        if kind == 'GLOBAL_POSITION_INT':
            self.boot = m.time_boot_ms / 1000
            if 'HEARTBEAT' in self.msg and self.gz.pose and self.boot - self.last_sample >= .09:
                self.sample()
                self.last_sample = self.boot

    def on_message(self, kind, message):
        """Handle model-specific messages such as mission upload requests."""

    @property
    def armed(self):
        return bool(self.msg['HEARTBEAT'].base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)

    def sample(self):
        p = self.gz.pose
        pos = self.msg['GLOBAL_POSITION_INT']
        data = dict(stage=self.stage, time=self.boot, armed=self.armed, mode=self.msg['HEARTBEAT'].custom_mode,
                    north=round(p.north, 3), east=round(p.east, 3), z=round(p.z, 3),
                    yaw=round(p.heading, 3) % 360, roll=round(p.roll, 3), pitch=round(p.pitch, 3),
                    heading=pos.hdg / 100, relative_alt=pos.relative_alt / 1000)
        if 'VFR_HUD' in self.msg:
            data['speed'] = round(self.msg['VFR_HUD'].groundspeed, 3)
        if 'MISSION_CURRENT' in self.msg:
            data['waypoint'] = self.msg['MISSION_CURRENT'].seq
        data.update(self.measurements())
        if self.ros:
            data.update(self.ros.sample())
        print(json.dumps(data), file=self.trace, flush=True)
        self.check_sample(data)
        return data

    def measurements(self):
        return {}

    def check_sample(self, data):
        """Check model-specific limits across all stages."""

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
        if self.ros and name in ('LAND', 'AUTO', 'STEERING'):
            self.ros.mode(name)
        else:
            self.command(M.MAV_CMD_DO_SET_MODE, M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, self.modes[name],
                         link=self.ros.commands if self.ros else self.link)
        self.wait(name, lambda: self.msg['HEARTBEAT'].custom_mode == self.modes[name]
                  and (not self.ros or self.ros.rx['state'].mode == name), timeout=10)

    def at_rest(self):
        return self.msg['EXTENDED_SYS_STATE'].landed_state == M.MAV_LANDED_STATE_ON_GROUND

    def preflight(self):
        if self.ros:
            # Prove both bridges work before any client requests sensor streams.
            required = {'ATTITUDE', 'GPS_RAW_INT', 'LOCAL_POSITION_NED'}
            self.wait('telemetry', lambda: self.ros.ready(self) and required <= self.msg.keys())
            self.request_intervals()

        def ready():
            needed = {'SIMSTATE', 'LOCAL_POSITION_NED', 'EXTENDED_SYS_STATE', 'GPS_RAW_INT', 'SYS_STATUS'}
            needed.update(self.extra_messages)
            return (needed <= self.msg.keys() and self.boot >= 25 and self.msg['GPS_RAW_INT'].fix_type >= 3
                    and self.at_rest()
                    and self.msg['SYS_STATUS'].onboard_control_sensors_health & M.MAV_SYS_STATUS_PREARM_CHECK)

        self.wait('ready', ready, timeout=180)
        self.origin = self.gz.pose
        true_heading = self.origin.heading
        estimate = self.msg['GLOBAL_POSITION_INT'].hdg / 100
        if not (estimate < 360 and error_degrees(true_heading, self.heading) <= .5
                and error_degrees(estimate, true_heading) <= 1):
            raise RuntimeError(f'Heading mismatch: requested {self.heading}, Gazebo {true_heading}, autopilot {estimate}')

    def arm(self):
        if self.ros:
            self.ros.arm()
        else:
            self.command(M.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        self.wait('armed', lambda: self.armed and (not self.ros or self.ros.rx['state'].armed), timeout=20)


def run(prefix, simulator, profile, ros=False):
    with contextlib.ExitStack() as stack:
        env = dict(os.environ, XOVIUM_AP_EPHEMERAL='1', GZ_IP='127.0.0.1')
        bridge = None
        if ros:
            from ardupilot_ros import RosBridge
            bridge = RosBridge(stack, prefix, env)
        port = bridge.app_port if bridge else 0
        link = stack.enter_context(contextlib.closing(mavutil.mavlink_connection(
            f'udpin:127.0.0.1:{port}', source_component=190 if bridge else 0)))
        input_port = bridge.input_port if bridge else link.port.getsockname()[1]
        env['XOVIUM_AP_GCS_PORT'] = str(input_port)
        flags = ['--ros'] if bridge else ['--no-router', '--no-ros']
        session = subprocess.Popen([prefix / 'scripts/run.sh', simulator, '--model', profile.model, '--headless',
                                    *flags, '--no-qgc', '--output', 'files'], env=env)

        def stop():
            if session.poll() is None:
                session.send_signal(signal.SIGINT)
            session.wait(timeout=20)

        stack.callback(stop)
        folder = prefix / 'runtime/sessions' / (simulator + '-0')
        deadline = time.monotonic() + 15
        while True:
            config = next(folder.glob(f'*-{session.pid}/sitl.json'), None)
            if config and (config.parent / 'sitl').is_dir():
                break
            if session.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError('Expected isolated SITL storage. Refresh the installed launchers.')
            time.sleep(.1)
        settings = json.loads(config.read_text())
        if bridge:
            bridge.connect_session(stack, config.parent)
            input_port = bridge.input_port
        if settings['port'] != input_port:
            raise RuntimeError('Expected the dedicated telemetry port')
        world = ET.parse(config.parent / 'world.sdf').find('world')
        partition = f'xovium-ardupilot-{os.getuid()}-{session.pid}'
        observer = Gazebo(simulator, partition, world.get('name'), profile.gz_model)
        gz = stack.enter_context(contextlib.closing(observer))
        trace = stack.enter_context((config.parent / 'flight.jsonl').open('x'))
        test = profile(session, link, gz, settings, trace)
        test.ros = bridge
        test.preflight()
        test.exercise()
        if bridge:
            bridge.finish(test)
        print(f'PASS {simulator} {profile.model} | trace {trace.name}', flush=True)


def main(profile):
    parser = argparse.ArgumentParser(description=profile.__doc__)
    parser.add_argument('prefix', type=Path)
    parser.add_argument('--simulator', choices=TRANSPORT, default='ardupilot-gazebo-harmonic')
    parser.add_argument('--ros', action='store_true', help='Exercise MAVROS and routed MAVLink together')
    args = parser.parse_args()
    run(args.prefix.resolve(), args.simulator, profile, args.ros)
