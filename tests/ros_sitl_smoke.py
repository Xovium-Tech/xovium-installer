#!/usr/bin/env python3
"""Run a disarmed, installed SITL session and check both ROS 2 and MAVLink outputs."""
import argparse
import configparser
import contextlib
import math
from pathlib import Path
import socket
import subprocess
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from mavros_msgs.msg import State
from sensor_msgs.msg import Imu, NavSatFix


def heartbeat(packet, system):
    # MAVLink v2 or v1 HEARTBEAT from the autopilot component.
    return ((len(packet) >= 21 and packet[:2] == b'\xfd\x09' and
             packet[5:10] == bytes([system, 1, 0, 0, 0])) or
            (len(packet) >= 17 and packet[:2] == b'\xfe\x09' and
             packet[3:6] == bytes([system, 1, 0])))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('prefix', type=Path)
    parser.add_argument('--simulator', default='ardupilot')
    parser.add_argument('--model', default='cessna')
    parser.add_argument('--system-id', type=int, default=1)
    parser.add_argument('--timeout', type=float, help='Startup timeout in seconds (600 for Isaac, 60 otherwise)')
    args = parser.parse_args()
    if args.timeout is None:
        args.timeout = 600 if args.simulator == 'isaac' else 60
    settings = configparser.ConfigParser(interpolation=None)
    settings.read(args.prefix / 'tools/mavlink-router/ros.conf')
    # The PX4 x500_flow airframe explicitly disables simulated GPS.
    flow = args.simulator.startswith('gazebo-') and args.model == 'x500_flow'
    expected = {'state', 'imu', 'flow' if flow else 'gps', 'qgc', 'primary_app'}
    seen = set()
    with contextlib.ExitStack() as stack:
        listeners = {}
        for role in ('qgc', 'primary_app'):
            endpoint = settings['UdpEndpoint ' + role]
            sock = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
            sock.bind(('127.0.0.1', endpoint.getint('Port')))
            sock.setblocking(False)
            listeners[role] = sock
        rclpy.init()
        stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node('xovium_telemetry_test')
        stack.callback(node.destroy_node)
        node.create_subscription(State, '/mavros/state',
                                 lambda m: seen.add('state') if m.connected and not m.armed else None, 10)
        node.create_subscription(Imu, '/mavros/imu/data',
                                 lambda m: seen.add('imu') if math.isfinite(m.orientation.w) else None,
                                 qos_profile_sensor_data)
        node.create_subscription(NavSatFix, '/mavros/global_position/global',
                                 lambda m: seen.add('gps') if m.status.status >= 0 else None,
                                 qos_profile_sensor_data)
        command = [args.prefix / 'scripts/run.sh', args.simulator, '--model', args.model,
                   '--no-qgc', '--ros', '--output', 'files']
        if args.simulator != 'flightgear':
            command.append('--headless')
        session = subprocess.Popen(command)
        try:
            deadline = time.monotonic() + args.timeout
            next_flow = 0
            while expected - seen:
                if session.poll() is not None:
                    raise SystemExit(f'SITL exited early with status {session.returncode}')
                if time.monotonic() >= deadline:
                    raise SystemExit('Missing telemetry: ' + ', '.join(sorted(expected - seen)))
                for role, sock in listeners.items():
                    try:
                        for _ in range(500):
                            if heartbeat(sock.recv(65535), args.system_id):
                                seen.add(role)
                                break
                    except BlockingIOError:
                        pass
                rclpy.spin_once(node, timeout_sec=.1)
                if flow and 'state' in seen and 'flow' not in seen and time.monotonic() >= next_flow:
                    listener = args.prefix / 'px4/source/build/px4_sitl_default/bin/px4-listener'
                    sample = subprocess.run([listener, 'sensor_optical_flow'], capture_output=True,
                                            text=True, timeout=5)
                    if sample.returncode == 0 and 'pixel_flow' in sample.stdout:
                        seen.add('flow')
                    next_flow = time.monotonic() + 1
            sensor = 'PX4 optical flow' if flow else 'GPS'
            print(f'Observed disarmed MAVROS connection, IMU, {sensor} and both MAVLink heartbeats.')
        finally:
            session.terminate()
            session.wait(timeout=15)


if __name__ == '__main__':
    main()
