"""Optional live ROS 2 checks for the installed Gazebo ArduPilot profiles."""
import collections
import configparser
import contextlib
import math
import os
import secrets
import time

from pymavlink import mavutil
import rclpy
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import OverrideRCIn, State
from mavros_msgs.srv import CommandBool, SetMode
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import Float64


class RosBridge:
    """Observe MAVROS and the QGC feed independently of the MAVLink app link."""

    def __init__(self, stack, prefix, env):
        config = configparser.ConfigParser(interpolation=None)
        config.read(prefix / 'tools/mavlink-router/ros.conf')
        if config.getint('General', 'TcpServerPort') != 0 or any(
                config[s]['Address'] != '127.0.0.1' for s in config if s.startswith('UdpEndpoint ')):
            raise RuntimeError('Expected the managed loopback-only ROS router')

        def port(name, mode):
            endpoint = config['UdpEndpoint ' + name]
            if endpoint['Mode'].lower() != mode:
                raise RuntimeError(f'Unexpected router mode for {name}')
            return endpoint.getint('Port')

        self.input_port = port('px4_source', 'server')
        self.app_port = port('primary_app', 'normal')
        qgc = port('qgc', 'normal')
        self.command_port = port('primary_app_commands', 'server')
        self.qgc = stack.enter_context(contextlib.closing(mavutil.mavlink_connection(f'udpin:127.0.0.1:{qgc}')))
        # Keep test commands off the user's usual ROS graph.
        domain = secrets.randbelow(99) + 1
        env.update(ROS_DOMAIN_ID=str(domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                   ROS_STATIC_PEERS='', XOVIUM_ROUTER_PX4_PORT=str(self.input_port))
        for key in ('ROS_AUTOMATIC_DISCOVERY_RANGE', 'ROS_STATIC_PEERS'):
            os.environ[key] = env[key]
        rclpy.init(args=[], domain_id=domain)
        stack.callback(rclpy.try_shutdown)
        self.node = rclpy.create_node('xovium_gazebo_test')
        stack.callback(self.node.destroy_node)
        self.rx = {}
        self.counts = collections.Counter()
        self.latest = {}
        self.qgc_armed = None
        self.qgc_saw_arm = False
        self.max_motion = self.max_height = 0
        self.origin = None

        def listen(cls, topic, key):
            def receive(msg):
                self.rx[key] = msg
                self.counts[key] += 1
                self.latest[key] = time.monotonic()
            qos = 10 if key == 'state' else qos_profile_sensor_data
            self.node.create_subscription(cls, '/mavros/' + topic, receive, qos)

        listen(State, 'state', 'state')
        listen(Imu, 'imu/data', 'imu')
        listen(NavSatFix, 'global_position/global', 'gps')
        listen(Float64, 'global_position/compass_hdg', 'heading')
        listen(Float64, 'global_position/rel_alt', 'alt')
        listen(PoseStamped, 'local_position/pose', 'pose')
        self.arm_client = self.node.create_client(CommandBool, '/mavros/cmd/arming')
        self.mode_client = self.node.create_client(SetMode, '/mavros/set_mode')
        self.rc = self.node.create_publisher(OverrideRCIn, '/mavros/rc/override', 10)
        print(f'Isolated ROS domain {domain}, MAVLink app {self.app_port}, QGC {qgc}', flush=True)

    def connect_session(self, stack, session):
        config = configparser.ConfigParser(interpolation=None)
        if config.read(session / 'ros.conf'):
            for name in ('px4_source', 'primary_app_commands'):
                endpoint = config['UdpEndpoint ' + name]
                if endpoint['Address'] != '127.0.0.1' or endpoint['Mode'].lower() != 'server':
                    raise RuntimeError('Expected local session router sockets')
            self.input_port = config.getint('UdpEndpoint px4_source', 'Port')
            self.command_port = config.getint('UdpEndpoint primary_app_commands', 'Port')
        self.commands = stack.enter_context(contextlib.closing(mavutil.mavlink_connection(
            f'udpout:127.0.0.1:{self.command_port}', source_system=254, source_component=190)))
        print(f'Session router input {self.input_port}, commands {self.command_port}', flush=True)

    def poll(self, system):
        rclpy.spin_once(self.node, timeout_sec=0)
        for _ in range(32):
            msg = self.qgc.recv_match()
            if msg is None:
                break
            if msg.get_srcSystem() != system or msg.get_srcComponent() != 1:
                continue
            if msg.get_type() == 'HEARTBEAT':
                self.qgc_armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                self.qgc_saw_arm |= self.qgc_armed
            if msg.get_type() in ('HEARTBEAT', 'GLOBAL_POSITION_INT'):
                key = 'qgc_' + msg.get_type()
                self.counts[key] += 1
                self.latest[key] = time.monotonic()

    def fresh(self):
        required = ('state', 'imu', 'gps', 'heading', 'alt', 'pose', 'qgc_HEARTBEAT', 'qgc_GLOBAL_POSITION_INT')
        return (all(self.counts[k] >= 2 and time.monotonic() - self.latest[k] < 4 for k in required)
                and self.rx['state'].connected and self.rx['gps'].status.status >= 0)

    def ready(self, vehicle):
        if not self.fresh() or self.rx['state'].armed or self.qgc_armed is not False:
            return False
        gps, q = self.rx['gps'], self.rx['imu'].orientation
        return (abs(gps.latitude - vehicle.lat) < .0002 and abs(gps.longitude - vehicle.lon) < .0002
                and abs(math.hypot(q.x, q.y, q.z, q.w) - 1) < .01
                and abs((self.rx['heading'].data - vehicle.gz.pose.heading + 180) % 360 - 180) < 1
                and abs(self.rx['alt'].data) < 1)

    def call(self, client, request, field):
        if not client.wait_for_service(timeout_sec=5):
            raise RuntimeError(f'Missing MAVROS service {client.srv_name}')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=8)
        if not future.done() or not getattr(future.result(), field):
            raise RuntimeError(f'MAVROS command failed: {request}, {future.result()}')
        print(f'ROS {request} -> {future.result()}', flush=True)

    def arm(self):
        self.origin = self.rx['pose'].pose.position
        self.call(self.arm_client, CommandBool.Request(value=True), 'success')

    def mode(self, name):
        self.call(self.mode_client, SetMode.Request(custom_mode=name), 'mode_sent')

    def override(self, steering, throttle):
        self.rc.publish(OverrideRCIn(channels=[steering, 65535, throttle] + [65535] * 15))

    def sample(self):
        if not self.fresh():
            if self.origin is not None:
                raise RuntimeError(f'Lost ROS or QGC telemetry while exercising vehicle: {self.counts}')
            return {}
        p, state = self.rx['pose'].pose.position, self.rx['state']
        if self.origin is not None and state.armed:
            self.max_motion = max(self.max_motion, math.hypot(p.x - self.origin.x, p.y - self.origin.y))
            self.max_height = max(self.max_height, self.rx['alt'].data)
        return dict(ros_mode=state.mode, ros_armed=state.armed, ros_heading=round(self.rx['heading'].data, 2),
                    ros_alt=round(self.rx['alt'].data, 3), ros_north=round(p.y, 3), ros_east=round(p.x, 3))

    def finish(self, vehicle):
        def stopped():
            return (self.fresh() and not self.rx['state'].armed and not vehicle.armed
                    and self.qgc_saw_arm and self.qgc_armed is False
                    and abs(self.rx['alt'].data) < 1
                    and abs((self.rx['heading'].data - vehicle.gz.pose.heading + 180) % 360 - 180) < 1)

        vehicle.wait('ROS disarmed', stopped, timeout=12)
        distance, height = {'iris': (7, 4), 'cessna': (300, 20), 'rover': (6, 0)}[vehicle.model]
        if self.max_motion < distance or self.max_height < height:
            raise RuntimeError(f'MAVROS did not observe the expected travel: {self.max_motion}, {self.max_height}')
        print(f'ROS and QGC {dict(self.counts)}, peak horizontal distance {self.max_motion:.2f} m, '
              f'peak relative altitude {self.max_height:.2f} m', flush=True)
