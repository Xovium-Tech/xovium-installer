"""Run an isolated or installed Unreal build against PX4; observe real MAVLink bytes.

The forwarding proxy records timestamps and verifies selected routed payloads. Different unused instance ports
let it sit between Unreal and PX4 without modifying either implementation.
python3 tests/unreal_high_rate_smoke.py --hz 250 500 1000
"""
import argparse
import json
import math
import os
from pathlib import Path
import re
import selectors
import signal
import socket
import struct
import subprocess
import threading
import time
import uuid
from px4_routing_checks import EXTRA, decode_packet, verify_routing

ROOT = Path(__file__).resolve().parents[1]


def unrotate_vector(vector, quaternion):
    """Inverse unit-quaternion rotation; independent of Unreal's DVL solver."""
    x, y, z, w = quaternion
    x, y, z = -x, -y, -z
    a, b, c = vector
    tx, ty, tz = 2*(y*c-z*b), 2*(z*a-x*c), 2*(x*b-y*a)
    return [a+w*tx+y*tz-z*ty, b+w*ty+z*tx-x*tz, c+w*tz+x*ty-y*tx]


class MavlinkTimes:
    def __init__(self):
        self.buffer = bytearray()
        self.hil = []
        self.actuators = []
        self.packets = {message: [] for message in EXTRA}

    def feed(self, data):
        self.buffer.extend(data)
        while len(self.buffer) >= 3:
            marker = self.buffer[0]
            if marker not in (0xFD, 0xFE):
                raise ValueError('Unexpected bytes on the simulator MAVLink connection')
            header = 10 if marker == 0xFD else 6
            size = header + self.buffer[1] + 2 + (13 if marker == 0xFD and self.buffer[2] & 1 else 0)
            if len(self.buffer) < size:
                return
            message = int.from_bytes(self.buffer[7:10], 'little') if marker == 0xFD else self.buffer[5]
            if message in (107, 93):
                timestamp = struct.unpack_from('<Q', self.buffer, header)[0]
                (self.hil if message == 107 else self.actuators).append(timestamp)
            if message in EXTRA:
                self.packets[message].append(decode_packet(bytes(self.buffer[:size]), header, message))
            del self.buffer[:size]


class Proxy:
    def __init__(self, front, back):
        self.front, self.back = front, back
        self.stopping = threading.Event()
        self.error = None
        self.to_px4, self.from_px4 = MavlinkTimes(), MavlinkTimes()
        self.listener = socket.socket()
        # Sequential suites reuse these local ports after TCP enters TIME_WAIT.
        self.listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.listener.bind(('127.0.0.1', front))
        self.listener.listen(1)
        self.listener.settimeout(.2)
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        try:
            while not self.stopping.is_set():
                try:
                    client, _ = self.listener.accept()
                    break
                except socket.timeout:
                    continue
            else:
                return
            with client:
                server = None
                while not self.stopping.is_set():
                    try:
                        server = socket.create_connection(('127.0.0.1', self.back), timeout=.2)
                        break
                    except (ConnectionRefusedError, ConnectionAbortedError, socket.timeout):
                        self.stopping.wait(.05)
                if server is None:
                    return
                with server:
                    server.settimeout(5)
                    client.settimeout(5)
                    for connection in (client, server):
                        connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    with selectors.DefaultSelector() as select:
                        select.register(server, selectors.EVENT_READ, (client, self.to_px4))
                        select.register(client, selectors.EVENT_READ, (server, self.from_px4))
                        while not self.stopping.is_set():
                            for key, _ in select.select(.2):
                                data = key.fileobj.recv(65536)
                                if not data:
                                    return
                                other, parser = key.data
                                parser.feed(data)
                                other.sendall(data)
        except Exception as error:
            if not self.stopping.is_set():
                self.error = str(error)

    def close(self):
        self.stopping.set()
        self.thread.join(timeout=6)
        self.listener.close()
        if self.thread.is_alive():
            raise RuntimeError('Proxy did not stop')


def stop(process):
    if process.poll() is not None:
        return
    os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=10)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=5)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--timeout', type=float, default=600, help='Includes first-run shader compilation; runtime checks still require five simulation seconds.')
    parser.add_argument('--route-managed', action='store_true', help='Route all six supported managed streams to live PX4; compare native-bus traces to decoded MAVLink packets.')
    parser.add_argument('--route-optical-flow', action='store_true', help='Also route native rendered optical flow; requires --route-managed --render offscreen.')
    parser.add_argument('--flow-output-rate', type=int, choices=[20,30,100], default=20)
    parser.add_argument('--flow-no-gyro', action='store_true', help='Send explicit unavailable flow gyro; requires --route-optical-flow.')
    parser.add_argument('--route-distance-gpu', action='store_true', help='Select the asynchronous GPU LiDAR range cell for PX4; requires managed routing and offscreen rendering.')
    parser.add_argument('--route-imu-rate', type=int, choices=[30,100,250,500,1000], help='Use this managed IMU rate for live freshness/suppression tests; requires --route-managed and cannot exceed physics rate.')
    parser.add_argument('--route-real-gps-denied', action='store_true', help='Exercise the preserved Real GPS receiver in Denied mode through HIL_GPS; requires --route-managed.')
    parser.add_argument('--add-airspeed', action='store_true', help='Add a managed pitot sensor to the isolated test export only.')
    parser.add_argument('--add-lidar', action='store_true', help='Add a ground-facing CPU lidar and verify collision returns and organized cloud data, including headless.')
    parser.add_argument('--environmental-csv', action='store_true', help='Load environmental probes from the shipped CSV with explicit NED/static mappings; requires --add-environmental.')
    parser.add_argument('--add-touch', action='store_true', help='Add Touch and Contact probes; verify a real Cessna contact event and rover physical-contact absence with periodic status.')
    parser.add_argument('--add-environmental', action='store_true', help='Add scalar/vector environmental probes and validate authored spatial fields, units and timing.')
    parser.add_argument('--add-logical-audio', action='store_true', help='Add a mounted logical source and detector; verify source identity, level, distance and timing.')
    parser.add_argument('--add-gpu-lidar', action='store_true', help='Add a ground-facing rendered GPU lidar and verify scan/cloud capture timing; requires offscreen GPU mode.')
    parser.add_argument('--add-logical', action='store_true', help='Add a CPU logical camera and verify body-relative model-origin detections, including headless.')
    parser.add_argument('--add-wide-angle', action='store_true', help='Add a wide-angle camera and verify calibrated full images; requires offscreen GPU mode.')
    parser.add_argument('--add-brown-camera', action='store_true', help='Add a color camera with an active Brown distortion GPU pass and verify publication; requires offscreen rendering.')
    parser.add_argument('--add-thermal', action='store_true', help='Add a thermal camera and verify Kelvin payloads/timestamps; requires offscreen GPU mode.')
    parser.add_argument('--add-bounding-box', action='store_true', help='Add a bounding-box camera to verify native capture timing and payloads; requires offscreen GPU mode.')
    parser.add_argument('--add-segmentation', action='store_true', help='Add a semantic camera to verify native capture timing and payloads; requires offscreen GPU mode.')
    parser.add_argument('--add-rgbd', action='store_true', help='Add a synchronized RGBD and point-cloud sensor; requires offscreen GPU mode.')
    parser.add_argument('--add-tactile', action='store_true', help='Add an asynchronous optical tactile camera; requires offscreen GPU mode.')
    parser.add_argument('--add-contact', action='store_true', help='Add a managed contact sensor and verify fresh native manifold capture.')
    parser.add_argument('--add-dvl', action='store_true', help='Add a managed DVL to the isolated export and verify its scheduled publications.')
    parser.add_argument('--dvl-water-table', action='store_true', help='Add a separate DVL on an elevated test mount; verify time-varying CSV current, independent physical mount velocity and table diagnostics.')
    parser.add_argument('--render', choices=['headless', 'offscreen'], default='headless')
    parser.add_argument('--hz', type=int, nargs='+', choices=[250, 500, 1000], default=[250, 500, 1000])
    parser.add_argument('--vehicles', nargs='+', choices=['rc_cessna', 'r1_rover'], default=['rc_cessna', 'r1_rover'])
    parser.add_argument('--build-root', type=Path, default=ROOT / '.build/sensor-validation')
    parser.add_argument('--install-root', type=Path, default=ROOT.parent / 'xovium')
    args = parser.parse_args()
    if args.route_optical_flow and (not args.route_managed or args.render != 'offscreen'):
        parser.error('--route-optical-flow requires --route-managed --render offscreen')
    if args.flow_no_gyro and not args.route_optical_flow:
        parser.error('--flow-no-gyro requires --route-optical-flow')
    if args.route_real_gps_denied and not args.route_managed:
        parser.error('--route-real-gps-denied requires --route-managed')
    if args.route_imu_rate and (not args.route_managed or any(args.route_imu_rate>hz for hz in args.hz)):
        parser.error('--route-imu-rate requires routing and a compatible physics rate')
    if args.route_distance_gpu and (not args.route_managed or args.render != 'offscreen'):
        parser.error('--route-distance-gpu requires --route-managed --render offscreen')
    args.add_gpu_lidar = args.add_gpu_lidar or args.route_distance_gpu
    args.add_airspeed = args.add_airspeed or args.route_managed
    args.add_lidar = args.add_lidar or args.route_managed
    args.add_contact = args.add_contact or args.add_touch
    if args.environmental_csv and not args.add_environmental:
        parser.error('--environmental-csv requires --add-environmental')
    if (args.add_tactile or args.add_rgbd or args.add_segmentation or args.add_bounding_box or args.add_thermal or args.add_wide_angle or args.add_gpu_lidar or args.add_brown_camera) and args.render != 'offscreen':
        parser.error('--add-tactile/--add-rgbd/--add-segmentation/--add-bounding-box/--add-thermal/--add-wide-angle/--add-gpu-lidar require --render offscreen')
    built, installed = args.build_root.resolve(), args.install_root.resolve()
    base = installed / 'simulation/unreal-engine'
    model_link = built / 'Unreal/Content/Models'
    if not model_link.exists():
        model_link.symlink_to(base / 'models', target_is_directory=True)
    output = built / 'runtime' / ('high-rate-' + uuid.uuid4().hex[:10])
    output.mkdir(parents=True)
    results = []
    print('Smoke evidence:', output, flush=True)
    for ordinal, (vehicle, hz) in enumerate((v, h) for v in args.vehicles for h in args.hz):
        ue_instance = 120 + ordinal * 2
        px4_instance = ue_instance + 1
        runtime = output / f'{vehicle}-{hz}'
        runtime.mkdir()
        model = json.loads((base / 'models' / vehicle / 'project.json').read_text())
        imu_ids = []
        imu_rate = args.route_imu_rate or hz
        for sensor in model['sensors']:
            if sensor['type'] == 'imu' and sensor['enabled']:
                sensor['rate_hz'] = imu_rate
                imu_ids.append(sensor['id'])
        if not imu_ids:
            raise RuntimeError('Smoke model requires an enabled authored IMU')
        if args.add_airspeed:
            model['sensors'].append(dict(enabled=True, id='smoke-pitot', name='Smoke pitot',
                                         type='airspeed', rate_hz=50, parent='base_link',
                                         pose=[.2, 0, 0, 0, 0, 0], parameters={'pressure_noise': 0.01}))
        if args.route_optical_flow:
            model['sensors'].append(dict(enabled=True, id='smoke-flow', name='Smoke optical flow',
                                         type='optical_flow', rate_hz=100, parent='base_link',
                                         pose=[.85, 0, .5, 0, math.pi/2, 0], parameters={
                                             'width': 64, 'height': 64, 'horizontal_fov': .25,
                                             'optical_flow': {'outputRateHz': args.flow_output_rate,
                                                              'bGyroEnabled': not args.flow_no_gyro}}))
        if args.add_brown_camera:
            model['sensors'].append(dict(enabled=True, id='smoke-brown', name='Smoke Brown camera',
                                         type='camera', rate_hz=30, parent='base_link',
                                         pose=[.85, 0, .15, 0, 0, 0], parameters={
                                             'width': 64, 'height': 48, 'horizontal_fov': math.pi/3,
                                             'camera': {'distortion': {'bApplyToImage': True, 'k1': -.2,
                                                                      'k2': .01, 'k3': .001, 'p1': .003,
                                                                      'p2': -.004, 'center': {'x': .35, 'y': .6}}}}))
        if args.add_dvl:
            model['sensors'].append(dict(enabled=True, id='smoke-dvl', name='Smoke DVL',
                                         type='dvl', rate_hz=30, parent='base_link',
                                         pose=[0, 0, -.2, 0, 0, 0], parameters={}))
        if args.dvl_water_table:
            # An elevated virtual mount leaves the 20–60 m water layer unobstructed
            # while the disarmed vehicle rests on land. This is an integration probe,
            # not a claim that these vehicles have an underwater installation.
            # Sample each physics boundary so the independent physical mount
            # telemetry has exactly the measurement's timestamp, even after PX4
            # bootstrap changes the simulation epoch. Lower rates are automated
            # separately; a 30 Hz reading may legitimately precede this log.
            model['sensors'].append(dict(enabled=True, id='smoke-dvl-water', name='Smoke DVL water table',
                                         type='dvl', rate_hz=hz, parent='base_link',
                                         pose=[0, 0, 80, 0, 0, 0], parameters={'noise_stddev': 0,
                                         'dvl': {'bottomMode': 'Never', 'waterMode': 'Always',
                                                 'waterSource': 'EnvironmentalDataset', 'waterDataset': {
                                                     'datasetId': 'smoke-water', 'fileFormat': 'Csv',
                                                     'datasetFile': str(built / 'Unreal/Plugins/XoviumSensors/TestData/dvl-current-example.csv'),
                                                     'csv': {'coordinates': 'WorldEnu', 'bStaticTime': False}}}}))
        if args.add_contact:
            model['sensors'].append(dict(enabled=True, id='smoke-contact', name='Smoke contact',
                                         type='contact', rate_hz=100, parent='base_link',
                                         pose=[0, 0, 0, 0, 0, 0], parameters={}))
        if args.add_tactile:
            model['sensors'].append(dict(enabled=True, id='smoke-tactile', name='Smoke optical tactile',
                                         type='optical_tactile', rate_hz=30, parent='base_link',
                                         pose=[0, 0, -.2, 0, 1.5707963267948966, 0], parameters={'width': 64, 'height': 64}))
        if args.add_rgbd:
            model['sensors'].append(dict(enabled=True, id='smoke-rgbd', name='Smoke RGBD',
                                         type='rgbd_camera', rate_hz=30, parent='base_link',
                                         pose=[0.85, 0, 0.15, 0, 0, 0], parameters={'width': 64, 'height': 48}))
        if args.add_segmentation:
            model['sensors'].append(dict(enabled=True, id='smoke-segmentation', name='Smoke segmentation',
                                         type='segmentation_camera', rate_hz=30, parent='base_link',
                                         pose=[0.85, 0, 0.15, 0, 0, 0], parameters={'width': 64, 'height': 48}))
        if args.add_bounding_box:
            model['sensors'].append(dict(enabled=True, id='smoke-bounding-box', name='Smoke bounding boxes',
                                         type='boundingbox_camera', rate_hz=30, parent='base_link',
                                         pose=[0.85, 0, 0.15, 0, 0, 0], parameters={'width': 64, 'height': 48}))
        if args.add_thermal:
            model['sensors'].append(dict(enabled=True, id='smoke-thermal', name='Smoke thermal',
                                         type='thermal_camera', rate_hz=30, parent='base_link',
                                         pose=[0.85, 0, 0.15, 0, 0, 0], parameters={'width': 64, 'height': 48}))
        if args.add_wide_angle:
            model['sensors'].append(dict(enabled=True, id='smoke-wide-angle', name='Smoke wide angle',
                                         type='wide_angle_camera', rate_hz=30, parent='base_link',
                                         pose=[0.85, 0, 0.15, 0, 0, 0], parameters={'width': 64, 'height': 48}))
        for add_lidar, lidar_kind in [(args.add_lidar, 'lidar'), (args.add_gpu_lidar, 'gpu_lidar')]:
            if not add_lidar:
                continue
            model['sensors'].append(dict(enabled=True, id='smoke-'+lidar_kind.replace('_','-'), name='Smoke '+lidar_kind,
                                         type=lidar_kind, rate_hz=20, parent='base_link',
                                         pose=[0.85, 0, 0.5, 0, 1.5707963267948966, 0],
                                         parameters={'horizontal_samples': 31, 'vertical_samples': 3,
                                                     'horizontal_min_angle': -.35, 'horizontal_max_angle': .35,
                                                     'vertical_min_angle': -.1, 'vertical_max_angle': .1,
                                                     'min_range': .1, 'max_range': 100, 'frame_id': 'smoke-laser'}))
        if args.add_logical:
            model['sensors'].append(dict(enabled=True, id='smoke-logical', name='Smoke logical camera',
                                         type='logical_camera', rate_hz=30, parent='base_link',
                                         pose=[-0.85, 0, 0.15, 0, 0, 0], parameters={'near': 0.05, 'far': 100, 'horizontal_fov': 1.2, 'aspect_ratio': 1.3333333333333333, 'include_owner': True}))
        if args.add_logical_audio:
            model['sensors'].append(dict(enabled=True, id='smoke-audio-source', name='Smoke audio source',
                                         type='logical_audio', rate_hz=30, parent='base_link',
                                         pose=[2, 0, 0, 0, 0, 0], parameters={'detect': False, 'emit': True,
                                         'playing': True, 'volume': .7, 'inner_radius': 1, 'falloff_distance': 8}))
            model['sensors'].append(dict(enabled=True, id='smoke-audio', name='Smoke audio detector',
                                         type='logical_audio', rate_hz=30, parent='base_link',
                                         pose=[0, 0, 0, 0, 0, 0], parameters={'volume_threshold': .1}))
        if args.add_touch:
            model['sensors'].append(dict(enabled=True, id='smoke-touch', name='Smoke contact duration',
                                         type='touch', rate_hz=30, parent='base_link', pose=[0, 0, 0, 0, 0, 0],
                                         parameters={'target': '.', 'time': .02, 'armed': True}))
        if args.add_environmental:
            model['sensors'].append(dict(enabled=True, id='smoke-environment', name='Smoke temperature probe',
                                         type='environmental_sensor', rate_hz=30, parent='base_link',
                                         pose=[.2, .1, .3, 0, 0, 0], parameters={'environment_variable': 'temperature', 'frame_id': 'smoke-temperature'}))
            model['sensors'].append(dict(enabled=True, id='smoke-wind', name='Smoke wind field probe',
                                         type='environmental_sensor', rate_hz=30, parent='base_link',
                                         pose=[0, 0, 0, 0, 0, 0], parameters={'output': 'Vector3', 'environment_variable_x': 'wind_north',
                                         'environment_variable_y': 'wind_east', 'environment_variable_z': 'wind_down', 'vector_basis': 'WorldNed', 'frame_id': 'smoke-wind'}))
        if args.environmental_csv:
            for sensor in model['sensors']:
                if sensor['id'] in ('smoke-environment', 'smoke-wind'):
                    sensor['parameters'].update(dataset_file=str(built / 'Unreal/Plugins/XoviumSensors/TestData/environmental-example.csv'),
                                                dataset_format='Csv', csv={'coordinates': 'WorldNed', 'bStaticTime': True})
        routing_args = []
        if args.route_managed:
            ids = {s['type']: s['id'] for s in model['sensors'] if s['enabled']}
            routes = dict(bEnabled=True, imuId=imu_ids[0], gpsId=ids['gps'], magnetometerId=ids['magnetometer'],
                          barometerId=ids['barometer'], airspeedId='smoke-pitot', distanceId='smoke-gpu-lidar' if args.route_distance_gpu else 'smoke-lidar',
                          distanceDeviceId=42, unavailable='Suppress')
            if args.route_optical_flow:
                routes['opticalFlowId'] = 'smoke-flow'
            route_file = runtime / 'px4-routes.json'
            route_file.write_text(json.dumps(routes, indent=2)+'\n')
            routing_args = ['-XoviumPx4SensorRoutes='+str(route_file), '-XoviumPx4RoutingTrace']
            if args.route_real_gps_denied:
                for sensor in model['sensors']:
                    if sensor['id'] == ids['gps']:
                        sensor['parameters']['real_gps'] = dict(bEnabled=True, quality='Denied')
        expected_contacts = {s['id'] for s in model['sensors'] if s['enabled'] and s['type'] == 'contact'}
        expected_native = {s['id']: s['rate_hz'] for s in model['sensors']
                           if s['enabled'] and s['type'] in ('barometer', 'airspeed', 'gps', 'magnetometer', 'dvl', 'contact', 'logical_camera', 'logical_audio', 'lidar', 'environmental_sensor', 'touch')}
        sensor_model = runtime / 'project.json'
        sensor_model.write_text(json.dumps(model, indent=2) + '\n')
        env = dict(os.environ, UE_ROOT=str(base / 'engine'), PX4_ROOT=str(installed / 'px4/source'),
                   PX4_UNREAL_CONFIG='/dev/null', XOVIUM_VEHICLE=vehicle, PX4_MAVLINK_ROUTER='0',
                   RUNTIME_DIR=str(runtime), SIM_HZ=str(hz), SIM_SPEED='1',
                   XDG_CONFIG_HOME=str(built / 'sandbox/config'), XDG_CACHE_HOME=str(built / 'sandbox/cache'),
                   XDG_DATA_HOME=str(built / 'sandbox/data'),
                   XOVIUM_UE_MODEL=f'/Game/Models/{vehicle}/{vehicle}.{vehicle}',
                   XOVIUM_UE_CAMERA_SCENE=str(base / 'models' / vehicle / 'scene.json'),
                   XOVIUM_UE_SENSOR_MODEL=str(sensor_model))
        for name in ('XOVIUM_TERRAIN_CONFIG', 'XOVIUM_UE_WORLD', 'XOVIUM_SESSION_MODEL', 'XOVIUM_SESSION_SIMULATOR'):
            env.pop(name, None)
        # Reuse the installed GPU shader cache; a fresh per-test XDG cache would
        # compile the engine's entire shader catalog before any simulation starts.
        if args.render == 'offscreen':
            for name in ('XDG_CONFIG_HOME', 'XDG_CACHE_HOME', 'XDG_DATA_HOME'):
                env.pop(name, None)
        cache_args = (['-ddc=NoZenLocalFallback', '-LocalDataCachePath=' + str(built / 'derived-data')]
                      if args.render == 'headless' else [])
        proxy = Proxy(4560 + px4_instance, 4560 + ue_instance)
        processes = []
        try:
            with (runtime / 'unreal-console.log').open('w') as uelog, (runtime / 'px4-console.log').open('w') as px4log:
                ue = subprocess.Popen(['bash', str(built / 'scripts/run_unreal.sh'), '--' + args.render, '--instance', str(ue_instance), '--hz', str(hz), '--',
                    *cache_args, *routing_args, '-notraceserver', '-traceautostart=0'],
                    env=env, stdout=uelog, stderr=subprocess.STDOUT, start_new_session=True)
                processes.append(ue)
                px4 = subprocess.Popen(['bash', str(built / 'scripts/run_px4.sh'), '-d'], env={**env, 'PX4_INSTANCE': str(px4_instance)},
                    stdout=px4log, stderr=subprocess.STDOUT, start_new_session=True)
                processes.append(px4)
                deadline = time.monotonic() + args.timeout
                while time.monotonic() < deadline:
                    if proxy.error:
                        raise RuntimeError('Transport proxy: ' + proxy.error)
                    if any(p.poll() is not None for p in processes):
                        raise RuntimeError(f'{vehicle}/{hz} process exited; see {runtime}')
                    path = runtime / f'unreal-{ue_instance}.log'
                    text = path.read_text(errors='replace') if path.exists() else ''
                    if 'PX4_SIM_FAILED' in text or 'Fatal error:' in text:
                        raise RuntimeError(f'{vehicle}/{hz} simulation failed; see {path}')
                    counts = {name: int(count) for name, count in re.findall(r'XOVIUM_IMU id=([^ ]+) samples=(\d+)', text)}
                    readings = {name: dict(kind=kind, samples=int(count), time_us=int(stamp), diagnostic=diagnostic.strip())
                                for kind, name, count, stamp, diagnostic in re.findall(
                                    r'XOVIUM_SENSOR type=(\S+) id=(\S+) samples=(\d+) time_us=(\d+) enabled=1 simulation_only=[01] diagnostic=([^\r\n]*)', text)}
                    native_ready = all(readings.get(name, {}).get('samples', 0) >= rate * 5 for name, rate in expected_native.items())
                    # UE writes the per-sensor snapshot over several log lines.
                    # Do not validate a partial snapshot while its trailing image
                    # telemetry is still being flushed by the running process.
                    extra_telemetry = [(args.route_managed, 'XOVIUM_PX4_ROUTE channel=Distance '),(args.route_optical_flow, 'XOVIUM_OPTICAL_FLOW id=smoke-flow '),(args.add_touch, 'XOVIUM_TOUCH id=smoke-touch '),
                                       (args.dvl_water_table, 'XOVIUM_DVL_MOUNT id=smoke-dvl-water '),
                                       (args.add_tactile, 'XOVIUM_TACTILE id=smoke-tactile '),
                                       (args.add_rgbd, 'XOVIUM_RGBD id=smoke-rgbd '),
                                       (args.add_segmentation, 'XOVIUM_SEGMENTATION id=smoke-segmentation '),
                                       (args.add_bounding_box, 'XOVIUM_BOUNDING_BOX id=smoke-bounding-box '),
                                       (args.add_thermal, 'XOVIUM_THERMAL id=smoke-thermal '),
                                       (args.add_wide_angle, 'XOVIUM_WIDE id=smoke-wide-angle '),
                                       (args.add_logical, 'XOVIUM_LOGICAL id=smoke-logical '),
                                       (args.add_logical_audio, 'XOVIUM_AUDIO id=smoke-audio '),
                                       (args.add_environmental, 'XOVIUM_ENVIRONMENT id=smoke-environment '),
                                       (args.add_environmental, 'XOVIUM_ENVIRONMENT id=smoke-wind '),
                                       (args.add_lidar, 'XOVIUM_LIDAR id=smoke-lidar '),
                                       (args.add_gpu_lidar, 'XOVIUM_GPU_LIDAR id=smoke-gpu-lidar ')]
                    extra_ready = all(re.search(re.escape(prefix) + r'[^\r\n]*\r?\n', text)
                                      for enabled, prefix in extra_telemetry if enabled)
                    if f'PX4_SIM_READY hz={hz:.3f}' in text and all(counts.get(name, 0) >= imu_rate * 5 for name in imu_ids) and native_ready and extra_ready:
                        assert all(not readings[name]['diagnostic'] for name in expected_native if name not in expected_contacts), readings
                        contact_readings = {name: dict(samples=int(count), available=bool(int(available)), points=int(points), force_points=int(forces), truncated=bool(int(truncated)))
                            for name, count, available, points, forces, truncated in re.findall(
                                r'XOVIUM_CONTACT id=(\S+) samples=(\d+) available=(\d) points=(\d+) force_points=(\d+) truncated=(\d)', text)}
                        assert expected_contacts.issubset(contact_readings), contact_readings
                        assert all(contact_readings[name]['available'] and not contact_readings[name]['truncated']
                                   and 0 <= contact_readings[name]['force_points'] <= contact_readings[name]['points']
                                   for name in expected_contacts), contact_readings
                        times = proxy.to_px4.hil.copy()
                        intervals = sorted(set(b - a for a, b in zip(times, times[1:])))
                        assert len(times) >= 1250 and intervals == [4000], (len(times), intervals)
                        if vehicle == 'rc_cessna':
                            assert len(proxy.from_px4.actuators) >= min(1000, int(imu_rate*3.5)), 'Flight lockstep did not exchange actuator responses'
                        factors = re.findall(r'PX4_SIM time=([\d.]+) s real_time_factor=([\d.]+)', text)
                        camera_counts = {name: int(count) for name, count in re.findall(r'XOVIUM_SENSOR type=camera id=([^ ]+) samples=(\d+)', text)}
                        if args.render == 'offscreen':
                            expected_cameras = {s['id'] for s in model['sensors'] if s['type'] == 'camera' and s['enabled']}
                            assert all(camera_counts.get(name, 0) > 0 for name in expected_cameras), camera_counts
                        tactile_readings = {name: dict(samples=int(count), capture_us=int(capture), delivery_us=int(delivery), width=int(width), height=int(height), valid_pixels=int(valid), skipped=int(skipped))
                            for name, count, capture, delivery, width, height, valid, skipped in re.findall(
                                r'XOVIUM_TACTILE id=(\S+) samples=(\d+) capture_us=(\d+) delivery_us=(\d+) width=(\d+) height=(\d+) valid_pixels=(\d+) skipped=(\d+)', text)}
                        if args.add_tactile:
                            tactile = tactile_readings['smoke-tactile']
                            assert tactile['samples'] >= 10 and tactile['width'] == 64 and tactile['height'] == 64, tactile
                            latest_physics_stamp = max(value['time_us'] for value in readings.values())
                            assert 0 < tactile['capture_us'] < tactile['delivery_us'] <= latest_physics_stamp, tactile
                            assert latest_physics_stamp - tactile['capture_us'] < 250000, tactile
                            assert 0 <= tactile['valid_pixels'] <= 62 * 62, tactile
                        rgbd_readings = {}
                        for values in re.findall(r'XOVIUM_RGBD id=(\S+) samples=(\d+) capture_us=(\d+) delivery_us=(\d+) width=(\d+) height=(\d+) color_bytes=(\d+) depth_bytes=(\d+) cloud_bytes=(\d+) color_us=(\d+) depth_us=(\d+) cloud_us=(\d+) skipped=(\d+)', text):
                            rgbd_readings[values[0]] = dict(zip(('samples','capture_us','delivery_us','width','height','color_bytes','depth_bytes','cloud_bytes','color_us','depth_us','cloud_us','skipped'),map(int,values[1:])))
                        if args.add_rgbd:
                            rgbd = rgbd_readings['smoke-rgbd']
                            assert rgbd['samples'] >= 10 and (rgbd['width'],rgbd['height']) == (64,48), rgbd
                            assert (rgbd['color_bytes'],rgbd['depth_bytes'],rgbd['cloud_bytes']) == (64*48*3,64*48*4,64*48*16), rgbd
                            assert rgbd['capture_us'] == rgbd['color_us'] == rgbd['depth_us'] == rgbd['cloud_us'] < rgbd['delivery_us'], rgbd
                            assert max(value['time_us'] for value in readings.values()) - rgbd['capture_us'] < 250000, rgbd
                        segmentation_readings = {}
                        for values in re.findall(r'XOVIUM_SEGMENTATION id=(\S+) samples=(\d+) capture_us=(\d+) delivery_us=(\d+) width=(\d+) height=(\d+) label_bytes=(\d+) color_bytes=(\d+) objects=(\d+) skipped=(\d+)', text):
                            segmentation_readings[values[0]] = dict(zip(('samples','capture_us','delivery_us','width','height','label_bytes','color_bytes','objects','skipped'),map(int,values[1:])))
                        if args.add_segmentation:
                            segmentation = segmentation_readings['smoke-segmentation']
                            assert segmentation['samples'] >= 10 and (segmentation['width'],segmentation['height']) == (64,48), segmentation
                            assert (segmentation['label_bytes'],segmentation['color_bytes']) == (64*48*3,64*48*3), segmentation
                            assert 0 < segmentation['capture_us'] < segmentation['delivery_us'], segmentation
                            assert max(value['time_us'] for value in readings.values()) - segmentation['capture_us'] < 250000, segmentation
                        bounding_box_readings = {}
                        for values in re.findall(r'XOVIUM_BOUNDING_BOX id=(\S+) samples=(\d+) capture_us=(\d+) delivery_us=(\d+) width=(\d+) height=(\d+) rgb_bytes=(\d+) boxes=(\d+) skipped=(\d+)', text):
                            bounding_box_readings[values[0]] = dict(zip(('samples','capture_us','delivery_us','width','height','rgb_bytes','boxes','skipped'),map(int,values[1:])))
                        if args.add_bounding_box:
                            boxes = bounding_box_readings['smoke-bounding-box']
                            assert boxes['samples'] >= 10 and (boxes['width'],boxes['height']) == (64,48), boxes
                            assert boxes['rgb_bytes'] == 64*48*3, boxes
                            assert 0 < boxes['capture_us'] < boxes['delivery_us'], boxes
                            assert max(value['time_us'] for value in readings.values()) - boxes['capture_us'] < 250000, boxes
                        thermal_readings = {}
                        for values in re.findall(r'XOVIUM_THERMAL id=(\S+) samples=(\d+) capture_us=(\d+) delivery_us=(\d+) width=(\d+) height=(\d+) bytes=(\d+) centre_k=([\d.]+) resolution_k=([\d.]+) skipped=(\d+)', text):
                            thermal_readings[values[0]] = dict(zip(('samples','capture_us','delivery_us','width','height','bytes'), map(int,values[1:7])), centre_k=float(values[7]), resolution_k=float(values[8]), skipped=int(values[9]))
                        if args.add_thermal:
                            thermal = thermal_readings['smoke-thermal']
                            assert thermal['samples'] >= 10 and (thermal['width'],thermal['height']) == (64,48), thermal
                            assert thermal['bytes'] == 64*48*2 and 200 < thermal['centre_k'] < 350 and abs(thermal['resolution_k']-.01) < 1e-8, thermal
                            assert 0 < thermal['capture_us'] < thermal['delivery_us'], thermal
                            assert max(value['time_us'] for value in readings.values()) - thermal['capture_us'] < 250000, thermal
                        wide_readings = {}
                        for values in re.findall(r'XOVIUM_WIDE id=(\S+) samples=(\d+) capture_us=(\d+) delivery_us=(\d+) width=(\d+) height=(\d+) bytes=(\d+) calibrated=(\d+) hfov=([\d.]+) faces=(\d+) skipped=(\d+)', text):
                            wide_readings[values[0]] = dict(zip(('samples','capture_us','delivery_us','width','height','bytes','calibrated'), map(int,values[1:8])), hfov=float(values[8]), faces=int(values[9]), skipped=int(values[10]))
                        if args.add_wide_angle:
                            wide = wide_readings['smoke-wide-angle']
                            assert wide['samples'] >= 10 and (wide['width'],wide['height']) == (64,48), wide
                            assert wide['bytes'] == 64*48*3 and wide['calibrated'] == 1 and abs(wide['hfov']-2.6) < 1e-8, wide
                            assert 0 < wide['capture_us'] < wide['delivery_us'] and wide['faces'] == 512, wide
                            assert max(value['time_us'] for value in readings.values()) - wide['capture_us'] < 250000, wide
                        lidar_readings = {}
                        for v in re.findall(r'XOVIUM_LIDAR id=(\S+) samples=(\d+) time_us=(\d+) rays=(\d+) hits=(\d+) bytes=(\d+) valid=(\d+) nearest_m=([-\d.]+)', text):
                            lidar_readings[v[0]] = dict(samples=int(v[1]), time_us=int(v[2]), rays=int(v[3]), hits=int(v[4]), bytes=int(v[5]), valid=bool(int(v[6])), nearest_m=float(v[7]))
                        if args.add_lidar:
                            lidar = lidar_readings['smoke-lidar']
                            assert lidar['samples'] == 100 and lidar['valid'] and lidar['rays'] == 93 and lidar['bytes'] == 93*18, lidar
                            assert 0 < lidar['hits'] <= 93 and .1 <= lidar['nearest_m'] <= 100, lidar
                            assert lidar['time_us'] == readings['smoke-lidar']['time_us'], lidar
                        gpu_lidar_readings = {}
                        for v in re.findall(r'XOVIUM_GPU_LIDAR id=(\S+) capture_us=(\d+) delivery_us=(\d+) faces=(\d+) skipped=(\d+)', text):
                            gpu_lidar_readings[v[0]] = dict(zip(('capture_us','delivery_us','face_size','skipped'),map(int,v[1:])))
                        if args.add_gpu_lidar:
                            lidar = lidar_readings['smoke-gpu-lidar']
                            timing = gpu_lidar_readings['smoke-gpu-lidar']
                            assert lidar['samples'] >= 10 and lidar['valid'] and lidar['rays'] == 93 and lidar['bytes'] == 93*18, lidar
                            assert 0 < lidar['hits'] <= 93 and .1 <= lidar['nearest_m'] <= 100, lidar
                            assert lidar['time_us'] == timing['capture_us'] == readings['smoke-gpu-lidar']['time_us'], (lidar,timing)
                            assert 0 < timing['capture_us'] < timing['delivery_us'] and timing['face_size'] == 128, timing
                            assert max(value['time_us'] for value in readings.values()) - timing['capture_us'] < 250000, timing
                        logical_readings = {}
                        for v in re.findall(r'XOVIUM_LOGICAL id=(\S+) samples=(\d+) time_us=(\d+) models=(\d+) valid=(\d+) owner=(\d+) owner_x=([-\d.]+) owner_y=([-\d.]+) owner_z=([-\d.]+)', text):
                            logical_readings[v[0]] = dict(samples=int(v[1]), time_us=int(v[2]), models=int(v[3]), valid=bool(int(v[4])), owner=bool(int(v[5])), owner_frd_m=list(map(float, v[6:9])))
                        if args.add_logical:
                            logical = logical_readings['smoke-logical']
                            assert logical['samples'] == 150 and logical['valid'] and logical['owner'], logical
                            assert all(abs(a-b) < 1e-6 for a,b in zip(logical['owner_frd_m'], [.85, 0, .15])), logical
                            assert logical['time_us'] == readings['smoke-logical']['time_us'], logical
                        audio_readings = {}
                        for v in re.findall(r'XOVIUM_AUDIO id=(\S+) samples=(\d+) time_us=(\d+) sources=(\d+) valid=(\d+) playing=(\d+) source_id=(\S+) own_vehicle=(\d+) level=([-\d.]+) distance_m=([-\d.]+)', text):
                            audio_readings[v[0]] = dict(samples=int(v[1]), time_us=int(v[2]), sources=int(v[3]), valid=bool(int(v[4])), playing=bool(int(v[5])), source_id=v[6], own_vehicle=bool(int(v[7])), level=float(v[8]), distance_m=float(v[9]))
                        if args.add_logical_audio:
                            audio = audio_readings['smoke-audio']
                            source = audio_readings['smoke-audio-source']
                            assert audio['samples'] == 150 and audio['valid'] and audio['sources'] == 1, audio
                            assert audio['source_id'] == 'smoke-audio-source' and audio['own_vehicle'], audio
                            assert abs(audio['level']-.6) < 1e-8 and abs(audio['distance_m']-2) < 1e-7, audio
                            assert audio['time_us'] == readings['smoke-audio']['time_us'], audio
                            assert source['playing'] and source['valid'] and source['sources'] == 0, source
                        touch_readings = {}
                        for v in re.findall(r'XOVIUM_TOUCH id=(\S+) samples=(\d+) time_us=(\d+) valid=(\d+) available=(\d+) contact=(\d+) armed=(\d+) events=(\d+) last_event_us=(-?\d+) elapsed_s=([-+\d.eE]+)', text):
                            touch_readings[v[0]] = dict(samples=int(v[1]), time_us=int(v[2]), valid=bool(int(v[3])), available=bool(int(v[4])), contact=bool(int(v[5])), armed=bool(int(v[6])), events=int(v[7]), last_event_us=int(v[8]), elapsed_s=float(v[9]))
                        if args.add_touch:
                            touch = touch_readings['smoke-touch']
                            assert 150 <= touch['samples'] <= 151 and touch['valid'] and touch['available'], touch
                            assert touch['time_us'] == readings['smoke-touch']['time_us'], touch
                            if vehicle == 'rc_cessna':
                                assert touch['events'] == 1 and not touch['armed'] and touch['elapsed_s'] > .02, touch
                                assert 0 < touch['last_event_us'] <= touch['time_us'], touch
                            else:
                                # Rover wheels use suspension ray queries; the chassis has no resting
                                # Chaos manifold. Verify absence independently with the Contact sensor.
                                assert touch['events'] == 0 and touch['armed'] and not touch['contact'], touch
                                assert touch['last_event_us'] == -1 and touch['elapsed_s'] == 0, touch
                                assert contact_readings['smoke-contact']['points'] == 0, contact_readings
                        dvl_readings = {}
                        for v in re.findall(r'XOVIUM_DVL id=(\S+) samples=(\d+) time_us=(\d+) mode=(\d+) valid=(\d+) available=(\d+) velocity=(\d+) locked=(\d+) source=(\d+) bound=(\d+) revision=(\S+) lookup_us=(-?\d+) fallbacks=(\d+) retained=(\d+) vx=([-\d.]+) vy=([-\d.]+) vz=([-\d.]+)', text):
                            dvl_readings[v[0]+':'+v[3]] = dict(zip(('samples','time_us','mode','valid','available','velocity','locked','source','bound'), map(int,v[1:10])), revision=v[10], lookup_us=int(v[11]), fallbacks=int(v[12]), retained=int(v[13]), velocity_frd_mps=list(map(float,v[14:17])))
                        if args.dvl_water_table:
                            dvl = dvl_readings['smoke-dvl-water:1']
                            mounts = re.findall(r'XOVIUM_DVL_MOUNT id=smoke-dvl-water time_us=(\d+) vx=([-\d.]+) vy=([-\d.]+) vz=([-\d.]+) qx=([-\d.]+) qy=([-\d.]+) qz=([-\d.]+) qw=([-\d.]+)', text)
                            mount = mounts[-1]
                            assert dvl['samples'] == hz*5 and all(dvl[k] for k in ('valid','available','velocity','bound')), dvl
                            assert dvl['locked'] == 4 and dvl['source'] == 1 and dvl['fallbacks'] == 0 and dvl['retained'] == 0, dvl
                            assert int(dvl['revision'],16) != 0, dvl
                            assert dvl['time_us'] == dvl['lookup_us'] == int(mount[0]) == readings['smoke-dvl-water']['time_us'], (dvl,mount)
                            seconds = dvl['time_us']*1e-6
                            # Shipped table: ENU (1+.001*t, 2+.002*t, .1+.0001*t) m/s.
                            current_ned = [2+.002*seconds, 1+.001*seconds, -(.1+.0001*seconds)]
                            relative = [float(value)-current for value,current in zip(mount[1:4],current_ned)]
                            expected = unrotate_vector(relative, list(map(float,mount[4:8])))
                            dvl['expected_frd_mps'] = expected
                            dvl['maximum_error_mps'] = max(abs(a-b) for a,b in zip(dvl['velocity_frd_mps'],expected))
                            assert dvl['maximum_error_mps'] < 1e-7, dvl
                        environmental_readings = {}
                        for v in re.findall(r'XOVIUM_ENVIRONMENT id=(\S+) samples=(\d+) time_us=(\d+) output=(\d+) valid=(\d+) units=(\S+) scalar=([-\d.]+) vx=([-\d.]+) vy=([-\d.]+) vz=([-\d.]+) x=([-\d.]+) y=([-\d.]+) z=([-\d.]+)', text):
                            environmental_readings[v[0]] = dict(samples=int(v[1]), time_us=int(v[2]), output=int(v[3]), valid=bool(int(v[4])), units='' if v[5]=='-' else v[5], scalar=float(v[6]), vector=list(map(float, v[7:10])), coordinates=list(map(float, v[10:13])))
                        if args.add_environmental:
                            for name in ('smoke-environment', 'smoke-wind'):
                                field = environmental_readings[name]
                                assert field['samples'] == 150 and field['valid'], field
                                assert field['time_us'] == readings[name]['time_us'], field
                                x, y, z = field['coordinates']
                                if name == 'smoke-environment':
                                    assert field['output'] == 0 and field['units'] == ('' if args.environmental_csv else 'K'), field
                                    assert abs(field['scalar'] - (293.15+.00005*x+.0065*z)) < 1e-7, field
                                else:
                                    assert field['output'] == 1 and field['units'] == ('' if args.environmental_csv else 'm/s'), field
                                    assert all(abs(a-b) < 1e-7 for a,b in zip(field['vector'], (4+.0001*y, 1-.0002*x, 0))), field
                        flow_readings = {}
                        if args.route_optical_flow:
                            v = re.findall(r'XOVIUM_OPTICAL_FLOW id=smoke-flow samples=(\d+) capture_us=(\d+) delivery_us=(\d+) start_us=(\d+) quality=(\d+) gyro=(\d+) valid=(\d+) skipped=(\d+)', text)[-1]
                            flow_readings = dict(zip(('samples','capture_us','delivery_us','start_us','quality','gyro','valid','skipped'),map(int,v)))
                            assert flow_readings['samples'] >= 50 and flow_readings['valid'], flow_readings
                            assert 0 <= flow_readings['start_us'] < flow_readings['capture_us'] <= flow_readings['delivery_us'], flow_readings
                            assert flow_readings['gyro'] == int(not args.flow_no_gyro), flow_readings
                        routed = verify_routing(text, proxy.to_px4.packets, args.route_real_gps_denied, args.route_optical_flow) if args.route_managed else {}
                        if args.route_managed:
                            receiver = {}
                            listener = installed / 'px4/source/build/px4_sitl_default/bin/px4-listener'
                            topics = ['sensor_accel', 'sensor_gyro', 'sensor_mag', 'sensor_baro', 'differential_pressure', 'sensor_gps', 'distance_sensor']
                            if args.route_optical_flow:
                                topics.append('sensor_optical_flow')
                            for topic in topics:
                                command = subprocess.run([str(listener), '--instance', str(px4_instance), topic, '-n', '1'],
                                                         capture_output=True, text=True, timeout=10)
                                (runtime / ('uorb-'+topic+'.txt')).write_text(command.stdout+command.stderr)
                                assert command.returncode == 0 and 'timestamp:' in command.stdout, (topic,command.stdout,command.stderr)
                                receiver[topic] = command.stdout
                            fix = int(re.search(r'fix_type:\s*(\d+)', receiver['sensor_gps'])[1])
                            assert fix <= 1 if args.route_real_gps_denied else fix >= 3, receiver['sensor_gps']
                            assert int(re.search(r'orientation:\s*(\d+)', receiver['distance_sensor'])[1]) == 25, receiver['distance_sensor']
                            routed['uorb_topics_verified'] = list(receiver)
                            routed['uorb_gps_fix'] = fix
                            if args.route_optical_flow:
                                param = installed / 'px4/source/build/px4_sitl_default/bin/px4-param'
                                command = subprocess.run([str(param), '--instance', str(px4_instance), 'show', 'SENS_FLOW_ROT'],capture_output=True,text=True,timeout=10)
                                (runtime / 'flow-rotation-param.txt').write_text(command.stdout+command.stderr)
                                assert command.returncode == 0 and re.search(r'SENS_FLOW_ROT\s*\[\d+,\d+\]\s*:\s*0\b',command.stdout), command.stdout
                                value = receiver['sensor_optical_flow']
                                assert bool(re.search(r'delta_angle_available:\s*(?:True|true|1)\b',value)) == (not args.flow_no_gyro), value
                                assert re.search(r'distance_available:\s*(?:False|false|0)\b',value), value
                                span = int(re.search(r'integration_timespan_us:\s*(\d+)',value)[1]);quality = int(re.search(r'quality:\s*(\d+)',value)[1])
                                xy = list(map(float,re.search(r'pixel_flow:\s*\[([^\]]+)\]',value)[1].split(',')))
                                # listener rounds floating values; compare to a real received
                                # packet, not an independently recomputed sensor estimate.
                                assert any(p['integration_us']==span and p['quality']==quality and all(abs(a-b)<=.0006 for a,b in zip(p['flow'],xy)) for p in proxy.to_px4.packets[114]), value
                                routed['uorb_flow_interval_us'] = span
                                routed['uorb_flow_quality'] = quality
                                routed['uorb_flow_gyro_available'] = not args.flow_no_gyro
                        result = dict(routing=routed, vehicle=vehicle, physics_hz=hz, render=args.render, environmental_source='csv' if args.environmental_csv else 'asset', imu_counts=counts, camera_counts=camera_counts,
                                      native_readings={name: readings[name] for name in expected_native}, contact_readings=contact_readings, tactile_readings=tactile_readings, rgbd_readings=rgbd_readings, segmentation_readings=segmentation_readings, bounding_box_readings=bounding_box_readings, thermal_readings=thermal_readings, wide_angle_readings=wide_readings, logical_readings=logical_readings, lidar_readings=lidar_readings, gpu_lidar_readings=gpu_lidar_readings, audio_readings=audio_readings, environmental_readings=environmental_readings, touch_readings=touch_readings,
                                      dvl_readings=dvl_readings, optical_flow_readings=flow_readings, hil_sensor_packets=len(times), hil_intervals_us=intervals,
                                      actuator_packets=len(proxy.from_px4.actuators), realtime_factors=factors,
                                      evidence=os.path.relpath(runtime, ROOT), status='passed')
                        results.append(result)
                        (output / 'results.json').write_text(json.dumps(results, indent=2) + '\n')
                        print(json.dumps(result), flush=True)
                        break
                    time.sleep(.2)
                else:
                    raise RuntimeError(f'{vehicle}/{hz} timeout; see {runtime}')
        finally:
            proxy.stopping.set()
            for process in reversed(processes):
                stop(process)
            proxy.close()
    print('All PX4 high-rate scenarios passed:', output / 'results.json', flush=True)


if __name__ == '__main__':
    main()
