#!/usr/bin/env python3
"""Build a session-only SDF and launch ArduPilot without touching PX4 exports."""
import argparse
import json
import math
import os
import runpy
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
import zipfile

PREFIX = Path(__file__).resolve().parents[2]
VEHICLES = {
    'rc_cessna': ('cessna', 'arduplane', 'plane', ['models/plane.parm']),
    'r1_rover': ('rover', 'ardurover', 'rover-skid', ['default_params/rover.parm', 'default_params/rover-skid.parm']),
    'iris': (None, 'arducopter', 'x', ['default_params/copter.parm', 'default_params/copter-X.parm']),
}
SIMULATORS = ('ardupilot', 'ardupilot-gazebo-harmonic', 'ardupilot-gazebo-jetty')


def project(prefix, key):
    folder = VEHICLES[key][0]
    if not folder:
        return None, {}
    bundle = prefix / 'shared/models' / folder / 'model.xovmodel'
    with zipfile.ZipFile(bundle) as archive:
        infos = [item for item in archive.infolist() if item.filename == 'project.json']
        if len(infos) != 1 or infos[0].file_size > 16 * 1024**2:
            raise ValueError(f'Invalid project.json in {bundle}')
        doc = json.loads(archive.read(infos[0]))
    if (not isinstance(doc, dict) or doc.get('format') != 'xovium-model' or doc.get('version') != 1
            or doc.get('vehicle') not in ('custom', 'fixed-wing' if folder == 'cessna' else 'rover')):
        raise ValueError(f'Incompatible {folder} project')
    return bundle, doc


def system_id(document):
    settings = document.get('ardupilot', {})
    if not isinstance(settings, dict):
        raise ValueError('Invalid ArduPilot model settings')
    result = settings.get('system_id', 1)
    if type(result) is not int or not 1 <= result <= 255:
        raise ValueError('ArduPilot system ID must be an integer from 1 to 255')
    return result


def world_settings(path):
    if path.is_symlink() or path.stat().st_size > 16 * 1024**2:
        raise ValueError('Expected a regular SITL world up to 16 MiB')
    root = ET.parse(path).getroot()
    if root.tag != 'sdf' or len(root.findall('world')) != 1:
        raise ValueError('Expected one SITL world')
    world = root.find('world')
    geo = world.find('spherical_coordinates')
    if geo is None or geo.findtext('world_frame_orientation', 'ENU') != 'ENU' or float(geo.findtext('heading_deg', '0')) != 0:
        raise ValueError('ArduPilot needs an ENU world with heading_deg 0')
    lat, lon, alt = [float(geo.findtext(k, 'nan')) for k in ('latitude_deg', 'longitude_deg', 'elevation')]
    if not (-90 <= lat <= 90 and -180 <= lon <= 180 and -1000 <= alt <= 100000):
        raise ValueError('Invalid SITL location or elevation')
    frames = world.findall("frame[@name='xovium_spawn']")
    if len(frames) != 1 or frames[0].get('attached_to') or frames[0].find('pose') is None or frames[0].find('pose').attrib:
        raise ValueError('Use one world-relative xovium_spawn frame with a pose in radians')
    pose = list(map(float, frames[0].findtext('pose').split()))
    if len(pose) != 6 or any(pose[:5]) or not math.isfinite(pose[5]):
        raise ValueError('Spawn at the origin with a finite yaw')
    heading = (90 - math.degrees(pose[5])) % 360
    return root, f'{lat:.8f},{lon:.8f},{alt:.3f},{heading:.4f}', pose[5]


def home_declination(source, home):
    """Seed native yaw alignment before GPS supplies the automatic declination."""
    lat, lon = map(float, home.split(',')[:2])
    # Use the magnetic tables bundled with this SITL build. The lookup excludes
    # the upper grid edges, which are valid coordinates in the world editor.
    module = source / 'modules/mavlink/pymavlink/mavextra.py'
    if not module.is_file():
        raise ValueError(f'Missing ArduPilot magnetic tables at {module}. Repair the ArduPilot installation.')
    lookup = runpy.run_path(str(module))['get_mag_field_ef']
    field = lookup(min(lat, math.nextafter(90, 0)), min(lon, math.nextafter(180, 0)))
    if not field or not math.isfinite(field[0]):
        raise ValueError('No magnetic declination for the SITL home')
    return math.radians(field[0])


def fields(element, **values):
    for name, value in values.items():
        ET.SubElement(element, name).text = str(value)


def bridge(model, document, key):
    """Match the two supplied FLU models to ArduPilot's default servo functions."""
    selected = document.get('ardupilot', {}).get('imu_id')
    sensor = next((s for s in document['sensors'] if s['type'] == 'imu' and s['enabled']
                   and (not selected or s['id'] == selected)), None)
    if not sensor:
        raise ValueError('Select an enabled IMU in Vehicle settings before using Gazebo')
    # ArduPilotPlugin transforms the link pose, but forwards accelerometer
    # and gyro readings unchanged. Rotate only the selected FLU sensor into
    # forward-right-down axes in this session's export.
    imu = next((node for link in model.findall('link') if link.get('name') == sensor['parent']
                for node in link.findall('sensor') if node.get('type') == 'imu'
                and node.get('name') == sensor['name']), None)
    if imu is None:
        raise ValueError('Selected IMU missing from the Gazebo export')
    pose = list(sensor['pose'])
    pose[3] += math.pi
    imu_pose = imu.find('pose')
    if imu_pose is None:
        imu_pose = ET.SubElement(imu, 'pose')
    imu_pose.text = ' '.join(map(str, pose))
    for plugin in list(model.findall('plugin')):
        name = plugin.get('name', '').split('::')[-1]
        if name in ('JointController', 'JointPositionController', 'MulticopterMotorModel', 'ArduPilotPlugin'):
            model.remove(plugin)
    ap = ET.SubElement(model, 'plugin', name='ArduPilotPlugin', filename='ArduPilotPlugin')
    fields(ap, fdm_addr='127.0.0.1', fdm_port_in=9002, lock_step=1, no_time_sync=1,
           imuName=sensor['parent'] + '::' + sensor['name'])
    for tag, yaw in [('modelXYZToAirplaneXForwardZDown', 0), ('gazeboXYZToNED', 90)]:
        ET.SubElement(ap, tag, degrees='true').text = f'0 0 0 180 0 {yaw}'
    joints = {joint.get('name') for joint in model.findall('joint')}

    def control(joint, channel, kind, scale, offset=-.5, servo_min=1000, servo_max=2000, **kwargs):
        if joint not in joints:
            raise ValueError('Missing ArduPilot adapter joint ' + joint)
        node = ET.SubElement(ap, 'control', channel=str(channel))
        fields(node, jointName=joint, type=kind, multiplier=scale, offset=offset,
               servo_min=servo_min, servo_max=servo_max, useForce=int(kind == 'POSITION'), **kwargs)

    if key == 'r1_rover':
        # R1 carries SDF 1.6 wheel axes into the editor's SDF 1.11 export.
        # Preserve their reference frame using the current SDF attribute.
        for axis in model.findall('joint/axis'):
            legacy = axis.find('use_parent_model_frame')
            if legacy is not None:
                xyz = axis.find('xyz')
                if xyz is not None and (legacy.text or '').strip().lower() in ('true', '1'):
                    xyz.attrib.setdefault('expressed_in', '__model__')
                axis.remove(legacy)
        # Skid steering uses SERVO1 on the left and SERVO3 on the right.
        # The right wheel axes in R1 point along -Y.
        for index in range(4):
            left = index < 2
            control(f'motor_{index}', 0 if left else 2, 'VELOCITY', 120 if left else -120)
    else:
        position = dict(p_gain=10, cmd_max=2.5, cmd_min=-2.5)
        control('servo_0', 0, 'POSITION', -1.04, **position)
        control('servo_1', 0, 'POSITION', 1.04, **position)
        # Map ArduPlane's elevator PWM endpoints to the Cessna joint's
        # full +/-0.78 rad travel so it can flare at low airspeed.
        control('servo_2', 1, 'POSITION', 1.56, servo_min=1100, servo_max=1900, **position)
        control('rudder_joint', 3, 'POSITION', 1.04, **position)
        # ArduPilot publishes a scalar. Use the stock Gazebo axial thruster
        # on the Cessna's propeller joint, matching its 12 N peak thrust.
        joint = 'rotor_puller_joint'
        control(joint, 2, 'COMMAND', 12, 0, cmd_topic=f'/model/{key}/joint/{joint}/cmd_thrust')
        motor = ET.SubElement(model, 'plugin', name='gz::sim::systems::Thruster', filename='gz-sim-thruster-system')
        fields(motor, joint_name=joint, fluid_density=1.2041, thrust_coefficient=.12,
               propeller_diameter=.3, velocity_control='true', min_thrust_cmd=0, max_thrust_cmd=12)


def catapult_plugin(prefix, simulator, sysid, port):
    base = prefix / 'ardupilot' / simulator.removeprefix('ardupilot-')
    plugin = ET.parse(base / 'bridge/catapult-plugin.sdf').getroot()
    if plugin.tag != 'plugin' or plugin.get('name') != 'custom::CatapultSystem':
        raise ValueError('Invalid ArduPilot Gazebo catapult configuration')
    plugin.find('mavlink_system_id').text = str(sysid)
    plugin.find('mavlink_udp_port').text = str(port)
    return plugin


def prepare_world(prefix, session, root, key, bundle, doc, yaw, catapult=None, real_gps='off'):
    # A clouds-only upgrade can keep an older PX4 model helper.
    if real_gps != 'off':
        if __package__:
            from .gazebo_model import add_real_gps
        else:
            from gazebo_model import add_real_gps
    world = root.find('world')
    include = ET.SubElement(world, 'include')
    height = {'rc_cessna': .246, 'r1_rover': .1, 'iris': .195}[key]
    fields(include, pose=f'0 0 {height} 0 0 {yaw}')
    if key == 'iris' and real_gps != 'off':
        # Iris has a nested vehicle. Mount the receiver on the inner model
        # and retain the upstream controller and scoped IMU names.
        models = prefix / 'ardupilot/gazebo/models'
        vehicle = ET.parse(models / 'iris_with_standoffs/model.sdf')
        add_real_gps(vehicle.getroot(), real_gps)
        vehicle.write(session / 'iris.sdf', encoding='utf-8', xml_declaration=True)
        controller = ET.parse(models / 'iris_with_ardupilot/model.sdf')
        controller.find('model/include/uri').text = (session / 'iris.sdf').as_uri()
        controller.write(session / 'controller.sdf', encoding='utf-8', xml_declaration=True)
        fields(include, uri=(session / 'controller.sdf').as_uri())
    elif key == 'iris':
        fields(include, uri='model://iris_with_ardupilot')
    else:
        target = session / 'vehicle'
        tool = prefix / 'tools/xovium-model-editor/run.sh'
        with tempfile.TemporaryDirectory(dir=session) as tmp:
            for args in (['import', bundle], ['export', '--target', 'gazebo', '--output', target]):
                result = subprocess.run([tool, '--cli', *args, '--workspace', Path(tmp) / 'project'],
                                        text=True, stdout=subprocess.PIPE)
                if result.returncode:
                    raise ValueError('Model conversion failed: ' + result.stdout[:1000])
        path = target / 'model.sdf'
        sdf = ET.parse(path)
        model = sdf.getroot().find('model')
        model.set('name', key)
        bridge(model, doc, key)
        if real_gps != 'off':
            add_real_gps(sdf.getroot(), real_gps)
        if key == 'rc_cessna' and catapult is not None:
            model.append(catapult)
        sdf.write(path, encoding='utf-8', xml_declaration=True)
        fields(include, uri=path.as_uri())
        # Preserve native sensor systems required by the exported bundle.
        systems = ET.parse(target / 'world-systems.sdf').getroot().find('world')
        present = {p.get('name') for p in world.findall('plugin')}
        for plugin in systems.findall('plugin'):
            if plugin.get('name') not in present:
                world.append(plugin)
    ET.ElementTree(root).write(session / 'world.sdf', encoding='utf-8', xml_declaration=True)


def gazebo_messages(session, distro, directory=Path('/usr/share/gz/protos'), *, env=None):
    # Harmonic and Jetty install incompatible descriptors into one search path.
    # Isolate them per launch without changing the packages or other simulators.
    if env is None:
        env = os.environ
    if env.get('GZ_MSGS_INSTALL_PREFIX'):
        return
    version = 10 if distro == 'harmonic' else 12
    descriptor = directory / f'gz-msgs{version}.gz_desc'
    if descriptor.is_file() and len(list(directory.glob('gz-msgs*.gz_desc'))) > 1:
        target = session / 'share/gz/protos' / descriptor.name
        target.parent.mkdir(parents=True, exist_ok=True)
        if not target.exists():
            target.symlink_to(descriptor)
        env['GZ_MSGS_INSTALL_PREFIX'] = str(session)


def telemetry_port(env):
    router = env.get('PX4_MAVLINK_ROUTER') == '1'
    port = int(env.get('XOVIUM_ROUTER_PX4_PORT' if router else 'XOVIUM_AP_GCS_PORT', '14550'))
    if not 1024 <= port <= 65535:
        raise ValueError('MAVLink UDP destination must be 1024..65535')
    return port


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('prepare', 'check', 'run'))
    parser.add_argument('simulator', choices=SIMULATORS)
    args = parser.parse_args()
    key = os.environ['XOVIUM_SESSION_MODEL']
    simulator = os.environ['XOVIUM_SESSION_SIMULATOR']
    if key not in VEHICLES or simulator not in SIMULATORS:
        raise ValueError('Unknown ArduPilot model or simulator')
    ap = PREFIX / 'ardupilot'
    source = ap / 'source'
    _, binary, frame, defaults = VEHICLES[key]
    gazebo = simulator != 'ardupilot'
    if args.action != 'run':
        bundle, doc = project(PREFIX, key)
        sysid = system_id(doc)
        root, home, yaw = world_settings(PREFIX / 'shared/worlds/sitl/world.sdf')
        port = telemetry_port(os.environ)
        settings = json.loads((PREFIX / 'state.json').read_text())['config']
        launch = key == 'rc_cessna' and settings.get('ardupilot_catapult', False)
        print(f'{binary} | {"JSON" if gazebo else frame} | home {home} | system {sysid} | UDP 127.0.0.1:{port}',
              file=sys.stderr)
        if args.action == 'prepare':
            session = Path(os.environ['XOVIUM_SESSION_LOG_DIR'])
            config = dict(home=home, port=port, sysid=sysid, catapult=launch)
            if gazebo:
                plugin = None
                if launch:
                    # Keep SERIAL0 for QGC/router. The simulator gets its own
                    # local heartbeat output with this model's actual system ID.
                    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver:
                        receiver.bind(('127.0.0.1', 0))
                        config['catapult_port'] = receiver.getsockname()[1]
                    plugin = catapult_plugin(PREFIX, simulator, sysid, config['catapult_port'])
                prepare_world(PREFIX, session, root, key, bundle, doc, yaw, plugin,
                              settings.get('ardupilot_real_gps', 'off'))
            (session / 'sitl.json').write_text(json.dumps(config))
        print(sysid)
        return
    session = Path(os.environ['XOVIUM_SESSION_LOG_DIR'])
    if args.simulator != 'ardupilot':
        distro = args.simulator.split('-')[-1]
        gazebo_messages(session, distro)
        major, physics, renderer = ('8', 7, 'gz-rendering8') if distro == 'harmonic' else ('10', 9, 'gz-rendering')
        system = '/usr/lib/x86_64-linux-gnu'
        engines = f'{system}/gz-rendering-{major}/engine-plugins'
        # Both Gazebo releases provide an unversioned ogre2 library. Select the
        # exact ABI for both the camera server and GUI when they coexist.
        plugins = ap / f'gazebo-{distro}/plugins'
        os.environ.update(GZ_SIM_SYSTEM_PLUGIN_PATH=f'{ap}/build-{distro}:{plugins}/catapult/build:{plugins}/real-gps/build:{system}/gz-sim-{major}/plugins',
                          GZ_SIM_PHYSICS_ENGINE_PATH=f'{system}/gz-physics-{physics}/engine-plugins',
                          GZ_SIM_RESOURCE_PATH=f'{ap}/gazebo/models:{session}/vehicle',
                          GZ_RENDERING_PLUGIN_PATH=engines, GZ_SIM_RENDER_ENGINE_PATH=engines)
        world = session / 'world.sdf'
        if os.environ.get('XOVIUM_CLOUDS') == '1':
            from xovium_clouds import configure
            # Use the same session-local SDF adapter without changing the
            # ArduPilot session identity or the vehicle's native JSON bridge.
            share = 'gz-sim8' if distro == 'harmonic' else 'gz-sim'
            env = dict(os.environ, XOVIUM_SESSION_SIMULATOR='gazebo-' + distro,
                       PX4_GZ_WORLDS=str(session), PX4_GZ_WORLD='world',
                       PX4_GZ_SERVER_CONFIG=f'/usr/share/gz/{share}/server.config')
            configure(PREFIX, 'px4-gazebo', [], [], env)
            world = Path(env['PX4_GZ_WORLDS']) / 'world.sdf'
            for name in ('GZ_SIM_SYSTEM_PLUGIN_PATH', 'GZ_GUI_PLUGIN_PATH'):
                os.environ[name] = env[name]
        flags = ['-s', '--headless-rendering'] if os.environ.get('HEADLESS') == '1' else []
        os.execvp('gz', ['gz', 'sim', '--force-version', major, '--render-engine', f'{engines}/lib{renderer}-ogre2.so',
                         '-r', '-v', '3', *flags, str(world)])
    config = json.loads((session / 'sitl.json').read_text())
    launch = key == 'rc_cessna' and config.get('catapult')
    os.environ['XOVIUM_CATAPULT'] = '1' if launch and not gazebo else '0'
    serial1 = f"udpclient:127.0.0.1:{config['catapult_port']}" if launch and gazebo else 'none'
    if gazebo and key == 'iris':
        defaults = [defaults[0], 'default_params/gazebo-iris.parm']
    # Persistent parameters are isolated per vehicle and physics engine.
    directory = PREFIX / 'runtime/ardupilot' / simulator / key
    if os.environ.get('XOVIUM_AP_EPHEMERAL') == '1':
        # Keep test parameters, missions and logs separate from normal sessions.
        directory = session / 'sitl'
    directory.mkdir(parents=True, exist_ok=True)
    os.chdir(directory)
    executable = str(source / 'build/sitl/bin' / binary)
    params = ','.join(str(source / 'Tools/autotest' / file) for file in defaults)
    if key == 'r1_rover':
        rover = 'ardupilot-gazebo-rover.parm' if gazebo else 'ardupilot-rover.parm'
        params += ',' + str(PREFIX / 'scripts/lib' / rover)
    if gazebo and key == 'rc_cessna':
        params += ',' + str(PREFIX / 'scripts/lib/ardupilot-gazebo-cessna.parm')
    if not gazebo:
        # Session defaults preserve saved parameters and COMPASS_AUTODEC.
        compass = session / f'{key}.parm'
        compass.write_text(f"COMPASS_DEC {home_declination(source, config['home']):.10f}\n")
        params += ',' + str(compass)
    if gazebo and key == 'iris':
        # No IR-LOCK sensor. Keep the synthetic sonar relative to the Gazebo
        # launch surface. Terrain tiles sent by a GCS can be tens of metres
        # below an edited world and make Guided takeoff look like a descent.
        iris = session / 'iris.parm'
        # The JSON backend has no motor mask. Mark outputs 1-4 so SITL's
        # battery model computes current and voltage sag from motor demand.
        iris.write_text('PLND_ENABLED 0\nSIM_TERRAIN 0\nSIM_VIB_MOT_MASK 15\n')
        params += ',' + str(iris)
    # SERIAL0 is the single telemetry link, both direct and through the router.
    # ArduCopter otherwise sends heartbeats but no sensor data until a GCS asks.
    params += ',' + str(PREFIX / 'scripts/lib/ardupilot-telemetry.parm')
    os.execv(executable, [executable, '-S', '--model', 'JSON' if gazebo else frame,
                         '--defaults', params, '--home', config['home'], '--sysid', str(config['sysid']),
                         '--serial0', f"udpclient:127.0.0.1:{config['port']}", '--serial1', serial1, '--serial2', 'none'])


if __name__ == '__main__':
    try:
        main()
    except (ValueError, KeyError, OSError, ET.ParseError, subprocess.CalledProcessError, zipfile.BadZipFile) as exc:
        sys.exit(f'ArduPilot session failed: {exc}')
