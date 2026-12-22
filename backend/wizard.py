#!/usr/bin/env python3
import argparse
import json
import os
from pathlib import Path
import sys
import traceback

from assets.shared.transform.camera_streams import GAZEBO_CAMERAS, gazebo_camera
import xovium_installer as cli
from installers import real_gps
from xovium.core import Context, Error
from xovium.paths import location, validate_path
from xovium import battery, clouds, profiles, simulation_profiles, router_config
from xovium.catalog import ARDUPILOT_VERSION, QGC_VERSION, QGC_RELEASES
from xovium import px4_compatibility as compatibility

FIELDS = {'schema', 'autopilot', 'mode', 'prefix', 'jetty', 'harmonic', 'backend', 'sih',
          'flightgear', 'unreal', 'unreal_archive', 'isaac_sih', 'isaac_physx', 'qgc',
          'router', 'world', 'seed', 'gazebo_model', 'flightgear_model', 'airspeed',
          'lidar', 'camera', 'license', 'jobs'}
BOOLS = {'jetty', 'harmonic', 'sih', 'flightgear', 'unreal', 'isaac_sih', 'isaac_physx',
         'qgc', 'router', 'airspeed', 'lidar', 'camera', 'license'}


def validate_ardupilot(data, root):
    data = dict(data)
    data.setdefault('ros', False)
    fields = {'ros', 'schema', 'autopilot', 'mode', 'ardupilot_version', 'ardupilot_model', 'prefix', 'jobs',
              'jetty', 'harmonic', 'qgc', 'qgc_version', 'router', 'router_ports'}
    if 'catapult' in data: fields.add('catapult')
    if 'gazebo_real_gps' in data:
        fields.add('gazebo_real_gps')
        real_gps.validate(data['gazebo_real_gps'], data.get('jetty') or data.get('harmonic'))
    if 'clouds' in data:
        fields.add('clouds')
        data['clouds'] = clouds.validate(data['clouds'])
    if set(data) != fields or data['schema'] != 1 or data['mode'] != 'SITL':
        raise Error('Invalid ArduPilot SITL profile. Reopen the wizard.')
    if not isinstance(data['prefix'], str):
        raise Error('Choose an installation folder.')
    if data['ardupilot_version'] != ARDUPILOT_VERSION or data['ardupilot_model'] not in ('cessna', 'rover', 'iris'):
        raise Error('Choose a supported ArduPilot release and vehicle.')
    if any(type(data[k]) is not bool for k in ('jetty', 'harmonic', 'qgc', 'router', 'ros')) or type(data.get('catapult', False)) is not bool:
        raise Error('Checkbox values must be booleans.')
    if type(data['jobs']) is not int or not 1 <= data['jobs'] <= 128:
        raise Error('Build jobs must be 1..128.')
    if data['qgc_version'] not in QGC_RELEASES:
        raise Error('Select a supported QGC version.')
    if data['ros']: data['router'] = True
    return dict(data, prefix=str(validate_path(root, data['prefix'])),
                router_ports=router_config.validate(data['router_ports']))


def validate(data, root):
    if isinstance(data, dict) and data.get('autopilot') == 'ArduPilot':
        return validate_ardupilot(data, root)
    schema = data.get('schema') if isinstance(data, dict) else None
    if type(schema) is not int or schema not in range(1, 9):
        raise Error('Invalid wizard schema. Reopen the wizard and review the selection.')
    expected = FIELDS | ({'simulations'} if schema in (2, 3, 4) else set())
    if schema >= 3: expected |= {'qgc_version', 'router_ports'}
    if schema >= 4: expected.add('px4_version')
    if schema >= 5: expected.add('shared_selection')
    if schema >= 5 and 'ros' in data: expected.add('ros')
    if schema >= 6: expected.add('catapult')
    if schema >= 7: expected.add('unreal_scene')
    if schema >= 8: expected.add('battery')
    if 'clouds' in data: expected.add('clouds')
    if 'gazebo_real_gps' in data: expected.add('gazebo_real_gps')
    if 'gazebo_camera' in data:
        expected.add('gazebo_camera')
        if not isinstance(data['gazebo_camera'], str) or data['gazebo_camera'] not in GAZEBO_CAMERAS:
            raise Error('Unknown Gazebo camera selection.')
    if set(data) != expected:
        raise Error('Invalid wizard request fields; reopen the wizard and review the selection.')
    if data['autopilot'] != 'PX4' or data['mode'] != 'SITL':
        raise Error('Choose a supported PX4 or ArduPilot SITL profile.')
    if any(type(data[k]) is not bool for k in BOOLS) or type(data.get('ros', False)) is not bool or type(data.get('catapult', False)) is not bool:
        raise Error('Checkbox values must be booleans.')
    if type(data['jobs']) is not int or not 1 <= data['jobs'] <= 128:
        raise Error('Build jobs must be 1..128.')
    if type(data['seed']) is not int or not 0 <= data['seed'] <= 1000000:
        raise Error('World seed must be 0..1000000.')
    if not any(data[k] for k in ('jetty', 'harmonic', 'sih', 'flightgear', 'unreal', 'isaac_sih', 'isaac_physx')):
        raise Error('Select at least one simulator.')
    if data['backend'] not in ('jetty', 'harmonic'):
        raise Error('Unknown Gazebo backend.')
    gazebo = data['jetty'] or data['harmonic']
    if 'gazebo_real_gps' in data:
        real_gps.validate(data['gazebo_real_gps'], gazebo, data.get('px4_version', compatibility.DEFAULT))
    if not gazebo and data.get('gazebo_camera', 'enhanced') != 'enhanced':
        raise Error('Realistic cameras require a Gazebo simulator.')
    if gazebo and not data[data['backend']]:
        raise Error('The active Gazebo backend must also be checked.')
    if data['world'] not in profiles.WORLDS or data['gazebo_model'] not in profiles.MODELS:
        raise Error('Unsupported world or Gazebo model.')
    if data['flightgear_model'] not in profiles.FG_MODELS:
        raise Error('Unsupported FlightGear model.')
    for key in ('prefix', 'unreal_archive'):
        if not isinstance(data[key], str) or any(c in data[key] for c in '\r\n\0'):
            raise Error(f'Invalid {key}.')
    data = dict(data)
    if 'clouds' in data:
        data['clouds'] = clouds.validate(data['clouds'])
    if 'battery' in data:
        data['battery'] = battery.validate(data['battery'])
        if data['battery']['enabled'] and not gazebo:
            raise Error('Battery simulation requires a Gazebo simulator.')
    if data.get('ros'): data['router'] = True
    if data.get('qgc_version', QGC_VERSION) not in QGC_RELEASES:
        raise Error('Select a supported QGC version from the list.')
    if 'router_ports' in data: data['router_ports'] = router_config.validate(data['router_ports'])
    data['prefix'] = str(validate_path(root, data['prefix']))
    editor = Path(data['prefix']) / 'simulation/unreal-engine/engine/Engine/Binaries/Linux/UnrealEditor'
    if data['unreal'] and not (editor.is_file() and not data['unreal_archive']):
        archive = Path(data['unreal_archive']).expanduser()
        if not archive.is_file() or archive.suffix.lower() != '.zip':
            raise Error('Select the official Linux Unreal Engine 5.6.1 ZIP downloaded from Epic.')
        data['unreal_archive'] = str(archive.resolve())
    if (data['isaac_sih'] or data['isaac_physx']) and not data['license']:
        raise Error('The Isaac options require acceptance of the NVIDIA Omniverse license.')
    result = simulation_profiles.validate(data)
    if result.get('unreal_scene', 'off') not in ('off', 'worldwide', 'zurich', 'swiss'):
        raise Error('Unknown Unreal buildings and LiDAR selection.')
    if result.get('unreal_scene', 'off') != 'off' and (not result['unreal'] or result['world'] != 'dynamic'):
        raise Error('Buildings and LiDAR require Unreal Engine and Dynamic terrain.')
    compatibility.validate_profile(result)
    return result


def arguments(data):
    plugin_args = []
    if 'gazebo_real_gps' in data and (data['jetty'] or data['harmonic']):
        plugin_args += ['--gazebo-real-gps', data['gazebo_real_gps']]
    if 'clouds' in data:
        settings = data['clouds']
        plugin_args += ['--clouds' if settings['enabled'] else '--no-clouds',
                      '--cloud-base', str(settings['base_m']), '--cloud-height', str(settings['thickness_m']),
                      '--cloud-quality', settings['quality']]
    if data['autopilot'] == 'ArduPilot':
        args = ['install', '--prefix', data['prefix'], '--ardupilot', data['ardupilot_version'],
                '--ardupilot-model', data['ardupilot_model'], '--jobs', str(data['jobs'])]
        for checkbox, flag in [('jetty', 'gazebo-jetty'), ('harmonic', 'gazebo-harmonic'), ('router', 'mavlink-router')]:
            if data[checkbox]: args.append('--' + flag)
        if data.get('ros'): args.append('--ros')
        if 'catapult' in data: args.append('--catapult' if data['catapult'] else '--no-catapult')
        if data['qgc']: args += ['--qgc', data['qgc_version']]
        return args + plugin_args
    args = ['install', '--prefix', data['prefix'], '--px4', data.get('px4_version', compatibility.DEFAULT), '--jobs', str(data['jobs'])]
    for checkbox, flag in [('jetty', 'gazebo-jetty'), ('harmonic', 'gazebo-harmonic'),
                           ('sih', 'sih-core'), ('isaac_sih', 'sih'), ('isaac_physx', 'isaac'),
                           ('flightgear', 'flightgear'), ('qgc', 'qgc'), ('router', 'mavlink-router')]:
        if data[checkbox]:
            args.append('--' + flag)
            if checkbox == 'qgc': args.append(data.get('qgc_version', QGC_VERSION))
    if data.get('ros'): args.append('--ros')
    if data.get('catapult'):
        args.append('--gazebo-catapult' if data['jetty'] or data['harmonic'] else '--catapult')
    elif 'catapult' in data:
        args.append('--no-catapult')
    if data['jetty'] or data['harmonic']:
        args += ['--gazebo-backend', data['backend']]
        if 'gazebo_camera' in data:
            args += ['--gazebo-camera', data['gazebo_camera']]
        if data.get('battery', {}).get('enabled'): args.append('--gazebo-battery')
        if any(simulation_profiles.selected(data, name) and simulation_profiles.get(data, name)['dynamic_terrain'] for name in ('gazebo-jetty', 'gazebo-harmonic')):
            args.append('--gazebo-plugins')
    if data['unreal']:
        args += ['--unreal-engine', data['unreal_archive']]
    return args + plugin_args


def execute(data, *, dry):
    data = validate(data, cli.ROOT)
    options = cli.parser().parse_args(arguments(data) + (['--dry-run'] if dry else []))
    ctx = Context(cli.ROOT, options)
    def operation():
        plan = cli.configure(ctx, cli.selection(options))
        if data['autopilot'] == 'ArduPilot':
            # Shared tools can change without rewriting the retained PX4 model or world.
            if data['router']:
                ctx.config['wizard'].update(router=True, router_ports=data['router_ports'])
            if data['qgc']:
                ctx.config['wizard'].update(qgc=True, qgc_version=data['qgc_version'])
        else:
            # Clouds are shared with ArduPilot and stored at workspace scope.
            selection = {k: v for k, v in data.items() if k != 'clouds'}
            ctx.config['wizard'] = profiles.merge_selection(ctx.config.get('wizard', {}), selection)
        # Global choices apply to all retained components, including CLI installs.
        plan = simulation_profiles.configure_shared(ctx.config)
        print('Wizard profile: ' + json.dumps(data, sort_keys=True), flush=True)
        if ctx.state.get('components'):
            print('Existing components are retained; unchecked boxes do not uninstall previous selections.', flush=True)
        cli.install_plan(ctx, plan)
        if not dry:
            print(f"Ready. Launch with: {ctx.storage}/scripts/run.sh", flush=True)
    if dry:
        operation()
    else:
        with ctx.locked():
            operation()


def main():
    parser = argparse.ArgumentParser()
    modes = parser.add_mutually_exclusive_group(required=True)
    modes.add_argument('--defaults', action='store_true')
    modes.add_argument('--model-info', action='store_true')
    modes.add_argument('--edit-world', action='store_true')
    modes.add_argument('--edit-model', choices=('cessna', 'rover'))
    parser.add_argument('--prefix', help='Installation path for model information/editing')
    modes.add_argument('--preview', metavar='REQUEST')
    modes.add_argument('--install', metavar='REQUEST')
    modes.add_argument('--uninstall', action='store_true')
    modes.add_argument('--uninstall-preview', action='store_true')
    options = parser.parse_args()
    if options.edit_world:
        from installers.ardupilot import edit_world
        edit_world(cli.ROOT, options.prefix)
        return 0
    if options.prefix and not (options.model_info or options.edit_model):
        parser.error('--prefix is used with --model-info or --edit-model')
    if options.model_info or options.edit_model:
        from xovium import model_library
        data = (model_library.edit(cli.ROOT, options.edit_model, options.prefix) if options.edit_model
                else model_library.info(cli.ROOT, options.prefix))
        model_library.print_info(data)
    elif options.defaults:
        prefix = location(cli.ROOT)
        print(prefix)
        accepted = False
        for name in ('wizard.env', 'local.env'):
            settings = prefix / 'scripts' / name
            if settings.is_file():
                for line in settings.read_text().splitlines():
                    value = line.strip().removeprefix('export ')
                    if value in ('OMNI_KIT_ACCEPT_EULA=YES', 'OMNI_KIT_ACCEPT_EULA=NO'):
                        accepted = value.endswith('=YES')
        print('accepted' if accepted else 'not-accepted')
        state_path = prefix / 'state.json'
        state = json.loads(state_path.read_text()) if state_path.is_file() else {}
        print(state.get('config', {}).get('qgc_version', QGC_VERSION))
        for port in router_config.read(prefix / 'tools/mavlink-router/main.conf').values(): print(port)
        print(state.get('config', {}).get('px4_version', compatibility.DEFAULT))
        print('installed' if state.get('components', {}).get('px4') else 'new')
        shared = state.get('config', {}).get('wizard', {}).get('shared_selection', {})
        for key, default in [('world', 'baylands'), ('model', 'rc_cessna'), ('model_path', ''), ('model_base', 'rc_cessna')]:
            print(shared.get(key, default))
        config = state.get('config', {})
        print(config.get('ardupilot_model', 'rc_cessna'))
        for distro in ('harmonic', 'jetty'):
            print(int('ardupilot-gazebo-' + distro in config.get('requested', [])))
        for tool in ('mavlink-router', 'ros'):
            print(int(tool in config.get('requested', [])))
        print('catapult' if state.get('config', {}).get('wizard', {}).get('catapult', False) else 'no-catapult')
        print('catapult' if config.get('ardupilot_catapult') else 'no-catapult')
        print(state.get('config', {}).get('wizard', {}).get('unreal_scene', 'off'))
        print(gazebo_camera(state.get('config', {})))
        pack = battery.validate(state.get('config', {}).get('wizard', {}).get('battery', {}))
        print(int(pack['enabled']), pack['chemistry'], pack['cells'],
              *(pack[k] for k in battery.DEFAULTS if k not in ('enabled', 'chemistry', 'cells', 'ocv_curve')))
        print(pack['ocv_curve'])
        settings = clouds.validate(config.get('clouds', {}))
        print(int(settings['enabled']), settings['base_m'], settings['thickness_m'],
              settings['quality'], int(bool(clouds.installed_simulators(state))))
        print(real_gps.mode(config), real_gps.mode(config, ardupilot=True))
    elif options.uninstall or options.uninstall_preview:
        return cli.main(['uninstall'] + (['--dry-run'] if options.uninstall_preview else []))
    else:
        request = Path(options.preview or options.install)
        if request.stat().st_size > 131072:
            raise Error('Wizard request is too large.')
        execute(json.loads(request.read_text()), dry=bool(options.preview))
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (Error, OSError, ValueError, TypeError) as exc:
        print(f'Error: {exc}', file=sys.stderr, flush=True)
        sys.exit(1)
    except KeyboardInterrupt:
        print('Stopped. Completed components are recorded. Review and start again to resume.', flush=True)
        sys.exit(130)
