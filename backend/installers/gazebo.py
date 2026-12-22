import os
from pathlib import Path

from assets.shared.transform.camera_streams import gazebo_camera, streamer_attributes
from installers.px4 import paths, environment
from xovium.core import Error
from xovium.layout import simulator
from xovium.terrain_sources import GAZEBO_BUILD, GAZEBO_SOURCE, install_source


def resources(ctx, distro):
    base = simulator(ctx, f"gazebo-{distro}")
    from xovium import model_tool
    model_tool.adopt(ctx)
    portable = model_tool.portable_keys(ctx)
    source, _ = paths(ctx)
    for model in sorted((source / 'Tools/simulation/gz/models').iterdir()):
        if model.name != '.git' and model.name not in portable:
            ctx.copy_tree(model, f'simulation/gazebo-{distro}/models/{model.name}', omit=('.git',))
    ctx.copy_tree(source / 'Tools/simulation/gz/worlds', f'simulation/gazebo-{distro}/worlds', omit=('.git',))
    from xovium.px4_compatibility import release
    server = source / "src/modules/simulation/gz_bridge/server.config"
    if release(ctx.config.get('px4_version', '1.16.0'))['legacy_models']:
        server = ctx.assets / 'patches/px4-1.15-server.config'
    ctx.copy_tree(server, f"simulation/gazebo-{distro}/bridge/server.config")
    from xovium.gazebo_cameras import configure_file, configure_model_file
    for model in (source / 'Tools/simulation/gz/models').glob('*/model.sdf'):
        if model.parent.name not in portable:
            configure_model_file(ctx, base / 'models' / model.parent.name / 'model.sdf')
    configure_file(ctx, base / 'bridge/server.config')
    for world in (source / 'Tools/simulation/gz/worlds').glob('*.sdf'):
        configure_file(ctx, base / 'worlds' / world.name)
    if distro == ctx.config["backend"]:
        built = source / "build/px4_sitl_default/src/modules/simulation/gz_plugins"
        for library in built.rglob("*.so"):
            ctx.copy_tree(library, f"simulation/gazebo-{distro}/plugins/px4/{library.name}")
    return base


def gazebo_environment(ctx, distro):
    base = ctx.prefix / f"simulation/gazebo-{distro}"
    major, physics = (8, 7) if distro == "harmonic" else (10, 9)
    system = "/usr/lib/x86_64-linux-gnu"
    plugin_path = ":".join(str(base / path) for path in ("plugins/px4", f"plugins/{camera_folder(ctx)}/build",
                             f"plugins/terrain/{GAZEBO_BUILD}", "plugins/terrain/build", "plugins/catapult/build",
                             "plugins/battery/build", "plugins/real-gps/build"))
    plugin_path += f":{system}/gz-sim-{major}/plugins"
    env = {"PX4_GZ_MODELS": base / "models", "PX4_GZ_WORLDS": base / "worlds",
            "PX4_GZ_PLUGINS": base / "plugins/px4", "PX4_GZ_SERVER_CONFIG": base / "bridge/server.config",
            "GZ_SIM_RESOURCE_PATH": f"{base}/models:{base}/worlds",
            "GZ_SIM_SYSTEM_PLUGIN_PATH": plugin_path, "GZ_SIM_SERVER_CONFIG_PATH": base / "bridge/server.config",
            "GZ_RENDERING_PLUGIN_PATH": f"{system}/gz-rendering-{major}/engine-plugins",
            "GZ_SIM_RENDER_ENGINE_PATH": f"{system}/gz-rendering-{major}/engine-plugins",
            "GZ_SIM_PHYSICS_ENGINE_PATH": f"{system}/gz-physics-{physics}/engine-plugins"}
    descriptors = base / 'plugins/battery/build'
    if ctx.config.get('wizard', {}).get('battery', {}).get('enabled') or (descriptors / 'share/gz/protos').is_dir():
        env['GZ_MSGS_INSTALL_PREFIX'] = descriptors
    elif (base / 'bridge/share/gz/protos').is_dir():
        env['GZ_MSGS_INSTALL_PREFIX'] = base / 'bridge'
    return env


def launchers(ctx, distro):
    major, transport, msgs = (8, 13, 10) if distro == "harmonic" else (10, 15, 12)
    selector = ctx.managed(f"simulation/gazebo-{distro}/bridge/gz")
    selector.parent.mkdir(parents=True, exist_ok=True)
    contents = (ctx.assets / "runtime/gazebo-selector.sh.in").read_text()
    values = {"SIM_MAJOR": major, "TRANSPORT_MAJOR": transport, "MSGS_MAJOR": msgs,
              "ENGINE_DIRECTORY": f"/usr/lib/x86_64-linux-gnu/gz-rendering-{major}/engine-plugins",
              "RENDERING_PREFIX": "gz-rendering8" if distro == "harmonic" else "gz-rendering"}
    for key, value in values.items():
        contents = contents.replace("@" + key + "@", str(value))
    selector.write_text(contents)
    selector.chmod(0o755)
    # Harmonic and Jetty can put incompatible message schemas in /usr/share/gz.
    # Keep one descriptor per bridge even if no battery plugin was selected.
    descriptor = Path(f'/usr/share/gz/protos/gz-msgs{msgs}.gz_desc')
    if descriptor.is_file():
        ctx.copy_tree(descriptor, f'simulation/gazebo-{distro}/bridge/share/gz/protos/{descriptor.name}')
    launcher = ctx.launcher(f"gazebo-{distro}", [selector, "sim"], gazebo_environment(ctx, distro))
    return [selector, launcher]


def install(ctx, distro):
    cameras = camera_for(ctx, distro)
    resources(ctx, distro)
    result = launchers(ctx, distro)
    ctx.run(result[0], "sim", "--versions")
    result.extend(cameras)
    if distro == ctx.config["backend"]:
        result.append(px4_launcher(ctx))
    return result


def px4_launcher(ctx):
    source, _ = paths(ctx)
    backend = ctx.config["backend"]
    env = environment(ctx)
    env.pop("DONT_RUN", None)
    env["PATH"] = f"{ctx.prefix}/simulation/gazebo-{backend}/bridge:" + env["PATH"]
    env.update(gazebo_environment(ctx, backend))
    env.update(catapult_environment(ctx))
    env.update(battery_environment(ctx, backend))
    env['XOVIUM_GAZEBO_REAL_GPS'] = ctx.config.get('wizard', {}).get('gazebo_real_gps', 'off')
    env["PX4_SIM_MODEL"] = "gz_rc_cessna"
    env["GZ_IP"] = "127.0.0.1"
    env["PX4_GZ_WORLD"] = "default"
    if ctx.config["plugins"]:
        env["PX4_GZ_WORLD"] = "xovium_terrain"
    if ctx.config.get("wizard"):
        from xovium.profiles import gazebo_settings
        env.update(gazebo_settings(ctx, ctx.config["wizard"]))
    build = source / "build/px4_sitl_default"
    return ctx.launcher("px4-gazebo", ["bash", ctx.prefix / "scripts/lib/px4-console.sh",
                                      build / "bin/px4", build / "etc", "-w", build / "rootfs"], env)


def plugins(ctx):
    from xovium.simulation_profiles import get, selected
    wizard = ctx.config.get('wizard', {})
    backends = [d for d in ('jetty', 'harmonic') if selected(wizard, 'gazebo-' + d) and get(wizard, 'gazebo-' + d)['dynamic_terrain']]
    if not backends:
        backends = [ctx.config['backend']]
    outputs = []
    for distro in backends:
        outputs.extend(plugins_for(ctx, distro))
    return outputs


def plugins_for(ctx, backend):
    resources(ctx, backend)
    return camera_for(ctx, backend) + terrain_for(ctx, backend)


ENHANCED = ('gz-gstreamer-enhanced-camera-plugin', 'v0.3.0', '6a2ab847fae0629b222867c09c19ca0cc77d6fdd')
REALISTIC = ('gz-gstreamer-realistic-camera-plugin', 'v0.4.0', '9686921ce049c811d6b4bbec99e5d11f3cd4c2ac')


def camera_folder(ctx):
    # Keep the existing Enhanced checkout and its CMake cache when switching.
    return 'camera' if gazebo_camera(ctx.config) == 'enhanced' else 'camera-realistic'


def camera_source(ctx):
    name, tag, commit = ENHANCED if gazebo_camera(ctx.config) == 'enhanced' else REALISTIC
    sibling = ctx.root.parent / name
    # Clone the pinned tag. Never build from the user's working tree.
    url = sibling.as_uri() if (sibling / '.git').exists() else f'https://github.com/Xovium-Tech/{name}.git'
    return url, tag, commit


def check_camera_access(ctx, plan):
    """Fail before changing the installation if the private source is unavailable."""
    if gazebo_camera(ctx.config) == 'enhanced':
        return
    if not any(d in plan and not ctx.managed(f'simulation/{d}/plugins/{camera_folder(ctx)}/source/.git').exists()
               for d in ('gazebo-harmonic', 'gazebo-jetty')):
        return
    url, tag, commit = camera_source(ctx)
    try:
        refs = ctx.run('git', 'ls-remote', '--exit-code', url, f'refs/tags/{tag}', f'refs/tags/{tag}^{{}}',
                       capture=True, env={'GIT_TERMINAL_PROMPT': '0'})
    except Error as exc:
        raise Error(f'Realistic requires Git access to the private {REALISTIC[0]} repository. '
                    f'Sign in to Git, place a clone with {tag} beside the installer, or select Enhanced.') from exc
    if commit not in {line.split()[0] for line in refs.splitlines() if line}:
        raise Error(f'The Realistic camera tag {tag} does not match the pinned commit in {url}.')


def camera_for(ctx, backend):
    """Build the selected streamer for this Gazebo ABI, including static worlds."""
    folder = f"simulation/gazebo-{backend}/plugins/{camera_folder(ctx)}"
    url, tag, commit = camera_source(ctx)
    source = ctx.clone(url, tag, folder + '/source', commit)
    build = ctx.managed(folder + '/build')
    ctx.run("cmake", "-S", source, "-B", build, f"-DGZ_DISTRO={backend}", "-DBUILD_TESTING=OFF",
            "-DCMAKE_BUILD_TYPE=Release", env={"CC": "/usr/bin/gcc", "CXX": "/usr/bin/g++"})
    ctx.run("cmake", "--build", build, "--parallel", ctx.options.jobs)
    return [build / streamer_attributes(gazebo_camera(ctx.config))['filename']]


def terrain_for(ctx, backend):
    """Build the pinned terrain source release for the selected Gazebo ABI."""
    root = f"simulation/gazebo-{backend}/plugins/terrain"
    source = install_source(ctx, "gazebo", root + "/" + GAZEBO_SOURCE)
    build = ctx.managed(root + "/" + GAZEBO_BUILD)
    ctx.run("cmake", "-S", source, "-B", build, f"-DGZ_DISTRO={backend}",
            "-DBUILD_SIMULATOR=ON", "-DBUILD_GUI=OFF", "-DBUILD_TESTING=OFF",
            "-DCMAKE_BUILD_TYPE=Release", env={"CC": "/usr/bin/gcc", "CXX": "/usr/bin/g++"})
    ctx.run("cmake", "--build", build, "--parallel", ctx.options.jobs)
    return [build / name for name in ("libgz-dynamic-terrain-core.so", "libgz-dynamic-terrain-system.so")]


def plugin_backends(ctx):
    from xovium.simulation_profiles import selected
    wizard = ctx.config.get('wizard', {})
    return [d for d in ('harmonic', 'jetty')
            if 'gazebo-' + d in ctx.config.get('requested', []) or selected(wizard, 'gazebo-' + d)] or [ctx.config['backend']]


catapult_backends = plugin_backends


def catapult_environment(ctx):
    enabled = ctx.config.get('wizard', {}).get('catapult', False)
    if not enabled:
        return {'XOVIUM_GAZEBO_CATAPULT': '0'}
    from xovium.router_config import settings
    # Keep the dedicated heartbeat sockets separate from configurable router roles.
    used = {value for key, value in settings(ctx).items() if key != 'tcp'}
    ports = []
    for preferred in (14560, 14660):
        while preferred in used: preferred += 1
        ports.append(preferred)
        used.add(preferred)
    return {'XOVIUM_GAZEBO_CATAPULT': '1', 'XOVIUM_CATAPULT_PORT': str(ports[0]),
            'XOVIUM_CATAPULT_SOURCE_PORT': str(ports[1])}


def catapult(ctx):
    outputs = []
    for distro in catapult_backends(ctx):
        outputs.extend(catapult_for(ctx, distro))
    return outputs


def catapult_for(ctx, backend, *, root=None):
    root = root or f'simulation/gazebo-{backend}'
    url = 'https://github.com/Xovium-Tech/gz-catapult-plugin.git'
    for folder in ('gz-catapult-plugin', 'gz-catapult'):
        sibling = ctx.root.parent / folder
        if (sibling / '.git').exists():
            url = sibling.as_uri()
            break
    source = ctx.clone(url, 'v0.1.0',
                       root + '/plugins/catapult/source', 'b51c02623c4e9828145bd196aa3319aac1b117c2')
    build = ctx.managed(root + '/plugins/catapult/build')
    ctx.run('cmake', '-S', source, '-B', build, f'-DGZ_DISTRO={backend}',
            '-DBUILD_SIMULATOR=ON', '-DBUILD_TESTING=OFF', '-DCMAKE_BUILD_TYPE=Release',
            env={'CC': '/usr/bin/gcc', 'CXX': '/usr/bin/g++'})
    ctx.run('cmake', '--build', build, '--parallel', ctx.options.jobs)
    snippet = ctx.copy_asset('gazebo/catapult-plugin.sdf', root + '/bridge/catapult-plugin.sdf')
    return [build / 'libCatapultSystem.so', snippet]


BATTERY_TAG = 'v0.2.0'
BATTERY_REVISION = '20217d69fc18ee0a9e5dbd92d35b3f68b659e3d1'
BATTERY_CACHE = f'cache/gz-battery-{BATTERY_TAG}'


def battery_repository(ctx):
    # Local checkouts work offline. Always verify the release commit via ctx.clone.
    configured = os.environ.get('XOVIUM_BATTERY_REPOSITORY')
    if configured:
        return configured
    for folder in ('gz-battery-plugin', 'battery sim'):
        sibling = ctx.root.parent / folder
        if (sibling / '.git').exists():
            return sibling.as_uri()
    return 'git@github.com:Xovium-Tech/gz-battery-plugin.git'


def check_battery_access(ctx, plan):
    """Check the private release before installing packages or building PX4."""
    if 'gazebo-battery' not in plan or (ctx.managed(BATTERY_CACHE) / '.git').exists():
        return
    tag = f'refs/tags/{BATTERY_TAG}'
    try:
        refs = ctx.run('git', 'ls-remote', '--exit-code', battery_repository(ctx), tag, tag + '^{}',
                       capture=True, env={'GIT_TERMINAL_PROMPT': '0'})
    except Error as exc:
        raise Error(f'Cannot fetch Gazebo Battery Plugin {BATTERY_TAG}. Check GitHub access or set '
                    'XOVIUM_BATTERY_REPOSITORY to an accessible Git checkout or SSH URL.') from exc
    if BATTERY_REVISION not in {line.split()[0] for line in refs.splitlines() if line}:
        raise Error(f'Gazebo Battery Plugin {BATTERY_TAG} does not match the pinned commit.')


def battery(ctx):
    outputs = []
    source = ctx.clone(battery_repository(ctx), BATTERY_TAG, BATTERY_CACHE, BATTERY_REVISION)
    for distro in plugin_backends(ctx):
        root = f'simulation/gazebo-{distro}'
        build = ctx.managed(root + '/plugins/battery/build')
        ctx.run('cmake', '-S', source, '-B', build, f'-DGZ_DISTRO={distro}',
                '-DBUILD_TESTING=OFF', '-DCMAKE_BUILD_TYPE=Release',
                env={'CC': '/usr/bin/gcc', 'CXX': '/usr/bin/g++'})
        ctx.run('cmake', '--build', build, '--parallel', ctx.options.jobs)
        bridge = ctx.copy_tree(source / 'scripts/px4_battery.py', root + '/bridge/px4_battery.py')
        # Both packages install their descriptors in the same system directory.
        # Give each simulator and Python bridge only the matching message schema.
        version = 10 if distro == 'harmonic' else 12
        desc = Path(f'/usr/share/gz/protos/gz-msgs{version}.gz_desc')
        descriptor = ctx.copy_tree(desc, f'{root}/plugins/battery/build/share/gz/protos/{desc.name}')
        module = 'gz.msgs10' if distro == 'harmonic' else 'gz.msgs'
        transport = 'gz.transport13' if distro == 'harmonic' else 'gz.transport'
        ctx.run(paths(ctx)[1] / 'bin/python', '-sB', '-c',
                "import sys; from pymavlink import mavutil; sys.path.append('/usr/lib/python3/dist-packages'); "
                f'from {module}.battery_state_pb2 import BatteryState; '
                f'from {transport} import Node',
                env={'GZ_MSGS_INSTALL_PREFIX': build})
        outputs.extend([build / 'libDroneBatterySystem.so', bridge, descriptor])
    return outputs


def battery_environment(ctx, distro):
    if not ctx.config.get('wizard', {}).get('battery', {}).get('enabled'):
        return {'XOVIUM_GAZEBO_BATTERY': '0'}
    from xovium.router_config import ros_port, settings
    router = settings(ctx)
    used = {port for role, port in router.items() if role != 'tcp'}
    used.add(ros_port(router))
    catapult_env = catapult_environment(ctx)
    used.update(int(value) for key, value in catapult_env.items() if key.endswith('_PORT'))
    local, remote = [p for p in range(14760, 14800) if p not in used][:2]
    base = ctx.prefix / f'simulation/gazebo-{distro}'
    return {'XOVIUM_GAZEBO_BATTERY': '1', 'XOVIUM_BATTERY_PORT': local,
            'XOVIUM_BATTERY_REMOTE_PORT': remote,
            'XOVIUM_BATTERY_BRIDGE': base / 'bridge/px4_battery.py'}
