import json
import os
from xovium.catalog import ISAAC_VERSION, QGC_VERSION, QGC_SHA256, QGC_RELEASES
from xovium.core import Error, validate_zip, digest
from installers.px4 import environment
from installers.catapult import HEADER as CATAPULT_HEADER
from xovium.px4_compatibility import release
from xovium.layout import internal_link, native_project, simulator, adapt_assets
from xovium.simulation_profiles import launch_options
from xovium.terrain_sources import install_source

NATIVE_HEADERS = ('shared/animation/vehicle_animation.hpp', CATAPULT_HEADER)


def qgc(ctx):
    version = ctx.config["qgc_version"]
    asset = "QGroundControl-x86_64.AppImage"
    sha = QGC_RELEASES.get(version, "")
    if not sha:
        metadata_file = ctx.download(f"https://api.github.com/repos/mavlink/qgroundcontrol/releases/tags/v{version}",
                                     f"downloads/qgc-{version}.json")
        metadata = json.loads(metadata_file.read_text())
        selected = next((a for a in metadata.get("assets", []) if a["name"] == asset), None)
        if not selected:
            raise Error(f"Release v{version} has no {asset} asset.")
        sha = (selected.get("digest") or "").removeprefix("sha256:")
    if len(sha) != 64:
        raise Error("QGC release does not publish a SHA-256 asset digest; refusing an unverified download.")
    app = ctx.download(f"https://github.com/mavlink/qgroundcontrol/releases/download/v{version}/{asset}",
                       f"tools/qgc/{version}/{asset}", sha256=sha)
    app.chmod(0o755)
    launcher = qgc_launcher(ctx)
    return [app, launcher]


def qgc_launcher(ctx):
    version = ctx.config["qgc_version"]
    app = ctx.prefix / f"tools/qgc/{version}/QGroundControl-x86_64.AppImage"
    from xovium.qgc_link import port, enabled
    return ctx.launcher("qgc", ["bash", ctx.prefix / "scripts/lib/qgc.sh", app],
                        {"QGC_COMPAT_GLIB": "1" if version in QGC_RELEASES else "0",
                         "XOVIUM_ROUTER_QGC_PORT": port(ctx), "XOVIUM_QGC_ROUTER_DEFAULT": "1" if enabled(ctx) else "0"})


def isaac_environment(ctx):
    result = environment(ctx)
    result.update({"ISAAC_ROOT": ctx.prefix / "simulation/isaac/runtime/lib/python3.12/site-packages/isaacsim",
                   "ISAAC_PYTHON": ctx.prefix / "simulation/isaac/runtime/bin/python",
                   "NATIVE_SDK": ctx.prefix / "simulation/isaac/sdk"})
    result.pop("DONT_RUN", None)
    return result


def isaac_runtime(ctx):
    simulator(ctx, "isaac")
    venv = ctx.managed("simulation/isaac/runtime")
    if not (venv / "bin/python").exists():
        ctx.run("python3.12", "-m", "venv", "--copies", venv)
    python = venv / "bin/python"
    ctx.pip_install(python, "--upgrade", "pip")
    ctx.pip_install(python, "torch==2.11.0", "--index-url", "https://download.pytorch.org/whl/cu128")
    ctx.pip_install(python, f"isaacsim[all,extscache]=={ISAAC_VERSION}",
            "pymavlink==2.4.49", "--extra-index-url", "https://pypi.nvidia.com")
    ctx.run(python, "-c", f"from importlib.metadata import version; import pymavlink; assert version('isaacsim') == '{ISAAC_VERSION}'")
    launch = ctx.launcher("isaac-sim", [venv / "bin/isaacsim"])
    return [python, venv / "lib/python3.12/site-packages/isaacsim/VERSION", launch]


def sih(ctx):
    simulator(ctx, "sih")
    native = rover_bridge(ctx)
    for file in ("run_px4.sh", "px4_startup.sh"):
        ctx.copy_asset("isaac/SIH/" + file, "simulation/sih/bridge/" + file)
    adapt_assets(ctx, 'sih-router', native)
    env = isaac_environment(ctx)
    _, extra = launch_options(ctx, 'sih')
    env.update(extra)
    px4 = ctx.launcher("sih-px4", ["bash", native / "run_px4.sh"], env)
    view = sih_view_launcher(ctx)
    return [px4, view, native / "build/libxovium_sih.so", native / "native_receiver.py",
            native / "isaac_view.py", native / "px4_startup.sh"]


def bind_px4_release(ctx, project, relative):
    version = ctx.config['px4_version']
    ctx.adapt_text(project / relative, [('@XOVIUM_PX4_COMMIT@', release(version)['commit']),
                                       ('@XOVIUM_PX4_VERSION@', version)])


def isaac(ctx):
    project = native_project(ctx, "isaac/Isaac sim", "isaac")
    for header in NATIVE_HEADERS:
        ctx.copy_asset(header, 'simulation/isaac/bridge/native/include/' + (ctx.assets / header).name)
    terrain = install_source(ctx, "isaac", "simulation/isaac/bridge/dynamic-terrain")
    # Register configuration/Python ownership before CMake stages native output.
    ctx.copy_tree(terrain / "extensions", "simulation/isaac/plugins")
    adapt_assets(ctx, 'isaac-assets', project)
    bind_px4_release(ctx, project, 'build_native.sh')
    ctx.adapt_text(project / "run_isaac.sh", [("$SHARED_ROOT/.venv-isaac", "$SHARED_ROOT/runtime")])
    env = isaac_environment(ctx)
    ctx.run("bash", project / "build_native.sh", env=env)
    _, extra = launch_options(ctx, 'isaac')
    px4 = ctx.launcher("isaac-px4", ["bash", project / "run_px4.sh"], {**env, **extra})
    view = isaac_launcher(ctx)
    return [px4, view, project / "bin/isaac_native", project / "bin/px4_launcher",
            ctx.prefix / "simulation/isaac/plugins/px4.isaac.flight/bin/libpx4.isaac.flight.plugin.so",
            ctx.prefix / "simulation/isaac/plugins/px4.isaac.camera/bin/libpx4.isaac.camera.plugin.so",
            ctx.prefix / "simulation/isaac/plugins/px4.isaac.terrain/bin/libpx4.isaac.terrain.plugin.so",
            ctx.prefix / "simulation/isaac/plugins/xovium.dynamic_terrain/bin/libxovium.dynamic_terrain.plugin.so"]


def unreal_source(ctx):
    """Stage project and bundled plugins without replacing the managed Plugins link."""
    base = 'simulation/unreal-engine'
    source = ctx.assets / 'unreal'
    # Validate all bridge adaptations before copying anything into an installed
    # project. A stale patch must not leave new source with old module binaries.
    patched = {}
    for group in ('unreal-assets', 'unreal-output'):
        changes = json.loads((ctx.assets / ('patches/' + group + '.json')).read_text())
        for name, replacements in changes.items():
            value = patched.get(name, (source / name).read_text())
            for old, new in replacements:
                if old not in value:
                    raise Error(f'Unsupported bundled Unreal source layout in {name}: missing {old!r}')
                value = value.replace(old, new)
            patched[name] = value
    owned = ctx.state.get('copied_assets', {})
    for header in NATIVE_HEADERS:
        relative = base + '/bridge/native/include/' + (ctx.assets / header).name
        destination = ctx.managed(relative)
        if destination.exists() and digest(destination) not in (digest(ctx.assets / header), owned.get(relative)):
            raise Error(f'Locally modified managed source/config: {destination}. Preserve your edits before refreshing Unreal.')
    for folder, upstream in [('models', 'Content/Models'), ('worlds', 'Content/Worlds'), ('plugins', 'Plugins')]:
        link = ctx.prefix / base / 'bridge/Unreal' / upstream
        target = ctx.managed(base + '/' + folder)
        if link.is_symlink():
            if str(link.readlink()) != os.path.relpath(target, link.parent):
                raise Error(f'Internal project link changed locally: {link}')
        elif link.exists():
            raise Error(f'Internal project link would overwrite a file: {link}')
    for original in source.rglob('*'):
        if not original.is_file():
            continue
        relative = original.relative_to(source)
        if relative.parts[:2] == ('Unreal', 'Plugins'):
            destination = ctx.managed(base + '/plugins/' + str(relative.relative_to('Unreal/Plugins')))
        else:
            destination = ctx.managed(base + '/bridge/' + str(relative))
        if destination.exists() and digest(destination) not in (digest(original), owned.get(str(destination.relative_to(ctx.prefix)))):
            raise Error(f'Locally modified managed source/config: {destination}. Preserve your edits before refreshing Unreal.')
    simulator(ctx, "unreal-engine")
    project = ctx.copy_asset("unreal", base + "/bridge", omit=("Plugins",))
    for header in NATIVE_HEADERS:
        ctx.copy_asset(header, base + '/bridge/native/include/' + (ctx.assets / header).name)
    ctx.copy_asset('unreal/Unreal/Plugins', base + '/plugins')
    for folder, upstream in [("models", "Content/Models"), ("worlds", "Content/Worlds"), ("plugins", "Plugins")]:
        internal_link(ctx, f"{base}/bridge/Unreal/{upstream}", f"{base}/{folder}")
    return project


def unreal(ctx):
    from xovium import ray_lidar
    ray_artifacts = ray_lidar.stage(ctx)
    project = unreal_source(ctx)
    adapt_assets(ctx, 'unreal-assets', project)
    adapt_assets(ctx, 'unreal-output', project)
    bind_px4_release(ctx, project, 'scripts/run_px4.sh')
    install_source(ctx, "unreal", "simulation/unreal-engine/plugins/DynamicTerrain")
    engine = ctx.managed("simulation/unreal-engine/engine")
    env = environment(ctx)
    env.pop("DONT_RUN", None)
    env.update({"UE_ROOT": engine, "PX4_UNREAL_CONFIG": project / "config/xovium.env",
                "RUNTIME_DIR": project / ".runtime"})
    (project / "config/xovium.env").write_text("# Paths are supplied by the Xovium manager.\n")
    editor = engine / "Engine/Binaries/Linux/UnrealEditor"
    if not editor.exists():
        archive = ctx.options.unreal_engine
        if not archive:
            archive = ctx.config.get("unreal_archive")
        if not archive:
            raise Error("Unreal needs -unreal-engine /path/to/Linux_Unreal_Engine_5.6.1.zip.")
        validate_zip(archive)
        ctx.run("bash", project / "scripts/install_unreal.sh", "--archive", archive, env=env)
    else:
        ctx.run("bash", project / "scripts/install_unreal.sh", "--check", env=env)
        setup = engine / "Engine/Build/BatchFiles/Linux/SetupToolchain.sh"
        if setup.is_file():
            ctx.run("bash", setup, env=env)
    for script in (project / "scripts").glob("*.sh"):
        script.chmod(0o755)
    ctx.run("bash", project / "scripts/generate_mavlink.sh", env=env)
    from xovium import open_scene
    streaming = open_scene.selection(ctx) is not None
    env["XOVIUM_BUILD_OPEN_SCENE"] = "1" if streaming else "0"
    ctx.run("bash", project / "scripts/build_unreal.sh", env=env)
    launchers = unreal_launchers(ctx)
    return [editor, project / "Unreal/Binaries/Linux/libUnrealEditor-PX4Unreal.so",
            *unreal_sensor_artifacts(ctx),
            *ray_artifacts,
            ctx.prefix / "simulation/unreal-engine/plugins/DynamicTerrain/Binaries/Linux/libxovium_dynamic_terrain.so",
            ctx.prefix / "simulation/unreal-engine/plugins/DynamicTerrain/Binaries/Linux/libUnrealEditor-DynamicTerrain.so",
            *([ctx.prefix / open_scene.PLUGIN] if streaming else []),
            *launchers]


def unreal_sensor_artifacts(ctx):
    """Require runtime assets and notices, independently of development files."""
    root = ctx.prefix / "simulation/unreal-engine/plugins/XoviumSensors"
    templates = json.loads((ctx.assets / "unreal/tools/sensor_templates.json").read_text())
    render_resources = json.loads((ctx.assets / "unreal/tools/sensor_render_resources.json").read_text())
    return [root / "XoviumSensors.uplugin", root / "README.rst",
            ctx.prefix / "simulation/unreal-engine/engine/Engine/Binaries/Linux/libUnrealEditor-Cbor.so",
            root / "ThirdParty/RealGps/LICENSE", root / "ThirdParty/RealGps/upstream.json",
            root / "ThirdParty/NOTICE", root / "ThirdParty/Gazebo-Apache-2.0.txt",
            root / "ThirdParty/Eigen-3.4.0-MPL-2.0.txt",
            root / "ThirdParty/TinyXML2-9.0.0-license.txt",
            root / "Tools/xovrec.py",
            root / "ThirdParty/PX4-OpticalFlow-BSD-3-Clause.txt",
            root / "ThirdParty/AIT-OpticalFlow-BSD-3-Clause.txt",
            root / "ThirdParty/OpenCV-4.5.5-Apache-2.0.txt",
            *(ctx.prefix / "simulation/unreal-engine/engine/Engine/Plugins/Runtime/OpenCV" / name
              for name in ("OpenCV.uplugin", "Binaries/Linux/libUnrealEditor-OpenCVHelper.so",
                           "Binaries/ThirdParty/Linux/libopencv_world.so", "Binaries/ThirdParty/Linux/libopencv_world.so.405")),
            *(root / f"Binaries/Linux/libUnrealEditor-{module}.so" for module in
              ("XoviumSensorCore", "XoviumSensorRendering", "XoviumSensorUI")),
            *(root / "Content" / (entry[field] + ".uasset")
              for entry in templates for field in ("blueprint", "definition")),
            *(root / "Content" / (dataset["asset"] + ".uasset") for entry in templates for dataset in entry.get("datasets", [])),
            *(root / "Content" / (name + ".uasset") for name in render_resources)]


def refresh_unreal(ctx):
    """Repair only the installed Unreal integration, with no package changes."""
    from copy import deepcopy
    from xovium import open_scene, profiles
    from xovium.layout import check_layout
    from xovium.core import assert_idle
    from xovium.shared_assets import seed
    check_layout(ctx)
    if ctx.state.get('components', {}).get('unreal-engine', {}).get('status') != 'installed':
        raise Error('Install Unreal before using --refresh-unreal.')
    from xovium import ray_lidar
    ray_lidar.preview(ctx)
    if getattr(ctx.options, 'unreal_rt_lidar', None) is not None and getattr(ctx.options, 'unreal_scene', None) is None:
        return ray_lidar.refresh(ctx)
    # Keep the saved choice intact until the new maps and launchers are ready.
    ctx.config = deepcopy(ctx.state['config'])
    mode = getattr(ctx.options, 'unreal_scene', None)
    if mode is not None:
        profile = ctx.config.get('wizard', {})
        if not profile.get('unreal') or profile.get('shared_selection', {}).get('world') != 'dynamic':
            raise Error('Select Unreal Engine and Dynamic terrain in the wizard before using --unreal-scene.')
        if not ctx.managed('scripts/lib/session-model.py').is_file():
            raise Error('Repair the installed Xovium launchers before changing the Unreal scene.')
        profile_path = 'config/installer-profile.json'
        installed = ctx.managed(profile_path)
        if installed.exists() and digest(installed) != ctx.state.get('copied_assets', {}).get(profile_path):
            raise Error(f'Locally modified installer profile: {installed}. Preserve the file before refreshing Unreal.')
        profile['unreal_scene'] = mode
        if profile.get('schema') == 6:
            profile['schema'] = 7
        if mode == 'off':
            ctx.say('[Unreal] Disable Buildings and LiDAR and keep the downloaded maps.')
    open_scene.preview(ctx)
    if ctx.dry:
        ctx.say('Refresh Unreal source, bundled sensor plugin, libraries and launchers; preserve edited files. No other simulator rebuilds or apt changes.')
        return
    assert_idle([ctx.storage, ctx.prefix])
    ctx.start_log()
    # A scene change reuses the installed vehicle and session helpers. Only a
    # full bridge repair updates files shared with other simulators.
    refresh_files = []
    if mode is None:
        from xovium import clouds
        clouds.adopt_hook(ctx)
        # Refresh the model launcher's imports together on older installations.
        refresh_files = [('runtime/scripts/lib/' + name, 'scripts/lib/' + name) for name in
                         ('ardupilot.py', 'gazebo_model.py', 'session-model.py')]
        refresh_files += [('shared/transform/' + name, 'shared/transform/' + name) for name in
                          ('model_adapters.py', 'model_animation.py', 'model_cache.py', 'geometry.py',
                           'unreal_import.py', 'blender_export.py')]
    for name, relative in refresh_files:
        destination = ctx.managed(relative)
        ownership = 'shared_seeds' if relative.startswith('shared/') else 'copied_assets'
        if destination.exists() and digest(destination) not in (digest(ctx.assets / name), ctx.state.get(ownership, {}).get(relative)):
            raise Error(f'Locally modified managed source/config: {destination}')
    artifacts = unreal(ctx)
    if not all(path.is_file() and path.stat().st_size for path in artifacts):
        raise Error('Unreal refresh did not produce all required plugin/project artifacts.')
    for name, relative in refresh_files:
        if relative.startswith('shared/'):
            seed(ctx, ctx.assets / name, relative)
        else:
            ctx.copy_asset(name, relative)
    if mode is not None:
        profiles.write_installer_profile(ctx, ctx.config['wizard'])
        ctx.state['config'] = ctx.config
    ctx.state['components']['unreal-engine']['artifacts'] = [str(path.relative_to(ctx.prefix)) for path in artifacts]
    ctx.save()
    ctx.say('Unreal integration refreshed. Press F4 during simulation to manage sensors.')


def router(ctx):
    source = ctx.clone("https://github.com/mavlink-router/mavlink-router.git", "v4", "tools/mavlink-router/source",
                       "42529d55b665e0a9a29e424e186f514c56c2e5b5")
    build = ctx.managed("tools/mavlink-router/build")
    if not (build / "build.ninja").exists():
        ctx.run("meson", "setup", build, source, f"--prefix={ctx.prefix}/tools/mavlink-router",
                f"-Dsystemdsystemunitdir={ctx.prefix}/tools/mavlink-router/systemd")
    ctx.run("meson", "compile", "-C", build, "-j", ctx.options.jobs)
    ctx.run("meson", "install", "-C", build)
    binary = ctx.managed("tools/mavlink-router/bin/mavlink-routerd")
    from xovium.router_config import configure
    configure(ctx)
    config = ctx.managed("tools/mavlink-router/main.conf")
    launch = ctx.launcher("mavlink-router", [binary, "-c", config])
    return [binary, launch, config]


def sih_core(ctx):
    simulator(ctx, 'sih')
    native = rover_bridge(ctx)
    for file in ('run_px4.sh', 'px4_startup.sh'):
        ctx.copy_asset('isaac/SIH/' + file, 'simulation/sih/bridge/' + file)
    adapt_assets(ctx, 'sih-router', ctx.prefix / 'simulation/sih/bridge')
    env = environment(ctx)
    env.pop('DONT_RUN', None)
    _, extra = launch_options(ctx, 'sih')
    env.update(extra)
    return [ctx.launcher('sih-px4', ['bash', ctx.prefix / 'simulation/sih/bridge/run_px4.sh'], env),
            ctx.managed('simulation/sih/bridge/run_px4.sh'), ctx.managed('simulation/sih/bridge/px4_startup.sh'),
            native / 'build/xovium_rover']


def rover_bridge(ctx):
    """The lightweight ground FDM is also FlightGear's external rover FDM."""
    simulator(ctx, 'sih')
    native = ctx.copy_asset('sih-native', 'simulation/sih/bridge')
    for name in ('include/flight_core.hpp', 'include/rover_drive.hpp', 'include/terrain.hpp',
                 'src/flight_core.cpp', 'src/terrain.cpp'):
        ctx.copy_asset('isaac/Isaac sim/native/' + name, 'simulation/sih/bridge/native/' + name)
    ctx.copy_asset('isaac/Isaac sim/rover.json', 'simulation/sih/bridge/rover.json')
    source = ctx.prefix / 'px4/source'
    parse = source / 'src/lib/events/libevents/libs/cpp/parse'
    json_headers = next((path for path in (parse, parse / 'nlohmann_json/include')
                         if (path / 'nlohmann/json.hpp').is_file()), None)
    if json_headers is None:
        raise Error('PX4 JSON headers are missing; repair its submodules before building the rover bridge.')
    ctx.run('cmake', '-S', native, '-B', native / 'build', '-DCMAKE_BUILD_TYPE=Release',
            f'-DMAVLINK_INCLUDE_DIR={source}/build/px4_sitl_default/mavlink',
            f'-DFLIGHT_CORE_DIR={native}/native',
            f'-DJSON_INCLUDE_DIR={json_headers}')
    ctx.run('cmake', '--build', native / 'build', '--parallel', ctx.options.jobs)
    return native


def isaac_launcher(ctx):
    args, extra = launch_options(ctx, 'isaac')
    return ctx.launcher('isaac', ['bash', ctx.prefix / 'simulation/isaac/bridge/run_isaac.sh', *args],
                        {**isaac_environment(ctx), **extra})


def sih_view_launcher(ctx):
    args, extra = launch_options(ctx, 'sih')
    return ctx.launcher('sih-view', ['bash', ctx.prefix / 'simulation/sih/bridge/run_view.sh', *args],
                        {**isaac_environment(ctx), **extra})


def refresh_unreal_output(ctx):
    patches = json.loads((ctx.assets / 'patches/unreal-output.json').read_text())
    for relative, replacements in patches.items():
        path = ctx.managed('simulation/unreal-engine/bridge/' + relative)
        text = path.read_text()
        pending = [(old, new) for old, new in replacements if new not in text]
        if not pending:
            continue
        expected = ctx.state.get('copied_assets', {}).get(str(path.relative_to(ctx.prefix)))
        if digest(path) != expected:
            raise Error(f'Locally modified Unreal launcher: {path}. Preserve your edits before refreshing.')
        ctx.adapt_text(path, pending)


def unreal_launchers(ctx):
    from xovium import open_scene
    project = ctx.prefix / 'simulation/unreal-engine/bridge'
    env = environment(ctx)
    env.pop('DONT_RUN', None)
    _, extra = launch_options(ctx, 'unreal-engine')
    open_scene.configure(ctx, extra)
    env.update({'UE_ROOT': ctx.prefix / 'simulation/unreal-engine/engine',
                'PX4_UNREAL_CONFIG': project / 'config/xovium.env', 'RUNTIME_DIR': project / '.runtime', **extra})
    return [ctx.launcher(name, ['bash', project / 'scripts' / script], env)
            for name, script in [('unreal', 'run_sim.sh'), ('unreal-editor', 'run_editor.sh'), ('unreal-px4', 'run_px4.sh')]]
