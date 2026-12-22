"""Pinned native SITL and optional ArduPilot Gazebo JSON bridges."""
import os
from pathlib import Path
import shutil
import subprocess
import sys

from xovium import model_library, model_tool
from xovium.catalog import ARDUPILOT_VERSION
from xovium.core import Error, operation_lock
from xovium.paths import location
from xovium.shared_assets import seed

COMMIT = '3fc7011a7d3dc047cbb17d8bd98ee94577d144c6'
GAZEBO_COMMIT = '08b6199d7bfd16a984ed91b5bfb494533ad2720b'
WORLD = 'shared/worlds/sitl/world.sdf'
MODULES = ('modules/waf', 'modules/mavlink', 'modules/DroneCAN', 'modules/gtest', 'modules/gbenchmark')


def install(ctx):
    from installers import catapult
    source = ctx.clone('https://github.com/ArduPilot/ardupilot.git', 'Plane-' + ARDUPILOT_VERSION,
                       'ardupilot/source', COMMIT, modules=MODULES)
    launch_assets = [catapult.ardupilot(ctx)] if ctx.config.get('ardupilot_catapult') else []
    venv = ctx.managed('ardupilot/python')
    python = venv / 'bin/python3'
    ctx.run('python3', '-m', 'venv', venv)
    # DroneCAN in 4.6 uses pkg_resources and the pre-4.0 empy API.
    ctx.pip_install(python, 'setuptools==75.8.2', 'empy==3.3.4', 'pexpect==4.9.0',
                    'ptyprocess==0.7.0', 'lxml==5.4.0', 'future==1.0.0', 'pyserial==3.5')
    env = {'PATH': str(venv / 'bin') + os.pathsep + os.environ['PATH']}
    ctx.run(python, 'waf', 'configure', '--board', 'sitl', '--no-submodule-update', cwd=source, env=env)
    ctx.run(python, 'waf', 'plane', 'rover', 'copter', '-j', ctx.options.jobs, cwd=source, env=env)
    return [source / 'build/sitl/bin' / name for name in ('arduplane', 'ardurover', 'arducopter')] + launch_assets


def rapidjson(ctx):
    headers = ctx.managed('tools/ros/sysroot/usr')
    if ((headers / 'include/rapidjson/document.h').is_file() and
            (headers / 'share/cmake/RapidJSON/RapidJSONConfig.cmake').is_file()):
        return headers


def gazebo(ctx, distro):
    source = ctx.clone('https://github.com/ArduPilot/ardupilot_gazebo.git', GAZEBO_COMMIT,
                       'ardupilot/gazebo', GAZEBO_COMMIT)
    build = ctx.managed('ardupilot/build-' + distro)
    env = {'GZ_VERSION': distro}
    headers = rapidjson(ctx)
    if headers:
        env.update(CMAKE_PREFIX_PATH=headers, CPLUS_INCLUDE_PATH=headers / 'include')
    ctx.run('cmake', '-S', source, '-B', build, '-DCMAKE_BUILD_TYPE=Release', env=env)
    ctx.run('cmake', '--build', build, '--target', 'ArduPilotPlugin', '--parallel', ctx.options.jobs,
            env=env)
    artifacts = [build / 'libArduPilotPlugin.so', source / 'models/iris_with_ardupilot/model.sdf']
    if ctx.config.get('ardupilot_catapult'):
        from installers.gazebo import catapult_for
        artifacts.extend(catapult_for(ctx, distro, root='ardupilot/gazebo-' + distro))
    from installers import real_gps
    if real_gps.mode(ctx.config, ardupilot=True) != 'off':
        artifacts.append(real_gps.build(ctx, real_gps.checkout(ctx), distro, 'ardupilot/gazebo-' + distro))
    return artifacts


def edit_world(root, prefix):
    root, prefix = Path(root).resolve(), location(root, prefix)
    with operation_lock(root):
        installed = model_library._ordinary(prefix / WORLD, prefix)
        if model_library._state(root, prefix) and installed.is_file():
            path = installed
        else:
            stage = model_library._stage(root, prefix)
            stage.mkdir(parents=True, exist_ok=True)
            path = model_library._ordinary(stage / 'world.sdf', root)
            if not path.exists():
                shutil.copy2(root / 'backend/assets/ardupilot/world.sdf', path)
        from xovium.editor_source import resolve
        # The installed editor may predate world editing.
        launcher = resolve(root) / 'run.sh'
        result = subprocess.run(['bash', launcher, '--world', path], stdout=sys.stderr)
        if result.returncode:
            raise Error('World editor exited with code ' + str(result.returncode))


def refresh(ctx):
    model_tool.install(ctx)
    # A standalone ArduPilot install needs no PX4 checkout or Fuel downloads.
    model_library.apply_staged(ctx)
    for key in model_library.MODELS:
        source, checksum, _ = model_library._baseline(ctx.root, key)
        relative = f'shared/models/{key}/model.xovmodel'
        if not ctx.managed(relative).exists():
            seed(ctx, source, relative)
            ctx.state.setdefault('shared_portable_seeds', {})[relative] = {'bundle': checksum}
    path = ctx.managed(WORLD)
    staged = model_library._ordinary(model_library._stage(ctx.root, ctx.storage) / 'world.sdf', ctx.root)
    if not path.exists() and staged.is_file():
        path.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(staged, path)
    seed(ctx, ctx.assets / 'ardupilot/world.sdf', WORLD)
    ctx.run(ctx.prefix / 'tools/xovium-model-editor/run.sh', '--cli', 'world', path, capture=True)
    for name in ctx.config['requested']:
        if name == 'ardupilot' or name.startswith('ardupilot-gazebo-'):
            ctx.launcher(name, ['python3', '-B', ctx.prefix / 'scripts/lib/ardupilot.py', 'run', name])
    ctx.save()
