"""Build the Xovium receiver for each Gazebo ABI and adapt compatible PX4 builds."""
from pathlib import Path

from assets.runtime.scripts.lib.gazebo_model import GPS_MODES
from xovium.core import Error

TAG = 'v0.2.1'
COMMIT = 'fa66dd1ed880847841b15101c53f9a4ee2cb4f8f'
REPOSITORY = 'gz-real-gps-plugin'


def mode(config, ardupilot=False):
    value = (config.get('ardupilot_real_gps', 'off') if ardupilot
             else config.get('wizard', {}).get('gazebo_real_gps', 'off'))
    if value not in GPS_MODES:
        raise Error('Unknown Gazebo Real GPS reception setting.')
    return value


def validate(value, gazebo, px4_version=None):
    if value not in GPS_MODES:
        raise Error('Unknown Gazebo Real GPS reception setting.')
    if value == 'off':
        return
    if not gazebo:
        raise Error('Real GPS requires Gazebo Harmonic or Jetty for this autopilot.')
    if px4_version is not None and (not isinstance(px4_version, str) or not px4_version.startswith('1.16.')):
        raise Error('Real GPS requires the PX4 1.16.x Gazebo bridge. Choose stock GPS for this release.')


def checkout(ctx):
    sibling = ctx.root.parent / REPOSITORY
    url = sibling.as_uri() if (sibling / '.git').exists() else f'https://github.com/Xovium-Tech/{REPOSITORY}.git'
    source = ctx.clone(url, TAG, 'cache/' + REPOSITORY + '-' + TAG, COMMIT)
    if ctx.run('git', '-C', source, 'status', '--porcelain', '--untracked-files=all', capture=True).strip():
        raise Error(f'Modified Real GPS build checkout: {source}. Preserve local edits before repair.')
    return source


def build(ctx, source, distro, root):
    directory = ctx.managed(root + '/plugins/real-gps/build')
    ctx.run('cmake', '-S', source, '-B', directory, f'-DGZ_DISTRO={distro}',
            '-DBUILD_SIMULATOR=ON', '-DBUILD_TESTING=OFF', '-DCMAKE_BUILD_TYPE=Release',
            env={'CC': '/usr/bin/gcc', 'CXX': '/usr/bin/g++'})
    ctx.run('cmake', '--build', directory, '--parallel', ctx.options.jobs)
    return directory / 'libRealGpsSystem.so'


def px4(ctx):
    from installers import gazebo, px4 as firmware
    source = checkout(ctx)
    outputs = [build(ctx, source, distro, 'simulation/gazebo-' + distro)
               for distro in gazebo.plugin_backends(ctx)]
    # Stock PX4 invents GPS accuracy and satellite counts. The upstream
    # adapter checks the callback, keeps a backup and passes stock packets through.
    tree, _ = firmware.paths(ctx)
    bridge = Path('px4/source/src/modules/simulation/gz_bridge')
    files = [ctx.managed(bridge / name) for name in
             ('GZRealGps.hpp', 'GZBridge.cpp.gz-real-gps.backup', '.gz-real-gps-adapter.json')]
    ctx.managed(bridge / 'GZBridge.cpp')
    ctx.run('python3', '-B', source / 'scripts/px4_gnss_bridge.py', '--apply', tree)
    ctx.run('cmake', '--build', tree / 'build/px4_sitl_default', '--target', 'px4',
            '--parallel', ctx.options.jobs, env=firmware.environment(ctx))
    return outputs + files
