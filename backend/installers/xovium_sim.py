"""The fixed Cessna stack has its own sources, terrain cache and optional UE project."""
import hashlib
import json
import os
import re
import shutil
from pathlib import Path
import tempfile

from xovium.core import Error, digest, validate_zip
from xovium.paths import read_json
from xovium.shared_assets import seed

CORE = 'xovium-sim'
TERRAIN = 'dynamic-terrain-headless'
VIEW = 'xovium-sim-unreal'
BASE = 'simulation/xovium-sim'
SOURCE_PATHS = {
    CORE: ('CMakeLists.txt', 'LICENSE', 'THIRD_PARTY.md', 'include', 'models', 'px4', 'src', 'tools', 'viewer'),
    TERRAIN: ('CMakeLists.txt', 'LICENSE', 'include', 'src', 'vendor'),
}
PX4 = 'px4/source/build/px4_sitl_default'
ENGINE = 'simulation/unreal-engine/engine'
EDITOR = ENGINE + '/Engine/Binaries/Linux/UnrealEditor'
WORLD = 'shared/worlds/dynamic_terrain/terrain.json'
SCRIPTS = ('run.sh', 'xovium-sim/run.sh', 'models.sh', 'lib/common.sh', 'lib/session-output.py', 'lib/xovium-sim.sh')


def repository(name):
    return f'https://github.com/Xovium-Tech/{name}.git'


def sources(ctx):
    manifest = ctx.assets / CORE / 'sources.json'
    pins = read_json(manifest)
    if pins.keys() != SOURCE_PATHS.keys():
        raise Error(f'Expected both Xovium Sim repositories in {manifest}')
    for name, pin in pins.items():
        if (not isinstance(pin, dict) or pin.get('repository') != repository(name)
                or not isinstance(pin.get('commit'), str) or not re.fullmatch('[0-9a-f]{40}', pin['commit'])):
            raise Error(f'Invalid GitHub repository or commit for {name} in {manifest}')
    return pins


def check_px4(ctx):
    root = ctx.managed(PX4)
    for name in ('bin/px4', 'mavlink/common/mavlink.h', 'etc/init.d-posix/rcS',
                 'etc/init.d-posix/airframes/1030_gazebo-classic_plane'):
        if not (root / name).is_file():
            raise Error(f'Incomplete PX4 SITL build, repair PX4 1.16.x first. Missing {root / name}')
    return root


def engine_archive(ctx):
    if ctx.managed(EDITOR).is_file():
        return None
    value = ctx.options.xovium_sim_unreal or ctx.config.get('unreal_archive')
    if not value or not Path(value).expanduser().is_file():
        raise Error('Supply the official Linux UE 5.6 ZIP with --xovium-sim-unreal PATH or install headless with --xovium-sim.')
    archive = Path(value).expanduser().resolve()
    validate_zip(archive)
    return archive


def signature(ctx, pins):
    # Rebuild the isolated stack only when its own inputs change.
    sha = hashlib.sha256(json.dumps(pins, sort_keys=True).encode())
    sha.update(ctx.config['px4_version'].encode())
    sha.update(Path(__file__).read_bytes())
    return sha.hexdigest()


def stage_sources(ctx, pins):
    # Prepare both commits before touching the installed sources or build products.
    with tempfile.TemporaryDirectory() as staging:
        for name, paths in SOURCE_PATHS.items():
            url, commit = pins[name]['repository'], pins[name]['commit']
            cache = f'cache/xovium-sim/sources/{name}-{commit}'
            checkout = ctx.managed(cache)
            if (checkout / '.git').exists():
                origin = ctx.run('git', '-C', checkout, 'config', '--get', 'remote.origin.url', capture=True)
                if origin.strip() != url:
                    raise Error(f'Unexpected Git origin in {checkout}. Move the cached checkout aside and retry.')
            checkout = ctx.clone(url, commit, cache, commit=commit)
            target = Path(staging) / ('core' if name == CORE else name)
            target.mkdir()
            # Export tracked build inputs directly from the commit, ignoring edits in the cache.
            ctx.run('git', '-C', checkout, f'--work-tree={target}', 'restore', f'--source={commit}',
                    '--worktree', '--', *paths)
            if any(path.is_symlink() for path in target.rglob('*')):
                raise Error(f'Unsupported symbolic link in {name} at {commit}')
        ctx.copy_tree(Path(staging), BASE)
    ctx.state['components'].setdefault(CORE, {})['sources'] = pins


def sync_scripts(ctx):
    # Check all changed launcher templates for local edits before replacing any.
    with tempfile.TemporaryDirectory() as staging:
        for name in SCRIPTS:
            target = ctx.managed('scripts/' + name)
            source = ctx.assets / 'runtime/scripts' / name
            if (target.is_file() and digest(target) == digest(source)
                    and (not name.endswith('.sh') or os.access(target, os.X_OK))):
                continue
            path = Path(staging) / name
            path.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source, path)
        if any(Path(staging).iterdir()):
            ctx.copy_tree(Path(staging), 'scripts')


def install(ctx):
    px4 = check_px4(ctx)
    core = ctx.managed(BASE + '/core')
    terrain = ctx.managed(BASE + '/' + TERRAIN)
    build = ctx.managed(BASE + '/core/build')
    ctx.run('cmake', '-S', core, '-B', build, '-DCMAKE_BUILD_TYPE=Release', '-DBUILD_TESTING=OFF',
            '-DXOVIUM_TERRAIN=ON', f'-DDYNAMIC_TERRAIN_ROOT={terrain}', '-DXOVIUM_PX4=ON',
            f'-DPX4_BUILD={px4}', f'-DMAVLINK_INCLUDE_DIR={px4 / "mavlink"}')
    ctx.run('cmake', '--build', build, '--target', CORE, '--parallel', ctx.options.jobs)
    if not ctx.managed(WORLD).exists():
        seed(ctx, ctx.assets / WORLD, WORLD)
    cache = ctx.managed('cache/xovium-sim/terrain')
    cache.mkdir(parents=True, exist_ok=True)
    launcher = ctx.launcher(CORE, ['python3', '-B', core / 'tools/run.py', '--px4', '--terrain',
                                  ctx.prefix / WORLD, '--terrain-cache', cache],
                            env={'PX4_BUILD': px4, 'UE_ROOT': ctx.prefix / ENGINE})
    return [build / CORE, core / 'LICENSE', core / 'tools/run.py', core / 'px4/airframe.sh', core / 'models/cessna.xovmodel',
            core / 'tools/build-view.sh', core / 'tools/model.py', core / 'viewer/XoviumView.uproject',
            ctx.prefix / WORLD, launcher, *(ctx.prefix / 'scripts' / name for name in SCRIPTS)]


def viewer(ctx):
    archive = engine_archive(ctx)
    env = {'UE_ROOT': ctx.managed(ENGINE)}
    if archive:
        ctx.run('bash', ctx.assets / 'unreal/scripts/install_unreal.sh', '--archive', archive, env=env)
    core = ctx.managed(BASE + '/core')
    ctx.run('bash', core / 'tools/build-view.sh', env=env)
    view = core / 'viewer'
    return [ctx.prefix / EDITOR, view / 'XoviumView.uproject', view / 'Content/Cessna.json',
            view / 'Content/M_Terrain.uasset', view / 'Binaries/Linux/UnrealEditor.modules',
            view / 'Binaries/Linux/libUnrealEditor-XoviumView.so']
