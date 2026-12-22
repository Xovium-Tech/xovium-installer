"""Optional neighbourhood maps for the Unreal dynamic terrain launcher."""
import hashlib
import json
import os
from pathlib import Path
import re
import runpy
import tempfile

from xovium.core import Error, atomic_json, digest
from xovium.simulation_profiles import shared_terrain


BASE = 'simulation/unreal-engine'
PLUGIN = BASE + '/plugins/XoviumOpenScene/Binaries/Linux/libUnrealEditor-XoviumOpenScene.so'
WORKER = ('stream.py', 'stream_tiles.py', 'roof_tiles.py', 'lod_tiles.py', 'roads.py', 'satellite.py',
          'export.py', 'terrain.py', 'cloud.py',
          'requirements.txt', 'LICENSE')
SOURCES = ('export.py', 'cloud.py', 'terrain.py', 'requirements.txt', 'import_unreal.py',
           'create_maps.py', 'vegetation.py', 'zurich.json')


def selection(ctx):
    profile = ctx.config.get('wizard', {})
    mode = profile.get('unreal_scene', 'off')
    if mode == 'off':
        return None
    if (mode not in ('worldwide', 'zurich', 'swiss') or not profile.get('unreal')
            or profile.get('shared_selection', {}).get('world') != 'dynamic'):
        raise Error('Select Unreal Engine and Dynamic terrain for buildings and LiDAR.')
    swiss = json.loads((ctx.assets / 'open_scene/zurich.json').read_text())
    if mode == 'zurich':
        terrain = swiss
    else:
        terrain = shared_terrain(ctx)
        if terrain['elevation_url'] != swiss['elevation_url'] or terrain['zoom'] > 15:
            raise Error('Building placement requires Terrarium elevation at zoom 10–15.')
        if mode == 'swiss':
            lat, lon = (terrain['origin'][key] for key in ('latitude', 'longitude'))
            if not (45.7 <= lat <= 47.9 and 5.9 <= lon <= 10.6):
                raise Error('The shared origin is outside Switzerland. Choose Zurich or worldwide buildings.')
            terrain = {**swiss, 'origin': terrain['origin'], 'zoom': terrain['zoom'],
                       'radius': terrain['radius'], 'visual_outer_radius_m': 0}
    return mode, terrain


def preview(ctx):
    choice = selection(ctx)
    if choice:
        mode, terrain = choice
        origin = terrain['origin']
        data = 'satellite-derived vegetation' if mode == 'worldwide' else 'Swiss LiDAR, aerial imagery and satellite fallback'
        ctx.say(f"[Unreal] Buildings and LiDAR at {origin['latitude']}, {origin['longitude']}. "
                f"Streaming Overture buildings, roads, elevated bridges and {data}. Allow 3 GiB including the flight cache.")


def scene_python(ctx, tools):
    requirements = tools / 'requirements.txt'
    env = ctx.managed('cache/open-scene/python-' + digest(requirements)[:12])
    python = env / 'bin/python'
    ready = env / 'installed'
    if not (python.is_file() and ready.is_file()):
        ctx.run('python3', '-m', 'venv', '--copies', env)
        ctx.pip_install(python, '-r', requirements)
        ready.touch()
    return python


def prepare(ctx, tools, directory, mode, terrain):
    python = scene_python(ctx, tools)
    origin = terrain['origin']
    # A Swiss scene may span older zipped LAS tiles. Stream available
    # products per cell even when the editor cannot import a complete crop.
    fallback = mode == 'swiss' and ctx.run(
        python, '-B', tools / 'satellite.py', origin['latitude'], origin['longitude'],
        capture=True).strip() == 'stream'
    flags = (['--sample-buildings', '250000'] if mode == 'worldwide' or fallback
             else ['--swiss-lidar', '--rgb'])
    ctx.run(python, '-B', tools / 'export.py', '--lat', origin['latitude'], '--lon', origin['longitude'],
            '--zoom', terrain['zoom'], '--half-size', '200', *flags, '--output', directory)
    if mode == 'worldwide':
        if not json.loads((directory / 'scene.json').read_text())['solids']:
            ctx.say('[Unreal] No buildings at the origin. New cells will load as you travel.')
    else:
        if fallback:
            ctx.say('[Unreal] Incomplete Swiss crop. Flight will combine available LiDAR and satellite estimates. '
                    'The editor preview uses synthetic building samples.')
            manifest = directory / 'scene.json'
            atomic_json(manifest, {**json.loads(manifest.read_text()), 'swiss_stream': True})
        else:
            ctx.run(python, '-B', tools / 'vegetation.py', directory)
        # A local override keeps the other simulators and the editable shared file intact.
        atomic_json(directory / 'terrain.json', {**terrain, 'cache': '../../../../shared/cache/terrain'})
    base = ctx.managed(BASE)
    project = base / 'bridge/Unreal'
    settings = '[/Script/LidarPointCloudRuntime.LidarPointCloudSettings]'
    libraries = [str(project / 'Plugins' / name / 'Binaries/Linux')
                 for name in ('DynamicTerrain', 'XoviumSensors')]
    if os.getenv('LD_LIBRARY_PATH'):
        libraries.append(os.environ['LD_LIBRARY_PATH'])
    ctx.run(base / 'engine/Engine/Binaries/Linux/UnrealEditor-Cmd', project / 'PX4Unreal.uproject',
            '-nullrhi', '-unattended', '-nosound', '-NoSplash', '-nop4', '-NoLiveCoding',
            '-NoAnalytics', '-notraceserver', '-traceautostart=0', '-EnablePlugins=LidarPointCloud',
            f'-ini:Engine:{settings}:bUseAsyncImport=False,{settings}:DuplicateHandling=Ignore,{settings}:ImportScale=100',
            '-run=pythonscript', f'-script={tools / "create_maps.py"}',
            env={'XOVIUM_SCENE_DIRECTORY': directory, 'PYTHONDONTWRITEBYTECODE': '1',
                 'LD_LIBRARY_PATH': os.pathsep.join(libraries)})


def scene_folder(ctx, mode, terrain):
    tools = ctx.assets / 'open_scene'
    # Data and UE asset paths both depend on the scene frame and importer version.
    inputs = [mode, terrain['origin'], terrain['zoom'], terrain['radius'],
              *[digest(tools / name) for name in SOURCES]]
    key = hashlib.sha256(json.dumps(inputs, sort_keys=True).encode()).hexdigest()
    saved = ctx.state.setdefault('unreal_scenes', {})
    previous = saved.get(key, {})
    name = previous.get('name', '')
    if re.fullmatch(r'scene_[a-z0-9_]+', name) and previous.get('files'):
        complete = True
        for path, expected in previous['files'].items():
            file = ctx.managed(path)
            if not file.is_file():
                complete = False
            elif digest(file) != expected:
                raise Error(f'Preserve the locally modified Unreal scene file before regenerating it: {file}')
        if complete:
            ctx.say(f'[Unreal] Reuse buildings and LiDAR in {name}')
            return name

    root = ctx.managed(f'{BASE}/open_scene')
    root.mkdir(exist_ok=True, parents=True)
    directory = Path(tempfile.mkdtemp(prefix=f'scene_{mode}_', dir=root))
    content = ctx.managed(f'{BASE}/bridge/Unreal/Content/OpenScene/{directory.name}')
    if content.exists():
        raise Error(f'Unreal scene directory already exists: {content}')
    prepare(ctx, tools, directory, mode, terrain)
    required = [directory / 'scene.json', content / 'Simulation.umap', content / 'PointCloudView.umap',
                content / 'M_StreamBuildings.uasset']
    if mode != 'worldwide':
        required.append(directory / 'terrain.json')
        if mode == 'zurich' or not json.loads((directory / 'scene.json').read_text()).get('swiss_stream'):
            required.append(content / 'M_OrthoTerrain.uasset')
    if not all(p.is_file() and p.stat().st_size for p in required):
        raise Error('The Unreal scene import did not produce both maps and their terrain data.')
    files = {str(p.relative_to(ctx.prefix)): digest(p) for base in (directory, content)
             for p in base.rglob('*') if p.is_file()}
    saved[key] = {'name': directory.name, 'files': files}
    ctx.save()
    ctx.say(f'[Unreal] Prepared {directory.name}. Keep the credits and height sources in {directory / "scene.json"}.')
    return directory.name


def install_material(ctx):
    """Compile the shared flight shader without re-downloading or changing a saved survey."""
    tools = ctx.assets / 'open_scene'
    script = tools / 'building_material.py'
    recipe = runpy.run_path(str(script))
    name, ground, distant = recipe['asset_name'](), recipe['ground_name'](), recipe['distant_name']()
    project = ctx.managed(BASE + '/bridge/Unreal')
    assets = [ctx.managed(f'{BASE}/bridge/Unreal/Content/OpenScene/Materials/{n}.uasset')
              for n in (name, ground, distant)]
    if not all(asset.is_file() and asset.stat().st_size for asset in assets):
        libs = [str(project / 'Plugins' / p / 'Binaries/Linux') for p in ('DynamicTerrain', 'XoviumSensors')]
        if os.getenv('LD_LIBRARY_PATH'):
            libs.append(os.environ['LD_LIBRARY_PATH'])
        ctx.run(ctx.managed(BASE + '/engine/Engine/Binaries/Linux/UnrealEditor-Cmd'),
                project / 'PX4Unreal.uproject', '-nullrhi', '-unattended', '-nosound', '-NoSplash',
                '-nop4', '-NoLiveCoding', '-NoAnalytics', '-notraceserver', '-traceautostart=0',
                '-run=pythonscript', f'-script={script}',
                env={'PYTHONDONTWRITEBYTECODE': '1', 'LD_LIBRARY_PATH': os.pathsep.join(libs)})
    if not all(asset.is_file() and asset.stat().st_size for asset in assets):
        raise Error('Unreal did not produce the building, ground and distant materials.')
    return (f'/Game/OpenScene/Materials/{name}.{name}',
            f'/Game/OpenScene/Materials/{ground}.{ground}',
            f'/Game/OpenScene/Materials/{distant}.{distant}')


def install_worker(ctx, name, env):
    if not ctx.managed(PLUGIN).is_file():
        raise Error('Rebuild Unreal with Buildings and LiDAR enabled to install the streaming plugin.')
    source = ctx.assets / 'open_scene'
    revision = hashlib.sha256(''.join(digest(source / f) for f in WORKER).encode()).hexdigest()[:12]
    root = BASE + '/streaming/' + revision
    for file in WORKER:
        ctx.copy_asset('open_scene/' + file, root + '/' + file)
    worker = ctx.managed(root)
    python = scene_python(ctx, worker)
    cache = ctx.managed('cache/open-scene/' + name + '-' + revision)
    script = worker / 'stream.py'
    ctx.run(python, '-B', script, '--seed', ctx.managed(BASE + '/open_scene/' + name), cache)
    env.update(XOVIUM_SCENE_PYTHON=str(python), XOVIUM_SCENE_SCRIPT=str(script),
               XOVIUM_SCENE_CACHE=str(cache))


def configure(ctx, env):
    choice = selection(ctx)
    if not choice:
        return
    if ctx.dry:
        preview(ctx)
        return
    mode, terrain = choice
    name = scene_folder(ctx, mode, terrain)
    material, ground, distant = install_material(ctx)
    install_worker(ctx, name, env)
    package = '/Game/OpenScene/' + name
    env.update(XOVIUM_UE_WORLD=package + '/Simulation', XOVIUM_UE_SURVEY=package + '/PointCloudView',
               XOVIUM_UE_BUILDING_MATERIAL=material, XOVIUM_UE_GROUND_DETAIL=ground,
               XOVIUM_UE_LOD_MATERIAL=distant,
               XOVIUM_UE_SCENE_MANIFEST=str(ctx.prefix / BASE / 'open_scene' / name / 'scene.json'))
    if mode != 'worldwide':
        ortho = ctx.managed(f'{BASE}/bridge/Unreal/Content/OpenScene/{name}/M_OrthoTerrain.uasset')
        env['XOVIUM_UE_TERRAIN_MATERIAL'] = (ground if mode == 'swiss' and not ortho.exists() else
                                              package + '/M_OrthoTerrain.M_OrthoTerrain')
        env['XOVIUM_TERRAIN_CONFIG'] = str(ctx.prefix / BASE / 'open_scene' / name / 'terrain.json')
        for axis, field in [('LAT', 'latitude'), ('LON', 'longitude'), ('ALT', 'altitude')]:
            env['PX4_HOME_' + axis] = env['SIM_' + axis] = str(terrain['origin'][field])
