"""Install the optional, separately distributed Xovium cloud renderers."""
import hashlib
import os
from pathlib import Path
import tempfile

from xovium.core import Error, assert_idle, digest

REVISION = '799c72cfb5deb48d7da63c82d6ce3113cab9dd9e'
REPOSITORY = 'https://github.com/Xovium-Tech/xovium-clouds-plugin.git'
DEFAULTS = dict(enabled=False, base_m=320, thickness_m=360, quality='balanced')
GAZEBO = {'gazebo-harmonic': 'qtdeclarative5-dev', 'gazebo-jetty': 'qt6-declarative-dev'}
SIMULATORS = set(GAZEBO) | {'ardupilot-' + name for name in GAZEBO} | {'flightgear', 'isaac', 'sih', 'unreal-engine'}
UNREAL = 'simulation/unreal-engine'
UE_PLUGIN = UNREAL + '/plugins/XoviumClouds'
UE_OUTPUTS = [UE_PLUGIN + '/Binaries/Linux/' + name for name in
              ('libUnrealEditor-XoviumClouds.so', 'UnrealEditor.modules')]
ADAPTER = 'scripts/lib/xovium_clouds.py'
WRAPPER = 'scripts/run-clouds.sh'
SESSION = 'scripts/lib/session-model.py'
EXEC = '    os.execvpe(command[0], [*command, *user], env)'
# Also matches the standalone installer's hook on older Xovium installations.
HOOK = '''    if env.get("XOVIUM_CLOUDS") == "1":
        from xovium_clouds import configure
        configure(prefix, name, command, user, env)
'''


def validate(values):
    if not isinstance(values, dict) or values.keys() - DEFAULTS.keys():
        raise Error('Invalid cloud settings.')
    settings = {**DEFAULTS, **values}
    if type(settings['enabled']) is not bool or settings['quality'] not in ('balanced', 'lite'):
        raise Error('Choose a cloud checkbox value and balanced or lite quality.')
    for key, low, high in [('base_m', 1, 30000), ('thickness_m', 20, 5000)]:
        if type(settings[key]) is not int or not low <= settings[key] <= high:
            raise Error(f'Cloud {key} must be a whole number from {low} to {high} metres.')
    return settings


def requested(options):
    return any(getattr(options, key, None) is not None
               for key in ('clouds', 'cloud_base', 'cloud_height', 'cloud_quality'))


def configure(options, previous, config):
    if 'clouds' not in previous and not requested(options):
        return
    settings = validate(previous.get('clouds', {}))
    if requested(options):
        settings['enabled'] = options.clouds is not False
        for key, value in [('base_m', options.cloud_base), ('thickness_m', options.cloud_height),
                           ('quality', options.cloud_quality)]:
            if value is not None:
                settings[key] = value
    if settings != DEFAULTS or 'clouds' in previous:
        config['clouds'] = validate(settings)


def summary(settings):
    if not settings['enabled']:
        return 'Fly-through clouds disabled'
    return (f"Fly-through clouds enabled ({settings['quality']}, base {settings['base_m']} m, "
            f"thickness {settings['thickness_m']} m)")


def installed_simulators(state):
    return {name for name, entry in state.get('components', {}).items()
            if name in SIMULATORS and entry.get('status') == 'installed'}


def adopt_hook(ctx):
    """Recognize only the exact standalone insertion in an otherwise managed file."""
    path = ctx.managed(SESSION)
    previous = ctx.state.get('copied_assets', {}).get(SESSION)
    if not previous or not path.is_file():
        return
    contents = path.read_bytes()
    if contents.count((HOOK + EXEC).encode()) != 1:
        return
    clean = contents.replace((HOOK + EXEC).encode(), EXEC.encode())
    if hashlib.sha256(clean).hexdigest() == previous:
        ctx.state['copied_assets'][SESSION] = hashlib.sha256(contents).hexdigest()


def update_launchers(ctx, simulators):
    # Preserve the installed model/bridge protocol on a clouds-only update.
    adopt_hook(ctx)
    if any(not name.startswith('ardupilot-') for name in simulators):
        path = ctx.managed(SESSION)
        text = path.read_text()
        if text.count(EXEC) != 1:
            raise Error('Unsupported Xovium launcher. Refresh launchers before adding clouds.')
        if HOOK + EXEC not in text:
            updated = text.replace(EXEC, HOOK + EXEC)
            compile(updated, str(path), 'exec')
            with tempfile.TemporaryDirectory() as folder:
                source = Path(folder) / path.name
                source.write_text(updated)
                source.chmod(path.stat().st_mode & 0o777)
                ctx.copy_tree(source, SESSION)
        elif ctx.state.get('copied_assets', {}).get(SESSION) != digest(path):
            raise Error(f'Locally modified managed launcher: {path}')
    if any(name.startswith('ardupilot-') for name in simulators):
        ctx.copy_asset('runtime/scripts/lib/ardupilot.py', 'scripts/lib/ardupilot.py')
    ctx.copy_asset('runtime/scripts/lib/common.sh', 'scripts/lib/common.sh')


def preserve_standalone(ctx, source, output, target):
    """Keep the original standalone libraries when adopting an older install.

    Qt embeds the resource timestamp, so a rebuild of the same revision can
    produce a different GUI binary. Never grant ownership of edited sources.
    """
    owned = ctx.state.setdefault('copied_assets', {})
    for name in (ADAPTER, WRAPPER):
        path = ctx.managed(name)
        if not path.is_file() or digest(path) != digest(source / 'tools' / path.name):
            return
    for name in artifacts(target):
        path = ctx.managed(name)
        if name in owned or not path.is_file():
            continue
        previous = digest(path)
        if previous != digest(output / name.removeprefix('tools/clouds/')):
            backup = f'cache/clouds/standalone/{previous}/{path.name}'
            ctx.copy_tree(path, backup)
            ctx.say(f'[clouds] Preserved standalone library at {backup}')
            owned[name] = previous


def checkout(ctx):
    # Fetch only committed files. A dirty sibling checkout never contributes
    # local edits, generated binaries or credentials to a build.
    override = os.environ.get('XOVIUM_CLOUDS_SOURCE')
    sibling = ctx.root.parent / 'xovium-clouds-plugin'
    if override:
        sibling = Path(override).expanduser().resolve()
        if not (sibling / '.git').exists():
            raise Error('XOVIUM_CLOUDS_SOURCE must point to a local Git checkout of xovium-clouds-plugin.')
    origin = str(sibling) if (sibling / '.git').exists() else REPOSITORY
    relative = 'cache/clouds/' + REVISION
    path = ctx.managed(relative)
    try:
        # A first fetch may have failed before the user configured access.
        if (path / '.git').is_dir() and not (path / 'CMakeLists.txt').is_file():
            ctx.run('git', '-C', path, 'remote', 'set-url', 'origin', origin)
        source = ctx.clone(origin, REVISION, relative, REVISION)
    except Error as exc:
        raise Error(f'Cannot load private Xovium clouds at {REVISION[:12]}. Configure GitHub read access '
                    'or set XOVIUM_CLOUDS_SOURCE to a local checkout containing this revision.') from exc
    if ctx.run('git', '-C', source, 'status', '--porcelain', '--ignored', '--untracked-files=all', capture=True).strip():
        raise Error(f'Modified cloud build checkout: {source}. Preserve or move it aside before retrying.')
    return source


def artifacts(target):
    if target in GAZEBO:
        distro = target.split('-')[1]
        return [f'tools/clouds/lib/{distro}/libXoviumClouds{suffix}.so' for suffix in ('', 'Gui')]
    if target == 'isaac':
        return ['tools/clouds/isaac/' + name for name in
                ('clouds.usda', 'XoviumCumulus.mdl', 'slices.usda', 'mask.png', 'cumulus.png')]
    if target == 'unreal-engine':
        return [*UE_OUTPUTS, UE_PLUGIN + '/XoviumClouds.uplugin',
                UE_PLUGIN + '/Source/XoviumClouds/XoviumClouds.Build.cs',
                UE_PLUGIN + '/Source/XoviumClouds/Private/XoviumClouds.cpp']
    return []  # FlightGear uses the shared session adapter and native weather.


class CloudPlan:
    def __init__(self, ctx, plan):
        self.ctx = ctx
        self.settings = validate(ctx.config.get('clouds', {}))
        self.enabled = self.settings['enabled']
        self.simulators = installed_simulators(ctx.state) | SIMULATORS.intersection(plan)
        self.targets = sorted({'isaac' if name == 'sih' else name.removeprefix('ardupilot-')
                               for name in self.simulators})
        self.build = []
        self.packages = set()
        self.files = [ADAPTER, WRAPPER]
        self.need_source = False
        self.revision = ctx.state['components'].get('clouds', {}).get('revision')
        if not self.enabled:
            return
        if not self.targets:
            raise Error('Clouds require Gazebo Harmonic or Jetty, FlightGear, Isaac Sim or Unreal Engine.')
        for name in self.targets:
            paths = artifacts(name)
            self.files.extend(paths)
            if paths and not self.current(paths):
                self.build.append(name)
                if name in GAZEBO:
                    self.packages.update(['libgl-dev', 'zlib1g-dev', 'python3-numpy', GAZEBO[name]])
                elif name == 'isaac':
                    self.packages.update(['python3-pil', 'python3-numpy'])
        self.need_source = bool(self.build) or not self.current([ADAPTER, WRAPPER])

    def current(self, files):
        if self.revision != REVISION:
            return False
        hashes = self.ctx.state.get('copied_assets', {})
        for name in files:
            path = self.ctx.managed(name)
            if not path.is_file() or not path.stat().st_size:
                return False
            if name not in UE_OUTPUTS and hashes.get(name) != digest(path):
                return False
        return True

    def preview(self):
        if 'clouds' not in self.ctx.config:
            return
        self.ctx.say(summary(self.settings))
        if self.enabled:
            self.ctx.say(f"Private Xovium clouds {REVISION[:12]} for {', '.join(self.targets)}")
            if self.build:
                self.ctx.say('  Build: ' + ', '.join(self.build))
            else:
                self.ctx.say('  No renderer builds required.')

    def prepare(self):
        if 'clouds' in self.ctx.config and self.ctx.state['components']:
            assert_idle([self.ctx.storage, self.ctx.prefix])
        if self.enabled and self.need_source:
            self.source = checkout(self.ctx)

    def stage(self):
        """Install the Unreal module before the normal project build."""
        if not self.enabled or not self.need_source:
            return
        ctx = self.ctx
        for name in self.build:
            ctx.say(f'[clouds] {name}')
            if name == 'unreal-engine':
                ctx.copy_tree(self.source / 'unreal/XoviumClouds', UE_PLUGIN)
            elif name == 'isaac':
                with tempfile.TemporaryDirectory() as folder:
                    output = Path(folder) / 'isaac'
                    ctx.run('python3', '-B', self.source / 'tools/bake_isaac.py', output)
                    ctx.copy_tree(output, 'tools/clouds/isaac')
                ctx.copy_tree(self.source / 'isaac', 'tools/clouds/isaac')
            else:
                distro = name.split('-')[1]
                with tempfile.TemporaryDirectory(prefix='xovium-clouds-') as folder:
                    build = Path(folder) / 'build'
                    output = Path(folder) / 'install'
                    ctx.run('cmake', '-S', self.source, '-B', build, f'-DGZ_DISTRO={distro}',
                            '-DCMAKE_BUILD_TYPE=Release', '-DBUILD_TESTING=OFF')
                    ctx.run('cmake', '--build', build, '--parallel', ctx.options.jobs)
                    ctx.run('cmake', '--install', build, '--prefix', output)
                    preserve_standalone(ctx, self.source, output, name)
                    ctx.copy_tree(output, 'tools/clouds')
        ctx.copy_tree(self.source / 'tools/xovium_clouds.py', ADAPTER)
        ctx.copy_tree(self.source / 'tools/run-clouds.sh', WRAPPER)

    def finish(self, rebuilt=()):
        ctx = self.ctx
        if 'clouds' not in ctx.config:
            return
        if self.enabled:
            if 'unreal-engine' in self.build and 'unreal-engine' not in rebuilt:
                ctx.run('bash', ctx.managed(UNREAL + '/engine/Engine/Build/BatchFiles/Linux/Build.sh'),
                        'PX4UnrealEditor', 'Linux', 'Development', ctx.managed(UNREAL + '/bridge/Unreal/PX4Unreal.uproject'),
                        '-WaitMutex', '-NoHotReloadFromIDE', '-NoUBA', '-NoUBALocal',
                        f'-MaxParallelActions={ctx.options.jobs}')
            for name in self.files:
                path = ctx.managed(name)
                if not path.is_file() or not path.stat().st_size:
                    raise Error(f'Missing cloud artifact: {path}')
        from xovium.profiles import write_owned
        values = {'XOVIUM_CLOUDS': int(self.enabled), 'XOVIUM_CLOUD_BASE': self.settings['base_m'],
                  'XOVIUM_CLOUD_HEIGHT': self.settings['thickness_m'], 'XOVIUM_CLOUD_QUALITY': self.settings['quality']}
        write_owned(ctx, 'scripts/clouds.env', ''.join(f'export {k}="${{{k}:-{v}}}"\n' for k, v in values.items()))
        if self.enabled:
            ctx.state['components']['clouds'] = dict(status='installed', revision=REVISION,
                                                     targets=self.targets, artifacts=self.files + ['scripts/clouds.env'])
        ctx.state['config'] = ctx.config
        ctx.save()


def update(ctx):
    """Change only clouds in an existing installation, without re-resolving other sections."""
    from xovium.layout import check_layout
    check_layout(ctx)
    if not ctx.state['components']:
        raise Error('Choose a simulator with --clouds or select an existing Xovium installation.')
    ctx.config = dict(ctx.state['config'])
    configure(ctx.options, ctx.state['config'], ctx.config)
    plan = CloudPlan(ctx, [])
    ctx.say(f'Clouds only. Reusing the simulators in {ctx.storage}.')
    plan.preview()
    if plan.packages:
        ctx.say('Check build packages: ' + ' '.join(sorted(plan.packages)))
    if 'clouds' not in ctx.config:
        ctx.say('Clouds are already disabled.')
        return
    if ctx.dry:
        return
    plan.prepare()
    ctx.start_log()
    if plan.packages:
        ctx.recover_apt()
        ctx.ensure_packages(sorted(plan.packages))
    plan.stage()
    if plan.enabled:
        update_launchers(ctx, plan.simulators)
    plan.finish()
    ctx.say(f'Cloud settings saved. Launch with {ctx.storage}/scripts/run.sh')
