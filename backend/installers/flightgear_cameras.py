"""Private classical renderer for the two GT-compatible aircraft cameras."""
import hashlib
from pathlib import Path
import shutil
import tempfile

from xovium.catalog import FLIGHTGEAR_CAMERAS
from xovium.core import Error, assert_idle

VERSION = '2020.3.18'
ARCHIVES = {
    'flightgear': '46d79a63cfdd14095923cfcecc0ad18a553672b16bc6a4ed7cbb891a5211594a',
    'simgear': '7c60410f06fefd87929b717f11ccab358fcd95a26aefb3824c32b0fbff3e7881',
}
CACHE = 'cache/flightgear-cameras'
BASE = 'simulation/flightgear'
SCRIPTS = ('lib/flightgear.sh', 'flightgear/view-camera.sh')


def build(ctx):
    source = ctx.assets / 'flightgear/native-camera'
    revision = hashlib.sha256()
    for name in ('AircraftCamera.cxx', 'GstCameraCapture.cxx', 'AircraftCamera.hxx',
                 'GstCameraCapture.hxx', 'apply-source-patch.py', 'build.sh'):
        revision.update((source / name).read_bytes())
    # A different patch gets a fresh source tree. No git reset or system-wide install.
    work = ctx.managed(CACHE + '/' + revision.hexdigest()[:16])
    for project, sha in ARCHIVES.items():
        ctx.download(f'https://codeload.github.com/FlightGear/{project}/tar.gz/refs/tags/version/{VERSION}',
                     f'{CACHE}/{project}-{VERSION}.tar.gz', sha)
    ctx.run('bash', source / 'build.sh', ctx.managed(CACHE), work, ctx.options.jobs)
    binary = work / 'fg-build/src/Main/fgfs'
    data = ctx.prefix / 'tools/flightgear/usr/share/games/flightgear'
    if not (data / 'defaults.xml').is_file():
        data = Path('/usr/share/games/flightgear')
    if not (data / 'version').is_file() or not (data / 'version').read_text().strip().startswith('2020.3.'):
        raise Error(f'FlightGear cameras require 2020.3 data at {data}.')
    with tempfile.TemporaryDirectory() as home:
        info = ctx.run(binary, '--fg-root=' + str(data), '--version', env={'FG_HOME': home}, capture=True)
    if 'GT native camera export: 1' not in info or 'GT aircraft-relative cameras: 1' not in info:
        raise Error('The FlightGear build lacks the aircraft-mounted GStreamer cameras.')
    return binary


def install(ctx):
    binary = build(ctx)
    source = ctx.assets / 'flightgear/native-camera'
    with tempfile.TemporaryDirectory() as staging:
        tree = Path(staging)
        (tree / 'bin').mkdir()
        shutil.copy2(binary, tree / 'bin/fgfs')
        for name in ('cameras.xml', 'COPYING.flightgear', 'COPYING.simgear'):
            shutil.copy2(source / name, tree / name)
        target = ctx.copy_tree(tree, BASE + '/cameras')
    return [target / 'bin/fgfs', target / 'cameras.xml', *(ctx.prefix / 'scripts' / name for name in SCRIPTS)]


def refresh(ctx):
    entry = ctx.state['components'].get('flightgear', {})
    if entry.get('status') != 'installed':
        raise Error('Install FlightGear first with ./install.sh --flightgear.')
    ctx.say('FlightGear only. Build private 2020.3.18 renderer and install front/bottom RTP on UDP 5606/5604.')
    if ctx.dry:
        ctx.say('Dry run complete. No changes.')
        return
    assert_idle([ctx.prefix / BASE])
    ctx.start_log()
    ctx.recover_apt()
    ctx.ensure_packages(sorted(set(FLIGHTGEAR_CAMERAS) | {'curl', 'ca-certificates'}))
    artifacts = install(ctx)
    # The fallback Rascal used to open two desktop capture windows.
    rascal = 'Rascal110-Electric-YASim-set.xml'
    ctx.copy_asset('flightgear/' + rascal, BASE + '/models/Rascal/' + rascal)
    for name in SCRIPTS:
        ctx.copy_asset('runtime/scripts/' + name, 'scripts/' + name)
    entry['artifacts'] = list(dict.fromkeys([*entry['artifacts'], *(str(p.relative_to(ctx.prefix)) for p in artifacts)]))
    ctx.save()
    ctx.say(f'Ready: {ctx.storage}/scripts/run.sh flightgear --model cessna')
