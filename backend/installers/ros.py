"""Install ROS 2 Jazzy and a local MAVROS bridge alongside MAVLink."""
from pathlib import Path
import shutil
import tarfile
import tempfile

from xovium.core import Error, digest

ROS_ROOT = Path('/opt/ros/jazzy')
LOCAL_ROOT = 'tools/ros/sysroot/opt/ros/jazzy'
REQUIRED = ('setup.bash', 'lib/mavros/mavros_node',
            'share/mavros/launch/apm_pluginlists.yaml', 'share/mavros/launch/apm_config.yaml',
            'share/mavros/launch/px4_pluginlists.yaml', 'share/mavros/launch/px4_config.yaml')
SOURCE_PACKAGE = 'ros2-apt-source'
SOURCE_URL = ('https://github.com/ros-infrastructure/ros-apt-source/releases/download/'
              '1.3.0/ros2-apt-source_1.3.0.noble_all.deb')
SOURCE_SHA256 = 'f31d84adf5054c7d60ded0e82c0f776a77ea33af53d08f40b9ad7c94cca55296'
GEOID_URL = 'https://downloads.sourceforge.net/project/geographiclib/geoids-distrib/egm96-5.tar.bz2'
GEOID_SHA256 = 'c46224f8f723dc915d97179f4e1580a98d6c742fe2b82cd8fef0ecaaad13e614'
GRID_SHA256 = 'c4b25a03ec5845cec4778a54b580aeda676363f2205a89137e8677b2337af3ec'


def root(ctx):
    """A pre-staged Jazzy tree can be used on hosts without system APT access."""
    local = ctx.managed(LOCAL_ROOT)
    if not local.exists():
        return ROS_ROOT
    for name in (*REQUIRED, 'share/ros_base/package.xml'):
        path = ctx.managed(LOCAL_ROOT + '/' + name)
        if not path.is_file() or not path.stat().st_size:
            raise Error(f'Incomplete local ROS 2 Jazzy installation. Missing {path}.')
    return local


def repository(ctx):
    """Reuse an existing ROS repo or track the official signed-source package for uninstall."""
    before = ctx.installed_packages()
    if SOURCE_PACKAGE in before or {'ros-jazzy-ros-base', 'ros-jazzy-mavros'} <= before:
        return
    sources = [Path('/etc/apt/sources.list')]
    for suffix in ('*.list', '*.sources'):
        sources.extend(Path('/etc/apt/sources.list.d').glob(suffix))
    for source in sources:
        if source.is_file() and any('packages.ros.org/ros2/ubuntu' in line and not line.lstrip().startswith('#')
                                    for line in source.read_text().splitlines()):
            return
    for target in ('/etc/apt/sources.list.d/ros2.sources', '/usr/share/keyrings/ros2-archive-keyring.gpg',
                   '/usr/share/ros-apt-source/ros2.sources'):
        if Path(target).exists() or Path(target).is_symlink():
            raise Error('Refusing to overwrite an existing ROS repository file: ' + target)
    package = ctx.download(SOURCE_URL, 'downloads/ros2-apt-source.deb', SOURCE_SHA256)
    ctx.state['apt_pending'] = {'before': sorted(before), 'candidates': [SOURCE_PACKAGE]}
    ctx.save()
    try:
        ctx.run('sudo', 'dpkg', '--install', package)
    finally:
        ctx.recover_apt()


def geoid(ctx):
    """MAVROS needs EGM96. Keep its verified grid private to this installation."""
    archive = ctx.download(GEOID_URL, 'downloads/egm96-5.tar.bz2', GEOID_SHA256)
    with tempfile.TemporaryDirectory(prefix='xovium-geoid-') as folder:
        pgm = Path(folder) / 'egm96-5.pgm'
        with tarfile.open(archive, 'r:bz2') as files:
            item = files.getmember('geoids/egm96-5.pgm')
            if not item.isfile() or not 0 < item.size <= 32 * 1024**2:
                raise Error('Invalid GeographicLib EGM96 grid.')
            with files.extractfile(item) as src, pgm.open('wb') as dst:
                shutil.copyfileobj(src, dst)
        if digest(pgm) != GRID_SHA256:
            raise Error('GeographicLib EGM96 grid checksum mismatch.')
        return ctx.copy_tree(pgm, 'tools/ros/geoids/egm96-5.pgm')


def router_launcher(ctx):
    # Never fall back to the system router configuration or its drop-ins.
    folder = ctx.managed('tools/mavlink-router')
    dropins = ctx.managed('tools/ros/router.d')
    dropins.mkdir(parents=True, exist_ok=True)
    return ctx.launcher('ros-router', ['bash', '-c',
                        'exec "$1" -c "${XOVIUM_SESSION_LOG_DIR:?}/ros.conf" -d "$2"',
                        'ros-router', folder / 'bin/mavlink-routerd', dropins])


def launchers(ctx):
    directory = root(ctx)
    for relative in REQUIRED:
        if not (directory / relative).is_file():
            raise Error(f'Missing {directory / relative}. Repair ROS 2 Jazzy and ros-jazzy-mavros.')
    folder = ctx.managed('tools/mavlink-router')
    router = router_launcher(ctx)
    bridge = ctx.launcher('ros', ['bash', ctx.prefix / 'scripts/lib/mavros.sh', directory, ctx.prefix])
    local = [directory / name for name in REQUIRED] if directory != ROS_ROOT else []
    return [router, bridge, folder / 'ros.conf', *local]


def install(ctx):
    # A cached router installation may predate the optional ROS endpoint.
    from xovium.router_config import configure
    configure(ctx)
    return [geoid(ctx), *launchers(ctx)]
