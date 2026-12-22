ARDUPILOT_VERSION = "4.6.3"
PX4_VERSION = "1.16.0"
PX4_COMMIT = "6ea3539157ca358c70a515878b77077af7d4611d"
QGC_VERSION = "5.0.8"
QGC_SHA256 = "06969c67ef58ea063def0a8271447a1cc385438c4a7df36813315b4475146737"
QGC_RELEASES = {
    "5.0.8": QGC_SHA256,
    "5.0.7": "3f1ce90fc4f50e8675ac53c156112bfec45eaf7ba057b10c8a8945635d84967f",
    "5.0.6": "64a6c50580cd8d56907e4a1d92261e5f95e049dfb0ffe23cb31c2ea53b57240e",
}
ISAAC_VERSION = "6.1.0.0"
PUBLIC = ("px4", "qgc", "flightgear", "unreal-engine", "isaac", "sih", "sih-core",
          "gazebo-jetty", "gazebo-harmonic", "gazebo-plugins", "gazebo-catapult", "gazebo-battery", "mavlink-router", "ros")
BUILD = "build-essential ccache cmake file git libssl-dev libxml2-dev libxml2-utils ninja-build pkg-config python3-dev python3-venv rsync unzip zip libassimp-dev libpng-dev libarchive-dev libtinyxml2-dev python3-numpy".split()
MODEL_EDITOR_PACKAGES = BUILD + "libx11-dev libxrandr-dev libxi-dev libxcursor-dev libxinerama-dev libgl1-mesa-dev".split()
GST = "libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good gstreamer1.0-plugins-bad gstreamer1.0-plugins-ugly gstreamer1.0-libav".split()
GAZEBO_BUILD = ["libopencv-dev", "libeigen3-dev"] + GST
FLIGHTGEAR_CAMERAS = BUILD + GST + (
    "libopenscenegraph-dev libplib-dev libopenal-dev libboost-dev libcurl4-openssl-dev "
    "liblzma-dev zlib1g-dev libexpat1-dev libsqlite3-dev libudev-dev libevent-dev "
    "libx11-dev libxi-dev libxmu-dev libgl1-mesa-dev libglu1-mesa-dev"
).split()
PACKAGES = {
    "ardupilot": MODEL_EDITOR_PACKAGES + ["zlib1g-dev"],
    "px4": BUILD + ["bc"],
    "xovium-sim": "build-essential cmake git pkg-config python3 libeigen3-dev libpng-dev libjpeg-dev libjson-c-dev libcurl4-openssl-dev".split(),
    "qgc": "libfuse2t64 libxcb-cursor0 libxkbcommon-x11-0 libxcb-xinerama0 libxcb-render-util0 libxcb-icccm4 libxcb-keysyms1 libxcb-image0 libxcb-shape0 libxcb-xkb1 libopengl0 libpulse0".split() + GST,
    "flightgear": ["flightgear", "xdotool", "libeigen3-dev", "libpng-dev"] + FLIGHTGEAR_CAMERAS,
    "isaac-runtime": "python3.12 python3.12-venv libegl1 libgl1 libvulkan1 libxt6t64 libxrandr2 libxi6 libxrender1 libxkbcommon0 libnss3 libasound2t64".split(),
    "isaac": BUILD + GST + "7zip curl libcurl4-openssl-dev libpng-dev libjpeg-dev python3.12-dev".split(),
    "sih": [], "sih-core": ["libcurl4-openssl-dev", "libpng-dev"],
    "unreal-engine": BUILD + "bc curl git-lfs xz-utils libvulkan1 vulkan-tools mesa-vulkan-drivers libgl1 libegl1 libsdl2-2.0-0 libnss3 libnspr4 libgbm1 libasound2t64 libpulse0 libx11-6 libxrandr2 libxinerama1 libxcursor1 libxi6 libxss1 libxcomposite1 libxdamage1 libxfixes3 libxkbcommon0 libxkbcommon-x11-0 libgtk-3-0t64 libfreetype6 libfontconfig1 libatk1.0-0t64 libatk-bridge2.0-0t64 libdrm2 libglu1-mesa".split(),
    "gazebo-harmonic": ["gz-harmonic", "libgz-transport13-dev", "libgz-sim8-dev", "libgz-plugin2-dev", "libgz-rendering8-ogre2-dev"] + GAZEBO_BUILD,
    "gazebo-jetty": ["gz-jetty", "libgz-transport15-dev", "libgz-sim10-dev", "libgz-plugin4-dev", "libgz-rendering10-ogre2-dev"] + GAZEBO_BUILD,
    "gazebo-plugins": BUILD + GST + "libcurl4-openssl-dev libopencv-dev libjpeg-dev libprotobuf-dev protobuf-compiler".split(),
    "gazebo-catapult": BUILD,
    "gazebo-battery": BUILD + ["python3-protobuf"],
    "gazebo-real-gps": BUILD,
    "ros": ["ros-jazzy-ros-base", "ros-jazzy-mavros"],
    "mavlink-router": "git meson ninja-build pkg-config gcc g++ libsystemd-dev".split(),
}

# The viewer only needs the engine runtime and toolchain, without the other Unreal project's import pipeline.
PACKAGES['xovium-sim-unreal'] = PACKAGES['unreal-engine']

for distro in ('harmonic', 'jetty'):
    PACKAGES['ardupilot-gazebo-' + distro] = PACKAGES['gazebo-' + distro] + ['rapidjson-dev']


def dependencies(name, backend):
    if name.startswith('ardupilot-gazebo-'):
        return ['ardupilot']
    return {
        "ros": ["mavlink-router"],
        "xovium-sim": ["px4"], "xovium-sim-unreal": ["xovium-sim"],
        "flightgear": ["px4"], "isaac": ["px4", "isaac-runtime"],
        "sih": ["sih-core", "isaac-runtime"], "sih-core": ["px4"], "unreal-engine": ["px4"],
        "gazebo-plugins": [f"gazebo-{backend}", "px4"],
        "gazebo-catapult": [f"gazebo-{backend}", "px4"],
        "gazebo-battery": [f"gazebo-{backend}", "px4"],
        "gazebo-real-gps": [f"gazebo-{backend}", "px4"],
        "gazebo-harmonic": ["px4"], "gazebo-jetty": ["px4"],
    }.get(name, [])


def resolve(selected, backend):
    result = []
    def visit(name):
        for dep in dependencies(name, backend):
            visit(dep)
        if name not in result:
            result.append(name)
    for name in selected:
        visit(name)
    return result


def packages_for(plan, backend):
    packages = {"ca-certificates", "curl"}
    for name in plan:
        packages.update(PACKAGES[name])
    editor = {'px4', 'flightgear', 'isaac', 'sih', 'sih-core', 'unreal-engine',
              'gazebo-harmonic', 'gazebo-jetty', 'gazebo-plugins'}
    if 'xovium-sim' in plan:
        editor.discard('px4')  # The fixed Cessna stack builds without the graphical model editor.
    if editor.intersection(plan):
        packages.update(MODEL_EDITOR_PACKAGES)
    if 'unreal-engine' in plan:
        packages.update(['blender', 'libcurl4-openssl-dev', 'libopencv-dev', 'libjpeg-dev'])
    if "gazebo-battery" in plan:
        for distro, transport, msgs in (("harmonic", 13, 10), ("jetty", 15, 12)):
            if f"gazebo-{distro}" in plan:
                packages.update([f"python3-gz-transport{transport}", f"python3-gz-msgs{msgs}",
                                 f"libgz-msgs{msgs}-dev"])
    if "gazebo-plugins" in plan:
        for distro in ('harmonic', 'jetty'):
            if f'gazebo-{distro}' in plan or distro == backend:
                sim, plugin = (8, 2) if distro == 'harmonic' else (10, 4)
                packages.update([f"libgz-sim{sim}-dev", f"libgz-plugin{plugin}-dev",
                                 f"libgz-rendering{sim}-ogre2-dev"])
    return sorted(packages)
