import os

from xovium.core import Error, digest

SIMULATORS = ("gazebo-jetty", "gazebo-harmonic", "flightgear", "isaac", "sih", "unreal-engine")
FOLDERS = ("models", "bridge", "worlds", "plugins")
LAYOUT_VERSION = 2

# The first MAVROS launcher (27f0a40) was also staged outside copy_tree.
# Only this exact, untracked version can be adopted during an upgrade.
LEGACY_MAVROS = '0391d8967ae4885c0a8213500b26af9f54cb1b478e829412546a5f3de08ead02'


def check_layout(ctx):
    if ctx.state.get("components") and ctx.state.get("layout_version") != LAYOUT_VERSION:
        raise Error("This installation uses the old directory layout. Uninstall it before installing the new simulation/ layout; save personal models first.")


def simulator(ctx, name):
    if name not in SIMULATORS:
        raise Error(f"Unknown simulator: {name}")
    base = ctx.managed(f"simulation/{name}")
    for folder in FOLDERS:
        ctx.managed(f"simulation/{name}/{folder}").mkdir(parents=True, exist_ok=True)
    return base


def internal_link(ctx, relative, target):
    link = ctx.prefix / relative
    target = ctx.managed(target)
    target.mkdir(parents=True, exist_ok=True)
    if not link.parent.resolve().is_relative_to(ctx.storage):
        raise Error(f"Internal project link escapes the installation: {link}")
    desired = os.path.relpath(target, link.parent)
    if link.is_symlink():
        if str(link.readlink()) != desired:
            raise Error(f"Internal project link changed locally: {link}")
    elif link.exists():
        raise Error(f"Internal project link would overwrite a file: {link}")
    else:
        link.parent.mkdir(parents=True, exist_ok=True)
        link.symlink_to(desired, target_is_directory=True)


def native_project(ctx, asset, name):
    simulator(ctx, name)
    base = f"simulation/{name}"
    project = ctx.copy_asset(asset, base + "/bridge", omit=("models", "worlds", "extensions"))
    for original, folder in [("models", "models"), ("worlds", "worlds"), ("extensions", "plugins")]:
        if (ctx.assets / asset / original).is_dir():
            ctx.copy_asset(f"{asset}/{original}", f"{base}/{folder}")
        internal_link(ctx, f"{base}/bridge/{original}", f"{base}/{folder}")
    return project


def ensure_layout(ctx, *, check_only=False):
    check_layout(ctx)
    if check_only:
        return
    from xovium import clouds
    clouds.adopt_hook(ctx)
    name = 'scripts/lib/mavros.sh'
    owned = ctx.state.setdefault('copied_assets', {})
    if ctx.state.get('components') and name not in owned:
        launcher = ctx.managed(name)
        if launcher.is_file() and digest(launcher) == LEGACY_MAVROS:
            owned[name] = LEGACY_MAVROS
    ctx.state["layout_version"] = LAYOUT_VERSION
    ctx.copy_asset("runtime/scripts", "scripts", omit=("local.env", "__pycache__"))
    # An unrelated component upgrade can refresh run.sh without rebuilding ROS.
    if ctx.state.get('components', {}).get('ros', {}).get('status') == 'installed':
        from installers.ros import router_launcher
        router_launcher(ctx)
    from xovium.shared_assets import ensure as ensure_shared
    ensure_shared(ctx)
    requested = ctx.state.get("config", {}).get("requested", [])
    for name in SIMULATORS:
        if name in requested or (name == "isaac" and "sih" in requested) or (name == "sih" and "sih-core" in requested):
            simulator(ctx, name)
    ctx.save()


def refresh(ctx):
    if not ctx.state.get("components"):
        raise Error("Install a simulator section first; launcher refresh does not install dependencies.")
    check_layout(ctx)
    ctx.say("Refresh installed session scripts, native bridges and shared asset conversions.")
    ctx.config = ctx.state["config"]
    from xovium.simulation_profiles import migrate_shared
    migrate_shared(ctx)
    from xovium.clouds import CloudPlan
    clouds = CloudPlan(ctx, [])
    clouds.preview()
    if ctx.dry:
        ctx.say("Dry run: no packages, downloads, simulator rebuilds or files changed.")
        return
    clouds.prepare()
    ensure_layout(ctx)
    clouds.stage()
    from installers import apps, catapult, gazebo, px4, real_gps
    from xovium.router_config import configure as configure_router
    configure_router(ctx)
    installed = ctx.state["components"]
    px4.update_battery(ctx)
    # Older installs could enable launch in Gazebo alongside an unmodified
    # SIH binary. The SIH physics run inside PX4, including with the Isaac viewer.
    if catapult.sih_enabled(ctx.config) and installed.get('sih-core', {}).get('status') == 'installed':
        header = catapult.sih(ctx)
        px4.build_sitl(ctx, ctx.managed('px4/source'), 'px4_sitl_default')
        artifacts = installed['px4'].setdefault('artifacts', [])
        relative = str(header.relative_to(ctx.prefix))
        if relative not in artifacts:
            artifacts.append(relative)
            ctx.save()
    if installed.get("ros", {}).get("status") == "installed":
        from installers import ros
        ros.launchers(ctx)
    if installed.get("qgc", {}).get("status") == "installed":
        apps.qgc_launcher(ctx)
    if installed.get("flightgear", {}).get("status") == "installed":
        px4.flightgear_launcher(ctx)
    for distro in ("harmonic", "jetty"):
        if installed.get("gazebo-" + distro, {}).get("status") == "installed":
            from xovium.gazebo_cameras import configure_file, configure_model_file
            from xovium import model_tool
            model_tool.adopt(ctx)
            portable = model_tool.portable_keys(ctx)
            cameras = gazebo.camera_for(ctx, distro)
            base = ctx.prefix / f"simulation/gazebo-{distro}"
            configure_file(ctx, base / 'bridge/server.config')
            for path in (base / 'models').glob('*/model.sdf'):
                if path.parent.name not in portable:
                    configure_model_file(ctx, path)
            for path in (base / 'worlds').glob('*.sdf'):
                configure_file(ctx, path)
            installed['gazebo-' + distro]['artifacts'] = sorted(
                set(installed['gazebo-' + distro].get('artifacts', [])) |
                {str(path.relative_to(ctx.prefix)) for path in cameras})
            ctx.save()
            terrain = ctx.prefix / f"simulation/gazebo-{distro}/plugins/terrain"
            if (terrain / "source").is_dir() or (terrain / "source-bundled").is_dir():
                artifacts = gazebo.terrain_for(ctx, distro)
                if not all(path.is_file() and path.stat().st_size for path in artifacts):
                    raise Error(f"Gazebo {distro} terrain refresh did not produce its required libraries.")
                component = installed.get("gazebo-plugins")
                if component is not None:
                    component["artifacts"] = sorted(set(component.get("artifacts", [])) |
                                                    {str(path.relative_to(ctx.prefix)) for path in artifacts})
                    ctx.save()
            gazebo.launchers(ctx, distro)
    for name, builder in [('gazebo-catapult', gazebo.catapult), ('gazebo-battery', gazebo.battery),
                          ('gazebo-real-gps', real_gps.px4)]:
        if installed.get(name, {}).get('status') != 'installed':
            continue
        if name == 'gazebo-battery' and not ctx.config.get('wizard', {}).get('battery', {}).get('enabled'):
            continue
        if name == 'gazebo-real-gps' and real_gps.mode(ctx.config) == 'off':
            continue
        artifacts = builder(ctx)
        if not all(path.is_file() and path.stat().st_size for path in artifacts):
            raise Error(f'{name} refresh did not produce its required artifacts.')
        installed[name]['artifacts'] = [str(path.relative_to(ctx.prefix)) for path in artifacts]
        ctx.save()
    if real_gps.mode(ctx.config, ardupilot=True) != 'off':
        for distro in ('harmonic', 'jetty'):
            name = 'ardupilot-gazebo-' + distro
            if installed.get(name, {}).get('status') == 'installed':
                library = real_gps.build(ctx, real_gps.checkout(ctx), distro, 'ardupilot/gazebo-' + distro)
                if not library.is_file() or not library.stat().st_size:
                    raise Error(f'Missing ArduPilot Real GPS library: {library}')
    if installed.get("gazebo-" + ctx.config["backend"], {}).get("status") == "installed":
        gazebo.px4_launcher(ctx)
    if installed.get("isaac", {}).get("status") == "installed":
        artifacts = apps.isaac(ctx)
        if not all(path.is_file() and path.stat().st_size for path in artifacts):
            raise Error("Native Isaac refresh did not produce its required artifacts.")
        installed["isaac"]["artifacts"] = [str(path.relative_to(ctx.prefix)) for path in artifacts]
        ctx.save()
    if ctx.state["components"].get("sih", {}).get("status") == "installed":
        artifacts = apps.sih(ctx)
        if not all(path.is_file() and path.stat().st_size for path in artifacts):
            raise Error("Native SIH refresh did not produce its required artifacts.")
        ctx.state["components"]["sih"]["artifacts"] = [str(path.relative_to(ctx.prefix)) for path in artifacts]
        ctx.save()
    if installed.get('unreal-engine', {}).get('status') == 'installed':
        artifacts = apps.unreal(ctx)
        if not all(path.is_file() and path.stat().st_size for path in artifacts):
            raise Error("Native Unreal refresh did not produce its required artifacts.")
        installed['unreal-engine']['artifacts'] = [str(path.relative_to(ctx.prefix)) for path in artifacts]
        ctx.save()
    clouds.finish(installed)
    if installed.get('sih-core', {}).get('status') == 'installed' and installed.get('sih', {}).get('status') != 'installed':
        apps.sih_core(ctx)
    if installed.get('flightgear', {}).get('status') == 'installed':
        px4.flightgear(ctx)
    from xovium.shared_assets import refresh as refresh_shared
    refresh_shared(ctx)
    if ctx.config.get('wizard'):
        from xovium.profiles import apply
        apply(ctx, ctx.config['wizard'])
    from xovium.qgc_link import setup as setup_qgc_link
    setup_qgc_link(ctx)
    ctx.say(f"Launchers: {ctx.storage}/scripts\nSimulators: {ctx.storage}/simulation")


def adapt_assets(ctx, group, project):
    import json
    changes = json.loads((ctx.assets / ('patches/' + group + '.json')).read_text())
    for name, replacements in changes.items():
        ctx.adapt_text(project / name, replacements)
