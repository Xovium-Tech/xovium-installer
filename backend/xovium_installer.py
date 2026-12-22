#!/usr/bin/env python3
import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import re
import shutil
import sys

from assets.shared.transform.camera_streams import GAZEBO_CAMERAS, gazebo_camera
from installers import apps, ardupilot, catapult, gazebo, px4, real_gps, ros
from xovium.catalog import ARDUPILOT_VERSION, PUBLIC, PX4_VERSION, QGC_VERSION, dependencies, packages_for, resolve
from xovium.core import Context, Error, uninstall, validate_zip
from xovium.layout import check_layout, ensure_layout, refresh
from xovium.relocate import relocate
from xovium import battery, clouds, px4_compatibility as compatibility

ROOT = Path(os.environ.get("XOVIUM_KIT_ROOT", Path(__file__).resolve().parent)).resolve()


def parser():
    cli = argparse.ArgumentParser(description="Xovium: modular simulator installer for Ubuntu 24.04 x86-64.",
                                  epilog="Example: ./install.sh -PX4 1.16.0 -QGC -gazebo-harmonic -gazebo-plugins")
    cli.add_argument("action", nargs="?", choices=["install", "uninstall", "status"], default="install")
    cli.add_argument("-PX4", "-px4", "--px4", nargs="?", const=PX4_VERSION, metavar="VERSION")
    cli.add_argument("--ardupilot", nargs="?", const=ARDUPILOT_VERSION, choices=[ARDUPILOT_VERSION],
                     help="Build ArduPlane, Rover and Copter SITL. Add --gazebo-harmonic or --gazebo-jetty for 3D.")
    cli.add_argument("--ardupilot-model", choices=["cessna", "rover", "iris"], help="Default ArduPilot vehicle")
    cli.add_argument("--px4-version", metavar="VERSION")
    cli.add_argument("-QGC", "-qgc", "--qgc", nargs="?", const=QGC_VERSION, metavar="VERSION")
    cli.add_argument("--qgc-version", metavar="VERSION")
    for name in PUBLIC:
        if name in {"px4", "qgc", "unreal-engine"}:
            continue
        flags = ["-" + name, "--" + name]
        if name == "sih":
            flags += ["-SIH", "--SIH"]
        help_text = ("Install ROS 2 Jazzy and MAVROS alongside MAVLink Router" if name == "ros" else None)
        if name == "gazebo-battery":
            help_text = "Simulate aircraft battery drain in Gazebo and send it to PX4 (private plugin)"
        if name == 'gazebo-catapult':
            help_text = 'Legacy option. Install Gazebo and enable catapult launch for PX4 simulators.'
        cli.add_argument(*flags, action="store_true", help=help_text)
    cli.add_argument('--catapult', action=argparse.BooleanOptionalAction,
                     help='Launch Cessna aircraft once on arming in every installed simulator for the selected autopilot')
    cli.add_argument('--clouds', action=argparse.BooleanOptionalAction,
                     help='Enable or disable private fly-through clouds in all installed 3D simulators')
    cli.add_argument('--cloud-base', type=int, metavar='METRES', help='Cloud base above the world origin (1..30000, default 320)')
    cli.add_argument('--cloud-height', type=int, metavar='METRES', help='Cloud layer thickness (20..5000, default 360)')
    cli.add_argument('--cloud-quality', choices=['balanced', 'lite'], help='Gazebo and Unreal cloud rendering preset')
    cli.add_argument("-unreal-engine", "--unreal-engine", nargs="?", const="", metavar="UE_ZIP",
                     help="Official Linux UE 5.6 ZIP; omit path only when already installed")
    cli.add_argument("--xovium-sim", action="store_true",
                     help="Install only Xovium Sim with Cessna, PX4 1.16.x and Dynamic Terrain")
    cli.add_argument("--xovium-sim-unreal", nargs="?", const="", metavar="UE_ZIP",
                     help="Include Xovium Sim and its separate Unreal viewer. Reuse UE 5.6 or supply the Linux ZIP.")
    cli.add_argument("--all", action="store_true", help="PX4 sections and shared tools including ROS 2. Supply the Unreal archive initially. Clouds, battery simulation and catapult launch are opt-in.")
    cli.add_argument("--gazebo-backend", choices=["harmonic", "jetty"], help="PX4/plugin ABI; remembered between runs")
    cli.add_argument("--gazebo-camera", choices=GAZEBO_CAMERAS,
                     help="RTP camera for PX4 Gazebo sessions (default enhanced). Realistic requires private Git access or a local clone.")
    gps = cli.add_mutually_exclusive_group()
    gps.add_argument('--gazebo-real-gps', nargs='?', const='normal', choices=real_gps.GPS_MODES,
                     help='Simulate a Gazebo GPS receiver. PX4 1.16.x uses its quality data. ArduPilot keeps SITL GPS.')
    gps.add_argument('--no-gazebo-real-gps', dest='gazebo_real_gps', action='store_const', const='off',
                     help='Restore stock Gazebo GPS for the selected autopilot')
    cli.add_argument("--battery-config", type=Path, metavar="JSON", help="Enable Gazebo battery simulation with a pack settings file")
    cli.add_argument("--no-gazebo-battery", action="store_true", help="Disable the pack and restore PX4 battery simulation")
    cli.add_argument("--jobs", type=int, default=4)
    cli.add_argument("--prefix", metavar="PATH", help="New installation directory; remembered. Default: sibling folder ../xovium")
    cli.add_argument("--relocate", metavar="PATH", help="Move this kit's existing installation on the same filesystem; retain compatibility links")
    cli.add_argument("--print-prefix", action="store_true", help="Print the actual installation directory for scripts")
    cli.add_argument("--dry-run", action="store_true", help="Print plan without writing files or running installers")
    cli.add_argument("--status", action="store_true")
    cli.add_argument("--refresh-launchers", action="store_true", help="Refresh scripts, rebuild installed native bridges and regenerate shared assets; no apt changes")
    cli.add_argument("--refresh-assets", action="store_true", help="Regenerate installed simulator formats from the editable shared library")
    cli.add_argument("--refresh-flightgear-cameras", action="store_true",
                     help="Add or refresh native FlightGear video without rebuilding PX4 or other simulators")
    cli.add_argument("--refresh-unreal", action="store_true", help="Rebuild only the installed Unreal integration and bundled sensor plugin; no apt changes")
    cli.add_argument("--unreal-rt-lidar", nargs="?", const="", metavar="CHECKOUT",
                     help="Add hardware ray-traced LiDAR to Unreal from private GitHub or a local checkout")
    cli.add_argument("--unreal-scene", choices=("off", "zurich", "worldwide", "swiss"),
                     help="Set Buildings and LiDAR on an existing Dynamic terrain installation with --refresh-unreal")
    cli.add_argument("--keep-system-packages", action="store_true", help="Uninstall local files while retaining apt packages and repository")
    return cli


def selection(options):
    selected = [name for name in PUBLIC if name not in ("sih", "gazebo-battery", "gazebo-catapult")] if options.all else []
    if options.battery_config:
        selected.append("gazebo-battery")
    if options.px4 is not None or options.px4_version is not None:
        selected.append("px4")
    if options.qgc is not None or options.qgc_version is not None:
        selected.append("qgc")
    if options.unreal_engine is not None:
        selected.append("unreal-engine")
    selected += [name for name in PUBLIC if name not in {"px4", "qgc", "unreal-engine"}
                 and getattr(options, name.replace("-", "_"))]
    if options.ardupilot_model and not options.ardupilot:
        raise Error("--ardupilot-model requires --ardupilot.")
    if options.ardupilot:
        unsupported = set(selected) - {"gazebo-harmonic", "gazebo-jetty", "qgc", "mavlink-router", "ros"}
        if unsupported or options.gazebo_backend or options.gazebo_camera or options.no_gazebo_battery:
            raise Error("Choose ArduPilot with native SITL or Gazebo Harmonic/Jetty. Install PX4 sections separately.")
        selected = ["ardupilot"] + ["ardupilot-" + n if n.startswith("gazebo-") else n for n in selected]
    if "ros" in selected:
        selected.append("mavlink-router")
    return list(dict.fromkeys(selected))


def configure(ctx, selected):
    check_layout(ctx)
    ctx.selected = set(selected)
    old = ctx.state.get("config", {}) if ctx.state.get("components") else {}
    requested = list(dict.fromkeys(old.get("requested", []) + selected))
    backend = ctx.options.gazebo_backend or old.get("backend")
    if not backend:
        backend = "jetty" if "gazebo-jetty" in requested and "gazebo-harmonic" not in requested else "harmonic"
    pv = (ctx.options.px4_version or ctx.options.px4 or old.get("px4_version", PX4_VERSION)).removeprefix("v")
    qv = (ctx.options.qgc_version or ctx.options.qgc or old.get("qgc_version", QGC_VERSION)).removeprefix("v")
    compatibility.release(pv)
    if not re.fullmatch(r"5\.[0-9]+\.[0-9]+", qv):
        raise Error("QGC version must be a stable 5.x.y release (default 5.0.8).")
    if ctx.options.gazebo_backend and not any(n.startswith("gazebo-") for n in requested):
        requested.append(f"gazebo-{backend}")
    if any(n.startswith("gazebo-") for n in requested) and f"gazebo-{backend}" not in requested:
        requested.append(f"gazebo-{backend}")
    current = list(selected)
    if ctx.options.gazebo_backend:
        current.append(f"gazebo-{backend}")
    compatibility.validate(pv, current)
    previous_px4 = old.get('px4_version')
    if previous_px4 and pv != previous_px4 and ('px4' in ctx.state.get('components', {}) or (ctx.prefix / 'px4/source').exists()):
        choice = f'PX4 {pv}'
        if ctx.options.gazebo_backend:
            choice += f' with Gazebo {backend.title()}'
        raise Error(f'{choice} is supported, but this workspace contains PX4 {previous_px4}. Keep PX4 {previous_px4} to change simulators here, or use Manage installation to uninstall this workspace before installing PX4 {pv}. The installer does not overwrite an existing PX4 checkout with another release.')
    compatibility.validate(pv, requested)
    config = {"requested": requested, "backend": backend, "px4_version": pv, "qgc_version": qv,
              "plugins": "gazebo-plugins" in requested,
              "gazebo_enabled": any(n.startswith("gazebo-") for n in requested)}
    if "ardupilot" in requested:
        config["ardupilot_version"] = ARDUPILOT_VERSION
        config['ardupilot_catapult'] = old.get('ardupilot_catapult', False)
        if 'ardupilot_real_gps' in old:
            config['ardupilot_real_gps'] = old['ardupilot_real_gps']
        key = ctx.options.ardupilot_model
        config["ardupilot_model"] = {"cessna": "rc_cessna", "rover": "r1_rover", "iris": "iris"}.get(
            key, old.get("ardupilot_model", "rc_cessna"))
    archive = ctx.options.unreal_engine or old.get("unreal_archive")
    if archive:
        config["unreal_archive"] = str(Path(archive).expanduser().resolve())
        ctx.options.unreal_engine = config["unreal_archive"]
    if "wizard" in old:
        config["wizard"] = dict(old["wizard"])
    else:
        from xovium.simulation_profiles import defaults
        config['wizard'] = defaults(config)
    if 'gazebo-catapult' in selected:
        if ctx.options.catapult is False:
            raise Error('Choose either --gazebo-catapult or --no-catapult.')
        config['wizard']['catapult'] = True
    if ctx.options.catapult is not None:
        if 'ardupilot' in selected:
            config['ardupilot_catapult'] = ctx.options.catapult
        else:
            from xovium.simulation_profiles import SIMULATORS
            if not set(requested).intersection((*SIMULATORS, 'sih-core')):
                raise Error('Choose a PX4 simulator or use --ardupilot with the catapult option.')
            config['wizard']['catapult'] = ctx.options.catapult
    if 'gazebo-battery' in selected or ctx.options.no_gazebo_battery:
        if not config['gazebo_enabled']:
            raise Error('Battery simulation requires a PX4 Gazebo installation.')
        if ctx.options.no_gazebo_battery and 'gazebo-battery' in selected:
            raise Error('Choose either --gazebo-battery or --no-gazebo-battery.')
        values = config['wizard'].get('battery', {})
        if ctx.options.battery_config:
            values = json.loads(ctx.options.battery_config.read_text())
        config['wizard']['battery'] = dict(battery.validate(values), enabled=not ctx.options.no_gazebo_battery)
    if ctx.options.gazebo_camera:
        if not config['gazebo_enabled']:
            raise Error('Select --gazebo-jetty or --gazebo-harmonic with --gazebo-camera on a new installation.')
        config['wizard']['gazebo_camera'] = ctx.options.gazebo_camera
    if ctx.options.gazebo_real_gps is not None:
        value = ctx.options.gazebo_real_gps
        if 'ardupilot' in selected:
            real_gps.validate(value, any(n.startswith('ardupilot-gazebo-') for n in requested))
            config['ardupilot_real_gps'] = value
        else:
            if not config['gazebo_enabled']:
                raise Error('Choose a PX4 Gazebo backend or use --ardupilot with Gazebo for Real GPS.')
            real_gps.validate(value, True, pv)
            config['wizard']['gazebo_real_gps'] = value
    clouds.configure(ctx.options, old, config)
    ctx.config = config
    from xovium.simulation_profiles import configure_shared
    return configure_shared(config)


def recipe_hash(ctx):
    sha = hashlib.sha256()
    source_root = ctx.root / "backend" if (ctx.root / "backend/xovium_installer.py").is_file() else ctx.root
    files = [source_root / "xovium_installer.py"]
    for folder in ["xovium", "installers", "assets"]:
        files += sorted(p for p in (source_root / folder).rglob("*") if p.is_file() and "__pycache__" not in p.parts)
    for file in files:
        sha.update(str(file.relative_to(source_root)).encode())
        sha.update(file.read_bytes())
    return sha.hexdigest()


def fingerprints(ctx, plan):
    recipe = recipe_hash(ctx)
    result = {}
    for name in plan:
        config = {}
        if name == "px4":
            config = {key: ctx.config[key] for key in ["px4_version", "backend", "gazebo_enabled"]}
            config['sih_catapult'] = catapult.sih_enabled(ctx.config)
        elif name == "ardupilot":
            config = {"version": ctx.config["ardupilot_version"], "catapult": ctx.config.get('ardupilot_catapult', False)}
        elif name.startswith('ardupilot-gazebo-'):
            config = {'real_gps': real_gps.mode(ctx.config, ardupilot=True) != 'off'}
        elif name == 'ros':
            config = {'local': ros.root(ctx) != ros.ROS_ROOT}
        elif name == "qgc":
            config = {"version": ctx.config["qgc_version"]}
        elif name.startswith("gazebo"):
            config = {key: ctx.config[key] for key in ["backend", "plugins"]}
        if name in ('gazebo-jetty', 'gazebo-harmonic'):
            config['gazebo_camera'] = gazebo_camera(ctx.config)
        if name == 'gazebo-plugins':
            from xovium.simulation_profiles import get, selected
            wizard = ctx.config.get('wizard', {})
            config['terrain_backends'] = [d for d in ('jetty', 'harmonic') if selected(wizard, 'gazebo-' + d) and get(wizard, 'gazebo-' + d)['dynamic_terrain']]
        if name == 'gazebo-catapult':
            config['catapult_backends'] = gazebo.catapult_backends(ctx)
        if name == 'gazebo-battery':
            config['battery_backends'] = gazebo.plugin_backends(ctx)
        if name == 'gazebo-real-gps':
            config['gps_backends'] = gazebo.plugin_backends(ctx)
        payload = {"recipe": recipe, "config": config,
                   "dependencies": [result[n] for n in dependencies(name, ctx.config["backend"])]}
        result[name] = hashlib.sha256(json.dumps(payload, sort_keys=True).encode()).hexdigest()
    return result


def ready(ctx, name, fingerprint=None):
    if name == "unreal-engine" and getattr(getattr(ctx, "options", None), "unreal_rt_lidar", None) is not None:
        return False  # An explicit plugin install must also update a previously built Unreal project.
    entry = ctx.state["components"].get(name, {})
    if entry.get("status") != "installed" or (fingerprint and entry.get("fingerprint") != fingerprint):
        return False
    artifacts = entry.get("artifacts", [])
    if not artifacts:
        return False
    for artifact in artifacts:
        path = ctx.managed(artifact)
        if not path.is_file() or path.stat().st_size == 0:
            return False
    return True


def preflight(ctx, plan):
    if os.geteuid() == 0:
        raise Error("Run as your normal user, without sudo. Only apt/repository operations use sudo.")
    release = dict(line.split("=", 1) for line in Path("/etc/os-release").read_text().splitlines() if "=" in line)
    if release.get("ID", "").strip('"') != "ubuntu" or release.get("VERSION_ID", "").strip('"') != "24.04" or platform.machine() != "x86_64":
        raise Error("This initial kit supports Ubuntu 24.04 x86-64.")
    if "isaac-runtime" in plan:
        if not shutil.which("nvidia-smi"):
            raise Error("Isaac requires a working NVIDIA RTX driver. Install/check it before running this section.")
        ctx.run("nvidia-smi", "--query-gpu=name,driver_version,memory.total", "--format=csv,noheader")
    if "unreal-engine" in plan and not ctx.managed("simulation/unreal-engine/engine/Engine/Binaries/Linux/UnrealEditor").is_file():
        archive = ctx.config.get("unreal_archive")
        if not archive or not Path(archive).is_file():
            raise Error("Supply -unreal-engine /path/to/the/official/Linux_Unreal_Engine_5.6.1.zip.")
        validate_zip(archive)


def software(config, components):
    entries = []
    if 'ardupilot' in components:
        entries.append('ArduPilot ' + config['ardupilot_version'] + ' (' + config['ardupilot_model'] + ')')
    if 'px4' in components:
        entries.append('PX4 ' + config['px4_version'] + ' (' + config['backend'] + ')')
    if 'qgc' in components:
        entries.append('QGC ' + config['qgc_version'])
    if 'ros' in components:
        entries.append('ROS 2 Jazzy with MAVROS and MAVLink Router')
    return ', '.join(entries)


def install_components(ctx, plan, signatures, handlers):
    rebuilt = set()
    for name in plan:
        dependency_rebuilt = rebuilt.intersection(dependencies(name, ctx.config["backend"]))
        if ready(ctx, name, signatures[name]) and not dependency_rebuilt:
            ctx.say(f"[reuse] {name}")
            continue
        ctx.say(f"[install] {name}")
        entry = ctx.state["components"].setdefault(name, {})
        entry.update({"status": "installing", "fingerprint": signatures[name]})
        ctx.save()
        try:
            artifacts = handlers[name](ctx)
            if not all(p.is_file() and p.stat().st_size for p in artifacts):
                raise Error(f"{name} did not produce all required artifacts: {artifacts}")
            entry.update({"status": "installed", "artifacts": [str(p.relative_to(ctx.prefix)) for p in artifacts],
                          "backend": ctx.config["backend"]})
            rebuilt.add(name)
        except BaseException:
            entry["status"] = "failed"
            ctx.save()
            raise
        ctx.save()
    return rebuilt


def install_xovium_sim(ctx):
    """Keep the saved simulator selection, PX4 backend and generated exports intact."""
    from installers import xovium_sim as sim
    from xovium.build_paths import prepare
    from xovium.core import assert_idle
    from xovium.layout import LAYOUT_VERSION

    check_layout(ctx)
    old = ctx.state['config']
    opts = ctx.options
    version = (opts.px4_version or opts.px4 or old.get('px4_version', PX4_VERSION)).removeprefix('v')
    compatibility.release(version)
    if not version.startswith('1.16.'):
        raise Error('Xovium Sim needs PX4 1.16.x for its lockstep startup script.')
    visual = opts.xovium_sim_unreal is not None
    existing_px4 = ctx.state['components'].get('px4', {}).get('status') == 'installed'
    if existing_px4:
        if old['px4_version'] != version:
            raise Error(f"Reuse the installed PX4 {old['px4_version']} for Xovium Sim.")
        ctx.config = old
        sim.check_px4(ctx)
    elif old:
        # A QGC or ArduPilot workspace can acquire PX4 without rewriting any saved profiles.
        if set(old.get('requested', [])) & {'gazebo-jetty', 'gazebo-harmonic', 'flightgear', 'isaac',
                                           'sih', 'sih-core', 'unreal-engine'}:
            raise Error('The shared PX4 build is incomplete. Repair it before adding Xovium Sim.')
        if (ctx.prefix / 'px4/source').exists() and old['px4_version'] != version:
            raise Error(f"Reuse the existing PX4 {old['px4_version']} checkout.")
        requested = list(dict.fromkeys([*old['requested'], 'px4']))
        ctx.config = dict(old, requested=requested, px4_version=version)
    else:
        configure(ctx, ['px4'])

    pins = sim.sources(ctx)
    plan = resolve([sim.VIEW if visual else sim.CORE], ctx.config['backend'])
    if existing_px4:
        plan.remove('px4')
    signatures = fingerprints(ctx, ['px4']) if not existing_px4 else {}
    signatures[sim.CORE] = signatures[sim.VIEW] = sim.signature(ctx, pins)
    ctx.say(f'Xovium Sim / RC Cessna / PX4 {version} SITL / Dynamic Terrain')
    ctx.say(f'Installation: {ctx.storage}')
    for pin in pins.values():
        ctx.say(f"  Git: {pin['repository']} @ {pin['commit']}")
    if existing_px4:
        ctx.say('  reuse: px4 (existing lockstep build)')
    if visual:
        archive = sim.engine_archive(ctx)
        ctx.say(f'  Unreal Engine: {archive or "reuse installed UE 5.6"}')
    ctx.say('  Tiles: elevation' + (' and satellite imagery in Unreal' if visual else ' only (headless)'))
    for name in plan:
        ctx.say(f"  {'reuse' if ready(ctx, name, signatures[name]) else 'install/repair'}: {name}")
    packages = packages_for(plan, ctx.config['backend'])
    ctx.say('APT checks once, installs only missing packages: ' + ' '.join(packages))
    if ctx.dry:
        prepare(ctx, plan)
        ctx.say('Dry run complete; no downloads, builds, package changes or state writes.')
        return

    preflight(ctx, plan)
    assert_idle([ctx.storage, ctx.prefix])
    prepare(ctx, plan)
    ctx.state['config'] = ctx.config
    ctx.state['layout_version'] = LAYOUT_VERSION
    ctx.start_log()
    ctx.recover_apt()
    ctx.ensure_packages(packages)
    sim.sync_scripts(ctx)
    if not existing_px4 or not ready(ctx, sim.CORE, signatures[sim.CORE]):
        sim.stage_sources(ctx, pins)
    install_components(ctx, plan, signatures, {'px4': px4.install, sim.CORE: sim.install, sim.VIEW: sim.viewer})
    ctx.say(f"Run: {ctx.storage}/scripts/run.sh xovium-sim --headless")
    if visual:
        ctx.say(f"Run: {ctx.storage}/scripts/run.sh xovium-sim --unreal")
    ctx.say("Add --takeoff for an automatic PX4 takeoff.")


def install_plan(ctx, plan):
    from xovium.simulation_profiles import migrate_shared, configure_shared
    migrate_shared(ctx)
    plan = configure_shared(ctx.config)
    # An ArduPilot addition must not rebuild retained PX4 bridges or require their
    # installation media. The saved plan still records the entire workspace.
    shared_tools = {'qgc', 'mavlink-router', 'ros'}
    ap_only = 'ardupilot' in ctx.selected
    gps_only = (ctx.options.gazebo_real_gps is not None and not ctx.selected and not ctx.options.gazebo_backend
                and not ctx.options.gazebo_camera and not ctx.options.no_gazebo_battery
                and ctx.options.catapult is None and not clouds.requested(ctx.options)
                and all(ready(ctx, name) for name in ('px4', 'gazebo-harmonic', 'gazebo-jetty') if name in plan))
    previous = ctx.state.get('config', {})
    pack = ctx.config.get('wizard', {}).get('battery', {})
    pack_requested = (ctx.options.no_gazebo_battery or ctx.selected == {'gazebo-battery'}
                      or pack != previous.get('wizard', {}).get('battery', battery.DEFAULTS))
    pack_only = (pack_requested and not ap_only and battery.only_change(previous, ctx.config)
                 and all(ready(ctx, name) for name in ('px4', 'gazebo-harmonic', 'gazebo-jetty') if name in plan))
    ros_only = ('ros' in ctx.selected and ctx.selected <= shared_tools
                and not ctx.options.gazebo_backend and not ctx.options.gazebo_camera and not ctx.options.no_gazebo_battery
                and ctx.options.catapult is None and ctx.options.gazebo_real_gps is None)
    if ap_only:
        plan = [n for n in plan if n.startswith('ardupilot') or n in shared_tools]
    elif ros_only:
        # Adding telemetry to an existing installation needs no simulator rebuild.
        plan = [n for n in plan if n in ctx.selected]
    elif not pack_only and not gps_only:
        from xovium import open_scene
        open_scene.preview(ctx)
    compatibility.validate(ctx.config['px4_version'], ctx.config['requested'])
    if ctx.config.get('wizard'): compatibility.validate_profile(ctx.config['wizard'])
    signatures = fingerprints(ctx, plan)
    if gps_only:
        ctx.say('Real GPS settings only. Reusing the installed Gazebo simulators.')
        plan = [name for name in plan if name == 'gazebo-real-gps']
    elif pack_only:
        # Keep dependency fingerprints, but build only the optional plugin.
        if px4.needs_battery_update(ctx):
            ctx.say('Battery settings only. PX4 SITL needs a one-time battery update.')
        else:
            ctx.say('Battery settings only. Reusing the installed PX4 and Gazebo builds.')
        plan = [name for name in plan if name == 'gazebo-battery']
    else:
        for distro in ('harmonic', 'jetty'):
            if 'gazebo-' + distro in plan: ctx.say(compatibility.notice(ctx.config['px4_version'], distro))
        ctx.say(software(ctx.config, plan))
    ctx.say("Shared install directory: " + str(ctx.storage))
    if "unreal-engine" in plan:
        from xovium import ray_lidar
        ray_lidar.preview(ctx)
    if ap_only or 'px4' in plan:
        launch = ctx.config.get('ardupilot_catapult') if ap_only else ctx.config['wizard'].get('catapult')
        ctx.say('Catapult launch: ' + ('Cessna on arming' if launch else 'disabled'))
    if 'gazebo-jetty' in plan or 'gazebo-harmonic' in plan:
        ctx.say('Gazebo camera: ' + gazebo_camera(ctx.config))
    if gps_only or any(name in plan for name in ('gazebo-jetty', 'gazebo-harmonic')):
        ctx.say('PX4 Gazebo Real GPS: ' + real_gps.mode(ctx.config))
    if any(n.startswith('ardupilot-gazebo-') for n in plan):
        ctx.say('ArduPilot Gazebo Real GPS: ' + real_gps.mode(ctx.config, ardupilot=True)
                + ' (Gazebo NavSat only, SITL retains its own GPS)')
    if pack_only or 'gazebo-jetty' in plan or 'gazebo-harmonic' in plan:
        ctx.say(battery.summary(ctx.config))
    cloud_plan = clouds.CloudPlan(ctx, plan)
    cloud_plan.preview()
    ctx.say("Order: " + (" -> ".join(plan) or "refresh Gazebo profiles"))
    for name in plan:
        ctx.say(f"  {'reuse' if ready(ctx, name, signatures[name]) else 'install/repair'}: {name}")
    package_plan = plan
    if (pack_only or gps_only) and plan:
        package_plan = plan + ['gazebo-' + d for d in gazebo.plugin_backends(ctx)]
    packages = packages_for(package_plan, ctx.config["backend"]) if plan else []
    packages = sorted(set(packages) | cloud_plan.packages)
    local_ros = 'ros' in plan and ros.root(ctx) != ros.ROS_ROOT
    if local_ros:
        ctx.say(f'Reuse workspace ROS 2 Jazzy and MAVROS at {ros.root(ctx)}')
        packages = [p for p in packages if p not in ('ros-jazzy-ros-base', 'ros-jazzy-mavros')]
    if 'rapidjson-dev' in packages and ardupilot.rapidjson(ctx):
        packages.remove('rapidjson-dev')
        ctx.say('Reuse workspace RapidJSON headers for the ArduPilot Gazebo bridge.')
    if 'flightgear' in packages and px4.local_flightgear(ctx):
        packages.remove('flightgear')
        ctx.say('Reuse workspace FlightGear under tools/flightgear.')
    if packages:
        ctx.say("APT checks once, installs only missing packages: " + " ".join(packages))
    if "ros" in plan and not local_ros:
        ctx.say("ROS 2 Jazzy: use the existing ROS apt repository or install ros2-apt-source 1.3.0. "
                "Install MAVROS and a workspace-local EGM96 grid.")
    if ctx.dry:
        if pack_only or gps_only:
            ctx.say("Dry run complete; no downloads, builds, package changes or state writes.")
            return
        from xovium.build_paths import prepare as prepare_build_path
        prepare_build_path(ctx, plan)
        from xovium.qgc_link import setup as setup_qgc_link
        from xovium.router_config import configure as configure_router
        configure_router(ctx)
        setup_qgc_link(ctx)
        if ("unreal-engine" in plan and not ctx.config.get("unreal_archive")
                and not (ctx.prefix / "simulation/unreal-engine/engine/Engine/Binaries/Linux/UnrealEditor").is_file()):
            ctx.say("Before installation: provide the official UE 5.6 Linux ZIP with -unreal-engine PATH.")
        ctx.say("Dry run complete; no downloads, builds, package changes or state writes.")
        return
    preflight(ctx, plan)
    gazebo.check_camera_access(ctx, plan)
    if 'gazebo-battery' in plan and not ready(ctx, 'gazebo-battery', signatures['gazebo-battery']):
        gazebo.check_battery_access(ctx, plan)
    from xovium.build_paths import prepare as prepare_build_path
    prepare_build_path(ctx, plan)
    ctx.start_log()
    cloud_plan.prepare()
    # An existing GPS profile must remain usable if fetching or building the
    # optional receiver fails. Commit the new setting after updating the models.
    if not gps_only:
        ctx.state["config"] = ctx.config
    if pack_only:
        clouds.adopt_hook(ctx)
        # session-model imports the ArduPilot inventory on dual-autopilot kits.
        for name in ('ardupilot.py', 'gazebo_model.py', 'session-model.py', 'battery-session.py', 'px4-console.sh', 'qgc-link.py'):
            ctx.copy_asset(f'runtime/scripts/lib/{name}', f'scripts/lib/{name}')
    else:
        ensure_layout(ctx)
    ctx.recover_apt()
    gazebo_packages = any(n.startswith(("gazebo-", "ardupilot-gazebo-")) for n in plan)
    if packages and (pack_only or gazebo_packages):
        installed = {name.split(':')[0] for name in ctx.installed_packages()}
        packages = sorted(set(packages) - installed)
    if packages and gazebo_packages:
        ctx.ensure_packages(["ca-certificates", "curl"])
        ctx.gazebo_repository()
    if "ros" in plan and not local_ros:
        ctx.ensure_packages(["ca-certificates", "curl"])
        ros.repository(ctx)
    if packages:
        ctx.ensure_packages(packages)
    cloud_plan.stage()
    handlers = {"ardupilot": ardupilot.install,
                "ardupilot-gazebo-harmonic": lambda c: ardupilot.gazebo(c, "harmonic"),
                "ardupilot-gazebo-jetty": lambda c: ardupilot.gazebo(c, "jetty"),
                "px4": px4.install, "qgc": apps.qgc, "flightgear": px4.flightgear,
                "isaac-runtime": apps.isaac_runtime, "isaac": apps.isaac, "sih": apps.sih, "sih-core": apps.sih_core,
                "unreal-engine": apps.unreal, "mavlink-router": apps.router, "ros": ros.install,
                "gazebo-plugins": gazebo.plugins,
                "gazebo-catapult": gazebo.catapult,
                "gazebo-battery": gazebo.battery,
                "gazebo-real-gps": real_gps.px4,
                "gazebo-harmonic": lambda c: gazebo.install(c, "harmonic"),
                "gazebo-jetty": lambda c: gazebo.install(c, "jetty")}
    rebuilt = install_components(ctx, plan, signatures, handlers)
    cloud_plan.finish(rebuilt)
    if gps_only:
        from xovium.profiles import apply_gazebo, write_installer_profile
        apply_gazebo(ctx, ctx.config['wizard'])
        write_installer_profile(ctx, ctx.config['wizard'])
        ctx.state["config"] = ctx.config
        ctx.save()
        ctx.say(f'Real GPS profile updated. Launch with {ctx.storage}/scripts/run.sh')
        return
    if pack_only:
        from xovium.profiles import apply_gazebo, write_installer_profile
        from xovium.qgc_link import setup as setup_qgc_link
        px4.update_battery(ctx)
        setup_qgc_link(ctx)
        apply_gazebo(ctx, ctx.config['wizard'])
        write_installer_profile(ctx, ctx.config['wizard'])
        ctx.save()
        ctx.say(f"Battery profile updated. Launch with {ctx.storage}/scripts/run.sh")
        return
    from xovium.qgc_link import setup as setup_qgc_link
    from xovium.router_config import configure as configure_router
    configure_router(ctx)
    if "qgc" in ctx.config["requested"]: apps.qgc_launcher(ctx)
    setup_qgc_link(ctx)
    from xovium.shared_assets import refresh as refresh_shared
    if ap_only:
        ardupilot.refresh(ctx)
    elif not ros_only:
        refresh_shared(ctx)
        if ctx.config.get("wizard"):
            from xovium.profiles import apply
            apply(ctx, ctx.config["wizard"])
            ctx.save()
    ctx.say(f"Installation complete. Session scripts: {ctx.storage}/scripts\nModels, worlds, bridges and plugins: {ctx.storage}/simulation\nRerun the same command to check/repair; use ./install.sh --uninstall to remove this installation.")


def main(argv=None):
    cli = parser()
    options = cli.parse_args(argv)
    if clouds.requested(options) and (options.action != 'install' or options.print_prefix or options.status
            or options.relocate or options.refresh_assets or options.refresh_launchers or options.refresh_unreal):
        cli.error('Cloud settings are installation options')
    if options.unreal_rt_lidar is not None and (options.action != "install" or options.print_prefix or
            options.status or options.relocate or options.refresh_assets or options.refresh_launchers or
            not (options.refresh_unreal or options.all or options.unreal_engine is not None)):
        cli.error("--unreal-rt-lidar requires --unreal-engine, --all or --refresh-unreal")
    if options.catapult is not None and (options.action != 'install' or options.print_prefix or options.status
            or options.relocate or options.refresh_assets or options.refresh_launchers or options.refresh_unreal):
        cli.error("--catapult and --no-catapult are installation options")
    if options.unreal_scene is not None and not options.refresh_unreal:
        cli.error("--unreal-scene requires --refresh-unreal")
    if options.gazebo_camera and (options.action != 'install' or options.print_prefix or options.status
            or options.relocate or options.refresh_assets or options.refresh_launchers or options.refresh_unreal):
        cli.error("--gazebo-camera is an installation option")
    if options.gazebo_real_gps is not None and (options.action != 'install' or options.print_prefix or options.status
            or options.relocate or options.refresh_assets or options.refresh_launchers or options.refresh_unreal):
        cli.error("--gazebo-real-gps is an installation option")
    if options.no_gazebo_battery and (options.action != 'install' or options.print_prefix or options.status
            or options.relocate or options.refresh_assets or options.refresh_launchers or options.refresh_unreal):
        cli.error("--no-gazebo-battery is an installation option")
    if options.jobs < 1 or options.jobs > 128:
        cli.error("--jobs must be from 1 to 128")
    if options.refresh_flightgear_cameras:
        from installers import flightgear_cameras
        defaults = cli.parse_args([])
        allowed = {'refresh_flightgear_cameras', 'jobs', 'prefix', 'dry_run'}
        if any(value != getattr(defaults, key) for key, value in vars(options).items() if key not in allowed):
            cli.error('Use --refresh-flightgear-cameras on its own with optional --jobs, --prefix or --dry-run.')
        ctx = Context(ROOT, options)
        if ctx.dry:
            flightgear_cameras.refresh(ctx)
        else:
            with ctx.locked():
                preflight(ctx, ['flightgear'])
                flightgear_cameras.refresh(ctx)
        return 0
    if options.xovium_sim or options.xovium_sim_unreal is not None:
        if (options.action != 'install' or set(selection(options)) - {'px4'} or options.status
                or options.print_prefix or options.relocate or options.refresh_launchers or options.refresh_assets
                or options.refresh_unreal or options.keep_system_packages or options.gazebo_backend
                or options.gazebo_camera or options.gazebo_real_gps is not None or options.no_gazebo_battery
                or options.catapult is not None or clouds.requested(options)):
            cli.error('Install Xovium Sim separately. Use --xovium-sim [--xovium-sim-unreal [ZIP]] with optional --px4, --prefix, --jobs or --dry-run.')
        ctx = Context(ROOT, options)
        if options.dry_run:
            install_xovium_sim(ctx)
        else:
            with ctx.locked():
                install_xovium_sim(ctx)
        return 0
    if options.relocate:
        if (options.action != "install" or selection(options) or options.prefix or options.status
                or options.refresh_launchers or options.refresh_unreal or options.refresh_assets or options.gazebo_backend or options.keep_system_packages or options.print_prefix):
            cli.error("Use --relocate PATH on its own, optionally with --dry-run")
        relocate(ROOT, options)
        return 0
    ctx = Context(ROOT, options)
    if options.print_prefix:
        if options.action != "install" or selection(options) or options.refresh_launchers or options.refresh_unreal or options.refresh_assets or options.status or options.gazebo_backend:
            cli.error("Use --print-prefix on its own")
        print(ctx.storage)
        return 0
    if options.refresh_assets:
        if options.action != 'install' or selection(options) or options.refresh_launchers or options.refresh_unreal or options.gazebo_backend or options.status:
            cli.error('--refresh-assets is used on its own, optionally with --dry-run')
        from xovium.shared_assets import refresh as refresh_shared
        if not ctx.state.get('components'):
            raise Error('Install a simulator before refreshing shared assets.')
        from xovium.simulation_profiles import migrate_shared
        ctx.config = ctx.state['config']
        if ctx.dry:
            migrate_shared(ctx)
            refresh_shared(ctx)
        else:
            with ctx.locked():
                ctx.config = ctx.state['config']
                migrate_shared(ctx)
                from xovium.core import assert_idle
                assert_idle([ctx.storage, ctx.prefix])
                refresh_shared(ctx)
                if ctx.config.get('wizard'):
                    from xovium.profiles import apply
                    apply(ctx, ctx.config['wizard'])
        return 0
    if options.refresh_unreal:
        if options.action != 'install' or selection(options) or options.gazebo_backend or options.status or options.refresh_launchers or options.refresh_assets:
            cli.error('--refresh-unreal is used on its own, optionally with --unreal-scene, --jobs or --dry-run')
        if options.dry_run:
            apps.refresh_unreal(ctx)
        else:
            with ctx.locked():
                apps.refresh_unreal(ctx)
        return 0
    if options.refresh_launchers:
        if options.action != "install" or selection(options) or options.gazebo_backend or options.status:
            cli.error("--refresh-launchers is used on its own, optionally with --jobs or --dry-run")
        if options.dry_run:
            refresh(ctx)
        else:
            with ctx.locked():
                refresh(ctx)
        return 0
    if options.status or options.action == "status":
        if not ctx.state.get("components"):
            print(f"Nothing installed by this kit. Installation directory: {ctx.storage}")
        else:
            print("Managed installation: " + str(ctx.storage))
            if ctx.prefix != ctx.storage:
                print("Compatibility build path: " + str(ctx.prefix))
            config = ctx.state["config"]
            print(software(config, ctx.state["components"]))
            if 'clouds' in config:
                print(clouds.summary(clouds.validate(config['clouds'])))
            if config.get('gazebo_enabled'):
                print('Gazebo camera: ' + gazebo_camera(config))
                print('PX4 Gazebo Real GPS: ' + real_gps.mode(config))
                print(battery.summary(config))
            if any(name.startswith('ardupilot-gazebo-') for name in config.get('requested', [])):
                print('ArduPilot Gazebo Real GPS: ' + real_gps.mode(config, ardupilot=True))
            for name, entry in ctx.state["components"].items():
                print(f"{name}: {entry['status']} ({'artifacts present' if ready(ctx, name) else 'incomplete'})")
        return 0
    if options.action == "uninstall":
        if selection(options):
            cli.error("Uninstall removes all components managed by this kit; do not pass section flags.")
        if options.dry_run:
            uninstall(ctx, options.keep_system_packages)
        else:
            with ctx.locked():
                uninstall(ctx, options.keep_system_packages)
        return 0
    if options.keep_system_packages:
        cli.error("--keep-system-packages is an uninstall option")
    selected = selection(options)
    if (not selected and not options.gazebo_backend and not options.gazebo_camera and not options.no_gazebo_battery
            and options.gazebo_real_gps is None and options.catapult is None):
        if clouds.requested(options):
            if options.dry_run:
                clouds.update(ctx)
            else:
                with ctx.locked():
                    clouds.update(ctx)
            return 0
        cli.print_help()
        return 0
    if options.dry_run:
        install_plan(ctx, configure(ctx, selected))
    else:
        with ctx.locked():
            install_plan(ctx, configure(ctx, selected))
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (Error, OSError, ValueError) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        raise SystemExit(1)
    except KeyboardInterrupt:
        print("Interrupted. Completed sections are recorded; rerun to resume or use ./install.sh --uninstall.", file=sys.stderr)
        raise SystemExit(130)
