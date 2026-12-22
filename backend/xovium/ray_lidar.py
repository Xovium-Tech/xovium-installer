"""Optional private Vulkan LiDAR backend for the Unreal sensor manager."""
from pathlib import Path

from xovium.core import Error, digest


URL = "https://github.com/syvixi/xovium-rt-lidar-plugin.git"
REVISION = "456b92544c84b7d61e44cb74638c7eed12d4617f"
PLUGIN = "simulation/unreal-engine/plugins/XoviumRayLidar"
DESCRIPTOR = "XoviumRayLidar.uplugin"
BINARY = "Binaries/Linux/libUnrealEditor-XoviumRayLidar.so"
REQUIRED = (DESCRIPTOR, "Source/XoviumRayLidar/XoviumRayLidar.Build.cs",
            "Source/XoviumRayLidar/Private/RayBackend.cpp",
            "Source/XoviumRayLidar/Private/TraceSpv.inl",
            "Source/XoviumRayLidar/Private/RayLidarSensorComponent.cpp",
            "Shaders/Trace.comp")


def preview(ctx):
    option = getattr(ctx.options, "unreal_rt_lidar", None)
    if option is None:
        return
    origin = str(Path(option).expanduser().resolve()) if option else f"{URL} @ {REVISION} (private)"
    ctx.say(f"[Unreal] Install hardware ray-traced LiDAR from {origin}. Requires Vulkan KHR ray queries.")


def stage(ctx, extra=()):
    option = getattr(ctx.options, "unreal_rt_lidar", None)
    target = ctx.managed(PLUGIN)
    artifacts = [target / DESCRIPTOR, target / BINARY]
    if option is None:
        # Keep a previously installed backend enabled during offline refreshes.
        return artifacts if artifacts[0].is_file() else []
    if ctx.dry:
        return []
    if option:
        source = Path(option).expanduser().resolve()
    else:
        source = ctx.clone(URL, REVISION, f"cache/unreal-rt-lidar/{REVISION}")
        if ctx.run("git", "-C", source, "status", "--porcelain", "--untracked-files=all", capture=True).strip():
            raise Error(f"Changed private LiDAR checkout at {source}. Pass a trusted local checkout explicitly.")
    if source == target.resolve() or any(not (source / name).is_file() for name in REQUIRED):
        raise Error(f"Expected a separate XoviumRayLidar source checkout at {source}.")
    # Only import plugin code, the descriptor and shader sources. Preflight every
    # path before updating any managed file, including on local checkout updates.
    files = [source / DESCRIPTOR]
    for folder in ("Source", "Shaders"):
        root = source / folder
        if root.is_symlink():
            raise Error(f"Unexpected link in LiDAR plugin source: {root}")
        for path in sorted(root.rglob("*")):
            if path.is_symlink():
                raise Error(f"Unexpected link in LiDAR plugin source: {path}")
            if path.is_file() and path.suffix in {".cs", ".cpp", ".h", ".inl", ".comp"}:
                files.append(path)
    copies = list(extra)
    for path in files:
        if path.is_symlink():
            raise Error(f"Unexpected link in LiDAR plugin source: {path}")
        copies.append((path, f"{PLUGIN}/{path.relative_to(source)}"))
    _update(ctx, copies)
    return artifacts


def _update(ctx, copies):
    owned = ctx.state.get("copied_assets", {})
    changed = []
    for path, relative in copies:
        destination = ctx.managed(relative)
        if destination.exists():
            current = digest(destination)
            if current == digest(path):
                continue
            if current != owned.get(relative):
                raise Error(f"Locally modified managed source/config: {destination}. Preserve the file before refreshing Unreal.")
        changed.append((path, relative))
    for path, relative in changed:
        # A checkout can predate the current object files.
        ctx.copy_tree(path, relative).touch()


def refresh(ctx):
    """Rebuild the existing Unreal project without changing shared simulator files."""
    from xovium.core import assert_idle
    base = "simulation/unreal-engine"
    project = ctx.managed(f"{base}/bridge/Unreal/PX4Unreal.uproject")
    build = ctx.managed(f"{base}/engine/Engine/Build/BatchFiles/Linux/Build.sh")
    if not (project.is_file() and build.is_file() and
            (project.parent / "Plugins").resolve() == ctx.managed(f"{base}/plugins").resolve()):
        raise Error("Repair the installed Unreal project before adding ray-traced LiDAR.")
    if ctx.dry:
        ctx.say("[Unreal] Refresh only sensor and bridge code. Rebuild PX4UnrealEditor without changing launchers or maps.")
        return
    assert_idle([ctx.storage, ctx.prefix])
    ctx.start_log()
    # Keep the bridge and sensor types ABI-compatible. Leave assets, scripts,
    # terrain providers and config alone on this focused refresh.
    copies = []
    for source, target in (("Plugins/XoviumSensors/Source", "plugins/XoviumSensors/Source"),
                           ("Source", "bridge/Unreal/Source")):
        root = ctx.assets / "unreal/Unreal" / source
        for path in sorted(root.rglob("*")):
            if path.is_file():
                copies.append((path, f"{base}/{target}/{path.relative_to(root)}"))
    artifacts = stage(ctx, copies)
    ctx.run("bash", build, "PX4UnrealEditor", "Linux", "Development", project,
            "-WaitMutex", "-NoHotReloadFromIDE", "-NoUBA", "-NoUBALocal",
            "-ForceHeaderGeneration", f"-MaxParallelActions={ctx.options.jobs}")
    if not all(path.is_file() and path.stat().st_size for path in artifacts):
        raise Error("Unreal did not produce the ray-traced LiDAR plugin.")
    entry = ctx.state["components"]["unreal-engine"]
    for path in artifacts:
        name = str(path.relative_to(ctx.prefix))
        if name not in entry["artifacts"]:
            entry["artifacts"].append(name)
    ctx.save()
    ctx.say("Hardware ray-traced LiDAR installed. Press F4 and add rt_lidar.")
