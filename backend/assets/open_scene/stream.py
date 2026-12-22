"""Run the Unreal executable unchanged, with a session-local terrain worker."""
import ctypes
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

# Only prune generated cache files. Editor maps, the survey and user files live elsewhere.
CACHE_BUDGET = 1024**3


def prune(cache, keep, budget=CACHE_BUDGET):
    files = []
    folders = [cache, cache / 'sources']
    folders += [p for p in cache.glob('roofs-*') if re.fullmatch(r'roofs-(swiss|[0-9a-f]{16})', p.name)]
    for path in (f for folder in folders if not folder.is_symlink() for f in folder.glob('*')):
        try:
            if path.is_symlink() or not path.is_file():
                continue
            stat = path.stat()
            if re.fullmatch(r'(follow-\d+\.txt(\.tmp)?|\.xov-stream-[\w-]+)', path.name):
                if time.time() - stat.st_mtime > 86400:
                    path.unlink(missing_ok=True)
                continue
            if path.parent == cache:
                pattern = r'-?\d+_-?\d+\.((mesh|points|roads|flora)(\.json)?|blocks|crowns)'
            elif path.parent.name == 'sources':
                pattern = (r'(copc|root)_\d+_\d+\.npz|footprints_-?\d+_-?\d+\.geojson|'
                           r'streets_-?\d+_-?\d+\.json|decks_\d+_\d+\.npy')
            else:
                pattern = r'-?\d+_-?\d+\.roof(\.json)?'
            if not re.fullmatch(pattern, path.name):
                continue
        except FileNotFoundError:
            continue
        files.append((stat.st_mtime, stat.st_size, path))
    total = sum(v[1] for v in files)
    for _, size, path in sorted(files):
        if total <= budget:
            break
        if str(path.relative_to(cache)).removesuffix('.json') in keep:
            continue
        path.unlink(missing_ok=True)
        total -= size


def position(channel):
    try:
        if time.time() - channel.stat().st_mtime > 5:
            return None
        n, e, y, x, vy, vx, mode, *extra = channel.read_text().split()
        radius = float(extra[0]) if extra else 0.
        motion = tuple(map(float, (y, x, vy, vx)))
        if (len(extra) > 1 or not 0 <= radius <= 15000 or int(mode) not in (0, 1, 2)
                or not all(map(math.isfinite, motion))):
            return None
        return int(n), int(e), *motion, int(mode), radius
    except (OSError, ValueError):
        return None


def candidates(keys, active, attempts, now):
    """Keep live jobs bounded. Never queue a backlog beyond the next free slot."""
    for key in keys:
        if key not in active and attempts.get(key, (0,))[0] <= now:
            yield key


def watch(parent, channel, directory, cache):
    # The Linux launcher execs Unreal in place, keeping its PID. Stop even if a
    # network read is in progress when Unreal crashes or the session is stopped.
    if ctypes.CDLL(None).prctl(1, signal.SIGTERM, 0, 0, 0):
        raise OSError('Cannot attach the terrain worker to the Unreal process')
    if os.getppid() != parent:
        return
    # This process does decompression and geometry work in bursts. Prefer
    # the flight and renderer threads when all CPU cores are busy. The
    # Unreal launcher is the parent, so its scheduling priority is unchanged.
    try:
        os.nice(3)
    except OSError:
        pass
    from concurrent.futures import FIRST_COMPLETED, ThreadPoolExecutor, wait
    from stream_tiles import Source, demands, ready, target
    import roof_tiles, lod_tiles, roads, satellite
    mesh, cloud = Source(directory, cache), Source(directory, cache)
    workers = {'mesh': mesh.mesh, 'points': cloud.points,
               'roads': roads.Roads(directory,cache).build,
               'flora': satellite.Foliage(directory,cache).flora}
    workers['blocks'] = lod_tiles.Distant(directory, cache).blocks
    workers['crowns'] = lod_tiles.Distant(directory, cache).crowns
    if os.environ.get('XOVIUM_ROOF_CACHE'):
        roofs = roof_tiles.RoofSource(directory, cache, Path(os.environ['XOVIUM_ROOF_CACHE']),
                                      os.environ.get('XOVIUM_ROOF_GEOTIFF'))
        workers['roof'] = roofs.build
    # Reserve one slot per close layer even during the first horizon fill.
    # Only lightweight outer cells run concurrently within a layer. In
    # particular there is still just one full-resolution LiDAR reader.
    capacity = dict.fromkeys(workers, 1)
    capacity.update(blocks=2, crowns=3 if cloud.measured else 2)
    jobs = {kind: {} for kind in workers}
    attempts = {kind: {} for kind in workers}
    distant = {}
    verified = set()
    waiting = {}
    next_prune = 0
    with ThreadPoolExecutor(max_workers=sum(capacity.values())) as pool:
        while os.getppid() == parent:
            pending = [job for active in jobs.values() for job in active.values()]
            if pending:
                # Refill workers on completion instead of adding a fixed
                # 100 ms delay per cell. Still check for changes during I/O.
                wait(pending, timeout=.1, return_when=FIRST_COMPLETED)
            else:
                time.sleep(.25)
            report = position(channel)
            if report is None:
                time.sleep(.1)
                continue
            here, radius = report[:7], report[7]
            now = time.monotonic()
            keep = set()
            for kind, build in workers.items():
                points = kind == 'points'
                far = kind in lod_tiles.TAGS
                if far:
                    # Recompute the footprint after a cell, course or radius change.
                    stamp = lod_tiles.plan_key(here, radius)
                    if kind not in distant or distant[kind][0] != stamp:
                        keys = lod_tiles.demands(here, radius, kind)
                        names = {k: '%d_%d.%s' % (*k, kind) for k in keys}
                        distant[kind] = stamp, keys, names
                    _, keys, names = distant[kind]
                    keep.update(names.values())
                else:
                    keys = demands(here, points or kind=='flora')
                    if (points and here[-1]!=2) or (kind=='flora' and here[-1]!=1):
                        keys = []
                    paths = {k: roofs.target(k) if kind == 'roof' else cache/('%d_%d.'%k+kind)
                             for k in keys + [(0, 0)]}
                    keep.update(str(p.relative_to(cache)) for p in paths.values())
                    if kind=='flora' and cloud.measured:
                        keep.update('%d_%d.points'%k for k in keys)
                active, retry = jobs[kind], attempts[kind]
                for key, job in list(active.items()):
                    if not job.done():
                        continue
                    del active[key]
                    try:
                        job.result()
                        retry.pop(key, None)
                        print('[OpenScene] Cached', '%d_%d.%s' % (*key, kind), flush=True)
                    except Exception as exc:
                        delay = min(90, 2 * retry.get(key, (0, 2))[1])
                        retry[key] = (now + delay, delay)
                        print(f'[OpenScene] {kind} {key} {exc}. Retry in {delay}s.', flush=True)
                if len(active) >= capacity[kind]:
                    continue
                for key in candidates(keys, active, retry, now):
                    if far:
                        name = names[key]
                        if name in verified:
                            continue
                        if lod_tiles.ready(cache / name, key, kind):
                            verified.add(name)
                            continue
                    elif kind == 'roads':
                        if roads.valid(paths[key],key):
                            continue
                    elif kind == 'flora':
                        if satellite.valid(paths[key],key):
                            continue
                        # Allow the street mask to arrive first on a cold start.
                        # Network outages must not block foliage indefinitely.
                        if (not cloud.measured and not roads.valid(cache/('%d_%d.roads'%key),key)
                                and now-waiting.setdefault(key,now)<8):
                            continue
                        waiting.pop(key,None)
                    elif kind == 'roof':
                        # The ground needs the same page even before building
                        # and road geometry arrives. It also colours new trees.
                        if roof_tiles.ready(paths[key], key):
                            continue
                    elif ready(paths[key], key, points):
                        continue
                    if points and not cloud.measured and not ready(target(cache, key, False), key, False):
                        continue
                    active[key] = pool.submit(build, key)
                    if len(active) >= capacity[kind]:
                        break
            if now >= next_prune:
                verified.clear()
                waiting = {k:v for k,v in waiting.items() if now-v<30}
                for kind, failed in attempts.items():
                    attempts[kind] = {k: v for k, v in failed.items() if v[0] + 120 > now}
                prune(cache, keep)
                next_prune = now + 15


def launch(command, directory, cache):
    # Keep Unreal as the process managed by run_sim.sh. No TCP service or
    # credentials. The bridge publishes only position and velocity to this file.
    cache.mkdir(parents=True, exist_ok=True)
    channel = cache / f'follow-{os.getpid()}.txt'
    channel.unlink(missing_ok=True)
    os.environ.update(XOVIUM_SCENE_CHANNEL=str(channel), XOVIUM_SCENE_CACHE=str(cache))
    os.environ['XOVIUM_SCENE_VEGETATION'] = '1'
    from roof_tiles import layer
    os.environ.pop('XOVIUM_ROOF_CACHE', None)
    try:
        tiles, local = layer(directory, cache)
        if tiles:
            os.environ['XOVIUM_ROOF_CACHE'] = str(tiles)
            if os.environ.get('XOVIUM_UE_GROUND_DETAIL'):
                os.environ['XOVIUM_UE_TERRAIN_MATERIAL'] = os.environ['XOVIUM_UE_GROUND_DETAIL']
            if local:
                os.environ['XOVIUM_ROOF_GEOTIFF'] = str(local)
    except (OSError, ValueError) as exc:
        print(f'[OpenScene] Procedural roofs only. {exc}', flush=True)
    subprocess.Popen([sys.executable, '-B', '-u', __file__, '--watch', str(os.getpid()),
                      str(channel), str(directory), str(cache)],
                     env=dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', RAYON_NUM_THREADS='2'),
                     close_fds=True)
    os.execv(command[0], command)


if __name__ == '__main__':
    if sys.argv[1] == '--watch':
        watch(int(sys.argv[2]), *map(Path, sys.argv[3:]))
    elif sys.argv[1] == '--seed':
        from stream_tiles import seed
        seed(*map(Path, sys.argv[2:]))
    elif sys.argv[1] == '--run':
        launch(sys.argv[2:], Path(os.environ['XOVIUM_UE_SCENE_MANIFEST']).parent,
               Path(os.environ['XOVIUM_SCENE_CACHE']))
    else:
        sys.exit('Use --seed, --watch or --run')
