"""On-demand aircraft-relative scheduling, in a fixed Dynamic Terrain coordinate frame."""
from collections import defaultdict
from functools import lru_cache
import json
from math import floor, hypot
import os
from pathlib import Path
import struct
import tempfile
from threading import Lock

import laspy
import numpy as np
from pyproj import Transformer
import shapely
import trimesh

from cloud import swiss_assets
from export import buildings, model
from terrain import METRES, Origin, Terrain

SIDE = 400
MAX_POINTS = 240000
MAX_VERTICES = 1500000
HEADER = struct.Struct('<4siii')
# Near meshes and distance geometry can request the same Overture area at
# startup. Keep unrelated downloads independent and bound the lock count.
_BLOCK_LOCKS = [Lock() for _ in range(32)]
_SURVEY_LOCKS = [Lock() for _ in range(32)]
_CATALOG_LOCKS = [Lock() for _ in range(16)]
_TERRAIN_LOCK = Lock()
_SURFACE_INIT = Lock()
POINT = np.dtype([('pos', '<f4', 3), ('rgb', 'u1', 3), ('cls', 'u1')])


def index(metres):
    return floor(metres / SIDE + .5)


def ownership(feature, origin):
    # Assign the entire feature (including holes and multiple parts) exactly once.
    west, south, east, north = shapely.geometry.shape(feature['geometry']).bounds
    e, n = origin.local((west + east) / 2, (south + north) / 2)
    return index(n), index(e)


def demands(position, points):
    n, e, y, x, vy, vx, mode = position
    if points and not mode:
        return []
    radius = 1 if points else 2
    # Keep one extra row on disk in the direction of travel. Recompute after
    # each fetch, so a turn or teleport immediately drops stale queued work.
    scale = min(16, SIDE / max(1, hypot(vy, vx)))
    ahead = (index(y + vy * scale), index(x + vx * scale))
    keys = {(a+i, b+j) for a, b in ((n, e), ahead)
            for i in range(-radius, radius+1) for j in range(-radius, radius+1)}
    def priority(k):
        distance = hypot(k[0]*SIDE - y, k[1]*SIDE - x)
        lead = hypot(k[0]*SIDE - y - vy*scale, k[1]*SIDE - x - vx*scale)
        return (k != (n, e), .4*distance + .6*lead, k)
    return sorted(keys, key=priority)


def atomic(path, write):
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=path.parent, prefix='.xov-stream-', delete=False) as f:
        try:
            write(f)
            f.close()
            os.replace(f.name, path)
        finally:
            Path(f.name).unlink(missing_ok=True)


def save_json(path, data):
    atomic(path, lambda f: f.write(json.dumps(data, separators=(',', ':'), allow_nan=False).encode()))


def target(cache, key, points):
    return cache / ('%d_%d.%s' % (*key, 'points' if points else 'mesh'))


def ready(path, key, points, *, nonempty=False):
    try:
        with path.open('rb') as f:
            tag, n, e, size = HEADER.unpack(f.read(HEADER.size))
            return (tag == (b'XPC1' if points else b'XMB1') and (n, e) == key and
                    int(nonempty) <= size <= (MAX_POINTS if points else MAX_VERTICES) and (points or size % 3 == 0)
                    and os.fstat(f.fileno()).st_size == HEADER.size + size * (16 if points else 12))
    except (OSError, struct.error):
        return False


def publish(cache, key, data, points, info):
    path = target(cache, key, points)
    if len(data) > (MAX_POINTS if points else MAX_VERTICES):
        raise ValueError(f'Cell {key} exceeds the per-cell memory budget')
    tag = b'XPC1' if points else b'XMB1'
    def write(f):
        f.write(HEADER.pack(tag, *key, len(data)))
        data.tofile(f)
    save_json(path.with_suffix(path.suffix + '.json'), info)
    atomic(path, write)


def samples(key, north, east, up, rgb, classes):
    # Retain an unbiased reproducible subset rather than the first LAS strip.
    select = slice(None)
    if len(up) > MAX_POINTS:
        select = np.random.default_rng(42).choice(len(up), MAX_POINTS, replace=False)
    result = np.empty(min(len(up), MAX_POINTS), dtype=POINT)
    result['pos'][:, 0] = north[select] - key[0]*SIDE
    result['pos'][:, 1] = east[select] - key[1]*SIDE
    result['pos'][:, 2] = up[select]
    result['rgb'] = rgb[select]
    result['cls'] = classes[select]
    return result


def synthetic(vertices):
    if not len(vertices):
        return np.empty(0, dtype=POINT)
    # Convert north/east to east/north for area-weighted sampling with upward roofs.
    mesh = trimesh.Trimesh(vertices=vertices[:, [1, 0, 2]],
                           faces=np.arange(len(vertices)).reshape(-1, 3), process=False)
    weights = mesh.area_faces.copy()
    weights[mesh.face_normals[:, 2] < -.5] = 0
    count = min(MAX_POINTS, max(1, int(weights.sum() * 2)))
    xyz, faces = trimesh.sample.sample_surface(mesh, count, face_weight=weights, seed=7)
    roof = mesh.face_normals[faces, 2] > .5
    rgb = np.where(roof[:, None], [139, 131, 123], [214, 203, 184])
    return samples((0, 0), xyz[:, 1], xyz[:, 0], xyz[:, 2], rgb, np.full(count, 6))


def describe(rows, features):
    """Keep Overture appearance hints with each solid, including multipart footprints."""
    by_id = {f['id']: f['properties'] for f in features}
    for row in rows:
        props = by_id.get(row['id']) or {}
        for field in ('class', 'subtype', 'num_floors', 'roof_shape', 'facade_color', 'roof_color'):
            if props.get(field):
                row[field] = props[field]
    return rows


def seed(directory, cache):
    """Reuse the installer survey and model. This also works without a network."""
    scene = json.loads((directory / 'scene.json').read_text())
    origin = Origin(**scene['origin'])
    key = (0, 0)
    if not ready(target(cache, key, False), key, False):
        features = json.loads((directory / 'footprints.geojson').read_text())['features']
        ids = {f['id'] for f in features if ownership(f, origin) == key}
        rows, records = [], []
        if scene['solids']:
            model_data = trimesh.load(directory / 'buildings.glb', force='mesh', process=False)
            triangles = model_data.triangles
            start = 0
            for record in scene['buildings']:
                end = start + record['triangles']
                if record['id'] in ids:
                    rows.append(triangles[start:end])
                    records.append(record)
                start = end
            if start != len(triangles):
                raise ValueError('Building mesh does not match the scene manifest')
        verts = (np.concatenate(rows).reshape(-1, 3)[:, [0, 2, 1]] if rows else np.empty((0, 3)))
        publish(cache, key, verts.astype('<f4'), False, dict(buildings=describe(records, features), source='scene.json'))
    if scene.get('swiss_stream') or ready(target(cache, key, True), key, True):
        return
    measured = 'survey' in scene
    if not measured:
        # Generate the samples from the owned triangles only. The original
        # editor sample includes buildings that extend from neighbouring cells.
        Source(directory, cache).points(key)
        return
    source = directory / 'survey.LAS'
    result = np.empty(0, dtype=POINT)
    if source.exists():
        data = laspy.read(source)
        step = max(1, len(data) // MAX_POINTS)
        selection = np.arange(0, len(data), step)
        # The cached canopy has already been adjusted to terrain on a 5 m grid.
        trees = directory / 'vegetation.LAS'
        if trees.exists():
            vegetation = laspy.read(trees)
            cls = np.asarray(data.classification)
            other = selection[(cls[selection] < 3) | (cls[selection] > 5)]
            tree_ids = np.arange(0, len(vegetation), step)
            combined = [data[other], vegetation[tree_ids]]
        else:
            combined = [data[selection]]
        def field(name):
            return np.concatenate([np.asarray(getattr(part, name)) for part in combined])
        rgb = np.column_stack([field(c) // 257 for c in ('red', 'green', 'blue')])
        result = samples(key, field('x'), -field('y'), field('z'), rgb, field('classification'))
    publish(cache, key, result, True, dict(source=source.name, measured=measured))


@lru_cache(maxsize=12)
def _footprints(path, bounds, release, latitude, longitude):
    # Shared read-only groups for the near model, horizon and vegetation mask.
    # The cache path and coordinate frame are part of the key.
    if not path.exists():
        def download(f):
            buildings(bounds, release, Path(f.name))
        atomic(path, download)
    origin = Origin(latitude, longitude)
    groups = defaultdict(list)
    for feature in json.loads(path.read_text())['features']:
        groups[ownership(feature, origin)].append(feature)
    return dict(groups)


@lru_cache(maxsize=24)
def _survey_catalog(bounds):
    return swiss_assets('swisssurface3d', bounds, '.copc.laz')


class FlightTerrain(Terrain):
    """Share decoded elevation tiles between workers without sharing mutable meshes."""
    def pixel(self, x, y):
        key = ((x // 256) % self.size, y // 256)
        tile = self.tiles.get(key)
        if tile is None:
            with _TERRAIN_LOCK:
                # Only a missing elevation page serialises terrain reads. Hits
                # hold a local array reference even if the page is later evicted.
                super().pixel(x, y)
                tile = self.tiles[key]
                if len(self.tiles) > 48:
                    del self.tiles[next(iter(self.tiles))]
        return tile[y % 256, x % 256]


@lru_cache(maxsize=2)
def _flight_terrain(latitude, longitude, zoom, cells, zero):
    terrain = FlightTerrain(Origin(latitude, longitude), zoom, cells)
    terrain.zero = zero
    return terrain


class Source:
    def __init__(self, directory, cache):
        self.cache = cache
        self.scene = json.loads((directory / 'scene.json').read_text())
        self.origin = Origin(**self.scene['origin'])
        self.measured = 'survey' in self.scene or bool(self.scene.get('swiss_stream'))
        self.terrain = None
        self.forward = Transformer.from_crs(4326, 2056, always_xy=True) if self.measured else None
        self.inverse = Transformer.from_crs(2056, 4326, always_xy=True) if self.measured else None

    def surface(self):
        if self.terrain is None:
            with _SURFACE_INIT:
                self.terrain = _flight_terrain(self.origin.lat, self.origin.lon, self.scene['zoom'],
                                               self.scene['cells_per_tile'], self.scene['raw_terrain_origin_m'])
        return self.terrain

    def bounds(self, key, radius=SIDE/2):
        n, e = key
        lat, lon = self.origin.lat + n*SIDE/METRES, self.origin.lon + e*SIDE/self.origin.lon_scale
        dx, dy = radius/self.origin.lon_scale, radius/METRES
        return (max(-180, lon-dx), max(-85, lat-dy), min(180, lon+dx), min(85, lat+dy))

    def block(self, n, e):
        # A single spatial query supplies 25 independent cells.
        path = self.cache / 'sources' / f'footprints_{n}_{e}.geojson'
        with _BLOCK_LOCKS[hash((n, e)) % len(_BLOCK_LOCKS)]:
            return _footprints(path, self.bounds((n, e), SIDE*2.5+1), self.scene['overture_release'],
                               self.origin.lat, self.origin.lon)

    def mesh(self, key):
        anchor = tuple((v+2)//5*5 for v in key)
        features = self.block(*anchor).get(key, [])
        meshes, rows, skipped = model(features, self.surface(), 1e9, None, 6.) if features else ([], [], {})
        vertices = np.empty((0, 3), dtype='<f4')
        if meshes:
            vertices = np.concatenate([m.triangles for m in meshes]).reshape(-1, 3)[:, [1, 0, 2]]
            vertices -= (key[0]*SIDE, key[1]*SIDE, 0)
        publish(self.cache, key, vertices.astype('<f4'), False,
                dict(overture_release=self.scene['overture_release'], buildings=describe(rows, features), skipped=skipped))

    def survey_km(self, i, j, coarse=False, deck_only=False):
        if coarse:
            # Several horizon jobs can reach the same survey square. Fetch
            # its root once, independently of the large near-survey cache.
            with _SURVEY_LOCKS[hash((i, j)) % len(_SURVEY_LOCKS)]:
                return self._root(i, j)
        return self._near_survey(i, j, deck_only)

    @lru_cache(maxsize=20)
    def _root(self, i, j):
        return self._read_survey(i, j, True, False)

    @lru_cache(maxsize=4)
    def _near_survey(self, i, j, deck_only):
        return self._read_survey(i, j, False, deck_only)

    def _read_survey(self, i, j, coarse, deck_only):
        # Distant crowns only need the root of the COPC hierarchy. Never
        # substitute these sparse returns for the original three survey levels.
        layer = 'root' if coarse else 'copc'
        path = self.cache / 'sources' / f'{layer}_{i}_{j}.npz'
        if path.exists():
            with np.load(path, allow_pickle=False) as data:
                hits = data['returns']
                if deck_only:
                    hits = hits[hits['cls']==17]
                return hits, str(data['source'])
        # A catalogue query supplies a 3 by 3 group, but fetch point data
        # only for the kilometre squares a requested cell actually intersects.
        a, b = i//3*3000, j//3*3000
        bounds = self.inverse.transform_bounds(a+400, b+400, a+2600, b+2600)
        try:
            with _CATALOG_LOCKS[hash((a, b)) % len(_CATALOG_LOCKS)]:
                urls = _survey_catalog(bounds)
        except ValueError:
            # A region with many historical surveys may exceed the page size.
            bounds = self.inverse.transform_bounds(i*1000+400, j*1000+400, i*1000+600, j*1000+600)
            urls = _survey_catalog(bounds)
        url = urls.get(f'{i}-{j}')
        if not url:
            return np.empty(0, dtype=POINT), None
        with laspy.CopcReader.open(url, http_num_threads=3) as reader:
            if reader.header.parse_crs().to_epsg() != 2056:
                raise ValueError('Swiss LiDAR must be in LV95')
            # A road tile outside the point grid should not pull in the
            # entire near cloud. Retain two levels for fitting bridge grades.
            pts = reader.query(level=range(1 if coarse else 2 if deck_only else 3))
        good = (pts.withheld == 0)
        x, y = np.asarray(pts.x)[good], np.asarray(pts.y)[good]
        east, north = self.origin.local(*self.inverse.transform(x, y))
        up, cls = np.asarray(pts.z)[good], np.asarray(pts.classification)[good].copy()
        # Align the measured height above ground with the same triangulated
        # terrain as Xovium. Interpolate sparse ground from neighbouring cells.
        gx = np.clip(((x-i*1000)/10).astype(int), 0, 99)
        gy = np.clip(((y-j*1000)/10).astype(int), 0, 99)
        cell = gx + gy*100
        ground = cls == 2
        counts = np.bincount(cell[ground], minlength=10000)
        sums = np.bincount(cell[ground], weights=up[ground], minlength=10000)
        z = np.where(counts > 0, sums / np.maximum(counts, 1), np.nan).reshape(100, 100)
        for _ in range(12):
            if np.isfinite(z).all(): break
            pad = np.pad(z, 1, constant_values=np.nan)
            neighbours = np.stack((pad[1:-1,:-2], pad[1:-1,2:], pad[:-2,1:-1], pad[2:,1:-1]))
            z = np.where(np.isfinite(z), z, np.nansum(neighbours, axis=0) /
                         np.maximum(1, np.isfinite(neighbours).sum(axis=0)))
            z[(~np.isfinite(neighbours).any(axis=0)) & (counts.reshape(100, 100) == 0)] = np.nan
        centres = np.arange(10000)
        e, n = self.origin.local(*self.inverse.transform(i*1000+5+10*(centres%100), j*1000+5+10*(centres//100)))
        surface = self.surface()
        height = np.array([surface.height(a, b) for a, b in zip(e, n)])
        relative = up - z.ravel()[cell]
        valid = np.isfinite(relative)
        cls[(cls >= 3) & (cls <= 5) & (relative < 1)] = 1
        data = np.empty(int(valid.sum()), dtype=POINT)
        data['pos'] = np.column_stack((north[valid], east[valid], (relative + height[cell])[valid]))
        data['cls'] = cls[valid]
        palette = np.full((256, 3), (158, 153, 138), np.uint8)
        palette[2], palette[3:6], palette[6], palette[9] = (162, 151, 129), (70, 114, 55), (162, 120, 94), (55, 119, 164)
        data['rgb'] = palette[cls[valid]]
        if deck_only:
            return data[data['cls']==17], url
        atomic(path, lambda f: np.savez(f, returns=data, source=url))
        return data, url

    def points(self, key):
        if not self.measured:
            vertices = np.fromfile(target(self.cache, key, False), dtype='<f4', offset=HEADER.size).reshape(-1, 3)
            publish(self.cache, key, synthetic(vertices), True, dict(measured=False))
            return
        west, south, east, north = self.forward.transform_bounds(*self.bounds(key))
        chunks, sources, missing = [], [], []
        for i in range(floor(west / 1000), floor(east / 1000)+1):
            for j in range(floor(south / 1000), floor(north / 1000)+1):
                data, url = self.survey_km(i, j)
                if not url:
                    missing.append((i,j))
                    continue
                sources.append(url)
                p = data['pos']
                mask = ((np.floor(p[:, 0]/SIDE + .5) == key[0]) & (np.floor(p[:, 1]/SIDE + .5) == key[1]))
                chunks.append(data[mask])
        out = np.empty(0, dtype=POINT)
        if chunks:
            data = np.concatenate(chunks)
            out = samples(key, *data['pos'].T, data['rgb'], data['cls'])
        publish(self.cache, key, out, True, dict(measured=True, sources=sources, missing=missing))
