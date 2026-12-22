"""Lightweight, visual-only buildings and canopy for the terrain's outer cells."""
from math import ceil, floor, hypot
import os
import struct

import numpy as np
import shapely

from export import choose_height, polygons
from stream_tiles import HEADER, SIDE, Source, atomic, index

# Each visual instance stores a local centre, bottom, top, half-axis, half-width
# and a stable tint. Never consume a proxy as survey, building or collision data.
STRIDE = 32
TAGS = {'blocks': b'XBL1', 'crowns': b'XTR1'}
MAX_RECORDS = 4096


def coverage(radius, north, east):
    # The aircraft can be anywhere inside the centre cell. Test the shortest
    # distance between the two cells, so movement within a cell never opens a gap.
    span = ceil(radius / SIDE)
    for i in range(-span, span + 1):
        for j in range(-span, span + 1):
            if hypot(max(abs(i)-1, 0), max(abs(j)-1, 0))*SIDE < radius:
                yield north+i, east+j


def plan_key(position, radius):
    n, e, y, x, vy, vx, mode = position
    lead = min(16, SIDE / max(1, hypot(vy, vx)))
    ahead = index(y+vy*lead), index(x+vx*lead)
    return n, e, mode, radius, ahead


def demands(position, radius, kind):
    n, e, y, x, vy, vx, mode = position
    if not radius or (kind == 'crowns' and mode != 1):
        return []
    lead = min(16, SIDE / max(1, hypot(vy, vx)))
    ahead = plan_key(position, radius)[-1]
    cells = set(coverage(radius, n, e))
    cells.update(coverage(radius, *ahead))
    # Keep lightweight stand-ins under the outside ring of full-detail tiles.
    # This allows them to become visible as soon as the aircraft crosses a seam.
    if kind == 'blocks':
        cells.difference_update((n+i,e+j) for i in (-1,0,1) for j in (-1,0,1))
    else:
        cells.discard((n,e))
    return sorted(cells, key=lambda k: (hypot(k[0]*SIDE-y-vy*lead*.6, k[1]*SIDE-x-vx*lead*.6), k))


def ready(path, key, kind):
    try:
        with path.open('rb') as f:
            tag, n, e, count = HEADER.unpack(f.read(HEADER.size))
            return (tag == TAGS[kind] and (n, e) == key and 0 <= count <= MAX_RECORDS
                    and os.fstat(f.fileno()).st_size == HEADER.size + STRIDE*count)
    except (OSError, struct.error):
        return False


def publish(cache, key, kind, rows):
    data = np.asarray(rows, dtype='<f4').reshape(-1, 8)
    if len(data) > MAX_RECORDS or not np.isfinite(data).all():
        raise ValueError(f'Invalid {kind} input for {key}')

    def write(f):
        f.write(HEADER.pack(TAGS[kind], *key, len(data)))
        data.tofile(f)
    atomic(cache / ('%d_%d.' % key + kind), write)


class Distant(Source):
    def blocks(self, key):
        anchor = tuple((v+2)//5*5 for v in key)
        features = self.block(*anchor).get(key, ())
        rows = []
        for feature in features:
            props = feature['properties']
            if props.get('is_underground'):
                continue
            height, _ = choose_height(props, None, 6.)
            bottom = max(0, props.get('min_height') or 0)
            if height <= bottom:
                continue
            geom = shapely.transform(shapely.geometry.shape(feature['geometry']),
                                     self.origin.local, interleaved=False)
            for poly in polygons(geom):
                if poly.area < 24 and height < 12:
                    continue
                rect = shapely.oriented_envelope(poly)
                if rect.area < 1:
                    continue
                p = np.asarray(rect.exterior.coords)[:4, ::-1]  # north, east
                n, e = (p[0]+p[2])*.5
                # Reduce the area overstatement of concave outlines and courtyards.
                scale = float(np.clip(np.sqrt(poly.area/rect.area), .65, 1.))
                dn, de = (p[1]-p[0])*(.5*scale)
                half = hypot(*(p[2]-p[1]))*.5*scale
                ground = self.surface().height(e, n)
                rows.append((n-key[0]*SIDE, e-key[1]*SIDE, ground+(bottom or -1.5),
                             ground+height, dn, de, half, (n*.11+e*.29)%1))
        if len(rows) > MAX_RECORDS:
            rows = sorted(rows, key=lambda v: (v[3]-v[2])*hypot(v[4],v[5])*v[6],
                          reverse=True)[:MAX_RECORDS]
        publish(self.cache, key, 'blocks', rows)

    def crowns(self, key):
        from satellite import distant
        if not self.measured:
            publish(self.cache,key,'crowns',list(distant(self,key,[])))
            return
        west, south, east, north = self.forward.transform_bounds(*self.bounds(key))
        chunks, missing = [], []
        for i in range(floor(west/1000), floor(east/1000)+1):
            for j in range(floor(south/1000), floor(north/1000)+1):
                data, url = self.survey_km(i, j, coarse=True)
                if not url:
                    missing.append((i,j))
                    continue
                n, e, z = data['pos'].T
                cls = data['cls']
                mask = ((np.floor(n/SIDE+.5) == key[0]) & (np.floor(e/SIDE+.5) == key[1])
                        & (cls >= 3) & (cls <= 5))
                chunks.append(data['pos'][mask])
        rows = []
        if chunks:
            xyz = np.concatenate(chunks)
            xyz[:, :2] -= (key[0]*SIDE, key[1]*SIDE)
            # One representative treetop per 10 m square, chosen from real hits.
            cells = np.floor((xyz[:, :2]+SIDE/2)/10).astype(int)
            order = np.argsort(-xyz[:, 2], kind='stable')
            ids, idx, count = np.unique((cells[:, 0]*40+cells[:, 1])[order],
                                        return_index=True, return_counts=True)
            surface = self.surface() if len(ids) else None
            for (n,e,top), hits in zip(xyz[order[idx]], count):
                n, e, top = float(n), float(e), float(top)
                ground = surface.height(e+key[1]*SIDE, n+key[0]*SIDE)
                h = top-ground
                if h < 3 or h > 58:
                    continue
                width = min(7., 1.+h*.23+min(2., hits*.26))
                rows.append((n, e, ground+.26*h, top, width, 0, width*.91, (n*.38+e*.19)%1))
        if missing:
            rows.extend(distant(self,key,missing))
        publish(self.cache, key, 'crowns', rows)
