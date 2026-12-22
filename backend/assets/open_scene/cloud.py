"""Small, anonymous swissSURFACE3D crops and local Unreal LAS files."""

from math import floor

import laspy
import numpy as np
from pyproj import Transformer
import requests
import shapely

CATALOG = "https://data.geo.admin.ch/api/stac/v0.9/collections/ch.swisstopo."


def write_las(path, east, north, up, classes, rgb, intensity=None):
    """Use local coordinates. UE 5.6's LAS reader reverses Y during import."""
    cloud = laspy.create(point_format=2, file_version="1.2")
    cloud.header.scales = np.full(3, 0.001)
    cloud.x, cloud.y, cloud.z = north, -east, up
    cloud.classification = classes
    cloud.red, cloud.green, cloud.blue = rgb.astype(np.uint16).T * 257
    cloud.intensity = intensity if intensity is not None else np.full(len(up), 65535)
    cloud.write(path)


def swiss_assets(collection, bounds, suffix):
    url = CATALOG + collection + "/items"
    response = requests.get(url, params={"bbox": ",".join(map(str, bounds)), "limit": 100}, timeout=30)
    response.raise_for_status()
    items = response.json()
    if any(link["rel"] == "next" for link in items["links"]):
        raise ValueError("Too many Swiss catalog results. Use a smaller area.")
    latest = {}
    for feature in sorted(items["features"], key=lambda f: f["properties"]["datetime"]):
        for name, asset in feature["assets"].items():
            if name.endswith(suffix):
                tile = feature["id"].split("_")[-1]
                latest[tile] = asset["href"]
    return latest


def aerial_rgb(url, x, y):
    import rasterio
    from rasterio.windows import Window

    # Read a window of the public Cloud Optimized GeoTIFF, never the full mosaic.
    with rasterio.Env(GDAL_DISABLE_READDIR_ON_OPEN="EMPTY_DIR", GDAL_HTTP_TIMEOUT="45"):
        with rasterio.open(url) as src:
            if src.crs.to_epsg() != 2056:
                raise ValueError(f"Unexpected SWISSIMAGE coordinates in {url}")
            col, row = (~src.transform) * (x, y)
            col = np.clip(np.floor(col).astype(int), 0, src.width - 1)
            row = np.clip(np.floor(row).astype(int), 0, src.height - 1)
            window = Window(col.min(), row.min(), np.ptp(col) + 1, np.ptp(row) + 1)
            data = src.read((1, 2, 3), window=window)
            return data[:, row - window.row_off, col - window.col_off].T


def ortho_texture(photos, bounds, half_size, output):
    """Reproject the Swiss grid onto the actor's linear longitude/latitude grid."""
    from PIL import Image
    import rasterio
    from rasterio.transform import from_bounds
    from rasterio.warp import reproject, Resampling

    # Keep one mipmapped, power-of-two texture at roughly 10 cm/pixel.
    size = int(np.clip(2 ** round(np.log2(max(1, 2 * half_size / 0.1))), 64, 4096))
    data = np.zeros((3, size, size), dtype=np.uint8)
    with rasterio.Env(GDAL_DISABLE_READDIR_ON_OPEN="EMPTY_DIR", GDAL_HTTP_TIMEOUT="45"):
        for photo in photos:
            with rasterio.open(photo) as src:
                reproject(rasterio.band(src, (1, 2, 3)), data,
                          dst_transform=from_bounds(*bounds, size, size), dst_crs="EPSG:4326",
                          resampling=Resampling.bilinear, init_dest_nodata=False)
    Image.fromarray(data.transpose(1, 2, 0)).save(output, compress_level=2)
    return size


def swiss_crop(origin, half_size, output, colour):
    bounds = origin.bounds(half_size)
    forward = Transformer.from_crs(4326, 2056, always_xy=True)
    inverse = Transformer.from_crs(2056, 4326, always_xy=True)
    west, south, east, north = forward.transform_bounds(*bounds)
    lidar = swiss_assets("swisssurface3d", bounds, ".copc.laz")
    photos = swiss_assets("swissimage-dop10", bounds, "_0.1_2056.tif") if colour else {}
    sources, chunks, photo_tiles = [], [], []
    for i in range(floor(west / 1000), floor(east / 1000) + 1):
        for j in range(floor(south / 1000), floor(north / 1000) + 1):
            tile = f"{i}-{j}"
            if tile not in lidar or (colour and tile not in photos):
                raise ValueError(f"No matching Swiss COPC or imagery for {tile}. "
                                 "Try without --rgb or without --swiss-lidar.")
            if colour:
                photo_tiles.append(photos[tile])
            print("Reading", lidar[tile], flush=True)
            sources.append(lidar[tile])
            with laspy.CopcReader.open(lidar[tile], http_num_threads=3) as reader:
                if reader.header.parse_crs().to_epsg() != 2056:
                    raise ValueError(f"Unexpected LiDAR coordinates in {tile}")
                box = laspy.copc.Bounds(np.array([west, south]), np.array([east, north]))
                pts = reader.query(box)
            if not len(pts):
                continue
            x, y = np.asarray(pts.x), np.asarray(pts.y)
            e, n = origin.local(*inverse.transform(x, y))
            keep = (np.abs(e) <= half_size) & (np.abs(n) <= half_size) & (pts.withheld == 0)
            if not keep.any():
                continue
            cls = np.asarray(pts.classification)[keep]
            if colour:
                print("Sampling", photos[tile], flush=True)
                rgb = aerial_rgb(photos[tile], x[keep], y[keep])
            else:
                rgb = np.full((len(cls), 3), 165, np.uint8)
                for k, colour_rgb in {2: (193, 173, 146), 3: (86, 145, 90), 6: (196, 96, 65),
                                      9: (64, 144, 178), 26: (238, 215, 171)}.items():
                    rgb[cls == k] = colour_rgb
            chunks.append((e[keep], n[keep], np.asarray(pts.z)[keep], cls, rgb, pts.intensity[keep]))
    if not chunks:
        raise ValueError("No LiDAR returns in this area.")
    e, n, z, cls, rgb, intensity = (np.concatenate(a) for a in zip(*chunks))
    ground = cls == 2
    distance2 = e[ground] ** 2 + n[ground] ** 2
    if not len(distance2) or distance2.min() > 50**2:
        raise ValueError("No class 2 ground within 50 m of the origin to anchor the cloud.")
    count = min(50, len(distance2))
    nearby = np.argpartition(distance2, count - 1)[:count]
    zero = float(np.median(z[ground][nearby]))
    write_las(output / "survey.LAS", e, n, z - zero, cls, rgb, intensity)
    metadata = {
        "sources": sources + photo_tiles, "points": len(cls),
        "class_counts": dict(zip(*[a.tolist() for a in np.unique(cls, return_counts=True)])),
        "colour": "SWISSIMAGE projected from above" if colour else "class palette",
        "ground_ln02_m": zero, "ground_sample_radius_m": float(np.sqrt(distance2[nearby].max())),
        "las_axes_m": ["north", "west", "up from local survey ground"],
    }
    if colour:
        metadata["ortho_size_px"] = ortho_texture(photo_tiles, bounds, half_size, output / "ortho.png")
    return RoofSurvey(e, n, z, cls, half_size), metadata


class RoofSurvey:
    """Estimate height above local ground only where classification supports it."""

    def __init__(self, e, n, z, cls, half_size):
        self.coverage = shapely.box(-half_size, -half_size, half_size, half_size)
        self.samples = {}
        for label in (2, 6):
            mask = cls == label
            self.samples[label] = (e[mask], n[mask], z[mask])

    def heights(self, label, area):
        x, y, z = self.samples[label]
        x0, y0, x1, y1 = area.bounds
        keep = (x > x0) & (x < x1) & (y > y0) & (y < y1)
        return z[keep][shapely.contains_xy(area, x[keep], y[keep])]

    def estimate(self, polygon):
        ring = polygon.buffer(4)
        if not self.coverage.covers(ring):
            return None
        roof = self.heights(6, polygon)
        ground = self.heights(2, ring.difference(polygon))
        if min(len(roof), len(ground)) < 20 or len(roof) < polygon.area:
            return None
        height = float(np.percentile(roof, 90) - np.median(ground))
        return height if height >= 2 else None
