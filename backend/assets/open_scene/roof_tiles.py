"""North-up RGB roof imagery, prepared off the Unreal and collision threads."""
from functools import lru_cache
import hashlib
import json
from math import floor
import os
from pathlib import Path
import struct

from cloud import swiss_assets
from stream_tiles import Source, atomic, save_json

# Each 400 m owner cell has an extra 56 m apron for buildings across a seam.
SPAN, SIZE = 512, 1024
HEADER = struct.Struct('<4siii')
BYTES = HEADER.size + 4 * (4 * SIZE**2 - 1) // 3


def layer(directory, cache):
    override = os.environ.get('XOVIUM_ROOF_GEOTIFF')
    if override:
        path = Path(override).expanduser().resolve()
        if path.suffix.lower() not in ('.tif', '.tiff') or not path.is_file():
            raise ValueError('XOVIUM_ROOF_GEOTIFF must point to a local RGB GeoTIFF')
        stat = path.stat()
        key = hashlib.sha256(f'{path}:{stat.st_size}:{stat.st_mtime_ns}'.encode()).hexdigest()[:16]
        return cache / ('roofs-' + key), path
    scene = json.loads((directory / 'scene.json').read_text())
    if 'survey' in scene or scene.get('swiss_stream'):
        return cache / 'roofs-swiss', None
    return None, None


def ready(path, key):
    try:
        with path.open('rb') as f:
            return (HEADER.unpack(f.read(HEADER.size)) == (b'XRF1', *key, SIZE)
                    and os.fstat(f.fileno()).st_size == BYTES)
    except (OSError, struct.error):
        return False


def write_tile(path, key, rgba, metadata):
    """Supply the complete mip pyramid. Alpha zero requests procedural roofing."""
    from PIL import Image
    if rgba.shape != (SIZE, SIZE, 4) or rgba.dtype.name != 'uint8':
        raise ValueError('Unexpected orthophoto layout')
    def write(f):
        f.write(HEADER.pack(b'XRF1', *key, SIZE))
        image = Image.fromarray(rgba)
        while True:
            f.write(image.tobytes('raw', 'BGRA'))
            if image.width == 1:
                return
            image = image.reduce(2)
    save_json(path.with_suffix('.roof.json'), metadata)
    atomic(path, write)


class RoofSource(Source):
    def __init__(self, directory, cache, layer_dir, geotiff):
        super().__init__(directory, cache)
        self.directory, self.root, self.local = directory, layer_dir, geotiff

    def target(self, key):
        return self.root / ('%d_%d.roof' % key)

    @lru_cache(maxsize=8)
    def photo_km(self, i, j):
        # Read only one overview of each public kilometre square. The same
        # download serves adjacent cells, including their overlap.
        import rasterio
        from rasterio.enums import Resampling
        from rasterio.transform import from_bounds
        bounds = self.inverse.transform_bounds(i*1000+400, j*1000+400, i*1000+600, j*1000+600)
        # A second, 2 m product can share the same catalogue item.
        urls = swiss_assets('swissimage-dop10', bounds, ('_0.1_2056.tif', '_0.25_2056.tif'))
        url = urls.get(f'{i}-{j}')
        if not url:
            return None
        if not url.startswith('https://data.geo.admin.ch/'):
            raise ValueError('Unexpected SWISSIMAGE asset URL')
        with rasterio.Env(GDAL_DISABLE_READDIR_ON_OPEN='EMPTY_DIR', GDAL_HTTP_TIMEOUT='25',
                          GDAL_HTTP_CONNECTTIMEOUT='8'):
            with rasterio.open(url) as src:
                if src.crs.to_epsg() != 2056 or src.count < 3 or src.dtypes[0] != 'uint8':
                    raise ValueError('Unexpected SWISSIMAGE grid or pixel type')
                rgb = src.read((1, 2, 3), out_shape=(3, 2500, 2500), resampling=Resampling.bilinear)
                return rgb, from_bounds(*src.bounds, 2500, 2500), url

    def build(self, key):
        import numpy as np
        import rasterio
        from rasterio.transform import from_bounds
        from rasterio.warp import reproject, Resampling
        from PIL import Image
        bounds = self.bounds(key, SPAN/2)
        out = np.zeros((4, SIZE, SIZE), dtype=np.uint8)
        sources = []

        def project(rgb, transform, crs, nodata=0):
            reproject(rgb, out, src_transform=transform, src_crs=crs, dst_alpha=4,
                      dst_crs='EPSG:4326', dst_transform=from_bounds(*bounds, SIZE, SIZE),
                      src_nodata=nodata, init_dest_nodata=False, resampling=Resampling.bilinear)

        if self.local:
            with rasterio.open(self.local, driver='GTiff') as src:
                if not src.crs or src.count < 3 or any(t != 'uint8' for t in src.dtypes[:3]):
                    raise ValueError('Provide a georeferenced 8-bit RGB GeoTIFF')
                project(rasterio.band(src, (1, 2, 3)), src.transform, src.crs, src.nodata)
            sources.append(self.local.name)
        elif key == (0, 0) and (self.directory / 'ortho.png').is_file():
            with Image.open(self.directory / 'ortho.png') as image:
                rgb = np.asarray(image.convert('RGB')).transpose(2, 0, 1)
                project(rgb, from_bounds(*self.scene['bbox_wgs84'], image.width, image.height), 'EPSG:4326')
            sources.append('ortho.png')
        else:
            w, s, e, n = self.forward.transform_bounds(*bounds)
            for i in range(floor(w/1000), floor(e/1000)+1):
                for j in range(floor(s/1000), floor(n/1000)+1):
                    photo = self.photo_km(i, j)
                    if photo:
                        rgb, transform, url = photo
                        project(rgb, transform, 'EPSG:2056')
                        sources.append(url)
        write_tile(self.target(key), key, np.ascontiguousarray(out.transpose(1, 2, 0)),
                   dict(bbox_wgs84=bounds, sources=sources,
                        credit='Local GeoTIFF' if self.local else '©swisstopo',
                        coverage=round(np.count_nonzero(out[3]) / SIZE**2, 5)))
