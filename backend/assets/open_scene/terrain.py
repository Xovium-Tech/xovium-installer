"""Reproduce the plugin's near mesh for static building placement, in metres."""

from functools import lru_cache
from io import BytesIO
from math import asinh, atan, cos, degrees, floor, pi, radians, sinh, tan

import numpy as np
from PIL import Image
import requests

METRES = 6378137.0 * pi / 180
TERRARIUM = "https://s3.amazonaws.com/elevation-tiles-prod/terrarium/{z}/{x}/{y}.png"


class Origin:
    def __init__(self, latitude, longitude):
        self.lat, self.lon = latitude, longitude
        self.lon_scale = METRES * cos(radians(latitude))

    def local(self, lon, lat):
        # East, north in metres. Only the file writers change axes for Unreal.
        return (lon - self.lon) * self.lon_scale, (lat - self.lat) * METRES

    def bounds(self, half_size):
        dx, dy = half_size / self.lon_scale, half_size / METRES
        return self.lon - dx, self.lat - dy, self.lon + dx, self.lat + dy


class Terrain:
    """Match TerrainBuilder's b-c diagonal and TileStore's pixel-centre sampling."""

    def __init__(self, origin, zoom=14, cells=32):
        self.origin = origin
        self.zoom, self.cells = zoom, cells
        self.size = 2**zoom
        self.tiles = {}
        self.vertex = lru_cache(maxsize=65536)(self._vertex)
        self.zero = self.raw(*self.tile_xy(0, 0))

    def tile_xy(self, east, north):
        lat = self.origin.lat + north / METRES
        lon = self.origin.lon + east / self.origin.lon_scale
        return ((lon + 180) / 360 * self.size,
                (1 - asinh(tan(radians(lat))) / pi) / 2 * self.size)

    def pixel(self, x, y):
        key = ((x // 256) % self.size, y // 256)
        if key not in self.tiles:
            url = TERRARIUM.format(z=self.zoom, x=key[0], y=key[1])
            response = requests.get(url, timeout=30)
            response.raise_for_status()
            with Image.open(BytesIO(response.content)) as image:
                if image.size != (256, 256):
                    raise ValueError(f"Unexpected Terrarium dimensions from {url}")
                rgb = np.asarray(image.convert("RGB"), dtype=float)
            self.tiles[key] = rgb @ [256., 1., 1. / 256] - 32768
        return self.tiles[key][y % 256, x % 256]

    def raw(self, tx, ty):
        px, py = tx * 256 - 0.5, ty * 256 - 0.5
        i, j = floor(px), floor(py)
        u, v = px - i, py - j
        top = (1 - u) * self.pixel(i, j) + u * self.pixel(i + 1, j)
        bottom = (1 - u) * self.pixel(i, j + 1) + u * self.pixel(i + 1, j + 1)
        return (1 - v) * top + v * bottom

    def _vertex(self, i, j):
        return self.raw(i / self.cells, j / self.cells) - self.zero

    def height(self, east, north):
        tx, ty = self.tile_xy(east, north)
        x, y = tx * self.cells, ty * self.cells
        i, j = floor(x), floor(y)

        def latitude(row):
            return degrees(atan(sinh(pi * (1 - 2 * row / (self.size * self.cells)))))

        # Unreal interpolates in world coordinates, not in Mercator Y.
        top = latitude(j)
        u = x - i
        v = (top - self.origin.lat - north / METRES) / (top - latitude(j + 1))
        b, c = self.vertex(i + 1, j), self.vertex(i, j + 1)
        if u + v <= 1:
            return (1 - u - v) * self.vertex(i, j) + u * b + v * c
        return (u + v - 1) * self.vertex(i + 1, j + 1) + (1 - v) * b + (1 - u) * c
