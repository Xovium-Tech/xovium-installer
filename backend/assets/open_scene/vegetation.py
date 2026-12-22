"""Make a visual layer of measured vegetation relative to the streamed terrain."""
import json
from pathlib import Path
import sys

import laspy
import numpy as np

from terrain import Terrain, Origin


def prepare(directory):
    manifest = directory / 'scene.json'
    info = json.loads(manifest.read_text())
    surface = Terrain(Origin(**info['origin']), info['zoom'], info['cells_per_tile'])
    data = laspy.read(directory / 'survey.LAS')
    cls = np.asarray(data.classification)
    ground = cls == 2
    vegetation = np.flatnonzero((cls >= 3) & (cls <= 5))
    # Estimate local ground from 5 m cells. Leave out cells with no reliable
    # reference, plus grass and low shrub returns that would obscure the road.
    half = info['half_size_m']
    width = int(np.ceil(2 * half / 5))
    e, n, z = -np.asarray(data.y), np.asarray(data.x), np.asarray(data.z)
    def cell(axis):
        return np.clip(((axis + half) / 5).astype(int), 0, width - 1)

    index = cell(e) + width * cell(n)
    count = np.bincount(index[ground], minlength=width**2)
    total = np.bincount(index[ground], weights=z[ground], minlength=width**2)
    mean = total / np.maximum(count, 1)
    cells = index[vegetation]
    keep = vegetation[(count[cells] >= 5) & (z[vegetation] - mean[cells] >= 1.0)]
    if len(keep):
        offset = np.zeros_like(mean)
        for i in np.unique(index[keep]):
            x = (i % width + 0.5) * 5 - half
            y = (i // width + 0.5) * 5 - half
            offset[i] = surface.height(x, y) - mean[i]
        trees = data[keep]
        trees.z = z[keep] + offset[index[keep]]
        trees.write(directory / 'vegetation.LAS')
    info['vegetation_points'] = len(keep)
    info['vegetation_alignment'] = 'Classes 3–5 at least 1 m above measured ground, adjusted to the terrain in 5 m cells'
    manifest.write_text(json.dumps(info, indent=2, ensure_ascii=False) + '\n')


if __name__ == '__main__':
    prepare(Path(sys.argv[1]))
