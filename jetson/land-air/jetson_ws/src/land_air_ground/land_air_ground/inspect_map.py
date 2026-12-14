"""List plausible horizontal surfaces and the size of continuous ground regions."""
from collections import Counter
from pathlib import Path
import argparse

import numpy as np
from scipy.ndimage import distance_transform_edt, label

from .control import Config
from .ground_map import GroundMap, _read_header, _visit_tree


def candidates(filename, limit=10):
    areas = Counter()
    with Path(filename).expanduser().open('rb') as stream:
        resolution, size = _read_header(stream)

        def count(x, y, z, span, occupied):
            if occupied:
                areas[z + span] += span * span

        _visit_tree(stream, count, size)
    return [level * resolution for level, _ in areas.most_common(limit)]


def region(grid):
    # Four-neighbour connectivity agrees with A* that forbids diagonal corner cuts.
    labels, n = label(grid.safe)
    if not n:
        raise ValueError('no continuous supported region')
    counts = np.bincount(labels.ravel())
    largest = counts[1:].argmax() + 1
    distance = distance_transform_edt(labels == largest)
    i, j = np.unravel_index(distance.argmax(), labels.shape)
    x = grid.origin[0] + (i + .5) * grid.resolution
    y = grid.origin[1] + (j + .5) * grid.resolution
    return counts[largest] * grid.resolution**2, x, y


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('config')
    parser.add_argument('map_file')
    parser.add_argument('floor', nargs='?', type=float)
    args = parser.parse_args()
    cfg = Config.load(args.config)
    levels = candidates(args.map_file) if args.floor is None else [args.floor]
    print('候选平面可能包括桌面或天花板，请按实际测量确认地面。')
    found = False
    for level in levels:
        try:
            grid = GroundMap.load(args.map_file, level, cfg.radius_m + cfg.margin_m,
                                  cfg.height_m + cfg.margin_m, cfg.max_cells)
            area, x, y = region(grid)
            print(f'Z={grid.floor_z:.3f} m  最大连通可行区={area:.2f} m²  区内参考点=({x:.2f}, {y:.2f})')
            found = True
        except ValueError as exc:
            print(f'Z={level:.3f} m  {exc}')
    if not found:
        raise SystemExit('该范围未找到可行区。请指定实测地面 Z 或补扫地面和车体高度范围。')
