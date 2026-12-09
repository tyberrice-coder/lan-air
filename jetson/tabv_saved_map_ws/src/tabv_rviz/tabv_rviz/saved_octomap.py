"""Read an OctoMap binary OcTree into the TABV planner's observed-space grid."""
from math import floor, isfinite, prod
from numbers import Integral
from pathlib import Path

import numpy as np

from .camera_map import CameraMap


# The dense planner also builds integral volumes and scipy EDT scratch arrays.
MAX_GRID_CELLS = 4_000_000


def _read_header(stream):
    if stream.readline(256).rstrip() != b'# Octomap OcTree binary file':
        raise ValueError('Expected a binary OctoMap .bt file from octomap_saver_node')
    fields = {}
    while stream.tell() < 65536:
        line = stream.readline(4096)
        if not line:
            break
        line = line.strip()
        if line == b'data':
            break
        if line and not line.startswith(b'#'):
            parts = line.split(None, 1)
            if len(parts) != 2:
                raise ValueError('Invalid OctoMap header field')
            fields[parts[0]] = parts[1]
    else:
        raise ValueError('Oversized OctoMap header')
    if line != b'data' or fields.get(b'id') not in (b'OcTree', b'ColorOcTree'):
        raise ValueError('Expected an OcTree or ColorOcTree binary payload')
    resolution = float(fields.get(b'res', b'0'))
    size = int(fields.get(b'size', b'0'))
    if size <= 1 or resolution <= 0 or not isfinite(resolution * 65536):
        raise ValueError('Empty OctoMap or invalid map resolution')
    return resolution, size


def _visit_tree(stream, visit, expected_size):
    """Binary order follows OccupancyOcTreeBase::readBinaryNode (depth 16)."""
    def descend(x, y, z, span):
        bits = stream.read(2)
        if len(bits) != 2:
            raise ValueError('Truncated OctoMap tree')
        children = bits[0] | (bits[1] << 8)
        if not children:
            raise ValueError('Empty interior node in OctoMap')
        half = span // 2
        count = 1
        for index in range(8):
            code = (children >> (2 * index)) & 3
            if not code:
                continue
            i = x + half * (index & 1)
            j = y + half * ((index >> 1) & 1)
            k = z + half * ((index >> 2) & 1)
            if code == 3:
                if half == 1:
                    raise ValueError('OctoMap exceeds depth 16')
                count += descend(i, j, k, half)
            else:
                # Low bit only = free; high bit only = occupied.
                visit(i, j, k, half, code - 1)
                count += 1
        return count

    if descend(-32768, -32768, -32768, 65536) != expected_size or stream.read(1):
        raise ValueError('OctoMap binary payload and header size do not match')


class BinaryOctomap:
    """Axis-aligned metric cells in the saved map's global frame."""

    def __init__(self, grid, lower_key, resolution):
        self.resolution = resolution
        self._lower_key = tuple(lower_key)
        self.origin = np.array(lower_key, dtype=float) * resolution
        self.grid = grid
        self.grid.flags.writeable = False

    @classmethod
    def load(cls, path, max_cells=MAX_GRID_CELLS):
        if isinstance(max_cells, bool) or not isinstance(max_cells, Integral) or max_cells < 1:
            raise ValueError('max_map_cells must be a positive integer')
        with Path(path).expanduser().open('rb') as stream:
            resolution, size = _read_header(stream)
            data_start = stream.tell()
            lower = [32768] * 3
            upper = [-32768] * 3

            def measure(i, j, k, span, _value):
                for axis, key in enumerate((i, j, k)):
                    lower[axis] = min(lower[axis], key)
                    upper[axis] = max(upper[axis], key + span)

            # Two passes avoid expanding pruned coarse cells or collecting millions
            # of Python leaf objects before we know the actual allocation size.
            _visit_tree(stream, measure, size)
            shape = tuple(hi - lo for lo, hi in zip(lower, upper))
            cells = prod(shape)
            if cells > max_cells:
                raise ValueError(f'Map bounds {shape} require {cells} voxels; limit {max_cells}. '
                                 'Crop the map, use coarser resolution or increase max_map_cells '
                                 'on a host with enough RAM')
            grid = np.full(shape, -1, dtype=np.int8)
            x0, y0, z0 = lower

            def fill(i, j, k, span, value):
                grid[i-x0:i-x0+span, j-y0:j-y0+span, k-z0:k-z0+span] = value

            stream.seek(data_start)
            _visit_tree(stream, fill, size)
        return cls(grid, lower, resolution)

    def floor_surface(self, x, y, z):
        """Snap an RViz click to a nearby occupied top face with free space above."""
        if not all(isfinite(value) for value in (x, y, z)):
            raise ValueError('Floor selection must be finite')
        i = floor(x / self.resolution) - self._lower_key[0]
        j = floor(y / self.resolution) - self._lower_key[1]
        if not (0 <= i < self.grid.shape[0] and 0 <= j < self.grid.shape[1]):
            raise ValueError('Select a floor point inside the recorded map')
        column = self.grid[i, j]
        over_floor = np.flatnonzero((column[:-1] == 1) & (column[1:] == 0)) + 1
        faces = (over_floor + self._lower_key[2]) * self.resolution
        if faces.size:
            near = faces[np.argmin(np.abs(faces - z))]
            if abs(near - z) <= self.resolution + 1e-8:
                return float(near)
        raise ValueError('No observed floor top with free space above near this point')

    def planning_map(self, floor_z):
        if not isfinite(floor_z):
            raise ValueError('Floor height must be finite')
        floor_key = round(floor_z / self.resolution)
        k = floor_key - self._lower_key[2]
        if not 0 < k < self.grid.shape[2]:
            raise ValueError('Floor height outside observed vertical range')
        support = self.grid[:, :, k - 1] == 1
        if not np.any(support & (self.grid[:, :, k] == 0)):
            raise ValueError('Selected elevation has no observed floor with free space above')
        grid = self.grid[:, :, k:]
        return FloorMap(grid, self.origin[:2], self.resolution, floor_key * self.resolution, support)


class FloorMap(CameraMap):
    """Read-only, single-level map. XY is global; planner Z starts at the floor."""

    def __init__(self, grid, xy_origin, resolution, floor_z, support):
        nx, ny, nz = grid.shape
        x, y = xy_origin
        bounds = (x, x + nx * resolution, y, y + ny * resolution)
        super().__init__(bounds, resolution, nz * resolution)
        self.grid = grid
        self.shape = grid.shape
        self.floor_z = floor_z
        self.support = support
        self.support.flags.writeable = False

    def ground_supported(self, xmin, xmax, ymin, ymax):
        x0, x1, y0, y1 = self.bounds
        if not (x0 <= xmin < x1 and xmin <= xmax <= x1 and
                y0 <= ymin < y1 and ymin <= ymax <= y1):
            return False
        i = floor((xmin - x0) * self._scale)
        j = floor((ymin - y0) * self._scale)
        a = floor((xmax - x0) * self._scale) + 1
        b = floor((ymax - y0) * self._scale) + 1
        return bool(self.support[i:a, j:b].all())

    def ground_mask(self):
        return self.support & super().ground_mask()

    def box_occupied(self, xmin, xmax, ymin, ymax, zmin, zmax):
        # _pose_clear checks nominal ground penetration first. Its swept-envelope
        # padding can extend below the reference plane during a grounded morph.
        return zmax < 0 or super().box_occupied(xmin, xmax, ymin, ymax, max(0., zmin), zmax)

    def prediction_world(self):
        return self.world()
