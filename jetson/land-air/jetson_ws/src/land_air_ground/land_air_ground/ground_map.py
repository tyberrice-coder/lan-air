"""Ground-only routing on the observed, supported part of a saved .bt map."""
from heapq import heappop, heappush
from math import ceil, floor, hypot, isfinite
from numbers import Integral
from pathlib import Path

import numpy as np
from scipy.ndimage import binary_erosion, distance_transform_edt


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


def _safe_centers(observed, radius_cells):
    """Certify every point of a center cell, including turns and subcell offsets.

    A forbidden square reaches a candidate center square if the center-to-center
    distance, reduced by one cell on each axis, is within the disk radius. Eroding
    one cell then using Euclidean distances implements this square-to-square test.
    Outside the recorded map is forbidden.
    """
    interior = binary_erosion(observed, structure=np.ones((3, 3), dtype=bool))
    return distance_transform_edt(interior) > radius_cells + 1e-9


class GroundMap:
    """XY grid in global coordinates. safe[x, y] includes the footprint margin."""

    def __init__(self, safe, origin, resolution, floor_z):
        self.safe = safe
        self.safe.flags.writeable = False
        self.origin = origin
        self.resolution = resolution
        self.floor_z = floor_z

    @classmethod
    def load(cls, path, floor_z, radius, height, max_cells=4_000_000):
        if not all(isfinite(v) for v in (floor_z, radius, height)) or min(radius, height) <= 0:
            raise ValueError('Provide a finite floor elevation and positive radius and height')
        if isinstance(max_cells, bool) or not isinstance(max_cells, Integral) or max_cells < 1:
            raise ValueError('max_cells must be a positive integer')

        with Path(path).expanduser().open('rb') as stream:
            resolution, size = _read_header(stream)
            data_start = stream.tell()
            if not all(isfinite(v / resolution) for v in (floor_z, height, radius)):
                raise ValueError('Map resolution is too small for the requested dimensions')
            ground = round(floor_z / resolution)
            layers = ceil(height / resolution + max(0., floor_z / resolution - ground))
            top = ground + layers
            if ground <= -32768 or top > 32768:
                raise ValueError('Floor or vehicle top is outside the OctoMap key range')

            # Two passes but only 2D allocations, even for a tall or sparse room.
            x0 = y0 = 32768
            x1 = y1 = -32768

            def measure(x, y, z, span, occupied):
                nonlocal x0, y0, x1, y1
                if z < top and z + span >= ground:
                    x0, y0 = min(x0, x), min(y0, y)
                    x1, y1 = max(x1, x + span), max(y1, y + span)

            _visit_tree(stream, measure, size)
            shape = x1 - x0, y1 - y0
            if min(shape) <= 0:
                raise ValueError('No observations at the configured floor')
            cells = shape[0] * shape[1]
            if cells > max_cells:
                raise ValueError(f'Projected map requires {cells} XY cells, limit {max_cells}')
            support = np.zeros(shape, dtype=bool)
            free_layers = np.zeros(shape, dtype=np.int32)

            def project(x, y, z, span, occupied):
                region = np.s_[x - x0:x - x0 + span, y - y0:y - y0 + span]
                if occupied:
                    if z < ground <= z + span:
                        support[region] = True
                else:
                    # Leaves are disjoint. Counting only explicitly free layers
                    # rejects both obstacles and unobserved parts of each column.
                    overlap = min(top, z + span) - max(ground, z)
                    if overlap > 0:
                        free_layers[region] += overlap

            stream.seek(data_start)
            _visit_tree(stream, project, size)

        safe = _safe_centers(support & (free_layers == layers), radius / resolution)
        if not safe.any():
            raise ValueError('No supported ground with known clearance for this footprint')
        return cls(safe, (x0 * resolution, y0 * resolution), resolution, ground * resolution)

    def _grid_xy(self, point):
        return ((point[0] - self.origin[0]) / self.resolution,
                (point[1] - self.origin[1]) / self.resolution)

    def clear_segment(self, a, b):
        """Supercover rasterization, including both sides of edges and corners."""
        x0, y0 = self._grid_xy(a)
        x1, y1 = self._grid_xy(b)
        mask = self.safe
        nx, ny = mask.shape
        if not (0 <= x0 < nx and 0 <= x1 < nx and 0 <= y0 < ny and 0 <= y1 < ny):
            return False
        if abs(y1 - y0) > abs(x1 - x0):
            x0, y0, x1, y1 = y0, x0, y1, x1
            mask = mask.T
        if x1 < x0:
            x0, y0, x1, y1 = x1, y1, x0, y0
        slope = (y1 - y0) / (x1 - x0) if x1 > x0 else 0.
        eps = 1e-9
        for i in range(floor(x0 - eps), floor(x1 + eps) + 1):
            # Intersect the segment with this closed column, including exact
            # boundary touches. The major axis choice bounds |slope| by one.
            left = y0 + (max(x0, i) - x0) * slope
            right = y1 + (min(x1, i + 1) - x1) * slope
            lo = floor(min(left, right) - eps)
            hi = floor(max(left, right) + eps)
            if i < 0 or i >= mask.shape[0] or lo < 0 or hi >= mask.shape[1]:
                return False
            if not mask[i, lo:hi + 1].all():
                return False
        return True

    def _search(self, start, goal):
        """Eight-neighbor A* on safe cell centers, with no diagonal corner cutting."""
        nx, ny = self.safe.shape
        cost = np.full(self.safe.shape, np.inf)
        cost[start] = 0.
        previous = np.full(self.safe.shape, -1, dtype=np.int8)
        directions = [(dx, dy, hypot(dx, dy)) for dx in (-1, 0, 1)
                      for dy in (-1, 0, 1) if dx or dy]
        frontier = [(0., 0., start)]
        while frontier:
            _, distance, cell = heappop(frontier)
            if distance > cost[cell]:
                continue
            if cell == goal:
                result = [goal]
                while cell != start:
                    dx, dy, _ = directions[previous[cell]]
                    cell = (cell[0] - dx, cell[1] - dy)
                    result.append(cell)
                return result[::-1]
            x, y = cell
            for direction, (dx, dy, step) in enumerate(directions):
                i, j = x + dx, y + dy
                if not (0 <= i < nx and 0 <= j < ny and self.safe[i, j]):
                    continue
                if dx and dy and not (self.safe[i, y] and self.safe[x, j]):
                    continue
                new_cost = distance + step
                if new_cost < cost[i, j]:
                    cost[i, j] = new_cost
                    previous[i, j] = direction
                    priority = new_cost + hypot(goal[0] - i, goal[1] - j)
                    heappush(frontier, (priority, new_cost, (i, j)))
        raise ValueError('No continuous observed ground route to the goal')

    def route(self, start, goal):
        """Return metric waypoints including exact endpoints, or reject the route."""
        start, goal = tuple(start), tuple(goal)
        for label, point in (('Start', start), ('Goal', goal)):
            if len(point) != 2 or not self.clear_segment(point, point):
                raise ValueError(f'{label} outside safe ground')
        if self.clear_segment(start, goal):
            return [start, goal]
        cells = self._search(tuple(map(floor, self._grid_xy(start))),
                             tuple(map(floor, self._grid_xy(goal))))
        centers = [(self.origin[0] + (i + .5) * self.resolution,
                    self.origin[1] + (j + .5) * self.resolution) for i, j in cells]
        # Retain a waypoint whenever a longer chord would cut a blocked cell.
        route = [start]
        last_visible = start
        for candidate in [*centers, goal]:
            if not self.clear_segment(route[-1], candidate):
                if not self.clear_segment(last_visible, candidate):
                    raise ValueError('Ground route failed its final clearance check')
                route.append(last_visible)
            last_visible = candidate
        route.append(goal)
        return route
