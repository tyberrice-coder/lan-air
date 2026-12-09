"""Ground connectivity certificates and candidate endpoints for TABV flight searches."""
from collections import deque
from functools import lru_cache
from math import atan2, ceil, floor, hypot, pi, sqrt

import numpy as np
from scipy.ndimage import distance_transform_edt, label
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra
from scipy.spatial import cKDTree

from .model import CENTRAL, FOLDED, GROUND_BASE_Z, OPEN, Sample, collision_free


@lru_cache(maxsize=6)
def _ground_slice(world):
    """Relax the folded robot to its central link, then allow corner connectivity.

    Only mark a cell if EVERY position of the base in it is in collision for
    EVERY yaw. Thus disconnected free components rule out a continuous ground
    path. The converse needs the actual track search and swept-body checks.
    """
    xmin, xmax, ymin, ymax = world.bounds
    zlo = GROUND_BASE_Z + CENTRAL[4]
    zhi = GROUND_BASE_Z + CENTRAL[5]
    voxels = world.voxels
    if voxels is not None:
        step = voxels.resolution
        ox, oy, oz = voxels.origin
        # The base centre is inside the central box at every yaw. Any occupied
        # voxel overlapping its vertical interval blocks this entire XY cell.
        lo = max(0, floor((zlo - oz) / step))
        hi = min(voxels.occupied.shape[2], ceil((zhi - oz) / step))
        blocked = voxels.occupied[:, :, lo:hi].any(axis=2)
    else:
        step, ox, oy = .10, xmin, ymin
        blocked = np.zeros((ceil((xmax-xmin) / step), ceil((ymax-ymin) / step)), dtype=bool)
    x = ox + (np.arange(blocked.shape[0]) + .5) * step
    y = oy + (np.arange(blocked.shape[1]) + .5) * step
    # An inscribed disc of the central link contains this axis-aligned square
    # in every heading. Require the *entire* grid cell inside the expanded box.
    inner = min(-CENTRAL[0], CENTRAL[1], -CENTRAL[2], CENTRAL[3]) / sqrt(2)
    for box in world.obstacles:
        if box.zmin <= zhi and box.zmax >= zlo:
            xs = (x-step/2 >= box.xmin-inner) & (x+step/2 <= box.xmax+inner)
            ys = (y-step/2 >= box.ymin-inner) & (y+step/2 <= box.ymax+inner)
            blocked |= xs[:, None] & ys
    components, _ = label(~blocked, structure=np.ones((3, 3), dtype=bool))
    return components, x, y, step


def _component(grid, pose):
    components, x, y, step = grid
    i = floor((pose.x-x[0]) / step + .5)
    j = floor((pose.y-y[0]) / step + .5)
    if 0 <= i < len(x) and 0 <= j < len(y):
        return components[i, j]
    return 0


def ground_disconnected(world, src, dest, cfg):
    grid = _ground_slice(world)
    start, goal = _component(grid, src), _component(grid, dest)
    return bool(start and goal and start != goal)


def component_waypoints(world, src, dest, cfg):
    """Suggest ground anchors in intervening regions for missions with multiple barriers."""
    grid = _ground_slice(world)
    components, x, y, step = grid
    start, goal = _component(grid, src), _component(grid, dest)
    if not start or not goal or start == goal or np.max(components) < 3:
        return []
    # Extend each region to the nearest occupied cell, then inspect which
    # regions share a boundary. Two parallel, map-spanning walls have three
    # neighbours in order, irrespective of the direction the robot approaches.
    nearest = distance_transform_edt(components == 0, return_indices=True, return_distances=False)
    owners = components[tuple(nearest)]
    neighbours = {}
    for a, b in ((owners[:-1, :], owners[1:, :]), (owners[:, :-1], owners[:, 1:])):
        crossed = a != b
        pairs = np.sort(np.column_stack((a[crossed], b[crossed])), axis=1)
        for first, second in np.unique(pairs, axis=0):
            neighbours.setdefault(first, set()).add(second)
            neighbours.setdefault(second, set()).add(first)
    parents, pending = {start: None}, deque([start])
    while pending and goal not in parents:
        current = pending.popleft()
        for adjacent in sorted(neighbours.get(current, ())):
            if adjacent not in parents:
                parents[adjacent] = current
                pending.append(adjacent)
    if goal not in parents:
        return []
    middle = []
    current = parents[goal]
    while current != start:
        middle.append(current)
        current = parents[current]
    result = []
    clearance = distance_transform_edt(np.pad(components > 0, 1))[1:-1, 1:-1] * step
    for i, region in enumerate(reversed(middle), 1):
        ix, iy = np.nonzero(components == region)
        fraction = i / (len(middle)+1)
        tx, ty = src.x+(dest.x-src.x)*fraction, src.y+(dest.y-src.y)*fraction
        # Prefer clear poses near the mission line, with limited body clearance
        # as a fallback in a narrow corridor. Only verified track edges certify it.
        order = np.lexsort((np.hypot(x[ix]-tx, y[iy]-ty), clearance[ix, iy] < .45))
        for j in order:
            p = Sample(float(x[ix[j]]), float(y[iy[j]]), 0., src.yaw, FOLDED, 'GROUND', 0.)
            if collision_free(world, p, cfg):
                result.append(p)
                break
    return result


def _approach_clearance(world, grid, src, dest, cfg):
    """Estimate climbing room from ground-connected barriers between components."""
    components, x, y, step = grid
    n = max(2, ceil(hypot(dest.x-src.x, dest.y-src.y) / (.45*step)) + 1)
    line_x, line_y = np.linspace(src.x, dest.x, n), np.linspace(src.y, dest.y, n)
    ix = np.clip(np.rint((line_x-x[0])/step).astype(int), 0, len(x)-1)
    iy = np.clip(np.rint((line_y-y[0])/step).astype(int), 0, len(y)-1)
    owner = components[ix, iy]
    last, block_heights, barriers = owner[0], [], []
    for k, region in enumerate(owner):
        if region:
            if last != region and block_heights:
                barriers.append(min(block_heights))
            last, block_heights = region, []
        elif world.voxels is not None:
            voxels = world.voxels
            level = floor((GROUND_BASE_Z - voxels.origin[2]) / step)
            column = voxels.occupied[ix[k], iy[k]]
            if column[level]:
                while level < len(column) and column[level]:
                    level += 1
                block_heights.append(voxels.origin[2] + level*step)
        else:
            spans = sorted((b.zmin,b.zmax) for b in world.obstacles
                           if b.xmin <= line_x[k] <= b.xmax and b.ymin <= line_y[k] <= b.ymax)
            top = GROUND_BASE_Z
            for low, high in spans:
                if low > top:
                    break
                top = max(top, high)
            if top > GROUND_BASE_Z:
                block_heights.append(top)
    rise = max(0., max(barriers, default=0.) - cfg.trigger_height)
    return max(.5, rise * cfg.air_speed / cfg.climb_speed)


@lru_cache(maxsize=6)
def _ground_graph(world):
    """Eight-neighbour route lengths through the relaxed ground slice."""
    labels, _, _, step = _ground_slice(world)
    nx, ny = labels.shape
    ids = np.arange(labels.size).reshape(labels.shape)
    rows, cols, lengths = [], [], []
    for dx, dy in ((1,0), (0,1), (1,1), (1,-1)):
        lo = (slice(0,nx-dx), slice(max(0,-dy), min(ny,ny-dy)))
        hi = (slice(dx,nx), slice(max(0,dy), min(ny,ny+dy)))
        valid = (labels[lo] != 0) & (labels[hi] == labels[lo])
        rows.append(ids[lo][valid])
        cols.append(ids[hi][valid])
        lengths.append(np.full(rows[-1].size, step*hypot(dx,dy)))
    return csr_matrix((np.concatenate(lengths),(np.concatenate(rows), np.concatenate(cols))),
                      shape=(labels.size,labels.size))


def _frontier_pairs(start_sites, goal_sites, band, step, direction):
    """Keep sites near the facing boundary instead of trading ground travel for flight."""
    start_tree, goal_tree = cKDTree(start_sites), cKDTree(goal_sites)
    span, nearest_goal = goal_tree.query(start_sites)
    projected = start_tree.query(goal_sites[nearest_goal])[1]
    offset = np.linalg.norm(start_sites - start_sites[projected], axis=1)
    shell = max(2*step, .4*band)
    # Stop local proposals from drifting deep into either region. Widening a
    # clearance band already generates a second pair with more climbing room.
    local = (offset <= shell) & (span <= span.min() + max(1., 2*band))
    candidates = np.flatnonzero(local)
    near = nearest_goal[candidates]
    # A nearest-pair projection alone can never propose a slanted crossing
    # along a straight wall. Offset the landing query in the mission direction
    # and keep the projected landing on the goal-side frontier, too.
    near_start = start_tree.query(goal_sites)[1]
    boundary_offset = np.linalg.norm(goal_sites - goal_sites[goal_tree.query(start_sites[near_start])[1]], axis=1)
    goal_boundary = np.flatnonzero(boundary_offset <= shell)
    if not len(candidates) or not len(goal_boundary):
        return candidates, near
    directed_query = goal_sites[near] + direction * np.minimum(span[candidates], band)[:,None]
    slanted = goal_boundary[cKDTree(goal_sites[goal_boundary]).query(directed_query)[1]]
    distinct = (slanted != near) & (np.linalg.norm(goal_sites[slanted]-goal_sites[near], axis=1) <= band+step)
    return np.r_[candidates,candidates[distinct]], np.r_[near,slanted[distinct]]


def bridge_candidates(world, src, dest, cfg):
    """Propose portals using ground access from this query's actual endpoints.

    The nominal travel times only order candidates. The planner evaluates
    the exact track, air and transfer primitives with the TABV objective.
    """
    grid = _ground_slice(world)
    components, x, y, step = grid
    start, goal = _component(grid, src), _component(grid, dest)
    if not start or not goal or start == goal:
        return
    clearance = distance_transform_edt(np.pad(components != 0, 1))[1:-1, 1:-1] * step
    query_cells = [(floor((p.x-x[0])/step + .5), floor((p.y-y[0])/step + .5)) for p in (src,dest)]
    query_ids = [np.ravel_multi_index(cell, components.shape) for cell in query_cells]
    ground_dist = dijkstra(_ground_graph(world), directed=False, indices=query_ids).reshape((2,*components.shape))
    direction = np.array((dest.x-src.x, dest.y-src.y), dtype=float)
    direction /= np.linalg.norm(direction)
    climb_clearance = _approach_clearance(world, grid, src, dest, cfg)
    bands = sorted((.5, .8, .34, 1.2), key=lambda value: abs(value-climb_clearance))
    lists = []
    for band in bands:
        start_cells = np.nonzero((components == start) & (clearance >= band))
        goal_cells = np.nonzero((components == goal) & (clearance >= band))
        departures = np.column_stack((x[start_cells[0]],y[start_cells[1]]))
        arrivals = np.column_stack((x[goal_cells[0]],y[goal_cells[1]]))
        if not len(departures) or not len(arrivals):
            continue
        ia, ib = _frontier_pairs(departures,arrivals,band,step,direction)
        first, last = departures[ia], arrivals[ib]
        span = np.linalg.norm(first-last, axis=1)
        track = ground_dist[0][start_cells][ia] + ground_dist[1][goal_cells][ib]
        eta = track/cfg.track_speed + span/cfg.air_speed
        order = np.lexsort((span,eta))
        selected, options = [], []
        for idx in order:
            a, b = first[idx], last[idx]
            mid = (a+b)/2
            if any(hypot(*(mid-prior)) < max(.6, band*.75) for prior in selected):
                continue
            bearing = atan2(b[1]-a[1], b[0]-a[0])
            headings = ((src.yaw, dest.yaw), (round(bearing/(pi/4))*(pi/4),)*2)
            poses = []
            for yaws in dict.fromkeys(headings):
                endpoints = tuple(Sample(float(pt[0]), float(pt[1]), 0., yaw, FOLDED, 'GROUND', 0.)
                                  for pt, yaw in zip((a, b), yaws))
                def clear_site(p):
                    return (collision_free(world, p, cfg) and
                            collision_free(world, Sample(p.x, p.y, cfg.trigger_height, p.yaw,
                                                         OPEN, 'AIR', 0.), cfg))
                if all(clear_site(p) for p in endpoints):
                    poses.append(endpoints)
            if poses:
                selected.append(mid)
                options.append(poses)
            if len(options) >= 12:
                break
        if options:
            lists.append(options)
    # Give the climb-compatible band the first two proposals, then interleave
    # locations and bands. Alternate headings at an existing site come last.
    ordered = []
    if lists:
        ordered.extend(lists[0][:2])
        for i in range(max(map(len,lists))):
            ordered.extend(opts[i] for j,opts in enumerate(lists) if i<len(opts) and (j or i>=2))
    yielded = set()
    for heading_index in (0,1):
        for poses in ordered:
            if heading_index < len(poses) and poses[heading_index] not in yielded:
                yielded.add(poses[heading_index])
                yield poses[heading_index]
