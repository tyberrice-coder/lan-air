"""Plan a complete offline TABV route on an observed, level OctoMap floor."""
from concurrent.futures import CancelledError
from dataclasses import replace
from itertools import groupby
from math import hypot, isfinite, pi

from .model import (ARM_RADIUS, FOLDED, Config, Sample, _footprint, _pose_clear,
                    base_world_z, collision_free)
from .planner import _wrap, face_flight_motion
from .prediction_search import horizon_plan


def _interval_clear(a, b, world, cfg, depth=0):
    turn = _wrap(b.yaw - a.yaw)
    mid = Sample((a.x+b.x)/2, (a.y+b.y)/2, (a.z+b.z)/2,
                 _wrap(a.yaw+turn/2), (a.alpha+b.alpha)/2, b.mode, (a.t+b.t)/2)
    envelope, _ = _footprint(mid.alpha, mid.yaw)
    radius = hypot(max(abs(envelope.xmin), abs(envelope.xmax)),
                   max(abs(envelope.ymin), abs(envelope.ymax)))
    # Relative to the midpoint, a rotating link point moves at most its
    # hinge radius times the half-angle. The yaw sweep has its own bound.
    arm_sweep = ARM_RADIUS * abs(b.alpha-a.alpha)/2
    xy_pad = (hypot(b.x-a.x, b.y-a.y) + radius*abs(turn))/2 + arm_sweep
    z_pad = abs(b.z-a.z)/2 + arm_sweep
    if mid.mode == 'MORPH_GROUND':
        z_pad += arm_sweep  # the base also rises/falls as the lowest link moves
    if _pose_clear(world, mid.x, mid.y, base_world_z(mid), mid.yaw,
                   mid.alpha, xy_pad, z_pad):
        return True
    # A conservative sweep box may hit a nearby voxel as the body pivots,
    # even when the actual arc misses that voxel. Subdivide only those
    # intervals. Every accepted half must still certify its full envelope.
    if depth >= 8 or not collision_free(world, mid, cfg):
        return False
    return (_interval_clear(a, mid, world, cfg, depth+1)
            and _interval_clear(mid, b, world, cfg, depth+1))


def _check_reference(path, world, cfg, cancelled):
    """Check the body swept between returned poses under linear interpolation."""
    if not path or not collision_free(world, path[0], cfg):
        return False
    for a, b in zip(path, path[1:]):
        if cancelled and cancelled():
            raise CancelledError()
        if b.t <= a.t or not collision_free(world, b, cfg) or not _interval_clear(a, b, world, cfg):
            return False
    return True


def plan_saved_route(planning_map, start, goal, horizon=5., cancelled=None):
    """Join successive TABV predictions on a static, measured map.

    Start and goal are (global x, global y, yaw), both folded on the selected
    floor. Returned samples keep the existing planner's floor-relative Z.
    An unsuccessful search raises ValueError and never returns a partial route.
    """
    if len(start) != 3 or len(goal) != 3 or not all(isfinite(v) for v in (*start, *goal)):
        raise ValueError('Start and goal must each be a finite (x, y, yaw) pose')
    if not isfinite(horizon) or horizon <= 0.:
        raise ValueError('The TABV prediction horizon must be positive and finite')
    cfg = Config(forward_only=True, face_motion=True)
    world = planning_map.world()
    src = Sample(start[0], start[1], 0., _wrap(start[2]), FOLDED, 'GROUND', 0.)
    dest = Sample(goal[0], goal[1], 0., _wrap(goal[2]), FOLDED, 'GROUND', 0.)
    for label, sample in (('Start', src), ('Goal', dest)):
        box, _ = _footprint(sample.alpha, sample.yaw)
        if not planning_map.ground_supported(sample.x+box.xmin, sample.x+box.xmax,
                                             sample.y+box.ymin, sample.y+box.ymax):
            raise ValueError(f'{label} needs continuous observed floor beneath its footprint')
        if not collision_free(world, sample, cfg):
            raise ValueError(f'{label} body overlaps occupied, unknown, or out-of-bounds space')

    route, raw = [src], [src]
    visited = set()
    expanded = spline_fallbacks = 0
    while True:
        if cancelled and cancelled():
            raise CancelledError()
        pose = route[-1]
        if (pose.mode == 'GROUND' and abs(pose.alpha-FOLDED) < 1e-6
                and hypot(pose.x-dest.x, pose.y-dest.y, pose.z) < 1e-6
                and abs(_wrap(pose.yaw-dest.yaw)) < 1e-6):
            break
        # Re-entering the same planner lattice state on a fixed map means
        # further identical horizon requests would repeat the search.
        state = (round(pose.x/.14), round(pose.y/.14), round(pose.z/.10),
                 round(_wrap(pose.yaw)/(pi/4)) % 8, pose.mode)
        if state in visited:
            raise ValueError('TABV predictions stopped progressing before the requested goal')
        visited.add(state)
        stats = {}
        path, search = horizon_plan(world, pose, (dest.x, dest.y, dest.yaw), cfg,
                                    horizon, stats, cancelled)
        if not _check_reference(search, world, cfg, cancelled):
            raise ValueError('Searched path crosses unsupported floor, unknown space or an obstacle')
        if not _check_reference(path, world, cfg, cancelled):
            path = face_flight_motion(search, world, cfg)
            if not _check_reference(path, world, cfg, cancelled):
                raise ValueError('Swept camera-facing trajectory intersects the measured map')
            spline_fallbacks += 1
        raw_offset, route_offset = raw[-1].t, route[-1].t
        raw.extend(replace(s, t=raw_offset+s.t) for s in search[1:])
        route.extend(replace(s, t=route_offset+s.t) for s in path[1:])
        expanded += stats['expanded']
        spline_fallbacks += stats.get('spline_fallbacks', 0)
    return route, raw, dict(reached_goal=True, segments=len(visited), horizon=horizon,
                            expanded=expanded, spline_fallbacks=spline_fallbacks,
                            modes=[mode for mode, _ in groupby(s.mode for s in route)],
                            trajectory_seconds=route[-1].t)
