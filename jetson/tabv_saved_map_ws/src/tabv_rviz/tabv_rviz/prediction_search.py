"""Goal-conditioned TABV receding-horizon search for the tracked RViz model."""
from concurrent.futures import CancelledError
from dataclasses import replace
from heapq import heappop, heappush
from itertools import count
from math import atan2, cos, hypot, inf, isfinite, sin

from .model import FOLDED, OPEN, Sample, collision_free
from .planner import (_ground_arc, _ground_spline, _transfer, _wrap, face_flight_motion,
                      sample_ground_pieces)
from .tabv_bspline import optimize_trajectory
from .tabv_search import (ZERO, _BudgetExceeded, _Search, _air_connector, _bridge_seed,
                          _ground_connector, _piece_cost, estimate_heuristic, flight_potential)


def _ground(x, y, yaw):
    return Sample(x, y, 0., yaw, FOLDED, 'GROUND', 0.)


def _handoff(point, cfg):
    return Sample(point.x, point.y, cfg.trigger_height, point.yaw, OPEN, 'AIR', 0.)


def _distance(a, b):
    return hypot(a.x-b.x, a.y-b.y, a.z-b.z)


def _faces_clear(search, start, pieces):
    if not search.cfg.face_motion:
        return True
    try:
        path = sample_ground_pieces(start, pieces, search.cfg)
        face_flight_motion(path, search.world, search.cfg)
        return True
    except ValueError:
        return False


def _air_leg(search, start, landing, allow_lattice=False):
    """Finish an airborne leg at the 0.30 m handoff, then fold and touch down."""
    cfg = search.cfg
    handoff = _handoff(landing, cfg)
    down = _transfer(handoff, False, cfg)
    if not search.feasible(down):
        return None
    flight = _air_connector(start, ZERO, handoff, cfg)
    if flight is not None and search.feasible(flight) and _faces_clear(search, start, [*flight, *down]):
        return [*flight, *down]
    flight = _bridge_seed(search, start, handoff)
    if flight is not None and _faces_clear(search, start, [*flight, *down]):
        return [*flight, *down]
    if allow_lattice:
        try:
            flight = search.segment(start, handoff, True, 110)
        except _BudgetExceeded:
            return None
        if flight is not None and _faces_clear(search, start, [*flight, *down]):
            return [*flight, *down]
    return None


def _crossings(search, pose, goal, prefer_ground):
    """Propose landing sites beyond a detected obstruction on the goal bearing.

    The proposal reads the same accumulated voxel map as ground A*. It is only
    a candidate in the open list. A ground detour competes on its timed cost.
    """
    cfg = search.cfg
    span = hypot(goal.x-pose.x, goal.y-pose.y)
    if span < .45:
        return
    dx, dy = (goal.x-pose.x)/span, (goal.y-pose.y)/span
    heading = atan2(dy, dx)
    if abs(_wrap(pose.yaw-heading)) > .82:
        return

    def point(distance):
        return _ground(pose.x+distance*dx, pose.y+distance*dy,
                       goal.yaw if distance >= span-1e-8 else heading)

    def clear(q):
        return search.valid(q.x, q.y, q.z, q.yaw, q.alpha, q.mode)

    encountered = False
    first_hit = None
    first_clear = None
    last_distance = 0.
    for i in range(1, 28):
        distance = min(span, i*.16)
        q = point(distance)
        if not clear(q):
            encountered = True
            if first_hit is None:
                first_hit = distance
        elif encountered:
            first_clear = distance
            break
        if (not encountered and distance >= 2.4) or distance >= span:
            return
        last_distance = distance
    if first_clear is None:
        return
    if prefer_ground:
        # Is there a nearby ground lane past this obstacle? Keep a single
        # obstacle in the track search when a folded-body-width side passage
        # is available. A continuous observed wall blocks both side lanes.
        for side in (-1., 1.):
            offset = side * max(.7, 4*cfg.track_width)
            if all(clear(_ground(pose.x+d*dx-offset*dy, pose.y+d*dy+offset*dx, heading))
                   for d in (first_hit+j*.16 for j in range(1+int((first_clear-first_hit)/.16)))):
                return
    previous = None
    for airspace in (.48, .96):
        distance = min(span, first_clear+airspace)
        if distance <= last_distance or previous == distance:
            continue
        previous = distance
        q = point(distance)
        if clear(q):
            yield q


def _rank(search, pose, goal, g):
    cfg = search.cfg
    # The tracked base and this air model bound horizontal speed by its norm.
    # Evaluate TABV's rest-to-rest quartic in coordinates aligned with the
    # horizontal displacement, so its speed-derived time floor has no map-axis bias.
    horizontal = hypot(goal.x-pose.x, goal.y-pose.y)
    h, _ = estimate_heuristic((0., 0., pose.z), ZERO,
                              (horizontal, 0., goal.z), ZERO, cfg.time_weight, cfg.air_speed)
    return g + cfg.tabv_heuristic_weight*h


def _from_hover(search, start, goal, horizon):
    """Plan a fresh, rest-to-rest flight from the actual open-frame hover pose."""
    cfg = search.cfg
    bearing = atan2(goal.y-start.y, goal.x-start.x)
    total = hypot(goal.x-start.x, goal.y-start.y)
    length = min(horizon, total)
    # Prefer the route's final ground goal or the goal-directed horizon point.
    # Alternative landing sites remain in view of this route when obstructed.
    for angle in (0., .25, -.25, .5, -.5):
        yaw = bearing+angle
        dest = (_ground(goal.x, goal.y, goal.yaw) if total <= horizon and angle == 0.
                else _ground(start.x+length*cos(yaw), start.y+length*sin(yaw), yaw))
        if not collision_free(search.world, dest, cfg):
            continue
        pieces = _air_leg(search, start, dest)
        if pieces is not None:
            return pieces
    # If no direct landing can be seen, climb/continue toward the goal while
    # ending at rest. Retain the 3-D lattice for difficult obstacle geometry.
    for lift in (.35, .7, 0.):
        peak = min(start.z+lift, search.ceiling-.32)
        if peak < cfg.trigger_height:
            continue
        for angle in (0., .35, -.35):
            yaw = bearing+angle
            end = Sample(start.x+length*cos(yaw), start.y+length*sin(yaw),
                         peak, yaw, OPEN, 'AIR', 0.)
            pieces = _air_connector(start, ZERO, end, cfg)
            if pieces and search.feasible(pieces) and _faces_clear(search, start, pieces):
                return pieces
    # A near obstacle may preclude rotating at the current altitude. Gain
    # vertical clearance *at the same yaw* before attempting the next leg.
    # Use a joint check of both legs so a dead-end climb is not returned.
    for lift in (.4, .85, 1.3):
        high = replace(start, z=min(start.z+lift,search.ceiling-.32), t=0.)
        if high.z-start.z < .1:
            continue
        climb = _air_connector(start, ZERO, high, cfg)
        if not climb or not search.feasible(climb):
            continue
        for angle in (0., .35, -.35, .65, -.65):
            yaw = bearing+angle
            end = replace(high, x=start.x+length*cos(yaw), y=start.y+length*sin(yaw), yaw=yaw)
            across = _air_connector(high, ZERO, end, cfg)
            if across and search.feasible(across) and _faces_clear(search, start, [*climb,*across]):
                return [*climb,*across]
    if collision_free(search.world, goal, cfg):
        dest = goal if total <= horizon else _ground(start.x+length*cos(bearing),
                                                     start.y+length*sin(bearing), bearing)
        return _air_leg(search, start, dest, allow_lattice=True)
    return None


def _from_ground(search, start, goal, horizon, prefer_ground=True):
    cfg = search.cfg
    serial = count()
    parents = [(-1, ())]
    initial = search.label(start, ZERO)
    best = {initial: 0.}
    queue = [(_rank(search, start, goal, 0.), next(serial), 0., 0, start, initial, None)]
    nearby = _distance(start, goal) <= horizon
    while queue:
        if search.cancelled and search.cancelled():
            raise CancelledError()
        _, _, cost, index, pose, key, landing = heappop(queue)
        if cost > best.get(key, inf)+1e-8:
            continue

        def enqueue(end, pieces):
            g = cost + sum(_piece_cost(part, cfg) for part in pieces)
            label = search.label(end, ZERO)
            if g >= best.get(label, inf)-1e-8:
                return
            best[label] = g
            parents.append((index, pieces))
            heappush(queue, (_rank(search, end, goal, g), next(serial), g,
                             len(parents)-1, end, label, None))

        if isinstance(landing, tuple):
            end, flight_parts = landing
            enqueue(end, flight_parts)
            continue
        if landing is not None:
            up = _transfer(pose, True, cfg)
            if search.feasible(up):
                flight = _air_leg(search, _handoff(pose, cfg), landing)
                if flight is not None:
                    # Expose an airborne state to the same open set as ground
                    # candidates. The altitude potential influences which label
                    # is expanded, as in TABV; it cancels upon touchdown.
                    run = [*up, *flight]
                    peaks = ((part.evaluate(u), j, u) for j, part in enumerate(run)
                             if hasattr(part, 'state') for u in (.5, 1.))
                    peak, j, u = max(peaks, key=lambda item: item[0].z,
                                     default=(_handoff(pose, cfg), len(up), 0.))
                    phi = flight_potential(peak.z, cfg.tabv_flying_cost_base,
                                           cfg.tabv_flying_cost, cfg.tabv_barrier_max,
                                           peak.z >= cfg.tabv_ground_judge)
                    g = cost+sum(_piece_cost(p, cfg) for p in run[:j])
                    if u:
                        g += _piece_cost(replace(run[j],duration=u*run[j].duration), cfg)
                    heappush(queue, (_rank(search, peak, goal, g)+phi, next(serial), cost,
                                     index, pose, key, (landing, run)))
            continue
        search.stats['expanded'] += 1
        if search.stats['expanded'] > 1200:
            raise ValueError('No TABV prediction within the search budget')
        if search.near_goal(pose, goal, False):
            finish = _ground_connector(pose, goal, cfg)
            if finish is not None and search.feasible(finish):
                parents.append((index, finish))
                index = len(parents)-1
                break
        if not nearby and _distance(start, pose) >= horizon and _distance(pose, goal) < _distance(start, goal):
            break
        for part, _ in search.ground_edges(pose):
            end = part.end()
            if search.label(end, ZERO) != key and search.feasible((part,)):
                enqueue(end, (part,))
        bearing = atan2(goal.y-pose.y, goal.x-pose.x)
        turn = _wrap(bearing-pose.yaw)
        if abs(turn) > .025:
            distance = min(.96, _distance(pose, goal))
            aimed = _ground(pose.x+distance*cos(bearing), pose.y+distance*sin(bearing), bearing)
            part = _ground_spline(pose, aimed, cfg) if abs(turn) <= .8 else None
            if part is None:
                part = _ground_arc(pose, 0., turn, cfg)
            if search.label(part.end(), ZERO) != key and search.feasible((part,)):
                enqueue(part.end(), (part,))
        for dest in _crossings(search, pose, goal, prefer_ground):
            # Lazily evaluate an expensive bridge only when its optimistic
            # rank competes with ground nodes. This bound is never booked as g.
            transfer = _transfer(pose, True, cfg)
            duration_bound = (2*sum(p.duration for p in transfer)
                              + _distance(pose, dest)/cfg.air_speed)
            bound = _rank(search, dest, goal, cost+cfg.time_weight*duration_bound)
            heappush(queue, (bound, next(serial), cost, index, pose, key, dest))
    else:
        return None
    groups = []
    while index:
        index, pieces = parents[index]
        groups.append(pieces)
    return [p for parts in reversed(groups) for p in parts]


def horizon_plan(world, start, goal, cfg, horizon=5., diagnostics=None, cancelled=None):
    """Return the timed optimized prediction and its unsmoothed search path.

    Both paths end at a reachable search state or the requested goal. Neither
    includes a fictitious straight tail. Input world is an occupancy-only
    snapshot supplied by CameraMap.prediction_world(); unknown is optimistic.
    """
    if not isfinite(horizon) or horizon <= 0 or not all(isfinite(v) for v in goal):
        raise ValueError('Invalid goal or planning horizon')
    start = replace(start, t=0.)
    dest = _ground(*goal)
    if not cfg.forward_only:
        cfg = replace(cfg, forward_only=True)
    stats = diagnostics if diagnostics is not None else {}
    stats.update(backend='tabv_goal_conditioned_horizon', horizon=horizon,
                 expanded=0, lattice_generated=0)
    if cancelled and cancelled():
        raise CancelledError()
    search = _Search(world, cfg, stats, cancelled)
    if not collision_free(world, start, cfg):
        raise ValueError('Current body envelope overlaps mapped occupancy or map bounds')
    if not collision_free(world, dest, cfg):
        raise ValueError('Requested final ground pose overlaps mapped occupancy or map bounds')
    if start.mode == 'GROUND' and abs(start.alpha-FOLDED) < 1e-4:
        pieces = _from_ground(search, start, dest, horizon)
        if pieces is None:
            pieces = _from_ground(search, start, dest, horizon, prefer_ground=False)
    elif start.mode == 'AIR' and abs(start.alpha-OPEN) < 1e-4:
        pieces = _from_hover(search, start, dest, horizon)
    else:
        raise ValueError('Predict from folded ground or open air after a handoff')
    if pieces is None:
        raise ValueError('No collision-free goal-directed prediction')
    raw = sample_ground_pieces(start, pieces, cfg)
    if raw[-1].mode == 'LANDING':
        raw.append(replace(raw[-1], mode='GROUND', t=raw[-1].t+cfg.sample_dt))
    trajectory = optimize_trajectory(raw, world, cfg, stats) if pieces else raw
    if cfg.face_motion:
        try:
            trajectory = face_flight_motion(trajectory, world, cfg)
        except ValueError:
            trajectory = face_flight_motion(raw, world, cfg)
            stats['camera_facing_spline_fallback'] = True
    stats.update(raw_samples=len(raw), trajectory_samples=len(trajectory),
                 reached_goal=_distance(raw[-1], dest) < 1e-6 and abs(_wrap(raw[-1].yaw-dest.yaw)) < 1e-6,
                 prediction_extent=_distance(start, raw[-1]),
                 air_lattice_edges=sum(getattr(p,'kind','') == 'lattice' for p in pieces),
                 shot_edges=sum(getattr(p,'kind','') == 'shot' for p in pieces))
    return trajectory, raw
