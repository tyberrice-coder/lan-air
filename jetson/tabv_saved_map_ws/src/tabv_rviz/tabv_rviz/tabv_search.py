"""TABV kinodynamic search, adapted for independent tracks and explicit morphs.

Adapted from TIE_navigation/path_searching/src/kinodynamic_astar.cpp, based on
Fast-Planner (Copyright 2019 Boyu Zhou, HKUST Aerial Robotics Group).
SPDX-License-Identifier: LGPL-3.0-or-later
"""
from concurrent.futures import CancelledError
from dataclasses import dataclass
from functools import lru_cache
from heapq import heappop, heappush
from itertools import count, islice, product
from math import acos, atan2, ceil, cos, hypot, inf, isfinite, pi, sqrt

from .model import GROUND_BASE_Z, OPEN, Sample, base_height, collision_free


ZERO = (0., 0., 0.)
TIE = 2.0001  # Upstream returns (1 + tie_breaker_), with tie_breaker_=1.0001.


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def state_transit(p, v, acc, t):
    """Exact constant-input flow of the upstream double integrator."""
    return (tuple(x + u * t + .5 * a * t * t for x, u, a in zip(p, v, acc)),
            tuple(u + a * t for u, a in zip(v, acc)))


def _cubic_roots(p, q):
    """All real roots of s^3 + ps + q = 0."""
    discriminant = (q / 2)**2 + (p / 3)**3
    if discriminant > 0:
        d = sqrt(discriminant)

        def cbrt(x):
            return abs(x)**(1 / 3) * (1 if x >= 0 else -1)
        return (cbrt(-q / 2 + d) + cbrt(-q / 2 - d),)
    if p == 0:
        return (0.,)
    radius = 2 * sqrt(-p / 3)
    theta = acos(max(-1., min(1., 3 * q / (p * radius)))) / 3
    return tuple(radius * cos(theta - 2 * pi * k / 3) for k in range(3))


def estimate_heuristic(p, v, goal, goal_v, time_weight, speed_limit):
    """Original minimum-control-effort quartic, including upstream time floor.

    Isolate positive roots using the cubic derivative of the quartic. The
    optimum (and tie scaling) matches estimateHeuristic without the numerical
    singularities of Ferrari's formula at stationary / repeated roots.
    """
    d = tuple(b - a for a, b in zip(p, goal))
    c1 = -36 * dot(d, d)
    c2 = 24 * sum((a + b) * s for a, b, s in zip(v, goal_v, d))
    c3 = -4 * (dot(v, v) + dot(v, goal_v) + dot(goal_v, goal_v))
    lower = 2 * max(map(abs, d)) / speed_limit
    if c3 == 0:
        if c1 == 0:
            return 0., 0.
        t = max(lower, (-c1 / time_weight)**.25)
        return TIE * (-c1 / (3 * t**3) + time_weight * t), t

    def quartic(t):
        return ((time_weight * t * t + c3) * t + c2) * t + c1
    critical = sorted(t for t in _cubic_roots(c3 / (2 * time_weight), c2 / (4 * time_weight))
                      if t > lower)
    upper = 2 * max([1., lower] + critical)
    while quartic(upper) < 0:
        upper *= 2
    bounds = [lower] + critical + [upper]
    candidates = [t for t in bounds[:-1] if t > 1e-8]
    for lo, hi in zip(bounds, bounds[1:]):
        if quartic(lo) * quartic(hi) >= 0:
            continue
        negative = quartic(lo) < 0
        for _ in range(38):
            mid = .5 * (lo + hi)
            if (quartic(mid) < 0) == negative:
                lo = mid
            else:
                hi = mid
        candidates.append(.5 * (lo + hi))
    if not candidates:
        return 0., 0.
    cost, t = min(((-c1 / (3 * t**3) - c2 / (2 * t * t) - c3 / t + time_weight * t), t)
                  for t in candidates)
    return TIE * cost, t


def flight_potential(z, base, height_weight, barrier_height, airborne):
    """Local node potential: it is removed again when the next label is scored."""
    return base + height_weight * z / barrier_height if airborne else 0.


@dataclass
class AirPiece:
    origin: tuple
    velocity: tuple
    quadratic: tuple
    cubic: tuple
    duration: float
    yaw: float
    turn: float
    kind: str
    checks: int

    def state(self, t):
        return (tuple(x + t * (v + t * (b + t * a)) for x, v, b, a in
                      zip(self.origin, self.velocity, self.quadratic, self.cubic)),
                tuple(v + t * (2 * b + 3 * t * a) for v, b, a in
                      zip(self.velocity, self.quadratic, self.cubic)))

    def evaluate(self, u):
        t = self.duration * u
        p, _ = self.state(t)
        return Sample(*p, self.yaw + self.turn * u * u * (3 - 2 * u), OPEN, 'AIR', t)

    def end(self):
        return self.evaluate(1.)

    def reversed_in_time(self):
        """Exact p(T-t) and yaw(T-t) for rest-to-rest flight search in a static map."""
        t = self.duration
        end, v = self.state(t)
        return AirPiece(end, tuple(-a for a in v),
                        tuple(b + 3*c*t for b,c in zip(self.quadratic,self.cubic)),
                        tuple(-c for c in self.cubic), t, self.yaw+self.turn, -self.turn,
                        self.kind, self.checks)

    def effort(self):
        t = self.duration
        return sum(4 * b * b * t + 12 * b * a * t * t + 12 * a * a *
                   t**3 for b, a in zip(self.quadratic, self.cubic))


def shot(p, v, end, end_v, t, yaw, turn, cfg):
    """TABV computeShotTraj coefficients, with limits enabled for this robot."""
    if t < 1e-5:
        return None
    d = tuple(b - a for a, b in zip(p, end))
    cubic = tuple((-2 * s + (a + b) * t) / t**3 for s, a, b in zip(d, v, end_v))
    quadratic = tuple((3 * s - (2 * a + b) * t) / t**2 for s, a, b in zip(d, v, end_v))
    piece = AirPiece(p, v, quadratic, cubic, t, yaw, turn, 'shot', max(12, ceil(t * cfg.air_speed / .03)))
    acc_limit = getattr(cfg, 'tabv_air_accel', .9)
    if any(abs(2 * b + 6 * a * x) > acc_limit + 1e-8 for a, b in zip(cubic, quadratic) for x in (0., t)):
        return None
    # Bound each component on the complete interval, then conservatively bound
    # horizontal speed from its two component maxima (which need not coincide).
    peaks = []
    for a, b, u in zip(cubic, quadratic, v):
        times = [0., t]
        if abs(a) > 1e-12 and 0 < -b / (3 * a) < t:
            times.append(-b / (3 * a))
        peaks.append(max(abs(u + x * (2 * b + 3 * a * x)) for x in times))
    if hypot(*peaks[:2]) > cfg.air_speed + 1e-8 or peaks[2] > cfg.climb_speed + 1e-8:
        return None
    return piece


def _ground_connector(p, goal, cfg):
    from .planner import _ground_arc, _ground_spline, _wrap, forward_ground_connection
    dx, dy = goal.x - p.x, goal.y - p.y
    dist = hypot(dx, dy)
    if dist > 1.02:
        return None
    turn = _wrap(goal.yaw - p.yaw)
    if dist < 1e-8:
        if abs(turn) < 1e-8:
            return []
        return [_ground_arc(p, 0., turn, cfg)] if cfg.forward_only or getattr(cfg, 'allow_pivot', False) else None
    bearing = atan2(dy, dx)
    reverse = abs(_wrap(bearing - p.yaw)) > pi / 2
    if reverse and cfg.forward_only:
        return forward_ground_connection(p, goal, cfg)
    if abs(_wrap(bearing - p.yaw - (pi if reverse else 0.))) < 1e-7 and abs(turn) < 1e-7:
        return [_ground_arc(p, -dist if reverse else dist, 0., cfg)]
    curve = _ground_spline(p, goal, cfg, reverse)
    if curve:
        return [curve]
    return forward_ground_connection(p, goal, cfg) if cfg.forward_only else None


def _air_connector(p, v, goal, cfg):
    from .planner import _wrap
    start, end = (p.x, p.y, p.z), (goal.x, goal.y, goal.z)
    turn = _wrap(goal.yaw - p.yaw)
    if hypot(*(a - b for a, b in zip(start, end))) + abs(turn) + sum(map(abs, v)) < 1e-8:
        return []
    _, t = estimate_heuristic(start, v, end, ZERO, cfg.time_weight, cfg.air_speed)
    t = max(t, 1.5 * abs(turn) / getattr(cfg, 'air_yaw_rate', 1.), .05)
    for _ in range(12):
        curve = shot(start, v, end, ZERO, t, p.yaw, turn, cfg)
        if curve:
            return [curve]
        t *= 1.2
    return None


def _piece_cost(piece, cfg):
    # Original TABV running functional. On the ground or while transitioning,
    # estimate the squared translational acceleration from the actual curve.
    if isinstance(piece, AirPiece):
        effort = piece.effort()
    else:
        n = 8
        dt = piece.duration / n
        effort = 0.
        for i in range(n):
            a, b, c = (piece.evaluate((i + u) / n) for u in (0., .5, 1.))
            accel = [(getattr(a, k) - 2 * getattr(b, k) + getattr(c, k)) / (.25 * dt * dt)
                     for k in ('x', 'y', 'z')]
            effort += dot(accel, accel) * dt
    return cfg.time_weight * piece.duration + effort


class _BudgetExceeded(Exception):
    pass


class _Search:
    """Weighted TABV search of one mode; a flight has two measured handoff poses."""

    def __init__(self, world, cfg, stats, cancelled=None):
        self.world, self.cfg, self.stats = world, cfg, stats
        self.cancelled = cancelled
        self.ceiling = world.voxels.ceiling if world.voxels is not None else getattr(cfg, 'flight_ceiling', 1.5)
        # A reference z is measured from the folded, grounded base. In flight
        # only the open geometry's lowest point must stay above the floor.
        self.floor = max(0., base_height(OPEN) - GROUND_BASE_Z + 1e-6)
        self.accel, self.tau = cfg.tabv_air_accel, cfg.tabv_max_tau
        axis = [i * self.accel / 2 for i in range(-2, 3)]
        self.inputs = tuple(product(axis, repeat=3))
        self.valid = lru_cache(maxsize=80000)(self._valid)
        self.total_cap = getattr(cfg, 'max_expansions', 18000)

    def _valid(self, x, y, z, yaw, alpha, mode):
        if z > self.ceiling + 1e-8 or (mode == 'AIR' and z < self.floor):
            return False
        return collision_free(self.world, Sample(x, y, z, yaw, alpha, mode, 0.), self.cfg)

    def feasible(self, pieces):
        for piece in pieces:
            n = max(piece.checks, ceil(piece.duration / self.cfg.sample_dt))
            # Most rejected edges end in an obstacle. Check their endpoint first.
            for j in (n, *range(1, n)):
                p = piece.evaluate(j / n)
                if not self.valid(p.x, p.y, p.z, p.yaw, p.alpha, p.mode):
                    return False
        return True

    def near_goal(self, pose, goal, flying):
        if flying:
            return hypot(pose.x - goal.x, pose.y - goal.y, pose.z - goal.z) <= 1.1
        return hypot(pose.x - goal.x, pose.y - goal.y) <= 1.02

    def label(self, p, v):
        return (round(p.x / .14), round(p.y / .14), round(p.z / .10),
                round(p.yaw / (pi / 4)) % 8, tuple(round(t / (self.accel * self.tau / 2)) for t in v))

    def ground_edges(self, pose):
        from .planner import _ground_arc
        for sign in ((1,) if self.cfg.forward_only else (1, -1)):
            for distance, turn in ((.48, 0.), (.96, 0.), (.48, pi / 4), (.48, -pi / 4)):
                edge = _ground_arc(pose, sign * distance, sign * turn, self.cfg)
                yield edge, ZERO
        if self.cfg.forward_only or getattr(self.cfg, 'allow_pivot', False):
            for turn in (pi / 4, -pi / 4):
                yield _ground_arc(pose, 0., turn, self.cfg), ZERO

    def air_edges(self, pose, velocity):
        cfg, tau = self.cfg, self.tau
        origin = pose.x, pose.y, pose.z
        for acc in self.inputs:
            point, v = state_transit(origin, velocity, acc, tau)
            if hypot(*v[:2]) > cfg.air_speed + 1e-8 or abs(v[2]) > cfg.climb_speed + 1e-8:
                continue
            if not self.floor <= point[2] <= self.ceiling + 1e-8:
                continue
            if max(abs(a - b) for a, b in zip(origin, point)) < 1e-8:
                continue
            self.stats['lattice_generated'] += 1
            yield AirPiece(origin, velocity, tuple(a / 2 for a in acc), ZERO, tau, pose.yaw, 0., 'lattice',
                           max(10, ceil(tau * hypot(cfg.air_speed, cfg.climb_speed) / .03))), v

    def segment(self, src, dst, flying, budget):
        cfg, serial = self.cfg, count()
        goal = dst.x, dst.y, dst.z
        speed = cfg.air_speed if flying else cfg.track_speed
        weight = cfg.tabv_heuristic_weight
        def priority(p, v, g):
            h, _ = estimate_heuristic((p.x, p.y, p.z), v, goal, ZERO, cfg.time_weight, speed)
            potential = flight_potential(p.z, cfg.tabv_flying_cost_base, cfg.tabv_flying_cost,
                                          cfg.tabv_barrier_max, flying and p.z >= cfg.tabv_ground_judge)
            return g + potential + weight * h

        initial = self.label(src, ZERO)
        queue = [(priority(src, ZERO, 0.), next(serial), 0., src, ZERO, 0, initial)]
        parents = [(-1, ())]
        best = {initial: 0.}
        used = 0
        while queue:
            if self.cancelled is not None and self.cancelled():
                raise CancelledError()
            _, _, cost, p, velocity, index, key = heappop(queue)
            if key is None:  # Terminal connector entered open with its full cost.
                groups = []
                while index:
                    index, pieces = parents[index]
                    groups.append(pieces)
                return [piece for group in reversed(groups) for piece in group]
            if cost > best.get(key, inf) + 1e-8:
                continue
            if used >= budget or self.stats['expanded'] >= self.total_cap:
                raise _BudgetExceeded()
            used += 1
            self.stats['expanded'] += 1
            if self.near_goal(p, dst, flying):
                edge = _air_connector(p, velocity, dst, cfg) if flying else _ground_connector(p, dst, cfg)
                if edge is not None and self.feasible(edge):
                    terminal_cost = cost + sum(_piece_cost(part, cfg) for part in edge)
                    parents.append((index, edge))
                    # P at the aerial handoff is common to all arrivals.
                    heappush(queue, (priority(dst, ZERO, terminal_cost), next(serial), terminal_cost,
                                     dst, ZERO, len(parents) - 1, None))
            edges = self.air_edges(p, velocity) if flying else self.ground_edges(p)
            for part, v in edges:
                end = part.end()
                newkey = self.label(end, v)
                if newkey == key or not self.valid(end.x, end.y, end.z, end.yaw, end.alpha, end.mode):
                    continue
                g = cost + _piece_cost(part, cfg)
                if g >= best.get(newkey, inf) - 1e-8 or not self.feasible([part]):
                    continue
                best[newkey] = g
                parents.append((index, (part,)))
                heappush(queue, (priority(end, v, g), next(serial), g, end, v, len(parents)-1, newkey))
        return None


def search_pieces(world, src, dest, cfg, stats=None, cancelled=None):
    """Test ground reachability before connecting validated ground frontiers by flight."""
    from .tabv_topology import ground_disconnected

    if stats is None:
        stats = {}
    stats.update(expanded=0, lattice_generated=0, air_lattice_edges=0, shot_edges=0)
    if not all(isfinite(x) and x > 0 for x in (cfg.tabv_max_tau, cfg.tabv_air_accel, cfg.tabv_heuristic_weight,
                                               cfg.tabv_barrier_max, cfg.time_weight)):
        raise ValueError('TABV acceleration, sample duration, heuristic/time weights and barrier height must be positive')
    if not all(isfinite(x) and x >= 0 for x in (cfg.tabv_flying_cost, cfg.tabv_flying_cost_base)):
        raise ValueError('TABV altitude potential coefficients must be finite and nonnegative')
    search = _Search(world, cfg, stats, cancelled)
    disconnected = ground_disconnected(world, src, dest, cfg)
    stats['ground_disconnected'] = disconnected
    if not disconnected:
        try:
            ground = search.segment(src, dest, False, search.total_cap)
        except _BudgetExceeded:
            raise ValueError('Ground search budget reached before reachability was resolved.') from None
        if ground is not None:
            stats['mode_policy'] = 'ground_only'
            return ground

    xmin, xmax, ymin, ymax = world.bounds
    for box in world.obstacles:
        if box.zmin > 0 or box.zmax < search.ceiling + GROUND_BASE_Z:
            continue
        if ((box.ymin <= ymin and box.ymax >= ymax
             and min(src.x, dest.x) < box.xmin <= box.xmax < max(src.x, dest.x))
            or (box.xmin <= xmin and box.xmax >= xmax
                and min(src.y, dest.y) < box.ymin <= box.ymax < max(src.y, dest.y))):
            raise ValueError('No collision-free hybrid path across the full-width wall.')

    from .tabv_topology import component_waypoints
    stats['mode_policy'] = 'ground_frontiers_with_tabv_flight'
    intermediate = component_waypoints(world, src, dest, cfg)
    cutoffs = False
    if intermediate:
        chain_poses = [src, *intermediate, dest]
        flight_route = []
        # Leave room to test a direct flight if an intermediate site is blocked.
        deadline = stats['expanded'] + (search.total_cap - stats['expanded']) * 2 // 3
        for a, b in zip(chain_poses, chain_poses[1:]):
            leg, limited = _bridge(search, a, b, deadline)
            cutoffs |= limited
            if leg is None:
                break
            flight_route.extend(leg)
        else:
            return _report_flights(flight_route, stats)

    route, limited = _bridge(search, src, dest, search.total_cap)
    if route is not None:
        return _report_flights(route, stats)
    if limited or cutoffs:
        raise ValueError('TABV search budget reached while testing flight and ground connections.')
    raise ValueError('No collision-free hybrid path found on the sampled ground/air graph.')


def _report_flights(route, stats):
    legs = [p for p in route if isinstance(p, AirPiece)]
    stats['air_lattice_edges'] = sum(p.kind == 'lattice' for p in legs)
    stats['shot_edges'] = sum(p.kind == 'shot' for p in legs)
    if legs:
        stats['takeoff_xy'] = list(legs[0].origin[:2])
        stats['landing_xy'] = list(legs[-1].state(legs[-1].duration)[0][:2])
    return route


def _bridge_seed(search, start, goal):
    """Connect bounded rollouts of the two handoffs using the TABV terminal polynomial."""
    cfg, tau = search.cfg, search.tau
    dx, dy = goal.x-start.x, goal.y-start.y
    span = hypot(dx, dy)
    if span < 1e-8:
        return None
    from .planner import _wrap
    turn = _wrap(goal.yaw-start.yaw)
    checks = max(10, ceil(tau*hypot(cfg.air_speed, cfg.climb_speed)/.03))
    best, best_cost = None, inf
    # Both roots are at rest. Integrate members of the original acceleration
    # lattice outward from each, then connect their exact positions and velocities.
    # The altitudes reached depend on the controls and the collision checks.
    for az in (search.accel/2, search.accel):
        if az*tau > cfg.climb_speed + 1e-8:
            continue
        headings = dict.fromkeys((round(scale*dx/span), round(scale*dy/span))
                                 for scale in (1, 2, 0))
        for ix, iy in headings:
            ax, ay = ix*search.accel/2, iy*search.accel/2
            if hypot(ax, ay)*tau > cfg.air_speed + 1e-8:
                continue
            left, right = [], []
            p, v = (start.x,start.y,start.z), ZERO
            q, w = (goal.x,goal.y,goal.z), ZERO
            for depth in range(6):
                if search.cancelled is not None and search.cancelled():
                    raise CancelledError()
                ctrl = (ax,ay,az) if depth == 0 else ZERO
                rev = (-ctrl[0],-ctrl[1],ctrl[2])
                first = AirPiece(p,v,tuple(a/2 for a in ctrl),ZERO,tau,start.yaw,0.,'lattice',checks)
                last = AirPiece(q,w,tuple(a/2 for a in rev),ZERO,tau,goal.yaw,0.,'lattice',checks)
                if not search.feasible((first,last)):
                    break
                left.append(first)
                right.append(last.reversed_in_time())
                p,v = first.state(tau)
                q,w = last.state(tau)
                if (q[0]-p[0])*dx + (q[1]-p[1])*dy <= 0:
                    break
                end_v = tuple(-s for s in w)
                _, duration = estimate_heuristic(p,v,q,end_v,cfg.time_weight,cfg.air_speed)
                duration = max(duration, 1.5*abs(turn)/getattr(cfg, 'air_yaw_rate', 1.), .05)
                edge_cost = cfg.time_weight*2*len(left)*tau + 2*left[0].effort()
                for _ in range(7):
                    if edge_cost + cfg.time_weight*duration >= best_cost:
                        break
                    middle = shot(p,v,q,end_v,duration,start.yaw,turn,cfg)
                    if middle is not None:
                        cost = edge_cost + _piece_cost(middle, cfg)
                        if cost < best_cost and search.feasible((middle,)):
                            best_cost, best = cost, [*left, middle, *reversed(right)]
                            break
                    duration *= 1.2
    return best


def _bridge(search, src, dest, deadline):
    from .planner import _transfer, face_flight_motion, sample_ground_pieces as sample_pieces
    from .tabv_topology import bridge_candidates
    cfg, world = search.cfg, search.world
    def handoff(p):
        return Sample(p.x, p.y, cfg.trigger_height, p.yaw, OPEN, 'AIR', 0.)
    def remaining():
        return deadline - search.stats['expanded']
    ground_cache = {}
    def ground_leg(a, b):
        if a == b:
            return []
        key = a, b
        if key not in ground_cache:
            try:
                ground_cache[key] = search.segment(a, b, False, min(450, remaining()))
            except _BudgetExceeded:
                ground_cache[key] = None
                raise
        return ground_cache[key]

    def prepare(depart, arrive):
        up, down = _transfer(depart, True, cfg), _transfer(handoff(arrive), False, cfg)
        if not search.feasible(up) or not search.feasible(down):
            return None
        prefix = ground_leg(src, depart)
        if prefix is None:
            return None
        suffix = ground_leg(arrive, dest)
        if suffix is None:
            return None
        before, after = prefix + up, down + suffix
        fixed = sum(_piece_cost(p, cfg) for p in before + after)
        span = hypot(arrive.x-depart.x, arrive.y-depart.y)
        # Rest-to-rest, without obstacles. Relaxing the constraints on a flight
        # gives a lower bound on its actual TABV effort plus elapsed time.
        t = max(span/cfg.air_speed, (36*span**2/cfg.time_weight)**.25)
        bound = 12*span**2/t**3 + cfg.time_weight*t if t else 0.
        return fixed + bound, fixed, before, after, depart, arrive, span

    candidates = iter(bridge_candidates(world, src, dest, cfg))
    best_route, best_cost = None, inf
    limited = False
    stats = search.stats
    proposals = solved = 0
    def compare(air, fixed, before, after):
        nonlocal best_route, best_cost, solved
        if air is not None:
            solved += 1
            cost = fixed + sum(_piece_cost(p, cfg) for p in air)
            if cost < best_cost:
                if cfg.face_motion and air:
                    flight = sample_pieces(air[0].evaluate(0.), air, cfg)
                    try:
                        face_flight_motion(flight, world, cfg)
                    except ValueError:
                        return  # Continue testing alternative crossing sites and headings.
                best_cost, best_route = cost, before + air + after

    while remaining() > 0:
        batch = list(islice(candidates, 8))
        direct = not batch
        if direct:
            if best_route is not None:
                break
            batch = [(src, dest)]
        prepared = []
        for depart, arrive in batch:
            if remaining() <= 0:
                break
            proposals += 1
            try:
                option = prepare(depart, arrive)
            except _BudgetExceeded:
                limited = True
                continue
            if option is not None:
                prepared.append(option)
        prepared.sort(key=lambda item: item[0])
        for lower, fixed, before, after, depart, arrive, span in prepared:
            if lower < best_cost:
                air = _bridge_seed(search, handoff(depart), handoff(arrive))
                compare(air, fixed, before, after)
        if best_route is not None:
            deadline = min(deadline, stats['expanded'] + 450)
        for lower, fixed, before, after, depart, arrive, span in prepared:
            if lower >= best_cost or remaining() <= 0:
                continue
            cap = min(1600, max(350, ceil(400 * span)))
            a, b = handoff(depart), handoff(arrive)
            try:
                air = search.segment(a, b, True, remaining() if direct else min(cap, remaining()))
            except _BudgetExceeded:
                limited = True
                if remaining() <= 0:
                    break
                # Rest-to-rest segments in this static map can also be solved
                # from the other end. Recheck the exact reversed polynomials.
                try:
                    backward = search.segment(b, a, True, min(cap, remaining()))
                except _BudgetExceeded:
                    continue
                air = [p.reversed_in_time() for p in reversed(backward)] if backward else None
                if air and not search.feasible(air):
                    air = None
            compare(air, fixed, before, after)
            if best_route is not None:
                deadline = min(deadline, stats['expanded'] + 450)
        if direct or (best_route is not None and proposals >= 8):
            break
    stats['bridge_proposals'] = stats.get('bridge_proposals', 0) + proposals
    stats['bridge_routes_scored'] = stats.get('bridge_routes_scored', 0) + solved
    return best_route, limited or remaining() <= 0
