"""Timed tracked and transitional primitives for the TABV kinodynamic planner."""
from concurrent.futures import CancelledError
from dataclasses import dataclass, replace
from math import atan2, ceil, cos, hypot, isfinite, pi, sin, sqrt

from .model import Config, Sample, World, collision_free


FOLDED = -pi / 2.0
OPEN = 0.0


def _wrap(angle):
    return atan2(sin(angle), cos(angle))


@dataclass
class _Piece:
    duration: float
    checks: int
    evaluate: object  # normalised time in [0,1] -> Sample with local t

    def end(self):
        return self.evaluate(1.0)


def _smooth(u):
    return u * u * (3.0 - 2.0 * u)


def _checks(distance, angle=0.0):
    # Cubic time laws peak at 1.5x mean. Check at <=~3 cm or ~4 degrees.
    return max(2, ceil(1.6 * distance / 0.03), ceil(1.6 * abs(angle) / 0.07))


def _duration(distance, speed, acceleration):
    # Exact extrema of the derivatives of the cubic rest-to-rest time law.
    return max(1.5 * distance / speed, sqrt(6.0 * distance / acceleration), 1e-4)


def _ground_arc(start, distance, turn, cfg):
    if cfg.forward_only and distance < 0.:
        raise ValueError("Negative centre travel in front-camera navigation")
    longest_track = max(abs(distance - 0.5 * cfg.track_width * turn),
                        abs(distance + 0.5 * cfg.track_width * turn))
    duration = _duration(longest_track, cfg.track_speed, cfg.track_accel)

    def at(u):
        s = _smooth(u)
        yaw = start.yaw + turn * s
        if abs(turn) < 1e-10:
            x = start.x + distance * s * cos(start.yaw)
            y = start.y + distance * s * sin(start.yaw)
        else:
            radius = distance / turn
            x = start.x + radius * (sin(yaw) - sin(start.yaw))
            y = start.y - radius * (cos(yaw) - cos(start.yaw))
        return Sample(x, y, 0.0, _wrap(yaw), FOLDED, "GROUND", u * duration)

    return _Piece(duration, _checks(abs(distance), turn), at)


def ground_forward_arc(start, distance, turn, cfg):
    """Translate forward along a circular arc, or pivot when distance is zero."""
    if distance < 0.:
        raise ValueError("Forward arc distance must be nonnegative")
    return _ground_arc(start, distance, turn, cfg)


def forward_ground_connection(start, end, cfg):
    """Folded, rest-to-rest pivot, forward drive, and final heading correction."""
    if not all(p.mode == 'GROUND' and abs(p.z) < 1e-6 and abs(p.alpha-FOLDED) < 1e-5
               for p in (start, end)):
        raise ValueError("Ground connection requires folded ground endpoints")
    dx, dy = end.x-start.x, end.y-start.y
    distance = hypot(dx, dy)
    pieces = []
    pose = start
    if distance > 1e-8:
        turn = _wrap(atan2(dy, dx)-pose.yaw)
        if abs(turn) > 1e-8:
            pieces.append(ground_forward_arc(pose, 0., turn, cfg))
            pose = pieces[-1].end()
        pieces.append(ground_forward_arc(pose, distance, 0., cfg))
        pose = pieces[-1].end()
    turn = _wrap(end.yaw-pose.yaw)
    if abs(turn) > 1e-8:
        pieces.append(ground_forward_arc(pose, 0., turn, cfg))
    return pieces


def sample_ground_pieces(start, pieces, cfg):
    """Sample the entire primitive sweep for map certification and tracking."""
    samples = [start]
    elapsed = start.t
    for piece in pieces:
        count = max(piece.checks, ceil(piece.duration / cfg.sample_dt))
        for i in range(1, count+1):
            pose = piece.evaluate(i/count)
            samples.append(replace(pose, t=elapsed+pose.t))
        elapsed += piece.duration
    return samples


def _line(start, end, mode, cfg):
    dx, dy, dz = end.x - start.x, end.y - start.y, end.z - start.z
    da, dyaw = end.alpha - start.alpha, _wrap(end.yaw - start.yaw)
    distance = hypot(hypot(dx, dy), dz)
    duration = max(1.5 * hypot(dx, dy) / cfg.air_speed,
                   1.5 * abs(dz) / cfg.climb_speed,
                   1.5 * abs(da) / cfg.morph_rate,
                   1.5 * abs(dyaw) / getattr(cfg, "air_yaw_rate", 1.0), 1e-4)

    def at(u):
        # Clamped cubic B-spline [P0,P0,P1,P1]; zero endpoint velocity.
        s = _smooth(u)
        return Sample(start.x + dx*s, start.y + dy*s, start.z + dz*s,
                      _wrap(start.yaw + dyaw*s), start.alpha + da*s, mode, duration*u)

    return _Piece(duration, _checks(distance, max(abs(da), abs(dyaw))), at)


def _transfer(start, ascending, cfg):
    """Local lift/touchdown and arm motion only. TABV owns both free-flight endpoints."""
    if ascending:
        sequence = ((cfg.trigger_height, FOLDED, "TAKEOFF"),
                    (cfg.trigger_height, OPEN, "MORPH_AIR"))
    else:
        if abs(start.z-cfg.trigger_height) > 1e-7 or abs(start.alpha-OPEN) > 1e-7:
            raise ValueError("Landing requires an open-frame arrival at the morph height")
        sequence = ((cfg.trigger_height, FOLDED, "MORPH_AIR"),
                    (0.0, FOLDED, "LANDING"))
    pieces = []
    for z, alpha, mode in sequence:
        end = Sample(start.x, start.y, z, start.yaw, alpha, mode, 0.0)
        if abs(z - start.z) + abs(alpha - start.alpha) > 1e-10:
            pieces.append(_line(start, end, mode, cfg))
        start = end
    return pieces


def _ground_spline(start, end, cfg, reverse=False):
    """One cubic clamped B-spline, tangent-aligned at both ends.

    Independent wheel references follow from tangential speed and yaw rate. Time
    scaling uses sampled derivatives of the geometric terms (and a margin).
    Refuse cusps, high curvature and shortcuts with large heading disagreement.
    """
    dx, dy = end.x - start.x, end.y - start.y
    chord = hypot(dx, dy)
    if chord < 1e-6:
        return None
    gear = -1 if reverse else 1
    direction = atan2(gear*dy, gear*dx)
    if max(abs(_wrap(direction - start.yaw)), abs(_wrap(direction - end.yaw))) > 1.12:
        return None
    length = chord / 3.0
    pts = ((start.x, start.y),
           (start.x + gear*length*cos(start.yaw), start.y + gear*length*sin(start.yaw)),
           (end.x - gear*length*cos(end.yaw), end.y - gear*length*sin(end.yaw)),
           (end.x, end.y))
    ax, ay = (pts[3][i] - 3*pts[2][i] + 3*pts[1][i] - pts[0][i] for i in (0, 1))
    bx, by = (3*(pts[2][i] - 2*pts[1][i] + pts[0][i]) for i in (0, 1))
    cx, cy = (3*(pts[1][i] - pts[0][i]) for i in (0, 1))
    half_width = cfg.track_width / 2.0
    max_velocity, max_accel, max_turn = 0.0, 0.0, 0.0
    subdivisions = max(32, ceil(chord / 0.025))
    for j in range(subdivisions + 1):
        u = j / subdivisions
        s, sp, spp = _smooth(u), 6*u*(1-u), 6-12*u
        vx, vy = (3*ax*s+2*bx)*s+cx, (3*ay*s+2*by)*s+cy
        accx, accy = 6*ax*s+2*bx, 6*ay*s+2*by
        speed = hypot(vx, vy)
        if speed < 0.12*chord:
            return None
        cross = vx*accy - vy*accx
        yaw_s = cross / speed**2
        # Ordinary moving arcs keep both tracks turning in the same direction.
        if abs(yaw_s)*half_width > 0.98*speed:
            return None
        speed_s = (vx*accx + vy*accy)/speed
        yaw_ss = (vx*6*ay - vy*6*ax)/speed**2 - 2*yaw_s*speed_s/speed
        for side in (-1, 1):
            wheel_s = gear*speed + side*half_width*yaw_s
            wheel_ss = gear*speed_s + side*half_width*yaw_ss
            max_velocity = max(max_velocity, abs(wheel_s*sp))
            max_accel = max(max_accel, abs(wheel_ss*sp*sp + wheel_s*spp))
        max_turn = max(max_turn, abs(yaw_s*sp))
    duration = 1.02*max(max_velocity/cfg.track_speed, sqrt(max_accel/cfg.track_accel))

    def at(u):
        s = _smooth(u)
        if u >= 1.0:
            return Sample(end.x, end.y, 0.0, end.yaw, FOLDED, "GROUND", duration)
        x = ((ax*s+bx)*s+cx)*s+start.x
        y = ((ay*s+by)*s+cy)*s+start.y
        yaw = atan2(gear*((3*ay*s+2*by)*s+cy), gear*((3*ax*s+2*bx)*s+cx))
        return Sample(x, y, 0.0, yaw, FOLDED, "GROUND", duration*u)

    return _Piece(duration, _checks(chord*1.6, max_turn), at)


def _mode_distances(trajectory):
    """Measure the emitted reference in metres; handoff heights are relative to ground."""
    ground_distance = 0.0
    flights = []
    for a, b in zip(trajectory, trajectory[1:]):
        step = hypot(b.x-a.x, b.y-a.y)
        if b.mode == "GROUND":
            ground_distance += step
        elif b.mode == "AIR":
            if a.mode != "AIR":
                flights.append(dict(start_xyz=[a.x, a.y, a.z], peak_relative_z_m=a.z,
                                    horizontal_distance_m=0.0))
            segment = flights[-1]
            segment["end_xyz"] = [b.x, b.y, b.z]
            segment["peak_relative_z_m"] = max(segment["peak_relative_z_m"], b.z)
            segment["horizontal_distance_m"] += step
    return dict(ground_distance_m=ground_distance,
                flight_distance_m=sum(s["horizontal_distance_m"] for s in flights),
                flight_segments=flights)


def face_flight_motion(samples, world, cfg):
    """Orient the open frame along the horizontal tangent of the final sampled flight.

    A vertical segment has no horizontal bearing. Hold heading there. At a
    start, reversal or handoff, turn at fixed XYZ before resuming translation.
    Ground and morphology use their precomputed kinematically feasible poses.
    """
    if not samples:
        return []
    if not isfinite(cfg.air_yaw_rate) or cfg.air_yaw_rate <= 0.:
        raise ValueError("The flight yaw rate must be positive and finite")
    result = [samples[0]]

    def append_air(p):
        prev = result[-1]
        turn = _wrap(p.yaw-prev.yaw)
        n = max(1, ceil(hypot(p.x-prev.x, p.y-prev.y, p.z-prev.z)/.015),
                ceil(abs(turn)/.025))
        for j in range(1, n+1):
            u = j/n
            probe = Sample(prev.x+u*(p.x-prev.x), prev.y+u*(p.y-prev.y),
                           prev.z+u*(p.z-prev.z), _wrap(prev.yaw+u*turn),
                           p.alpha, p.mode, prev.t+u*(p.t-prev.t))
            if not collision_free(world, probe, cfg):
                raise ValueError("Camera-facing flight sweep intersects the map.")
        result.append(p)

    def align(yaw):
        prev = result[-1]
        turn = _wrap(yaw-prev.yaw)
        if abs(turn) <= 1e-8:
            return
        duration = 1.5*abs(turn)/cfg.air_yaw_rate
        count = max(2, ceil(duration/cfg.sample_dt), ceil(abs(turn)/.025))
        for j in range(1, count+1):
            u = j/count
            append_air(replace(prev, mode="AIR", yaw=_wrap(prev.yaw+turn*_smooth(u)),
                               t=prev.t+duration*u))

    def bearing(i):
        a, b = samples[i-1], samples[i]
        dx, dy = b.x-a.x, b.y-a.y
        return atan2(dy,dx) if b.mode == 'AIR' and hypot(dx,dy) > 1e-10 else None

    i = 1
    while i < len(samples):
        a, b = samples[i-1:i+1]
        angle = bearing(i)
        if angle is None:
            if a.mode == 'AIR' and b.mode != 'AIR':
                align(a.yaw)  # Restore the yaw used to certify the folding sweep.
            next_pose = replace(b, t=result[-1].t+b.t-a.t)
            if b.mode == 'AIR':
                append_air(replace(next_pose, yaw=result[-1].yaw))
            else:
                result.append(next_pose)
            i += 1
            continue
        first = i
        angles = [angle]
        i += 1
        while i < len(samples):
            nxt = bearing(i)
            if nxt is None or abs(_wrap(nxt-angles[-1])) > .35:
                break
            angles.append(nxt)
            i += 1
        headings = [angles[0]]
        headings.extend(_wrap(u+.5*_wrap(v-u)) for u,v in zip(angles,angles[1:]))
        headings.append(angles[-1])
        align(headings[0])
        # Stretch the complete continuous curve uniformly, preserving its shape
        # and velocity continuity if a turn would exceed the yaw actuator limit.
        run = samples[first-1:i]
        scale = max(1., max(abs(_wrap(h1-h0))/((p1.t-p0.t)*cfg.air_yaw_rate)
                            for p0,p1,h0,h1 in zip(run,run[1:],headings,headings[1:])))
        offset = result[-1].t
        for p,yaw in zip(run[1:],headings[1:]):
            append_air(replace(p, yaw=yaw, t=offset+(p.t-run[0].t)*scale))
    if samples[-1].mode == 'AIR':
        align(samples[-1].yaw)
    return result


def plan(world: World, start, goal, config: Config, diagnostics=None, cancelled=None):
    """Search from the current folded ground pose, then optimize the timed reference."""
    from .tabv_bspline import optimize_trajectory
    from .tabv_search import search_pieces

    cfg = config
    positive = (cfg.track_width, cfg.track_speed, cfg.track_accel, cfg.air_speed,
                cfg.climb_speed, cfg.morph_rate, cfg.sample_dt, cfg.time_weight)
    if not all(isfinite(v) and v > 0 for v in positive):
        raise ValueError("Speeds, acceleration, width, time weight and sample period must be positive.")
    if not (isfinite(cfg.trigger_height) and cfg.trigger_height > 0):
        raise ValueError("Morph handoff height must be finite and positive.")
    if not all(isfinite(v) for v in (*start, *goal)):
        raise ValueError("Start and goal must be finite (x, y, yaw).")
    src = Sample(*start[:2], 0., _wrap(start[2]), FOLDED, "GROUND", 0.)
    dest = Sample(*goal[:2], 0., _wrap(goal[2]), FOLDED, "GROUND", 0.)
    if not all(collision_free(world, s, cfg) for s in (src, dest)):
        raise ValueError("Start or goal body envelope overlaps an obstacle or the world boundary.")
    stats = diagnostics if diagnostics is not None else {}
    stats.update(backend="tabv_kinodynamic_bspline",
                 upstream_commit="b95ee3169b606ead6246dde092a836918ef3ef2b")
    if src == dest:
        stats.update(_mode_distances([src]))
        return [src]
    from time import perf_counter
    began = perf_counter()
    pieces = search_pieces(world, src, dest, cfg, stats, cancelled)
    stats["search_seconds"] = perf_counter()-began
    raw, clock = [src], 0.
    for piece in pieces:
        if cancelled is not None and cancelled():
            raise CancelledError()
        n = max(1, ceil(piece.duration/cfg.sample_dt), piece.checks)
        for j in range(1, n+1):
            s = piece.evaluate(j/n)
            if not collision_free(world, s, cfg):
                raise ValueError("Search edge intersected the map during dense sampling.")
            raw.append(Sample(s.x, s.y, s.z, s.yaw, s.alpha, s.mode, clock+s.t))
        clock += piece.duration
    last = raw[-1]
    if (hypot(last.x-dest.x, last.y-dest.y) > 1e-6 or abs(last.z) > 1e-6
            or abs(_wrap(last.yaw-dest.yaw)) > 1e-6 or abs(last.alpha-FOLDED) > 1e-6
            or last.mode not in ("GROUND", "LANDING")):
        raise ValueError("Search did not reach the requested folded ground pose.")
    if last.mode == "LANDING":
        raw.append(Sample(last.x, last.y, last.z, last.yaw, last.alpha, "GROUND", clock+cfg.sample_dt))
    began = perf_counter()
    trajectory = optimize_trajectory(raw, world, cfg, stats)
    if cfg.face_motion:
        try:
            trajectory = face_flight_motion(trajectory, world, cfg)
        except ValueError:
            # Reorientation changes the swept volume. The validated search
            # path is an alternative if the smoothed path clips an obstacle.
            trajectory = face_flight_motion(raw, world, cfg)
            stats["camera_facing_spline_fallback"] = True
    stats.update(spline_seconds=perf_counter()-began, search_samples=len(raw),
                 trajectory_samples=len(trajectory), trajectory_seconds=trajectory[-1].t)
    if (any(b.t <= a.t for a,b in zip(trajectory, trajectory[1:]))
            or any(not collision_free(world, s, cfg) for s in trajectory)):
        raise ValueError("Optimized trajectory failed the final timing or body collision check.")
    stats.update(_mode_distances(trajectory))
    return trajectory
