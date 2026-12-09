"""Uniform cubic B-splines for the TABV kinodynamic search output.

Mathematical port of Fast-Planner/TABV NonUniformBspline and BsplineOptimizer.
Original Fast-Planner copyright 2019 Boyu Zhou / HKUST Aerial Robotics Group.
SPDX-License-Identifier: LGPL-3.0-or-later
"""
from dataclasses import replace
from itertools import groupby
from math import atan2, ceil, cos, hypot, pi, sin, sqrt

import nlopt
import numpy as np
from scipy.interpolate import BSpline

from .model import GROUND_BASE_Z, Sample, _pose_clear, base_world_z, collision_free, has_reverse_ground_motion


def parameterize(points, dt, derivatives):
    """Original K+4 by K+2 position, velocity and acceleration fit."""
    points = np.asarray(points, dtype=float)
    k = len(points)
    matrix = np.zeros((k+4, k+2))
    rows = np.arange(k)
    for j, weight in enumerate((1, 4, 1)):
        matrix[rows, rows+j] = weight/6
    for row, window in ((k, slice(0, 3)), (k+1, slice(-3, None))):
        matrix[row, window] = np.array([-1., 0., 1.])/(2*dt)
        matrix[row+2, window] = np.array([1., -2., 1.])/dt**2
    return np.linalg.lstsq(matrix, np.vstack((points, derivatives)), rcond=None)[0]


def distance_gradient(world, q):
    """Signed distance/gradient in map coordinates to the nearest scene obstacle."""
    voxels = getattr(world, 'voxels', None)
    if voxels is not None:
        return voxels.distance_gradient(*q)
    nearest, gradient = float('inf'), (0., 0., 0.)
    for box in world.obstacles:
        low = np.array((box.xmin, box.ymin, box.zmin))
        high = np.array((box.xmax, box.ymax, box.zmax))
        offset = q-np.clip(q, low, high)
        distance = np.linalg.norm(offset)
        if distance > 1e-10:
            direction = offset/distance
        else:
            faces = np.r_[q-low, high-q]
            i = int(np.argmin(faces))
            distance = -faces[i]
            direction = np.zeros(3)
            direction[i%3] = -1 if i < 3 else 1
        if distance < nearest:
            nearest, gradient = distance, direction
    return nearest, gradient


def cost_gradient(q, dt, world, speed_limit, accel_limit, ground):
    """NORMAL_PHASE and ground curvature; weights from local kino_algorithm.xml."""
    jerk = np.diff(q, n=3, axis=0)
    cost = 10.*np.sum(jerk*jerk)
    grad = np.zeros_like(q)
    for j, w in enumerate((-1, 3, -3, 1)):
        grad[j:j+len(jerk)] += 20.*w*jerk

    # Positions in the trajectory are relative heights; the ESDF uses map z.
    if getattr(world, 'voxels', None) is not None or world.obstacles:
        for i in range(3, len(q)-3):
            distance, direction = distance_gradient(world, q[i]+[0., 0., GROUND_BASE_Z])
            if distance < 0.4:
                cost += 5.*(distance-0.4)**2
                norm = np.linalg.norm(direction)
                if norm > 1e-4:
                    grad[i] += 10.*(distance-0.4)*np.asarray(direction)/norm

    for order, weights, limit in ((1, (-1, 1), speed_limit), (2, (1, -2, 1), accel_limit)):
        diff = np.diff(q, n=order, axis=0)
        scale = dt**(-2*order)
        excess = np.maximum(0., diff*diff*scale-limit**2)
        cost += 1e-5*np.sum(excess*excess)
        direction = 4e-5*excess*diff*scale
        for j, w in enumerate(weights):
            grad[j:j+len(diff)] += w*direction

    if ground:
        # atan2 formulation has the same turning angle as acos but behaves well
        # near a straight track. Differentiate the actual scalar objective.
        edges = np.diff(q[:, :2], axis=0)
        a, b = edges[:-1], edges[1:]
        la, lb = np.linalg.norm(a, axis=1), np.linalg.norm(b, axis=1)
        theta = np.arctan2(a[:,0]*b[:,1]-a[:,1]*b[:,0], np.sum(a*b, axis=1))
        kappa = abs(theta)/np.maximum(la, 1e-10)
        idx = np.flatnonzero((la>1e-8) & (lb>1e-8) & (kappa>0.5))
        if len(idx):
            a, b = a[idx], b[idx]
            la, lb = la[idx,None], lb[idx,None]
            theta = theta[idx,None]
            excess = (kappa[idx,None]-0.5)
            cost += 1e-4*np.sum(excess**2)
            pa, pb = np.column_stack((-a[:,1],a[:,0])), np.column_stack((-b[:,1],b[:,0]))
            da = 2e-4*excess*(-np.sign(theta)*pa-abs(theta)*a)/la**3
            db = 2e-4*excess*np.sign(theta)*pb/(la*lb**2)
            grad[idx,:2] -= da
            grad[idx+1,:2] += da-db
            grad[idx+2,:2] += db
    return float(cost), grad


def _solve(q, dt, world, cfg, ground, flat):
    vmax = cfg.track_speed if ground else cfg.air_speed
    amax = cfg.track_accel if ground else cfg.tabv_air_accel
    # Exact start/end and ground tangent constraints are handled by removing
    # their controls from the variables. The 2-D ground search fixes altitude.
    margin = 4 if ground else 3
    rows = slice(margin, -margin)
    dims = 2 if flat else 3
    template = q.copy()
    x0 = q[rows,:dims].ravel().copy()
    shape = q[rows,:dims].shape
    best = q.copy()
    start_cost = cost_gradient(q, dt, world, vmax, amax, ground)[0]
    cost_best = start_cost
    evaluations = 0

    def objective(x, grad):
        nonlocal cost_best, best, evaluations
        template[rows,:dims] = x.reshape(shape)
        val, g = cost_gradient(template, dt, world, vmax, amax, ground)
        if grad.size:
            grad[:] = g[rows,:dims].ravel()
        if val <= cost_best:
            cost_best, best = val, template.copy()
        evaluations += 1
        return val

    solver = nlopt.opt(nlopt.LD_LBFGS, x0.size)  # algorithm2 = 11
    # Keep controls in the local corridor around the search path. The original
    # ten-metre bounds allow crossing entire trees on a long forest route.
    corridor = 0.16
    solver.set_lower_bounds(x0-corridor)
    solver.set_upper_bounds(x0+corridor)
    solver.set_xtol_rel(1e-5)
    solver.set_maxeval(300)
    solver.set_min_objective(objective)
    try:
        solver.optimize(x0)
    except (RuntimeError, nlopt.RoundoffLimited):
        # Like the reference optimizer, retain its best evaluated controls.
        pass
    return best, start_cost, cost_best, evaluations


def reallocate_knots(q, dt, vmax, amax):
    """Port of the original cubic local knot extensions, at most three sweeps."""
    knots = (np.arange(len(q)+4)-3.)*dt
    for _ in range(3):
        changed = False
        for i, delta in enumerate(np.diff(q, axis=0)):
            width = knots[i+4]-knots[i+1]
            maximum = np.max(abs(3*delta/width))
            if maximum > vmax + 1e-4:
                increment = width*(min(1.1, maximum/vmax+1e-4)-1)/3
                knots[i+2:i+5] += increment*np.arange(1,4)
                knots[i+5:] += 3*increment
                changed = True
        for i in range(len(q)-2):
            v1 = (q[i+1]-q[i])/(knots[i+4]-knots[i+1])
            v2 = (q[i+2]-q[i+1])/(knots[i+5]-knots[i+2])
            width = knots[i+4]-knots[i+2]
            maximum = np.max(abs(6*(v2-v1)/width))
            if maximum > amax + 1e-4:
                increment = width*(min(1.1, sqrt(maximum/amax)+1e-4)-1)/2
                if i in (1,2):
                    knots[2:6] += increment*np.arange(1,5)
                    knots[6:] += 4*increment
                else:
                    knots[i+3:i+5] += increment*np.arange(1,3)
                    knots[i+5:] += 2*increment
                changed = True
        if not changed:
            break
    return knots


def _fit(run, cfg, ground, gear, spacing=0.5):
    p = np.array([(s.x,s.y,s.z) for s in run])
    times = np.array([s.t-run[0].t for s in run])
    arclength = np.r_[0.,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]
    length = arclength[-1]
    # Source spacing = 0.5 m; minimum count leaves free interior controls after
    # enforcing endpoint poses and tangent directions for the folding vehicle.
    k = max(9, int(ceil(length/spacing))+1)
    t = np.linspace(0., times[-1], k)
    if ground:
        # Ground search edges have artificial rest-to-rest joins. Sampling those
        # at uniform time can fit a backwards control edge on a straight line
        # and introduce a spurious pi turn. Preserve signed gear and seed from
        # path length with zero velocity and acceleration at the true boundaries.
        u = t/t[-1]
        abscissa = length*u**3*(10.-15.*u+6.*u*u)
        points = np.stack([np.interp(abscissa, arclength, p[:,j]) for j in range(3)], axis=1)
    else:
        points = np.stack([np.interp(t, times, p[:,j]) for j in range(3)], axis=1)
    dt = t[1]
    q = parameterize(points, dt, np.zeros((4,3)))
    # A rest-to-rest join at a mechanical transition requires exact poses,
    # zero initial/final velocity and acceleration, which LS alone cannot ensure.
    q[:3], q[-3:] = p[0], p[-1]
    flat = np.ptp(p[:,2]) < 1e-8
    if flat:
        q[:,2] = p[0,2]
    if ground:
        for i, endpoint, direction in ((3,run[0],1),(-4,run[-1],-1)):
            tangent = gear*np.array([cos(endpoint.yaw), sin(endpoint.yaw)])
            xy = np.array([endpoint.x, endpoint.y])
            distance = max(0.015*length, np.linalg.norm(q[i,:2]-xy))
            q[i,:2] = xy + direction*min(distance, 0.4*length)*tangent
    return q, dt, float(length), flat


def _sample_controls(q, dt, run, world, cfg, ground, gear, length):
    vmax = cfg.track_speed if ground else cfg.air_speed
    amax = cfg.track_accel if ground else cfg.tabv_air_accel
    knots = reallocate_knots(q, dt, vmax, amax)
    curve = BSpline(knots, q, 3, extrapolate=False)
    lo, hi = knots[3], knots[-4]
    duration = hi-lo
    intervals = max(int(ceil(length/0.015)), len(q)*14, int(ceil(duration/cfg.sample_dt)))
    grid = np.linspace(lo, hi, intervals+1)
    xyz = curve(grid)
    v = curve(grid, 1)
    if np.any(xyz[:,2] < -1e-7):
        return None
    if ground:
        yaw = np.arctan2(gear*v[:,1], gear*v[:,0])
        yaw[0], yaw[-1] = run[0].yaw, run[-1].yaw
        yaw = np.unwrap(yaw)
        if np.max(abs(np.diff(yaw))) > pi/6:
            return None  # tangent singularity or cusp; split gear changes instead
        wheel_v = gear*np.linalg.norm(v[:,:2],axis=1)
        omega = np.gradient(yaw, grid, edge_order=2)
        wheels = np.column_stack((wheel_v-omega*cfg.track_width/2,
                                  wheel_v+omega*cfg.track_width/2))
        # Also measure acceleration from the commanded zero endpoint rates.
        change = np.diff(np.vstack(([0.,0.],wheels,[0.,0.])), axis=0)/(grid[1]-grid[0])
        ratio = max(1., np.max(abs(wheels))/cfg.track_speed,
                    sqrt(np.max(abs(change))/cfg.track_accel))
    else:
        t_input = np.array([s.t-run[0].t for s in run])
        yaw = np.interp((grid-lo)/duration*t_input[-1], t_input,
                        np.unwrap([s.yaw for s in run]))
        yaw_rate = np.max(abs(np.diff(yaw)/(grid[1]-grid[0])))
        ratio = max(1., np.max(np.linalg.norm(v[:,:2],axis=1))/cfg.air_speed,
                    np.max(abs(v[:,2]))/cfg.climb_speed,
                    sqrt(np.max(np.linalg.norm(curve(grid,2),axis=1))/amax),
                    yaw_rate/getattr(cfg,'air_yaw_rate',1.))
    ratio *= 1.03
    # Use the denser of temporal and spatial subdivisions for validating the
    # emitted reference. Arc angle, displacement, map bounds and all body parts
    # are checked by the collision callback at these poses.
    times = np.linspace(0., duration*ratio, max(intervals,int(ceil(duration*ratio/cfg.sample_dt)))+1)
    t = lo + (hi-lo)*(times/times[-1])
    xyz, yaw = curve(t), np.interp(t,grid,yaw)
    samples = [Sample(float(x),float(y),float(z),atan2(sin(a),cos(a)),run[-1].alpha,
                      run[-1].mode,float(stamp)) for (x,y,z),a,stamp in zip(xyz,yaw,times)]
    samples[0] = replace(run[0], t=0.)
    samples[-1] = replace(run[-1], t=float(times[-1]))
    if ground and cfg.forward_only and has_reverse_ground_motion(samples):
        return None
    if not all(_pose_clear(world,s.x,s.y,base_world_z(s),s.yaw,s.alpha,
                           0.009,0.003) for s in samples):
        return None
    return samples


def _edge_class(a, b):
    if a.alpha != b.alpha or b.mode not in ('GROUND','AIR'):
        return ('preserve',)
    dx, dy, dz = b.x-a.x, b.y-a.y, b.z-a.z
    if b.mode == 'GROUND':
        if hypot(dx,dy) < 1e-8:
            return ('preserve',)
        forward = dx*cos(a.yaw)+dy*sin(a.yaw)
        return ('ground', 1 if forward >= 0 else -1)
    return ('air',) if hypot(hypot(dx,dy),dz) > 1e-8 else ('preserve',)


def _interior_stop(run, cfg):
    """Find a search primitive's rest junction, including peripheral track rate."""
    def speed(a,b):
        distance = hypot(b.x-a.x,b.y-a.y)
        turn = abs(atan2(sin(b.yaw-a.yaw),cos(b.yaw-a.yaw)))
        return (distance + 0.5*cfg.track_width*turn)/(b.t-a.t)
    rates = np.array([speed(a,b) for a,b in zip(run,run[1:])])
    stops = []
    for i in range(max(2,len(run)//5), min(len(run)-2,4*len(run)//5)):
        if (max(rates[i-1], rates[i]) <= 0.06*cfg.track_speed
                and rates[i-1] <= rates[i-2] and rates[i] <= rates[i+1]):
            stops.append(i)
    return min(stops,key=lambda i: abs(i-len(run)//2)) if stops else None


def _optimize_run(run, world, cfg, key, log, splits_left=2):
    ground = key[0] == 'ground'
    gear = key[1] if ground else 1
    vmax = cfg.track_speed if ground else cfg.air_speed
    amax = cfg.track_accel if ground else cfg.tabv_air_accel
    last_count = 0
    for spacing in (0.5, 0.22):
        q, dt, length, flat = _fit(run, cfg, ground, gear, spacing)
        if len(q) == last_count:
            continue
        if last_count:
            log['spline_refinements'] += 1
        last_count = len(q)
        best, initial, _, evaluations = _solve(q, dt, world, cfg, ground, flat)
        log['spline_evaluations'] += evaluations
        for blend in (1.,0.5,0.25,0.125,0.0625,0.03125,0.):
            candidate = q + blend*(best-q)
            adjusted = _sample_controls(candidate, dt, run, world, cfg, ground, gear, length)
            if adjusted is not None:
                log['spline_runs'] += 1
                log['spline_accepted'] += 1
                log['spline_initial_cost'] += initial
                log['spline_backoffs'] += int(blend != 1.)
                value = cost_gradient(candidate,dt,world,vmax,amax,ground)[0]
                log['spline_applied_cost'] += value
                improved = int(value < initial - 1e-10*(1+abs(initial)))
                log['spline_improved'] += improved
                log['spline_'+key[0]+'_improved'] += improved
                return adjusted
    # Prefer local solutions joined at existing stop-to-stop primitive
    # boundaries. Preserve the searched continuous velocity across aerial edges.
    cut = _interior_stop(run, cfg) if ground and splits_left else None
    if cut is not None:
        log['spline_splits'] += 1
        left = _optimize_run(run[:cut+1],world,cfg,key,log,splits_left-1)
        right = _optimize_run(run[cut:],world,cfg,key,log,splits_left-1)
        return left + [replace(s,t=s.t+left[-1].t) for s in right[1:]]
    log['spline_runs'] += 1
    log['spline_fallbacks'] += 1
    return [replace(s,t=s.t-run[0].t) for s in run]


def optimize_trajectory(samples, world, cfg, diagnostics=None):
    """Return a timed reference, preserving morphology, pivot and gear boundaries."""
    log = diagnostics if diagnostics is not None else {}
    log.update(spline_runs=0, spline_accepted=0, spline_backoffs=0, spline_fallbacks=0,
               spline_improved=0, spline_raw_body_checks=len(samples),
               spline_refinements=0, spline_splits=0,
               spline_ground_improved=0, spline_air_improved=0,
               spline_evaluations=0, spline_initial_cost=0., spline_applied_cost=0.)
    if not samples:
        return []
    if cfg.forward_only and has_reverse_ground_motion(samples):
        raise ValueError('Search reference includes reverse ground motion')
    if not all(collision_free(world, s, cfg) for s in samples):
        raise ValueError('Search reference intersects body collision geometry')
    output = [samples[0]]
    indices = range(1,len(samples))
    for key, group in groupby(indices, key=lambda i: _edge_class(samples[i-1],samples[i])):
        idx = list(group)
        run = samples[idx[0]-1:idx[-1]+1]
        if key[0] == 'preserve':
            adjusted = [replace(s, t=s.t-run[0].t) for s in run]
        else:
            adjusted = _optimize_run(run,world,cfg,key,log)
        offset = output[-1].t
        output.extend(replace(s,t=offset+s.t) for s in adjusted[1:])
    log['spline_output_body_checks'] = len(output)
    if not all(collision_free(world, s, cfg) for s in output):
        raise ValueError('Output reference intersects body collision geometry')
    return output
