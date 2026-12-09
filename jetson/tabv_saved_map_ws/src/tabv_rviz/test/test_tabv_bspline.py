"""Regression against the user's actual ROS1 Noetic Fast-Planner/TABV binaries."""
from math import pi

import numpy as np
from scipy.interpolate import BSpline

from tabv_rviz.model import Box, Config, Sample, World
from tabv_rviz.tabv_bspline import cost_gradient, optimize_trajectory, parameterize, reallocate_knots


POINTS = np.array([[0,0,0],[.15,.05,0],[.35,.18,.02],[.63,.18,.10],
                   [.80,.14,.2],[1.02,0,.3]])
EMPTY = World((-5.,5.,-5.,5.), ())


def test_against_noetic_fit_evaluate_and_cost():
    dt = .4
    derivatives = np.array([[.1,0,0],[.05,-.1,0],[0,.1,0],[0,0,-.1]])
    q = parameterize(POINTS, dt, derivatives)
    expected = [[-.01662076821562,.01022354407286,-.00128399402698],
                [.02663842315685,.00293048254581,-.00147858805565],
                [.07005070741641,.01167143114675,-.00168281961199],
                [.38379796481234,.21156965626228,.01662898335956],
                [.58165955419095,.21441919441174,.06635829706337],
                [.93131611736204,.08009070026534,.26475306797246],
                [.95916465975132,.03550021722110,.27617706181507],
                [.98665929098426,-.00888293542399,.27144645252943]]
    np.testing.assert_allclose(q, expected, atol=1e-12)
    spline = BSpline((np.arange(len(q)+4)-3)*dt, q, 3)
    np.testing.assert_allclose(spline(.7), [.29791693675676834,.14823791958868299,
                                            .014308295179952477], atol=1e-12)
    j, _ = cost_gradient(POINTS, dt, EMPTY, .45, .60, False)
    assert abs(j - (10*.12200000000000005 + 1e-5*.19863559570312511)) < 1e-12


def test_ground_nonholonomic_with_distance_gradient():
    world = World(EMPTY.bounds, (Box(.6,.83,.31,.6,0.,.4),))
    q = np.vstack((POINTS, [[1.2,.10,.3],[1.5,.2,.3]]))
    _, gradient = cost_gradient(q, .4, world, .45, .60, True)
    numerical = np.zeros_like(q)
    eps = 1e-6
    for index in np.ndindex(q.shape):
        plus, minus = q.copy(), q.copy()
        plus[index] += eps
        minus[index] -= eps
        j1 = cost_gradient(plus, .4, world,.45,.60,True)[0]
        j2 = cost_gradient(minus, .4, world,.45,.60,True)[0]
        numerical[index] = (j1-j2)/(2*eps)
    np.testing.assert_allclose(gradient,numerical,atol=1e-6)


def test_original_local_time_extensions():
    base = (np.arange(len(POINTS)+4)-3.)*.2
    np.testing.assert_allclose(reallocate_knots(POINTS, .2, 100., 100.),base)
    extended = reallocate_knots(POINTS, .2, .4, .6)
    assert np.all(np.diff(extended)>0)
    assert extended[-4]-extended[3] > base[-4]-base[3]


def test_optimizer_is_active_and_keeps_pose_at_transition():
    cfg = Config()
    times = np.linspace(0.,4.,49)
    u = times/times[-1]
    x = 1.2*(3*u*u-2*u**3)
    samples = [Sample(xi,0.,0.,0.,-pi/2,'GROUND',t) for xi,t in zip(x,times)]
    samples += [Sample(1.2,0.,.3,0.,-pi/2,'TAKEOFF',5.),
                Sample(1.2,0.,.3,0.,0.,'MORPH_AIR',7.)]
    stats = {}
    out = optimize_trajectory(samples, EMPTY, cfg, stats)
    assert stats['spline_accepted'] == 1 and stats['spline_evaluations'] > 1
    assert stats['spline_applied_cost'] <= stats['spline_initial_cost']
    assert all(a.t < b.t for a,b in zip(out,out[1:]))
    assert out[0] == samples[0]
    assert [(s.x,s.y,s.z,s.alpha,s.mode) for s in out[-2:]] == [
        (s.x,s.y,s.z,s.alpha,s.mode) for s in samples[-2:]]
    assert abs(out[-1].t-out[-2].t-2.0) < 1e-10
