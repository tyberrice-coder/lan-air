from types import SimpleNamespace

import numpy as np

from tabv_rviz.depth_geometry import camera_rays, render_depth


OPTICAL_TO_WORLD = np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])


def box(x):
    return SimpleNamespace(xmin=x, xmax=x + 0.1, ymin=-0.2, ymax=0.2, zmin=0., zmax=2.)


def test_front_surface_occludes_distant_box():
    rays = camera_rays(3, 3, 1., 1.)
    depth = render_depth(rays, np.array([0., 0., 0.5]), OPTICAL_TO_WORLD,
                         [box(3.), box(1.2)], 0.10, 6.0)
    assert np.isclose(depth[1, 1], 1.2)
    assert np.isclose(depth[2, 1], 0.5)  # A downward pixel sees the floor.
    assert np.isnan(depth[0, 0])


def test_camera_turns_away_and_near_clip_preserves_occlusion():
    rays = camera_rays(3, 3, 1., 1.)
    origin = np.array([0., 0., 0.5])
    reverse = np.diag([-1., -1., 1.]) @ OPTICAL_TO_WORLD
    assert np.isnan(render_depth(rays, origin, reverse, [box(1.)], .1, 6.)[1, 1])
    assert np.isnan(render_depth(rays, origin, OPTICAL_TO_WORLD,
                                 [box(.05), box(2.)], .1, 6.)[1, 1])
