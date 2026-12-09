import hashlib
from math import pi

import numpy as np

from tabv_rviz.depth_geometry import camera_rays
from tabv_rviz.model import Config, Sample, collision_free, load_world

def test_captured_map_used_by_collision_checker_and_depth_camera():
    world, start, goal = load_world('tabv')
    forest = world.voxels
    assert forest.xyz.shape == (103260, 3)
    assert hashlib.sha256(forest.raw).hexdigest() == '70c5a3eb936b580940d8e652f6e32c03f237166e57076f6a4737f8e259f74dfc'
    assert all(collision_free(world, Sample(x, y, 0., 0., -pi/2, 'GROUND', 0.), Config())
               for x, y, _ in (start,goal))
    assert not collision_free(world, Sample(0., 0., 0., 0., -pi/2, 'GROUND', 0.), Config())
    assert collision_free(world, Sample(0., 0., 1.45, 0., 0., 'AIR', 0.), Config())
    # Choose a cross section with clear space to the west, then cast one ray into the wall.
    y = next(y for y in np.arange(-8.,8.,.1) if
             not forest.box_occupied(-.9,-.101,y,y,.51,.51))
    ray = camera_rays(1,1,1.,1.)
    rotation = np.array([[0.,0.,1.],[-1.,0.,0.],[0.,-1.,0.]])
    d = forest.render_depth(ray, np.array([-.9,y,.51]), rotation,.1,6.)[0,0]
    assert np.isclose(d,.8)
    assert forest.distance_gradient(0.,y,.51)[0] < 0.
    assert forest.distance_gradient(-.75,y,.51)[0] > 0.
