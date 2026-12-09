from math import radians, tan

import numpy as np
from scipy.spatial.transform import Rotation

from tabv_rviz.camera_map import CameraMap
from tabv_rviz.depth_geometry import camera_pose, camera_rays, mount_quaternion, render_depth
from tabv_rviz.model import FOLDED, GROUND_BASE_Z, body_pose_clear, load_world


K = np.eye(3)


def test_first_surface_and_blind_range_preserve_unknown():
    obs = CameraMap((0., 3., -1., 1.))
    origin, rotation = camera_pose((.05,.05,.25), 0., (0.,0.,0.))
    def observe(depth):
        return obs.update(np.array([[depth]]), K, origin, rotation, near=.20, far=2.)
    for invalid in (np.nan, -np.inf, 0., .10, 2.1):
        assert not observe(invalid)
    assert observe(1.15)
    assert obs.grid[0,10,2] == -1
    assert obs.grid[8,10,2] == 0 and obs.grid[12,10,2] == 1
    assert obs.grid[13,10,2] == -1
    assert obs.grid[5,9,2] == -1
    assert not observe(1.15)
    assert obs.box_occupied(1.25,1.275,.01,.05,.21,.24)
    assert not obs.box_occupied(.42,.47,.01,.05,.21,.24)
    assert obs.box_occupied(2.1,2.2,.01,.05,.21,.24)


def test_no_return_is_free_only_to_far_and_floor_is_not_an_obstacle():
    obs = CameraMap((0., 3., -1., 1.))
    origin = np.array([.05,.05,.25])
    _, forward = camera_pose(origin,0.,(0.,0.,0.))
    obs.update(np.array([[np.inf]]), K, origin, forward, far=1.)
    assert obs.grid[8,10,2] == 0 and obs.grid[12,10,2] == -1
    assert obs.grid[5,12,2] == -1 and not obs.occupied.any()
    down = Rotation.from_euler('y', 90, degrees=True).as_matrix() @ forward
    obs.update(np.array([[.25]]), K, origin, down)
    assert not obs.occupied.any()
    assert obs.grid[0,10,0] == 0
    assert obs.counts()['unknown'] + obs.counts()['free'] == obs.grid.size


def test_model_pose_only_seeds_its_component_cells_and_snapshot_isolated():
    obs = CameraMap((-1.,1.,-1.,1.))
    obs.seed_body(0.,0.,GROUND_BASE_Z,0.,FOLDED)
    snap = obs.snapshot()
    assert body_pose_clear(snap.world(),0.,0.,GROUND_BASE_Z,0.,FOLDED)
    assert not body_pose_clear(snap.world(),.5,0.,GROUND_BASE_Z,0.,FOLDED)
    assert not body_pose_clear(snap.world(),0.,0.,.5,0.,FOLDED)
    assert not snap.ground_mask()[15,10] and not snap.grid.flags.writeable
    obs.seed_body(.5,0.,GROUND_BASE_Z,0.,FOLDED)
    assert obs.version > snap.version
    assert not body_pose_clear(snap.world(),.5,0.,GROUND_BASE_Z,0.,FOLDED)


def test_static_tf_matches_the_forward_camera_and_ideal_miss_encoding():
    origin = (.4,-.2,.5)
    for pitch in (0.,12.,-8.):
        _, matrix = camera_pose(origin,.42,pitch_down_deg=pitch)
        static = Rotation.from_quat(mount_quaternion(pitch)).as_matrix()
        np.testing.assert_allclose(matrix, Rotation.from_euler('z',.42).as_matrix() @ static, atol=1e-12)
        assert abs(matrix[2,2] + np.sin(radians(pitch))) < 1e-12
    rays = camera_rays(3,3,1.,1.)
    _, matrix = camera_pose(origin,0.,(0.,0.,0.))
    depth = render_depth(rays, origin, matrix, (), .1, 6., distinguish_misses=True)
    assert np.isposinf(depth[0,1]) and np.isfinite(depth[2,1])


def test_camera_only_first_frame_can_certify_forward_motion_without_certifying_rear():
    # The simulator alone reads the forest in order to render this single frame.
    world, (x,y,yaw), _ = load_world('tabv')
    obs = CameraMap(world.bounds)
    obs.seed_body(x,y,GROUND_BASE_Z,yaw,FOLDED)
    origin, matrix = camera_pose((x,y,GROUND_BASE_Z),yaw,pitch_down_deg=12.)
    f = 80/(2*tan(radians(75/2)))
    depth = world.voxels.render_depth(camera_rays(80,48,f,f), origin, matrix,
                                      .10, 6., distinguish_misses=True)
    obs.update(depth, [f,0,39.5,0,f,23.5,0,0,1], origin, matrix)
    assert all(body_pose_clear(obs.world(),x+dx,y,GROUND_BASE_Z,yaw,FOLDED)
               for dx in np.arange(0.,1.01,.02))
    assert not body_pose_clear(obs.world(),x-.5,y,GROUND_BASE_Z,yaw,FOLDED)
    assert obs.occupied_xyz().shape == (np.count_nonzero(obs.occupied), 3)
