from math import hypot

import pytest

from tabv_rviz.execution import Motion, wrap
from tabv_rviz.model import Config, Sample, collision_free, load_world
from tabv_rviz.planner import plan
from tabv_rviz.tabv_search import AirPiece


def test_reversing_an_air_primitive_preserves_pose_yaw_and_limits():
    p = AirPiece((.8,-.4,.3), (.1,.25,.3), (-.15,.1,.05), (.05,0.,-.03),
                 .6, 2.9, .55, 'shot', 20)
    reverse = p.reversed_in_time()
    for u in (0., .2, .63, 1.):
        xyz, v = p.state((1-u)*p.duration)
        backward_xyz, backward_v = reverse.state(u*p.duration)
        assert backward_xyz == pytest.approx(xyz)
        assert backward_v == pytest.approx([-i for i in v])
        assert reverse.evaluate(u).yaw == pytest.approx(p.evaluate(1-u).yaw)
    assert reverse.effort() == pytest.approx(p.effort())


@pytest.mark.parametrize(('start','goal'), [
    ((8.,4.,0.), (-2.03164,-2.73824,0.)),
    ((2.61557,-3.79838,-2.48544), (-2.09718,-4.15209,-2.99898)),
])
def test_clicked_reverse_crossings_reach_requested_pose_with_one_flight(start, goal):
    world, _, _ = load_world('tabv')
    cfg, stats = Config(), {}
    path = plan(world, start, goal, cfg, stats)
    assert len(stats['flight_segments']) == 1
    assert stats['ground_distance_m'] > 1.
    motion = Motion(start, cfg)
    motion.follow(path)
    for tick in range(int((path[-1].t+8.) / .04)):
        if not motion.running:
            break
        motion.advance(.04)
        pose = Sample(motion.x,motion.y,motion.z,motion.yaw,motion.alpha,motion.mode,tick*.04)
        assert collision_free(world, pose, cfg)
    assert not motion.running and motion.mode == 'GROUND'
    assert hypot(motion.x-goal[0], motion.y-goal[1]) < .006
    assert abs(wrap(motion.yaw-goal[2])) < .01
