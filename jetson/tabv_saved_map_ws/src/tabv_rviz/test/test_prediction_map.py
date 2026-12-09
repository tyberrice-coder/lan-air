from unittest.mock import Mock, patch

import rclpy
from tabv_rviz.camera_map import CameraMap
from tabv_rviz.sim_depth import SimDepth


def test_forecast_unknown_is_open_but_an_obstacle_never_disappears_from_a_snapshot():
    observed = CameraMap((-2., 2., -2., 2.))
    box = (.01,.05,.01,.05,.01,.05)
    assert observed.box_occupied(*box)
    world = observed.prediction_world()
    assert not world.voxels.box_occupied(*box)
    observed.grid[20,20,0] = 1
    assert not world.voxels.box_occupied(*box)
    assert observed.prediction_world().voxels.box_occupied(*box)


def test_sensor_latches_both_frames_for_late_joining_forest_viewers():
    broadcast = Mock()
    rclpy.init(args=['--ros-args','-p','publish_scene:=true'])
    node = None
    try:
        with patch('tabv_rviz.sim_depth.StaticTransformBroadcaster', return_value=broadcast):
            node = SimDepth()
        broadcast.sendTransform.assert_called_once()
        frames = broadcast.sendTransform.call_args.args[0]
        assert {tf.child_frame_id for tf in frames} == {'world', 'sim_camera_optical'}
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
