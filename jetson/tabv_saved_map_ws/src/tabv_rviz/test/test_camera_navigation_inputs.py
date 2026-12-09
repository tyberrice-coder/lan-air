"""The navigation process can start with an unavailable scene file and no camera frames."""
from unittest.mock import patch

import pytest
import rclpy

from tabv_rviz.camera_demo import CameraDemo
from tabv_rviz.predictive_demo import PredictiveDemo

@pytest.mark.parametrize("node_type", [CameraDemo, PredictiveDemo])
def test_camera_navigation_waits_for_depth_without_loading_the_simulator_world(node_type):
    rclpy.init(args=['--ros-args', '-p', 'map_file:=/no-such-recording.npz',
                     '-p', 'autostart:=true'])
    node = None
    try:
        with patch('tabv_rviz.demo_node.load_world', side_effect=AssertionError('truth accessed')):
            node = node_type()
            for _ in range(3):
                node.tick()
            assert node.active_goal and node.future is None and not node.motion.running
            assert (node.motion.x, node.motion.y) == (-8., 0.)
            assert node.frames == node.segments == 0
            assert node.observed.counts()['occupied'] == 0
            assert not hasattr(node, 'cloud_pub')
    finally:
        if node is not None:
            node.pool.shutdown(wait=True, cancel_futures=True)
            node.destroy_node()
        rclpy.shutdown()
