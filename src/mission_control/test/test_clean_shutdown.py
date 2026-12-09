"""Regression tests for ROS2 Humble SIGINT cleanup."""

from pathlib import Path

import pytest
from rclpy.executors import ExternalShutdownException

from mission_control import common


ROOT = Path(__file__).parents[1]


class FakeNode:
    def __init__(self):
        self.destroy_count = 0

    def destroy_node(self):
        self.destroy_count += 1


@pytest.mark.parametrize('shutdown_exception', (
    KeyboardInterrupt(), ExternalShutdownException()))
def test_sigint_and_external_shutdown_are_clean(monkeypatch,
                                                 shutdown_exception):
    node = FakeNode()
    calls = []
    monkeypatch.setattr(common.rclpy, 'init',
                        lambda args=None: calls.append(('init', args)))

    def interrupted_spin(_node):
        raise shutdown_exception

    monkeypatch.setattr(common.rclpy, 'spin', interrupted_spin)
    monkeypatch.setattr(common.rclpy, 'try_shutdown',
                        lambda: calls.append(('try_shutdown', None)))
    common.run_ros_node(lambda: node, args=['--safe-test'])
    assert node.destroy_count == 1
    assert calls == [
        ('init', ['--safe-test']), ('try_shutdown', None)]


def test_already_shutdown_cleanup_remains_nonthrowing(monkeypatch):
    node = FakeNode()
    shutdown_calls = []
    monkeypatch.setattr(common.rclpy, 'init', lambda args=None: None)
    monkeypatch.setattr(common.rclpy, 'spin',
                        lambda _node: (_ for _ in ()).throw(
                            KeyboardInterrupt()))
    monkeypatch.setattr(common.rclpy, 'try_shutdown',
                        lambda: shutdown_calls.append('safe'))
    common.run_ros_node(lambda: node)
    common.run_ros_node(lambda: node)
    assert shutdown_calls == ['safe', 'safe']
    assert node.destroy_count == 2


def test_three_affected_nodes_use_safe_lifecycle_helper():
    files = (
        'parkur3_readiness_node.py',
        'parkur3_motion_adapter_node.py',
        'parkur3_fcu_feedback_node.py')
    for filename in files:
        source = (ROOT / 'mission_control' / filename).read_text(
            encoding='utf-8')
        assert 'run_ros_node(' in source
        assert 'rclpy.shutdown()' not in source


def test_all_production_python_nodes_have_guarded_shutdown():
    paths = (
        ROOT / 'mission_control/mission_manager_node.py',
        ROOT / 'mission_control/servo8_color_receiver_node.py',
        ROOT / 'mission_control/parkur3_guidance_node.py',
        ROOT / 'mission_control/parkur3_motion_adapter_node.py',
        ROOT / 'mission_control/parkur3_fcu_feedback_node.py',
        ROOT / 'mission_control/parkur3_readiness_node.py',
        ROOT.parent / 'yolo_jetson/yolo_jetson/zed_yolo_node.py',
        ROOT.parent / 'zed_obstacle_map/zed_obstacle_map/pointcloud_filter_node.py',
        ROOT.parent / 'zed_obstacle_map/zed_obstacle_map/obstacle_bridge_node.py',
        ROOT / 'mission_control/video_recorder_node.py',
        ROOT.parent / 'zed_obstacle_map/zed_obstacle_map/obstacle_map_node.py')
    for path in paths:
        source = path.read_text(encoding='utf-8')
        safe = ('run_ros_node(' in source or
                'if rclpy.ok()' in source or
                'rclpy.try_shutdown()' in source)
        assert safe, str(path)
