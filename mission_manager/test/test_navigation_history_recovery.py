"""Failed navigation tries saved map poses in reverse chronological order."""
from collections import deque
import math
import threading
from types import SimpleNamespace

from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
import pytest
from tf2_ros import TransformException

from mission_manager.errors import MissionCanceled, StepFailed
from mission_manager.node import MissionManager


def manager_for_history():
    manager = MissionManager.__new__(MissionManager)
    manager._arena = SimpleNamespace(
        frame_id='map', service_areas={}, has_target=lambda _: True,
        pose_for=lambda _: SimpleNamespace(x_m=2.0, y_m=3.0, yaw_rad=0.4))
    manager._current_location = 'start'
    manager._lock = threading.RLock()
    manager._map_history_odometry = None
    manager._map_pose_history = deque([(0.7, 1.0, 0.0), (0.8, 1.0, 0.0),
                                       (0.9, 1.0, 0.0), (1.0, 1.0, 0.0)])
    manager._base_odometry_snapshot = lambda: (0.0, 0.0, 0.0)
    manager._base_command_frame = 'base_footprint'
    manager._check_canceled = lambda: None
    manager._prepare_for_navigation = lambda: None
    manager._navigation_timeout = lambda: 120.0
    manager._navigate_client = object()
    manager._wait_for_localization = lambda _: None
    manager._wait_for_navigation_pose_recovery = lambda: None
    manager.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time))
    manager.get_logger = lambda: SimpleNamespace(warning=lambda _: None)
    velocities, poses, arrivals = [], [], []
    manager._publish_departure_velocity = lambda *v: velocities.append(v)
    manager._initial_pose_publisher = SimpleNamespace(publish=poses.append)
    manager._arrive_at_target = arrivals.append
    transform = TransformStamped()
    transform.transform.translation.x = transform.transform.translation.y = 1.0
    transform.transform.rotation.w = 1.0
    manager._tf_buffer = SimpleNamespace(lookup_transform=lambda *_, **__: transform)
    return manager, velocities, poses, arrivals


@pytest.mark.parametrize('success_attempt', [2, 3, 4, 5, None])
def test_navigation_tests_newest_pose_then_each_previous_until_success(success_attempt):
    manager, velocities, poses, arrivals = manager_for_history()
    calls = []
    recovery_faces = []
    manager._operation_recovery_publisher = SimpleNamespace(
        publish=lambda message: recovery_faces.append(message.data))

    def navigate(_client, goal, *_args):
        calls.append(goal)
        assert recovery_faces == ['navigation', ''] * (len(calls) - 1)
        # New map samples must not replenish the frozen recovery sequence.
        if len(calls) > 1:
            manager._map_pose_history.append((5.0, 0.0, 0.0))
        if len(calls) != success_attempt:
            raise StepFailed('failed')

    publish_pose = manager._initial_pose_publisher.publish
    def publish(message):
        assert recovery_faces[-1] == 'navigation'
        publish_pose(message)
    manager._initial_pose_publisher.publish = publish
    manager._call_action = navigate
    if success_attempt is None:
        with pytest.raises(StepFailed, match='failed'):
            manager._navigate('finish')
    else:
        manager._navigate('finish')
    expected = 4 if success_attempt is None else success_attempt - 1
    assert [p.pose.pose.position.x for p in poses] == pytest.approx([1.0, 0.9, 0.8, 0.7][:expected])
    assert len(calls) == expected + 1
    assert all(g is calls[0] for g in calls)
    assert arrivals == ([] if success_attempt is None else ['finish'])
    assert recovery_faces == ['navigation', ''] * expected
    assert all(v == (0.0, 0.0, 0.0) for v in velocities)


def test_saved_map_history_ignores_new_2d_pose_and_missing_tf():
    manager, _, _, _ = manager_for_history()
    saved = list(manager._map_pose_history)
    def unavailable(*_, **__):
        raise TransformException('TF unavailable after 2D Pose')
    manager._tf_buffer.lookup_transform = unavailable
    assert list(manager._navigation_recovery_poses()) == saved[::-1]


def test_empty_history_tries_last_known_arena_pose():
    manager, _, _, _ = manager_for_history()
    manager._map_pose_history.clear()
    assert list(manager._navigation_recovery_poses()) == [(2.0, 3.0, 0.4)]


def test_capture_keeps_old_map_coordinates_after_tf_changes():
    manager, _, _, _ = manager_for_history()
    manager._map_pose_history.clear()
    manager._record_navigation_pose()
    transform = TransformStamped()
    transform.transform.translation.x = 20.0
    transform.transform.rotation.w = 1.0
    manager._tf_buffer.lookup_transform = lambda *_, **__: transform
    manager._base_odometry_snapshot = lambda: (0.1, 0.0, 0.0)
    manager._record_navigation_pose()
    assert list(manager._navigation_recovery_poses()) == [(20.0, 0.0, 0.0), (1.0, 1.0, 0.0)]


def test_stationary_odom_noise_and_2d_pose_do_not_fill_history():
    manager, _, _, _ = manager_for_history()
    manager._map_pose_history.clear()
    manager._record_navigation_pose()
    transform = TransformStamped()
    transform.transform.translation.x = 20.0
    transform.transform.rotation.w = 1.0
    manager._tf_buffer.lookup_transform = lambda *_, **__: transform
    manager._base_odometry_snapshot = lambda: (0.001, 0.0, 0.001)
    manager._record_navigation_pose()
    assert list(manager._map_pose_history) == [(1.0, 1.0, 0.0)]


def test_missing_tf_during_capture_preserves_saved_poses():
    manager, _, _, _ = manager_for_history()
    saved = list(manager._map_pose_history)
    def unavailable(*_, **__):
        raise TransformException('missing')
    manager._tf_buffer.lookup_transform = unavailable
    manager._record_navigation_pose()
    assert list(manager._map_pose_history) == saved


def test_cancellation_stops_history_retries():
    manager, _, poses, arrivals = manager_for_history()
    attempts = [0]
    recovery_faces = []
    manager._operation_recovery_publisher = SimpleNamespace(
        publish=lambda message: recovery_faces.append(message.data))

    def navigate(*_):
        attempts[0] += 1
        if attempts[0] == 2:
            raise MissionCanceled('canceled')
        raise StepFailed('failed')

    manager._call_action = navigate
    with pytest.raises(MissionCanceled):
        manager._navigate('finish')
    assert len(poses) == 1
    assert arrivals == []
    assert recovery_faces == ['navigation', '']
