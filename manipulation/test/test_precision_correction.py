"""Validate push direction, geometry, perception modes and action failures."""

import math
import threading
from types import SimpleNamespace

from geometry_msgs.msg import Pose
from interfaces.action import CorrectPrecisionPlacement
from interfaces.msg import AprilTagStampedDetection, ManipulationResult
from manipulation.errors import ConfigurationError
from manipulation.node import ManipulationServer
from manipulation.precision_correction import CorrectionConfig, plan_correction
import pytest
from so_arm_101_moveit_config.movimento import OperacaoCancelada


def tilted_pose(roll=0.0, pitch=0.0, yaw=0.0):
    r, p, y = (math.radians(angle)/2 for angle in (roll, pitch, yaw))
    cr, cp, cy = math.cos(r), math.cos(p), math.cos(y)
    sr, sp, sy = math.sin(r), math.sin(p), math.sin(y)
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = .12, -.2, .10
    pose.orientation.x = sr*cp*cy - cr*sp*sy
    pose.orientation.y = cr*sp*cy + sr*cp*sy
    pose.orientation.z = cr*cp*sy - sr*sp*cy
    pose.orientation.w = cr*cp*cy + sr*sp*sy
    return pose


@pytest.mark.parametrize('yaw', [-180, -90, 0, 37, 180])
def test_level_cube_ignores_yaw(yaw):
    plan = plan_correction(tilted_pose(yaw=yaw), CorrectionConfig())
    assert plan.tilt_deg == pytest.approx(0)
    assert not plan.poses


@pytest.mark.parametrize('angles,direction', [
    ((0, 10, 0), (1, 0, 0)), ((0, -10, 0), (-1, 0, 0)),
    ((10, 0, 0), (0, -1, 0)), ((-10, 0, 0), (0, 1, 0)),
    ((0, 10, 90), (0, 1, 0)), ((10, 0, 90), (1, 0, 0)),
])
def test_push_goes_from_high_side_toward_low_side(angles, direction):
    config = CorrectionConfig()
    plan = plan_correction(tilted_pose(*angles), config)
    assert plan.tilt_deg == pytest.approx(10)
    assert plan.direction == pytest.approx(direction)
    approach, push, retreat = plan.poses
    assert retreat == approach
    travel = config.approach_clearance_m + config.push_distance_m
    assert (push[0]-approach[0], push[1]-approach[1]) == pytest.approx(
        (direction[0]*travel, direction[1]*travel))
    assert approach[2:] == push[2:]


def test_combined_roll_pitch_and_yaw_have_expected_plane_slope():
    r, p, y = map(math.radians, (8, -6, 35))
    nx = math.cos(y)*math.sin(p)*math.cos(r) + math.sin(y)*math.sin(r)
    ny = math.sin(y)*math.sin(p)*math.cos(r) - math.cos(y)*math.sin(r)
    nz = math.cos(p)*math.cos(r)
    config = CorrectionConfig(pusher_radius_m=0.0)
    pose = tilted_pose(8, -6, 35)
    plan = plan_correction(pose, config)
    assert plan.tilt_deg == pytest.approx(math.degrees(math.acos(nz)))
    assert plan.direction[:2] == pytest.approx((nx/math.hypot(nx, ny), ny/math.hypot(nx, ny)))
    # Before the push the TCP is on the high side of the top-face plane.
    approach, push, *_ = plan.poses
    assert nx*(push[0]-approach[0]) + ny*(push[1]-approach[1]) > 0
    # Reconstruct first contact; it must lie on a face of the rotated cube,
    # including for a diagonal approach (not outside a bounding circle).
    dx, dy, _ = plan.direction
    cx = pose.position.x - .021*nx
    cy = pose.position.y - .021*ny
    contact = (approach[0] + dx*config.approach_clearance_m - cx,
               approach[1] + dy*config.approach_clearance_m - cy, 0)
    axes = (
        (math.cos(y)*math.cos(p), math.sin(y)*math.cos(p), -math.sin(p)),
        (math.cos(y)*math.sin(p)*math.sin(r)-math.sin(y)*math.cos(r),
         math.sin(y)*math.sin(p)*math.sin(r)+math.cos(y)*math.cos(r),
         math.cos(p)*math.sin(r)),
        (nx, ny, nz),
    )
    local = [sum(a*b for a, b in zip(axis, contact)) for axis in axes]
    assert max(map(abs, local)) == pytest.approx(.021)


def test_threshold_and_scaled_quaternion():
    pose = tilted_pose(pitch=4)
    assert not plan_correction(pose, CorrectionConfig(tilt_threshold_deg=5)).poses
    plan = plan_correction(pose, CorrectionConfig(tilt_threshold_deg=3))
    for name in ('x', 'y', 'z', 'w'):
        setattr(pose.orientation, name, getattr(pose.orientation, name)*2)
    scaled = plan_correction(pose, CorrectionConfig())
    assert scaled.direction == pytest.approx(plan.direction)
    assert scaled.tilt_deg == pytest.approx(plan.tilt_deg)


@pytest.mark.parametrize('angles', [(0, 0, 0), (10, 0, 0), (0, -10, 90), (8, -6, 35)])
def test_opposite_tag_normal_preserves_tilt_push_direction_and_poses(angles):
    pose = tilted_pose(*angles)
    expected = plan_correction(pose, CorrectionConfig())
    q = pose.orientation
    # Post-multiply by a local 180-degree X rotation. The physical top plane
    # and tag X stay the same; tag Y and Z reverse.
    q.x, q.y, q.z, q.w = q.w, q.z, -q.y, -q.x
    actual = plan_correction(pose, CorrectionConfig())
    assert actual.tilt_deg == pytest.approx(expected.tilt_deg)
    assert actual.direction == pytest.approx(expected.direction)
    assert len(actual.poses) == len(expected.poses)
    for actual_pose, expected_pose in zip(actual.poses, expected.poses):
        assert actual_pose == pytest.approx(expected_pose)


@pytest.mark.parametrize('values', [
    {'tilt_threshold_deg': -1}, {'tilt_threshold_deg': 90},
    {'cube_size_m': 0}, {'approach_clearance_m': -1},
    {'push_distance_m': 0}, {'pusher_radius_m': -1},
    {'velocity_scale': 0}, {'acceleration_scale': 1.1},
    {'tcp_z_offset_m': float('nan')},
])
def test_invalid_configuration(values):
    with pytest.raises(ConfigurationError):
        CorrectionConfig(**values)


def server_goal(roll=0, pitch=10, yaw=0, cached=True):
    server = ManipulationServer.__new__(ManipulationServer)
    events = []
    server._cancel_event = threading.Event()
    server._lock = threading.RLock()
    server._set_active = lambda *_: None
    server._ensure_moveit = lambda: None
    server._feedback = lambda *_: None
    server.get_logger = lambda: SimpleNamespace(error=lambda *_: None, warning=lambda *_: None)
    parameters = {f'precision_correction.{k}': v for k, v in vars(CorrectionConfig()).items()}
    parameters['vision_analysis_duration_s'] = 2.0
    server.get_parameter = lambda name: SimpleNamespace(value=parameters[name])
    server._observation_state = lambda *_: 'detect_apriltags'
    server._arm_state = lambda name, *_: events.append(('arm', name))
    server._gripper = lambda name, *_: events.append(('gripper', name))
    goal = CorrectPrecisionPlacement.Goal()
    goal.tag_id = 7
    goal.use_observed_detection = cached
    detection = AprilTagStampedDetection()
    detection.id = 7
    detection.header.frame_id = 'arm_base_link'
    detection.pose = tilted_pose(roll, pitch, yaw)
    goal.observed_detection = detection

    def analyze(*_args, **kwargs):
        events.append(('analyze', kwargs))
        return [detection], []

    server._motion = SimpleNamespace(
        iniciar_monitoramento_dos_estados=lambda: None,
        aguardar_primeiro_estado=lambda: True,
        parar_monitoramento_dos_estados=lambda: None,
        analisar_cena=analyze,
        executar_objetivo=lambda *args: events.append(('motion', args)),
    )
    handle = SimpleNamespace(request=goal,
                             succeed=lambda: events.append(('succeed',)),
                             abort=lambda: events.append(('abort',)),
                             canceled=lambda: events.append(('canceled',)))
    return server, handle, events, parameters


@pytest.mark.parametrize('cached', [True, False])
def test_action_uses_detection_or_captures_once_then_pushes_and_returns_to_detect(cached):
    server, handle, events, _ = server_goal(cached=cached)
    result = server._execute_correct_precision_placement(handle)
    assert result.outcome.code == ManipulationResult.SUCCESS
    assert result.outcome.final_object_location == ManipulationResult.LOCATION_DESTINATION
    assert result.push_executed
    assert result.used_observed_detection is cached
    assert result.scene_observation.completed is (not cached)
    assert result.tilt_deg == pytest.approx(10)
    assert result.push_direction.x == pytest.approx(1)
    assert sum(e[0] == 'arm' for e in events) == 1 + int(not cached)
    assert sum(e[0] == 'analyze' for e in events) == int(not cached)
    if not cached:
        capture = next(e[1] for e in events if e[0] == 'analyze')
        assert capture['analisar_apriltags']
        assert not capture['analisar_containers_hsv']
        assert not capture['analisar_mesa_branca']
    moves = [e[1] for e in events if e[0] == 'motion']
    assert len(moves) == 3
    assert all(move[2:] == (.1, .1) for move in moves)
    assert ('gripper', 'closed') in events
    assert [event[0] for event in events[-5:]] == ['motion', 'motion', 'motion', 'arm', 'succeed']
    targets = [move[1][0].position_constraints[0].constraint_region.primitive_poses[0]
               for move in moves]
    assert targets[2] == targets[0]
    assert events[-2] == ('arm', 'detect_apriltags')
    assert events[-1] == ('succeed',)


def test_level_cube_does_not_close_gripper_or_move():
    server, handle, events, params = server_goal(pitch=2)
    params['precision_correction.tilt_threshold_deg'] = 3.0
    result = server._execute_correct_precision_placement(handle)
    assert result.outcome.code == ManipulationResult.SUCCESS
    assert not result.push_executed
    assert events == [('succeed',)]


@pytest.mark.parametrize('invalid', ['id', 'frame', 'nan', 'quaternion', 'vertical', 'config'])
def test_invalid_input_aborts_before_moving(invalid):
    server, handle, events, params = server_goal()
    detection = handle.request.observed_detection
    if invalid == 'id': detection.id = 99
    if invalid == 'frame': detection.header.frame_id = 'camera_link'
    if invalid == 'nan': detection.pose.position.x = float('nan')
    if invalid == 'quaternion':
        detection.pose.orientation.x = detection.pose.orientation.y = 0.0
        detection.pose.orientation.z = detection.pose.orientation.w = 0.0
    if invalid == 'vertical': detection.pose = tilted_pose(roll=90)
    if invalid == 'config': params['precision_correction.tilt_threshold_deg'] = -1
    result = server._execute_correct_precision_placement(handle)
    assert result.outcome.code == ManipulationResult.CONFIGURATION_ERROR
    assert not result.push_executed
    assert events == [('abort',)]


def test_missing_tag_does_not_close_gripper_or_push():
    server, handle, events, _ = server_goal(cached=False)
    server._motion.analisar_cena = lambda *_a, **_kw: ([], [])
    result = server._execute_correct_precision_placement(handle)
    assert result.outcome.code == ManipulationResult.OBJECT_NOT_FOUND
    assert not result.push_executed
    assert not any(e[0] in ('gripper', 'motion') for e in events)


@pytest.mark.parametrize('failed_step', [0, 1, 2, 3])
@pytest.mark.parametrize('cancel', [False, True])
def test_failed_or_canceled_motion_stops_sequence_and_preserves_push_status(failed_step, cancel):
    server, handle, events, _ = server_goal()
    count = 0

    def move(*_):
        nonlocal count
        index = count
        count += 1
        if index == failed_step:
            raise OperacaoCancelada('Cancelado') if cancel else RuntimeError('Falha de movimento')

    server._motion.executar_objetivo = move
    # Fourth movement returns to the named observation state after retreating.
    server._arm_state = lambda *_: move()
    result = server._execute_correct_precision_placement(handle)
    expected = ManipulationResult.CANCELED if cancel else ManipulationResult.MOTION_FAILED
    assert result.outcome.code == expected
    assert result.push_executed is (failed_step > 1)
    assert count == failed_step + 1
    assert events[-1][0] == ('canceled' if cancel else 'abort')
