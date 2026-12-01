import math
import threading
from dataclasses import replace
from types import SimpleNamespace

from geometry_msgs.msg import PoseStamped, TransformStamped
from tf2_ros import TransformException
from interfaces.action import PlaceInContainer, PlaceOnPrecisionTable, PlaceOnShelf, PlaceOnTable, StackObject
from interfaces.msg import (
    AprilTagStampedDetection, ContainerStampedDetection,
    ManipulationFeedback, ManipulationResult, SceneObservation, TableSurfaceGrid,
)

from manipulation.errors import (
    ConfigurationError,
    FeatureUnavailable,
    NoFreeSpace,
    ObjectNotFound,
    PerceptionUnavailable,
    PickRecoveryRequired,
)
from manipulation.node import ManipulationServer
from manipulation.profiles import PlacementProfile
import pytest
from so_arm_101_moveit_config.configuracao import (
    TOLERANCIA_DE_ANGULO,
    TOLERANCIA_DE_INCLINACAO,
    TOLERANCIA_DE_INCLINACAO_DA_PRE_PEGADA,
)


def _pose():
    pose = PoseStamped()
    pose.header.frame_id = 'arm_base_link'
    pose.pose.position.z = 0.10
    pose.pose.orientation.w = 1.0
    return pose


def _cartesian_profile():
    return PlacementProfile(
        name='explicit_pose',
        strategy='cartesian',
        enabled=True,
        named_state='',
        approach_height_m=0.08,
        retreat_height_m=0.10,
        reference_offset_xyz=(0.0, 0.0, 0.0),
        yaw_offset_deg=0.0,
        calibrated_reference=False,
    )


def _search_profile(**overrides):
    values = {
        'name': 'table',
        'strategy': 'perception',
        'enabled': True,
        'named_state': '',
        'approach_height_m': 0.08,
        'retreat_height_m': 0.08,
        'reference_offset_xyz': (0.0, 0.0, 0.0),
        'yaw_offset_deg': 0.0,
        'calibrated_reference': False,
        'tcp_release_offset_cm': -3.0,
        'free_space_half_extent_x_m': 0.07,
        'free_space_half_extent_y_m': 0.04,
        'free_space_min_padding_m': 0.0,
        'free_space_preferred_padding_m': 0.03,
        'free_space_preferred_yaw_deg': 0.0,
        'free_space_alternate_yaw_deg': -90.0,
        'reach_center_x_m': 0.0,
        'reach_center_y_m': 0.0,
        'reach_min_radius_m': 0.10,
        'reach_max_radius_m': 0.40,
        'search_x_min_m': -0.10,
        'search_x_max_m': 0.10,
        'search_y_min_m': -0.30,
        'search_y_max_m': -0.10,
        'search_step_m': 0.01,
    }
    values.update(overrides)
    return PlacementProfile(**values)


def _table_grid(default=TableSurfaceGrid.FREE):
    grid = TableSurfaceGrid()
    grid.header.frame_id = 'arm_base_link'
    grid.resolution_m = 0.01
    grid.x_min_m = -0.50
    grid.y_min_m = -0.60
    grid.width = 101
    grid.height = 101
    grid.cells = [default] * (grid.width * grid.height)
    return grid


def _set_grid_cell(grid, x, y, value):
    column = round((x - grid.x_min_m) / grid.resolution_m)
    row = round((y - grid.y_min_m) / grid.resolution_m)
    grid.cells[row * grid.width + column] = value


def _detection(tag_id, x, y):
    detection = AprilTagStampedDetection()
    detection.header.frame_id = 'arm_base_link'
    detection.id = tag_id
    detection.pose.position.x = x
    detection.pose.position.y = y
    return detection


@pytest.mark.parametrize('tolerance', [None, 0.0, 2.5, 15.0, 180.0])
def test_stack_applies_its_tilt_tolerance_only_at_release(tolerance):
    server = _operation_only_server()
    server._profiles = SimpleNamespace(
        placements={'stack': replace(
            _cartesian_profile(), name='stack', strategy='tag_relative',
            calibrated_reference=True, tilt_tolerance_deg=tolerance,
        )},
        pickup_profile=lambda _name: SimpleNamespace(observation_state='detect_apriltags'),
    )
    motions = []
    server._arm_state = lambda *_args: None
    server._analyze_for_operation = lambda *_args, **_kwargs: ([], [], None)
    server.get_parameter = lambda _name: SimpleNamespace(value=2.0)
    server._motion = SimpleNamespace(
        pose_da_april_tag=lambda *_args: (0.01, -0.22, 0.1, 20.0),
        executar_objetivo=lambda _group, constraints, *_args: motions.append(constraints[0]),
    )
    server._open_for_placement = lambda *_args: None
    server._return_after_placement = lambda: None
    goal = StackObject.Goal()
    goal.support_tag_id = 5

    server._execute_stack(SimpleNamespace(request=goal))

    release_tilt = TOLERANCIA_DE_INCLINACAO if tolerance is None else math.radians(tolerance)
    assert len(motions) == 3
    for constraints, tilt in zip(motions, (
        TOLERANCIA_DE_INCLINACAO_DA_PRE_PEGADA,
        release_tilt,
        TOLERANCIA_DE_INCLINACAO_DA_PRE_PEGADA,
    )):
        orientation = constraints.orientation_constraints[0]
        assert orientation.absolute_y_axis_tolerance == pytest.approx(TOLERANCIA_DE_ANGULO)
        assert orientation.absolute_x_axis_tolerance == pytest.approx(tilt)
        assert orientation.absolute_z_axis_tolerance == pytest.approx(tilt)


@pytest.mark.parametrize('tolerance', [None, 0.0, 5.0, 20.0, 180.0])
def test_precision_uses_same_tilt_tolerance_for_approach_and_release(tolerance):
    server = ManipulationServer.__new__(ManipulationServer)
    server._feedback = lambda *_args: None
    server._open_for_placement = lambda *_args: None
    server._return_after_placement = lambda: None
    motions = []
    server._motion = SimpleNamespace(
        executar_objetivo=lambda _group, constraints, *_args: motions.append(constraints[0]),
    )
    profile = replace(
        _cartesian_profile(), name='precision_table', approach_height_m=0.015,
        retreat_height_m=0.0, tilt_tolerance_deg=tolerance,
    )

    server._release_at_pose(None, PlaceOnPrecisionTable, _pose(), profile, 'precision_table')

    expected = TOLERANCIA_DE_INCLINACAO if tolerance is None else math.radians(tolerance)
    assert len(motions) == 2
    for constraints in motions:
        orientation = constraints.orientation_constraints[0]
        assert orientation.absolute_x_axis_tolerance == pytest.approx(expected)
        assert orientation.absolute_z_axis_tolerance == pytest.approx(expected)
        assert orientation.absolute_y_axis_tolerance == pytest.approx(TOLERANCIA_DE_ANGULO)
    positions = [c.position_constraints[0].constraint_region.primitive_poses[0].position.z
                 for c in motions]
    assert positions == pytest.approx([0.115, 0.10])


@pytest.mark.parametrize('action', [StackObject, PlaceOnTable])
@pytest.mark.parametrize('approach, retreat', [(0.0, 0.0), (0.0, 0.08), (0.03, 0.0), (0.03, 0.08)])
def test_zero_placement_heights_skip_optional_motion_but_report_approach(action, approach, retreat):
    server = ManipulationServer.__new__(ManipulationServer)
    server._effect_known = True
    server._effect_location = ManipulationResult.LOCATION_UNKNOWN
    events = []
    phases = []
    server._feedback = lambda _handle, _action, phase, *_args: phases.append(phase)
    server._gripper = lambda state, *_args: events.append(state)
    server._transfer_state = lambda *_args: events.append('observation')

    def move(_group, constraints, *_args):
        assert phases[0] == ManipulationFeedback.APPROACHING
        pose = constraints[0].position_constraints[0].constraint_region.primitive_poses[0]
        events.append(pose.position.z)

    server._motion = SimpleNamespace(executar_objetivo=move)
    profile = replace(
        _cartesian_profile(), approach_height_m=approach, retreat_height_m=retreat,
    )
    target = _pose()
    _message, location, result_pose = server._release_at_pose(
        object(), action, target, profile, 'teste',
    )

    expected = ([0.1 + approach] if approach else []) + [0.1, 'open']
    expected += ([0.1 + retreat] if retreat else []) + ['observation']
    assert events == expected
    assert phases.count(ManipulationFeedback.APPROACHING) == 1
    assert (ManipulationFeedback.RETREATING in phases) == bool(retreat)
    assert phases.count(ManipulationFeedback.RELEASING) == 1
    assert location == ManipulationResult.LOCATION_DESTINATION
    assert server._effect_known is True
    assert server._effect_location == ManipulationResult.LOCATION_DESTINATION
    assert result_pose is target
    assert target.pose.position.z == pytest.approx(0.1)


def test_stack_alignment_request_returns_support_pose_without_releasing():
    server = _operation_only_server()
    server._profiles = SimpleNamespace(
        placements={'stack': replace(
            _cartesian_profile(), name='stack', strategy='tag_relative',
            calibrated_reference=True,
        )},
        pickup_profile=lambda _name: SimpleNamespace(observation_state='detect_apriltags'),
    )
    server._arm_state = lambda *_args: None
    phases = []
    server._feedback = lambda _handle, _action, phase, *_: phases.append(phase)
    server.get_parameter = lambda _name: SimpleNamespace(value=2.0)
    server._analyze_for_operation = lambda *_args, **_kwargs: ([], [], None)
    server._motion = SimpleNamespace(pose_da_april_tag=lambda *_args: (0.04, -0.3, 0.15, 20.0))
    server._release_at_pose = lambda *_args: pytest.fail('Não deve soltar antes de alinhar.')
    goal = StackObject.Goal()
    goal.support_tag_id = 5
    goal.require_alignment = True

    with pytest.raises(PickRecoveryRequired) as captured:
        server._execute_stack(SimpleNamespace(request=goal))

    assert captured.value.recovery_reason == StackObject.Result.RECOVERY_ALIGNMENT_REQUIRED
    assert captured.value.detected_pose.pose.position.x == pytest.approx(0.04)
    assert captured.value.detected_pose.pose.position.y == pytest.approx(-0.3)
    assert phases == [ManipulationFeedback.OBSERVING]
    server._effect_known = True
    server._effect_location = ManipulationResult.LOCATION_UNKNOWN
    result = server._make_result(
        StackObject, SimpleNamespace(abort=lambda: None),
        ManipulationResult.MOTION_FAILED, 'Alinhamento necessário', failure=captured.value,
    )
    assert result.has_detected_pose
    assert result.recovery_reason == StackObject.Result.RECOVERY_ALIGNMENT_REQUIRED
    assert result.detected_pose == captured.value.detected_pose
    assert result.outcome.effect_known
    assert result.outcome.final_object_location == ManipulationResult.LOCATION_UNKNOWN


@pytest.mark.parametrize('action, profile_name', [
    (StackObject, 'stack'), (PlaceOnPrecisionTable, 'precision_table'),
])
@pytest.mark.parametrize('alignment', [False, True])
def test_reference_placement_reports_target_before_calculating_arm_pose(
    monkeypatch, action, profile_name, alignment,
):
    import manipulation.node as node_module

    server = _operation_only_server()
    server._profiles = SimpleNamespace(
        placements={profile_name: replace(
            _cartesian_profile(), name=profile_name, strategy='tag_relative',
                tcp_release_offset_cm=-1.25,
            calibrated_reference=True)},
        pickup_profile=lambda _: SimpleNamespace(observation_state='detect_apriltags'),
    )
    phases, releases, calculations = [], [], []
    server._feedback = lambda _handle, _action, phase, *_: phases.append(phase)
    server._arm_state = lambda *_: None
    server.get_parameter = lambda _: SimpleNamespace(value=2.0)

    def analyze(*_, **kwargs):
        assert phases == [ManipulationFeedback.OBSERVING]
        return [], [], None

    def reference(*_):
        assert phases == [ManipulationFeedback.OBSERVING]
        return 0.04, -0.3, 0.15, 20.0

    original_pose = node_module.criar_pose
    expected_phases = [ManipulationFeedback.OBSERVING]
    if not alignment:
        expected_phases.append(ManipulationFeedback.APPROACHING)

    def calculate(*args, **kwargs):
        assert phases == expected_phases
        calculations.append(True)
        return original_pose(*args, **kwargs)

    server._analyze_for_operation = analyze
    server._motion = SimpleNamespace(pose_da_april_tag=reference)
    server._release_at_pose = lambda *_: releases.append(True)
    monkeypatch.setattr(node_module, 'criar_pose', calculate)
    goal = action.Goal(require_alignment=alignment)
    if action is StackObject:
        goal.support_tag_id = 5
        execute = server._execute_stack
    else:
        goal.reference_tag_id = 5
        execute = server._execute_place_on_precision_table
    if alignment:
        with pytest.raises(PickRecoveryRequired):
            execute(SimpleNamespace(request=goal))
    else:
        execute(SimpleNamespace(request=goal))
    assert calculations == [True]
    assert releases == ([] if alignment else [True])
    assert phases == expected_phases


def test_common_release_reports_physical_effect_only_after_opening_gripper():
    server = ManipulationServer.__new__(ManipulationServer)
    server._effect_known = True
    server._effect_location = ManipulationResult.LOCATION_UNKNOWN
    motions = []
    gripper = []
    server._motion = SimpleNamespace(
        executar_objetivo=lambda *args: motions.append(args)
    )
    server._feedback = lambda *args: None
    server._gripper = lambda state, description: gripper.append(state)
    transfer_states = []
    server._transfer_state = lambda description: transfer_states.append(description)

    message, location, placed_pose = server._release_at_pose(
        object(), PlaceOnTable, _pose(), _cartesian_profile(), 'teste'
    )

    assert server._effect_known is True
    assert server._effect_location == ManipulationResult.LOCATION_DESTINATION
    assert gripper == ['open']
    assert len(motions) == 3
    assert transfer_states == ['Preparando a pose de observação após o depósito']
    assert placed_pose.pose.position.z == pytest.approx(0.10)
    assert 'depositado' in message
    assert location > 0


def test_container_release_restricts_position_and_wrist_then_returns_directly():
    server = ManipulationServer.__new__(ManipulationServer)
    server._effect_known = True
    server._effect_location = ManipulationResult.LOCATION_UNKNOWN
    events = []
    feedback = []
    motions = []
    targets = []

    def move(*args):
        assert feedback == [ManipulationFeedback.APPROACHING]
        events.append('motion')
        motions.append(args)

    def publish_target(target):
        events.append('target')
        targets.append(target)

    server._motion = SimpleNamespace(
        executar_objetivo=move
    )
    server.container_target_publisher = SimpleNamespace(publish=publish_target)
    server._feedback = lambda _handle, _action, status, *_args: (
        feedback.append(status)
    )
    server._gripper = lambda *_args: events.append('open')
    server._transfer_state = lambda *_args: events.append('observation')

    _message, location, placed_pose = server._release_in_container(
        object(), _pose(), 'contêiner azul', -25.0,
    )

    assert events == ['target', 'motion', 'open', 'observation']
    assert feedback == [ManipulationFeedback.APPROACHING, ManipulationFeedback.RELEASING]
    assert ManipulationFeedback.RETREATING not in feedback
    target_z = lambda motion: (
        motion[1][0].position_constraints[0]
        .constraint_region.primitive_poses[0].position.z
    )
    assert target_z(motions[0]) == pytest.approx(0.10)
    assert len(motions) == 1
    assert targets == [placed_pose]
    constraints = motions[0][1][0]
    assert motions[0][0] == 'arm_container'
    assert constraints.position_constraints[0].link_name == 'gripper_tcp_near'
    assert constraints.orientation_constraints == []
    assert len(constraints.joint_constraints) == 2
    wrist, elbow = constraints.joint_constraints
    assert wrist.joint_name == 'link4_to_link5'
    assert wrist.position == pytest.approx(math.pi / 2.0)
    assert wrist.tolerance_above == pytest.approx(math.radians(5.0))
    assert wrist.tolerance_below == pytest.approx(math.radians(5.0))
    assert elbow.joint_name == 'link3_to_link4'
    assert elbow.position == pytest.approx(math.radians(-25.0))
    assert elbow.tolerance_above == 0.0
    assert elbow.position - elbow.tolerance_below == pytest.approx(-math.pi)
    assert location == ManipulationResult.LOCATION_DESTINATION
    assert placed_pose.pose.position.z == pytest.approx(0.10)


def test_gripper_failure_presumes_release_at_commit_point():
    server = ManipulationServer.__new__(ManipulationServer)
    server._effect_known = True
    server._effect_location = ManipulationResult.LOCATION_UNKNOWN
    server._motion = SimpleNamespace(executar_objetivo=lambda *args: None)
    server._feedback = lambda *args: None
    server._gripper = lambda *args: (_ for _ in ()).throw(RuntimeError('falha'))

    with pytest.raises(RuntimeError, match='falha'):
        server._release_at_pose(
            object(), PlaceOnTable, _pose(), _cartesian_profile(), 'teste'
        )

    assert server._effect_known is True
    assert server._effect_location == ManipulationResult.LOCATION_DESTINATION


def _operation_only_server():
    server = ManipulationServer.__new__(ManipulationServer)
    server._feedback = lambda *args: None
    server._floor_frame = 'base_footprint'
    floor_transform = TransformStamped()
    floor_transform.transform.translation.z = -0.097
    server._tf_buffer = SimpleNamespace(lookup_transform=lambda *_a, **_k: floor_transform)
    server._table_apriltag_clearance_radius_m = 0.02
    server._table_apriltag_blocking_enabled = True
    server._profiles = SimpleNamespace(
        placements={
            'table': PlacementProfile(
                name='table',
                strategy='perception',
                enabled=True,
                named_state='',
                approach_height_m=0.08,
                retreat_height_m=0.08,
                reference_offset_xyz=(0.0, 0.0, 0.0),
                yaw_offset_deg=0.0,
                calibrated_reference=False,
            )
        }
    )

    def run(_action, _handle, _name, operation, **_kwargs):
        return operation()

    server._run = run
    return server


def test_table_deposit_always_uses_one_combined_scene_request():
    server = _operation_only_server()
    server._profiles = SimpleNamespace(
        placements={'table': _search_profile()},
        pickup_profile=lambda _name: SimpleNamespace(
            observation_state='detect_apriltags'
        ),
    )
    server._arm_state = lambda *_args: None
    server.get_parameter = lambda _name: SimpleNamespace(value=2.0)
    calls = []

    def analyze(duration, **kwargs):
        calls.append((duration, kwargs))
        return [], [], _table_grid()

    server._motion = SimpleNamespace(analisar_cena=analyze)
    server._release_at_pose = (
        lambda _handle, _action, pose, _profile, _destination:
        ('ok', 4, pose)
    )
    goal = PlaceOnTable.Goal()
    goal.ws_height_cm = 12.5
    server._execute_place_on_table(SimpleNamespace(request=goal))

    duration, request = calls[0]
    assert duration == 2.0
    assert request['analisar_apriltags'] is True
    assert request['analisar_containers_hsv'] is True
    assert request['analisar_mesa_branca'] is True
    assert request['altura_mesa_m'] == pytest.approx(0.125)
    assert request['resolucao_grade_m'] == pytest.approx(0.01)
    assert request['mesa_x_min_m'] < -0.16
    assert request['mesa_x_max_m'] > 0.16
    assert request['mesa_y_min_m'] < -0.24
    assert request['mesa_y_max_m'] > -0.14


@pytest.mark.parametrize('enabled,configured', [
    (True, SceneObservation.TABLE_SURFACE),
    (False, SceneObservation.TABLE_SURFACE | SceneObservation.APRILTAGS),
])
def test_table_apriltag_flag_does_not_change_detector_request(
    enabled, configured,
):
    server = _operation_only_server()
    server._table_apriltag_blocking_enabled = enabled
    server._vision_detector_masks = {'place_on_table': configured}
    assert server._detector_mask('place_on_table') == configured


def test_table_deposit_analyzes_tags_without_veto_when_disabled():
    server = _operation_only_server()
    server._table_apriltag_blocking_enabled = False
    server._vision_detector_masks = {
        'place_on_table': (
            SceneObservation.TABLE_SURFACE | SceneObservation.APRILTAGS
            | SceneObservation.CONTAINERS_HSV),
    }
    server._profiles = SimpleNamespace(
        placements={'table': _search_profile(
            search_x_min_m=0.0, search_x_max_m=0.0,
            search_y_min_m=-0.20, search_y_max_m=-0.20,
        )},
        pickup_profile=lambda _name: SimpleNamespace(
            observation_state='detect_apriltags'),
    )
    server._arm_state = lambda *_args: None
    server.get_parameter = lambda _name: SimpleNamespace(value=2.0)
    calls = []
    tag = _detection(7, 0.0, -0.20)
    tag.header.frame_id = 'camera_link'

    def analyze(_duration, **kwargs):
        calls.append(kwargs)
        return [tag], [], _table_grid()

    server._motion = SimpleNamespace(analisar_cena=analyze)
    released = []

    def release(_handle, _action, pose, _profile, _destination):
        released.append(pose)
        return 'ok', 4, pose

    server._release_at_pose = release
    goal = PlaceOnTable.Goal()
    goal.ws_height_cm = 10.0

    server._execute_place_on_table(SimpleNamespace(request=goal))

    assert len(calls) == 1
    assert calls[0]['analisar_apriltags'] is True
    assert calls[0]['analisar_containers_hsv'] is True
    assert calls[0]['analisar_mesa_branca'] is True
    assert len(released) == 1


def test_table_fallback_skips_perception_and_uses_normal_table_profile():
    server = _operation_only_server()
    profile = _search_profile(
        tcp_release_offset_cm=-3.0,
        free_space_preferred_yaw_deg=-90.0,
    )
    server._profiles = SimpleNamespace(placements={'table': profile})
    server._arm_state = lambda *_args: pytest.fail(
        'fallback não deve preparar uma nova observação')
    server._motion = SimpleNamespace(
        analisar_cena=lambda *_args, **_kwargs: pytest.fail(
            'fallback não deve analisar a cena'))
    captured = {}

    def release(_handle, action, pose, selected_profile, destination):
        captured.update(
            action=action,
            pose=pose,
            profile=selected_profile,
            destination=destination,
        )
        return 'ok', ManipulationResult.LOCATION_DESTINATION, pose

    server._release_at_pose = release
    goal = PlaceOnTable.Goal()
    goal.ws_height_cm = 12.5
    goal.use_fallback_pose = True

    server._execute_place_on_table(SimpleNamespace(request=goal))

    pose = captured['pose']
    assert captured['action'] is PlaceOnTable
    assert captured['profile'] is profile
    assert 'fallback' in captured['destination']
    assert pose.pose.position.x == pytest.approx(0.0)
    assert pose.pose.position.y == pytest.approx(-0.20)
    assert pose.pose.position.z == pytest.approx(0.095)
    assert pose.pose.orientation.x == pytest.approx(0.5)
    assert pose.pose.orientation.y == pytest.approx(-0.5)
    assert pose.pose.orientation.z == pytest.approx(-0.5)
    assert pose.pose.orientation.w == pytest.approx(0.5)


def test_table_requires_release_orientation_calibration_before_detection():
    server = _operation_only_server()
    server._profiles.placements['table'] = _search_profile(
        free_space_preferred_yaw_deg=None)
    goal = PlaceOnTable.Goal()
    goal.ws_height_cm = -200.25

    with pytest.raises(FeatureUnavailable, match='preferred_yaw_deg'):
        server._execute_place_on_table(SimpleNamespace(request=goal))


def test_table_empty_scene_uses_fixed_xy_and_height_plus_tcp_offset():
    server = _operation_only_server()
    server._profiles.placements['table'] = PlacementProfile(
        name='table',
        strategy='perception',
        enabled=True,
        named_state='',
        approach_height_m=0.08,
        retreat_height_m=0.08,
        reference_offset_xyz=(0.0, 0.0, 0.0),
        yaw_offset_deg=0.0,
        calibrated_reference=False,
        tcp_release_offset_cm=3.5,
        free_space_preferred_yaw_deg=15.0,
        free_space_alternate_yaw_deg=-75.0,
        reach_center_x_m=0.0,
        reach_center_y_m=0.0,
        reach_min_radius_m=0.10,
        reach_max_radius_m=0.40,
        search_x_min_m=0.21,
        search_x_max_m=0.21,
        search_y_min_m=-0.20,
        search_y_max_m=-0.20,
    )
    server._profiles.pickup_profile = lambda _name: SimpleNamespace(
        observation_state='detect_apriltags')
    server._arm_state = lambda *_args: None
    server.get_parameter = lambda _name: SimpleNamespace(value=2.0)
    server._motion = SimpleNamespace(
        analisar_cena=lambda *_args, **_kwargs: ([], [], _table_grid()))
    captured = {}

    def release(_handle, _action, pose, _profile, _destination):
        captured['pose'] = pose
        return 'ok', 4, pose

    server._release_at_pose = release
    goal = PlaceOnTable.Goal()
    goal.ws_height_cm = 12.5

    server._execute_place_on_table(SimpleNamespace(request=goal))

    pose = captured['pose']
    assert pose.pose.position.x == pytest.approx(0.21)
    assert pose.pose.position.y == pytest.approx(-0.20)
    assert pose.pose.position.z == pytest.approx(0.16)


def test_table_search_grid_starts_at_configured_bounds():
    candidates = ManipulationServer._table_search_candidates(_search_profile())

    assert candidates[0] == pytest.approx((-0.10, -0.30))
    assert any(point == pytest.approx((0.10, -0.10)) for point in candidates)
    assert all(y <= -0.10 + 1e-9 for _, y in candidates)


def test_table_search_keeps_only_rectangle_points_inside_reach_annulus():
    profile = _search_profile(
        reach_center_x_m=0.01,
        reach_center_y_m=-0.01,
        reach_min_radius_m=0.16,
        reach_max_radius_m=0.22,
    )

    candidates = ManipulationServer._table_search_candidates(profile)

    radii = [
        math.hypot(x - profile.reach_center_x_m, y - profile.reach_center_y_m)
        for x, y in candidates
    ]
    assert candidates
    assert min(radii) >= profile.reach_min_radius_m - 1e-9
    assert max(radii) <= profile.reach_max_radius_m + 1e-9


def test_table_search_rejects_disjoint_rectangle_and_reach_annulus():
    profile = _search_profile(
        search_x_min_m=0.0,
        search_x_max_m=0.0,
        search_y_min_m=-0.20,
        search_y_max_m=-0.20,
        reach_center_y_m=-0.20,
        reach_min_radius_m=0.10,
        reach_max_radius_m=0.20,
    )

    with pytest.raises(ConfigurationError, match='não contém candidatos'):
        ManipulationServer._table_search_candidates(profile)


def test_table_grid_requires_every_intersecting_footprint_cell_to_be_free():
    grid = _table_grid()
    assert ManipulationServer._table_grid_footprint_is_free(
        grid, 0.0, -0.20, 0.0, 0.07, 0.04, 0.0)

    _set_grid_cell(grid, 0.06, -0.20, TableSurfaceGrid.BLOCKED)
    assert not ManipulationServer._table_grid_footprint_is_free(
        grid, 0.0, -0.20, 0.0, 0.07, 0.04, 0.0)
    assert ManipulationServer._table_grid_footprint_is_free(
        grid, 0.0, -0.20, -90.0, 0.07, 0.04, 0.0)

    _set_grid_cell(grid, 0.0, -0.20, TableSurfaceGrid.UNKNOWN)
    assert not ManipulationServer._table_grid_footprint_is_free(
        grid, 0.0, -0.20, -90.0, 0.07, 0.04, 0.0)


def test_table_apriltag_clearance_uses_oriented_gripper_footprint():
    tag = _detection(7, 0.0, -0.13)
    clear = ManipulationServer._table_footprint_avoids_apriltags
    assert not clear([tag], 0.0, -0.20, 0.0, 0.04, 0.04, 0.01,
                     0.02, 'arm_base_link')
    assert clear([tag], 0.0, -0.20, -90.0, 0.04, 0.02, 0.0,
                 0.02, 'arm_base_link')
    assert not clear([tag], 0.0, -0.20, -90.0, 0.04, 0.02, 0.0,
                     0.03, 'arm_base_link')


def test_table_apriltag_clearance_rejects_other_reference_frame():
    tag = _detection(7, 0.0, -0.20)
    tag.header.frame_id = 'camera_link'
    with pytest.raises(PerceptionUnavailable, match='referenciais diferentes'):
        ManipulationServer._table_footprint_avoids_apriltags(
            [tag], 0.0, -0.20, 0.0, 0.04, 0.04, 0.0, 0.02,
            'arm_base_link')


def test_table_search_prefers_nearest_candidate_with_comfortable_clearance():
    selected = ManipulationServer._select_free_table_position(
        [(0.0, 0.05), (0.0, 0.07)],
        [(0.0, 0.0)],
        0.07, 0.04, 0.03, (0.0,),
    )
    assert selected == pytest.approx((0.0, 0.07, 0.0))


def test_table_search_falls_back_to_minimum_clearance_when_needed():
    selected = ManipulationServer._select_free_table_position(
        [(0.0, 0.05)],
        [(0.0, 0.0)],
        0.07, 0.04, 0.03, (0.0,),
    )
    assert selected == pytest.approx((0.0, 0.05, 0.0))


def test_table_search_never_falls_below_configured_minimum_padding():
    selected = ManipulationServer._select_free_table_position(
        [(0.06, 0.0), (0.08, 0.0)],
        [(0.0, 0.0)],
        0.05, 0.05, 0.05, (0.0,), minimum_padding_m=0.02,
    )

    assert selected == pytest.approx((0.08, 0.0, 0.0))


def test_table_search_reports_no_free_space():
    with pytest.raises(NoFreeSpace, match='Nenhuma pose'):
        ManipulationServer._select_free_table_position(
            [(0.0, 0.03)],
            [(0.0, 0.0)],
            0.07, 0.04, 0.03, (0.0,),
        )


def test_table_search_rotates_gripper_when_narrow_axis_fits():
    selected = ManipulationServer._select_free_table_position(
        [(0.0, 0.0)],
        [(0.055, 0.0)],
        0.07, 0.04, 0.0, (0.0, -90.0),
    )
    assert selected == pytest.approx((0.0, 0.0, -90.0))


def test_table_search_shuffles_positions_and_prefers_first_yaw(monkeypatch):
    monkeypatch.setattr(
        'manipulation.node.random.shuffle', lambda candidates: candidates.reverse())
    selected = ManipulationServer._select_free_table_position(
        [(0.0, 0.0), (0.04, 0.0), (0.08, 0.0)],
        [], 0.02, 0.02, 0.0, (-90.0, 0.0),
    )

    assert selected == pytest.approx((0.08, 0.0, -90.0))


def test_table_search_inflates_container_footprint_by_safety_distance():
    selected = ManipulationServer._select_free_table_position(
        [(0.0, 0.0), (0.30, 0.0)],
        [(0.12, 0.0, 0.10)],
        0.05, 0.05, 0.0, (0.0,),
    )

    assert selected == pytest.approx((0.30, 0.0, 0.0))


def test_table_search_uses_oriented_rectangle_instead_of_its_diagonal_circle(
    monkeypatch,
):
    monkeypatch.setattr(
        'manipulation.node.random.shuffle', lambda _candidates: None)
    # The point is 8 cm from the container center across its narrow side.
    # Its distance to the 10.2 cm wide rectangle is 2.9 cm.
    selected = ManipulationServer._select_free_table_position(
        [(0.0, 0.08), (0.20, 0.0)],
        [(0.0, 0.0, 0.173, 0.102, 0.0, 0.0)],
        0.02, 0.02, 0.0, (0.0,),
    )
    assert selected == pytest.approx((0.0, 0.08, 0.0))


def test_table_search_rotates_container_and_supports_clearance_uncertainty():
    selected = ManipulationServer._select_free_table_position(
        [(0.08, 0.0), (0.0, 0.20)],
        [(0.0, 0.0, 0.173, 0.102, math.pi / 2.0, 0.02)],
        0.02, 0.02, 0.0, (0.0,),
    )
    assert selected == pytest.approx((0.0, 0.20, 0.0))


def test_table_deposit_reports_no_space_without_confirmed_white_surface():
    server = _operation_only_server()
    server._profiles = SimpleNamespace(
        placements={'table': _search_profile()},
        pickup_profile=lambda _name: SimpleNamespace(
            observation_state='detect_apriltags'
        ),
    )
    server._arm_state = lambda *_args: None
    server.get_parameter = lambda _name: SimpleNamespace(value=2.0)
    server._motion = SimpleNamespace(analisar_cena=lambda *_args, **_kwargs: (
        [], [], _table_grid(TableSurfaceGrid.BLOCKED)
    ))
    server._release_at_pose = lambda *_args: ('ok', 4, _args[2])
    goal = PlaceOnTable.Goal()
    goal.ws_height_cm = 10.0

    with pytest.raises(NoFreeSpace, match='superfície livre'):
        server._execute_place_on_table(SimpleNamespace(request=goal))


def test_table_deposit_uses_first_shuffled_candidate_free_in_grid(monkeypatch):
    monkeypatch.setattr(
        'manipulation.node.random.shuffle', lambda _candidates: None)
    server = _operation_only_server()
    server._profiles = SimpleNamespace(
        placements={'table': _search_profile()},
        pickup_profile=lambda _name: SimpleNamespace(
            observation_state='detect_apriltags'
        ),
    )
    server._arm_state = lambda *_args: None
    server.get_parameter = lambda _name: SimpleNamespace(value=2.0)
    server._motion = SimpleNamespace(analisar_cena=lambda *_args, **_kwargs: (
        [], [], _table_grid()
    ))
    captured = {}

    def release(_handle, _action, pose, _profile, _destination):
        captured['pose'] = pose
        return 'ok', 4, pose

    server._release_at_pose = release
    goal = PlaceOnTable.Goal()
    goal.ws_height_cm = 10.0
    server._execute_place_on_table(SimpleNamespace(request=goal))

    assert captured['pose'].pose.position.x == pytest.approx(-0.10)
    assert captured['pose'].pose.position.y == pytest.approx(-0.30)


def test_table_deposit_rejects_tag_even_when_surface_grid_is_free():
    server = _operation_only_server()
    server._profiles = SimpleNamespace(
        placements={'table': _search_profile(
            search_x_min_m=0.0, search_x_max_m=0.0,
            search_y_min_m=-0.20, search_y_max_m=-0.20,
        )},
        pickup_profile=lambda _name: SimpleNamespace(
            observation_state='detect_apriltags'),
    )
    server._arm_state = lambda *_args: None
    server.get_parameter = lambda _name: SimpleNamespace(value=2.0)
    server._motion = SimpleNamespace(analisar_cena=lambda *_args, **_kwargs: (
        [_detection(7, 0.0, -0.20)], [], _table_grid()
    ))
    server._release_at_pose = lambda *_args: pytest.fail(
        'Não deve depositar sobre a AprilTag')
    goal = PlaceOnTable.Goal()
    goal.ws_height_cm = 10.0
    with pytest.raises(NoFreeSpace, match='superfície livre'):
        server._execute_place_on_table(SimpleNamespace(request=goal))


def test_table_deposit_applies_alternate_yaw_selected_by_free_space_search():
    server = _operation_only_server()
    server._profiles = SimpleNamespace(
        placements={'table': _search_profile(
            search_x_min_m=0.0,
            search_x_max_m=0.0,
            search_y_min_m=-0.20,
            search_y_max_m=-0.20,
            free_space_min_padding_m=0.0,
            free_space_preferred_padding_m=0.0,
        )},
        pickup_profile=lambda _name: SimpleNamespace(
            observation_state='detect_apriltags'
        ),
    )
    server._arm_state = lambda *_args: None
    server.get_parameter = lambda _name: SimpleNamespace(value=2.0)
    grid = _table_grid()
    _set_grid_cell(grid, 0.06, -0.20, TableSurfaceGrid.BLOCKED)
    server._motion = SimpleNamespace(analisar_cena=lambda *_args, **_kwargs: (
        [], [], grid
    ))
    captured = {}

    def release(_handle, _action, pose, _profile, _destination):
        captured['pose'] = pose
        return 'ok', 4, pose

    server._release_at_pose = release
    goal = PlaceOnTable.Goal()
    goal.ws_height_cm = 10.0
    server._execute_place_on_table(SimpleNamespace(request=goal))

    orientation = captured['pose'].pose.orientation
    assert orientation.x == pytest.approx(0.5)
    assert orientation.y == pytest.approx(-0.5)
    assert orientation.z == pytest.approx(-0.5)
    assert orientation.w == pytest.approx(0.5)


def test_table_deposit_tests_profile_yaw_preference_first():
    server = _operation_only_server()
    server._profiles = SimpleNamespace(
        placements={'table': _search_profile(
            free_space_preferred_yaw_deg=-90.0,
            free_space_alternate_yaw_deg=0.0,
        )},
        pickup_profile=lambda _name: SimpleNamespace(
            observation_state='detect_apriltags'
        ),
    )
    server._arm_state = lambda *_args: None
    server.get_parameter = lambda _name: SimpleNamespace(value=2.0)
    server._motion = SimpleNamespace(analisar_cena=lambda *_args, **_kwargs: (
        [], [], _table_grid()
    ))
    captured = {}

    def release(_handle, _action, pose, _profile, _destination):
        captured['pose'] = pose
        return 'ok', 4, pose

    server._release_at_pose = release
    goal = PlaceOnTable.Goal()
    goal.ws_height_cm = 10.0

    server._execute_place_on_table(SimpleNamespace(request=goal))

    orientation = captured['pose'].pose.orientation
    assert orientation.z == pytest.approx(-0.5)
    assert orientation.w == pytest.approx(0.5)


def test_table_apriltag_analysis_requires_complete_search_bounds_before_motion():
    server = _operation_only_server()
    server._profiles.placements['table'] = _search_profile(search_x_min_m=None)
    server._arm_state = lambda *_args: pytest.fail('não deveria mover o braço')
    goal = PlaceOnTable.Goal()
    goal.ws_height_cm = 10.0
    with pytest.raises(FeatureUnavailable, match='search_x_min_m'):
        server._execute_place_on_table(SimpleNamespace(request=goal))


def test_container_rejects_color_outside_enum_before_detection():
    server = _operation_only_server()
    goal = PlaceInContainer.Goal()
    goal.ws_height_cm = 10.0
    goal.container_color = 99

    with pytest.raises(ConfigurationError, match='Cor de contêiner inválida'):
        server._execute_place_in_container(SimpleNamespace(request=goal))


def _container_detection(color, x=0.02, y=-0.22, z=0.16):
    detection = ContainerStampedDetection()
    detection.header.frame_id = 'arm_base_link'
    detection.color = color
    detection.pose.position.x = x
    detection.pose.position.y = y
    detection.pose.position.z = z
    detection.pose.orientation.w = 1.0
    return detection


def _container_operation_server(detections):
    server = _operation_only_server()
    server._profiles = SimpleNamespace(
        placements={'container': PlacementProfile(
            name='container',
            strategy='perception',
            enabled=True,
            named_state='',
            approach_height_m=0.10,
            retreat_height_m=0.10,
            reference_offset_xyz=(0.0, 0.0, 0.07),
            yaw_offset_deg=90.0,
            calibrated_reference=True,
        )},
        pickup_profile=lambda _name: SimpleNamespace(
            observation_state='detect_apriltags'
        ),
    )
    server._arm_state = lambda *_args: None
    server.get_parameter = lambda name: SimpleNamespace(value={
        'container_deposit_y_min_m': -0.30,
        'container_deposit_y_max_m': -0.10,
        'vision_analysis_duration_s': 2.0,
    }[name])
    server._motion = SimpleNamespace(
        analisar_cena=lambda _duration, **_kwargs: ([], detections),
    )
    return server


def _container_goal(color, height_cm=12.5):
    goal = PlaceInContainer.Goal()
    goal.ws_height_cm = height_cm
    goal.container_color = color
    return SimpleNamespace(request=goal)


@pytest.mark.parametrize('color, height_cm, external_height_m', [
    (PlaceInContainer.Goal.RED, 12.5, 0.073),
    (PlaceInContainer.Goal.BLUE, 20.0, 0.090),
])
def test_hsv_container_release_uses_detected_top_and_offset(
    color, height_cm, external_height_m,
):
    selected = _container_detection(color)
    selected.pose.position.z = height_cm / 100.0 + external_height_m - 0.097
    selected.pose.orientation.w = 0.0
    other = _container_detection(
        PlaceInContainer.Goal.BLUE
        if color == PlaceInContainer.Goal.RED else PlaceInContainer.Goal.RED,
        x=-0.08,
    )
    server = _container_operation_server([other, selected])
    released = []
    server._release_in_container = lambda *args: released.append(
        args
    ) or (
        'ok', ManipulationResult.LOCATION_DESTINATION, args[1]
    )

    _message, _location, pose = server._execute_place_in_container(
        _container_goal(color, height_cm)
    )

    assert len(released) == 1
    assert pose.pose.position.x == pytest.approx(selected.pose.position.x)
    assert pose.pose.position.y == pytest.approx(selected.pose.position.y)
    assert pose.pose.position.z == pytest.approx(
        selected.pose.position.z + 0.07
    )
    assert pose.pose.orientation.w == pytest.approx(1.0)
    assert len(released[0]) == 4
    assert released[0][3] == pytest.approx(-10.0)


def test_partial_container_can_be_selected_as_deposit_target():
    target = _container_detection(PlaceInContainer.Goal.RED, x=0.04)
    target.partial = True
    server = _container_operation_server([target])
    server._vision_detector_masks = {
        'place_in_container': SceneObservation.CONTAINERS_HSV}
    feedback = []
    server._feedback = lambda *args: feedback.append(args[-1])
    server._release_in_container = lambda *args: ('ok', 4, args[1])

    _message, _location, pose = server._execute_place_in_container(
        _container_goal(PlaceInContainer.Goal.RED))

    assert pose.pose.position.x == pytest.approx(0.04)
    assert any('centro da parte visível' in message for message in feedback)




def test_missing_container_does_not_start_release():
    server = _container_operation_server([])
    released = []
    server._release_in_container = lambda *args: released.append(args)

    with pytest.raises(ObjectNotFound):
        server._execute_place_in_container(
            _container_goal(PlaceInContainer.Goal.RED)
        )
    assert released == []


def test_nearest_same_color_container_is_selected():
    farther = _container_detection(
        PlaceInContainer.Goal.RED, x=0.18, y=-0.22)
    nearest = _container_detection(
        PlaceInContainer.Goal.RED, x=0.03, y=-0.16)
    other_color = _container_detection(
        PlaceInContainer.Goal.BLUE, x=0.01, y=-0.05)
    server = _container_operation_server([farther, other_color, nearest])
    released = []
    server._release_in_container = lambda *args: released.append(args) or (
        'ok', ManipulationResult.LOCATION_DESTINATION, args[1]
    )

    _message, _location, pose = server._execute_place_in_container(
        _container_goal(PlaceInContainer.Goal.RED)
    )

    assert len(released) == 1
    assert pose.pose.position.x == pytest.approx(nearest.pose.position.x)
    assert pose.pose.position.y == pytest.approx(nearest.pose.position.y)


@pytest.mark.parametrize('invalid_field', ['x', 'y', 'z'])
def test_container_invalid_geometry_does_not_start_release(invalid_field):
    detection = _container_detection(PlaceInContainer.Goal.BLUE)
    if invalid_field == 'x':
        detection.pose.position.x = float('nan')
    elif invalid_field == 'y':
        detection.pose.position.y = float('inf')
    else:
        detection.pose.position.z = float('nan')
    server = _container_operation_server([detection])
    released = []
    server._release_in_container = lambda *args: released.append(args)

    with pytest.raises(PerceptionUnavailable, match='posição inválida'):
        server._execute_place_in_container(
            _container_goal(PlaceInContainer.Goal.BLUE)
        )
    assert released == []


def test_hsv_container_release_uses_top_height_in_arm_base_frame():
    detection = _container_detection(PlaceInContainer.Goal.BLUE)
    detection.pose.position.z = 0.076  # floor-to-arm offset already applied
    release = ManipulationServer._container_release_pose(
        detection, (0.0, 0.0, 0.015))
    assert release.pose.position.z == pytest.approx(0.091)


def test_hsv_partial_container_deposits_at_visible_center():
    target = _container_detection(PlaceInContainer.Goal.BLUE,
                                  x=0.19085, y=-0.23576, z=0.026)
    target.partial = True
    target.observation_count = 34
    server = _container_operation_server([target])
    feedback = []
    releases = []
    server._feedback = lambda *args: feedback.append(args[-1])
    server._release_in_container = lambda *args: releases.append(args[1]) or (
        'ok', 4, args[1])

    _message, _location, pose = server._execute_place_in_container(
        _container_goal(PlaceInContainer.Goal.BLUE, 5.0))

    assert len(releases) == 1
    assert pose.pose.position.x == pytest.approx(0.19085)
    assert pose.pose.position.y == pytest.approx(-0.23576)
    assert pose.pose.position.z == pytest.approx(0.096)  # top + profile offset
    assert any('centro da parte visível' in message for message in feedback)


def test_shelf_deposit_uses_fixed_high_state_then_releases_and_returns_to_observation():
    server = _operation_only_server()
    profile = _cartesian_profile()
    from dataclasses import replace
    server._profiles = SimpleNamespace(placements={
        'shelf': replace(
            profile, name='shelf', strategy='named_state',
            named_state='place_on_shelf_high'),
    }, pickup_profile=lambda name: SimpleNamespace(observation_state='observe_shelf'))
    events = []
    server._feedback = lambda *_args: None
    server._arm_state = lambda state, _description: events.append(('arm', state))
    server._gripper = lambda state, _description: events.append(('gripper', state))
    server._record_effect = lambda location: events.append(('effect', location))
    server._safe = lambda _loaded: pytest.fail('Depósito na prateleira não deve retornar a home')
    server._transfer_state = lambda _description: events.append(('arm', 'detect_apriltags'))

    message, location = server._execute_place_on_shelf(
        SimpleNamespace(request=PlaceOnShelf.Goal()))

    assert location == ManipulationResult.LOCATION_DESTINATION
    assert events == [
        ('arm', 'place_on_shelf_high'), ('gripper', 'open'),
        ('effect', ManipulationResult.LOCATION_DESTINATION), ('arm', 'observe_shelf'),
    ]


@pytest.mark.parametrize('alignment', [False, True])
@pytest.mark.parametrize('tag_z', [0.02, 0.10, 0.24])
@pytest.mark.parametrize('front', [False, True])
@pytest.mark.parametrize('height_cm', [12.5, 20.0])
@pytest.mark.parametrize('tag_yaw, rotated_xy, release_yaw', [
    (0.0, (0.03, -0.04), 15.0),
    (90.0, (0.04, 0.03), 15.0),
    (-90.0, (0.04, -0.03), 15.0),
    (180.0, (-0.03, -0.04), 15.0),
    (30.0, (0.03 * math.sqrt(3) / 2 + 0.02,
            0.015 - 0.04 * math.sqrt(3) / 2), 45.0),
    (40.0, (0.03 * math.cos(math.radians(40)) + 0.04 * math.sin(math.radians(40)),
            0.03 * math.sin(math.radians(40)) - 0.04 * math.cos(math.radians(40))), -35.0),
])
def test_precision_table_rotates_tag_offset_and_uses_fixed_table_z(
    alignment, tag_z, height_cm, tag_yaw, rotated_xy, release_yaw, front,
):
    from interfaces.action import PlaceOnPrecisionTable
    server = _operation_only_server()
    profile = replace(
        _cartesian_profile(), name='precision_table', strategy='tag_relative', tcp_release_offset_cm=-1.25,
        calibrated_reference=True, reference_offset_xyz=(0.03, -0.04, 0.05),
        yaw_offset_deg=15.0,
    )
    server._profiles = SimpleNamespace(
        placements={'precision_table': profile,
                    'precision_table_front': replace(
                        profile, name='precision_table_front',
                        reference_offset_xyz=(0.06, -0.08, 0.09), tcp_release_offset_cm=2.1)},
        pickup_profile=lambda _: SimpleNamespace(observation_state='detect_apriltags'),
    )
    server._arm_state = lambda *_: None
    server.get_parameter = lambda _: SimpleNamespace(value=2.0)
    detected = []
    server._analyze_for_operation = lambda *args, **kwargs: ([], [], None)
    server._motion = SimpleNamespace(pose_da_april_tag=lambda tags, tag, duration: (
        detected.append(tag) or (0.01, -0.22, tag_z, tag_yaw)))
    releases = []
    server._release_at_pose = lambda handle, action, pose, prof, destination: releases.append((pose, prof))
    server._release_front_at_pose = lambda *args: (
        releases.append((args[2], args[3])) if front else pytest.fail('Depósito frontal inesperado'))
    if front:
        server._release_at_pose = lambda *_: pytest.fail('Depósito vertical inesperado')
    goal = PlaceOnPrecisionTable.Goal(
        reference_tag_id=42, require_alignment=alignment, ws_height_cm=height_cm,
        use_front_place=front)
    if alignment:
        with pytest.raises(PickRecoveryRequired) as error:
            server._execute_place_on_precision_table(SimpleNamespace(request=goal))
        assert error.value.detected_pose.pose.position.x == pytest.approx(0.01)
        result = server._make_result(
            PlaceOnPrecisionTable, SimpleNamespace(abort=lambda: None),
            ManipulationResult.MOTION_FAILED, str(error.value),
            failure=error.value,
        )
        assert result.recovery_reason == PlaceOnPrecisionTable.Result.RECOVERY_ALIGNMENT_REQUIRED
        assert result.has_detected_pose is True
        assert result.detected_pose == error.value.detected_pose
        assert result.outcome.effect_known is True
        assert not releases
    else:
        server._execute_place_on_precision_table(SimpleNamespace(request=goal))
        pose, used_profile = releases[0]
        assert used_profile is server._profiles.placements[
            'precision_table_front' if front else 'precision_table']
        assert pose.header.frame_id == 'arm_base_link'
        assert pose.pose.position.x == pytest.approx(0.01 + rotated_xy[0] * (2 if front else 1))
        assert pose.pose.position.y == pytest.approx(-0.22 + rotated_xy[1] * (2 if front else 1))
        assert pose.pose.position.z == pytest.approx(-0.097 + (height_cm + (2.1 if front else -1.25)) / 100.0)
        from so_arm_101_moveit_config.restricoes import criar_pose
        expected = criar_pose(0, 0, 0, release_yaw)
        assert pose.pose.orientation == expected.pose.orientation
    assert detected == [42]



@pytest.mark.parametrize('tag_yaw', [-180.0, -135.0, -90.0, -30.0, 0.0, 30.0, 90.0, 135.0, 180.0])
@pytest.mark.parametrize('tag_xy', [(.1, -.22), (-.1, -.22), (.1, .22), (-.1, .22)])
@pytest.mark.parametrize('offset_y', [.065, -.065])
def test_pp_positive_y_selects_nearer_perpendicular_side(tag_yaw, tag_xy, offset_y):
    server = _operation_only_server()
    profile = replace(
        _cartesian_profile(), name='precision_table', strategy='tag_relative',
        tcp_release_offset_cm=0.0, calibrated_reference=True,
        reference_offset_xyz=(0.0, offset_y, 0.0),
    )
    server._profiles = SimpleNamespace(
        placements={'precision_table': profile},
        pickup_profile=lambda _: SimpleNamespace(observation_state='detect_apriltags'),
    )
    server._arm_state = lambda *_: None
    server.get_parameter = lambda _: SimpleNamespace(value=2.0)
    server._analyze_for_operation = lambda *args, **kwargs: ([], [], None)
    server._motion = SimpleNamespace(
        pose_da_april_tag=lambda *_: (*tag_xy, .02, tag_yaw))
    releases = []
    server._release_at_pose = lambda *args: releases.append(args[2])
    server._execute_place_on_precision_table(SimpleNamespace(
        request=PlaceOnPrecisionTable.Goal(reference_tag_id=42)))
    position = releases[0].pose.position
    dx, dy = position.x - tag_xy[0], position.y - tag_xy[1]
    assert math.hypot(dx, dy) == pytest.approx(abs(offset_y))
    assert dx * math.cos(math.radians(tag_yaw)) + dy * math.sin(math.radians(tag_yaw)) == pytest.approx(0)
    distance = math.hypot(position.x, position.y)
    opposite_distance = math.hypot(tag_xy[0] - dx, tag_xy[1] - dy)
    if offset_y > 0:
        assert distance < opposite_distance
        assert distance < math.hypot(*tag_xy)
    else:
        assert distance > opposite_distance
        assert distance > math.hypot(*tag_xy)


@pytest.mark.parametrize('floor_z', [-0.097, -0.15, 0.0])
def test_pp_surface_height_converts_floor_to_arm_frame(floor_z):
    server = _operation_only_server()
    def lookup(target, source, stamp, *, timeout):
        assert target == 'arm_base_link'
        assert source == 'base_footprint'
        transform = TransformStamped()
        transform.transform.translation.z = floor_z
        return transform
    server._tf_buffer.lookup_transform = lookup
    assert server._work_surface_z_in_arm_frame(.20) == pytest.approx(.20 + floor_z)


def test_pp_surface_height_requires_floor_transform():
    server = _operation_only_server()
    def missing(*_args, **_kwargs):
        raise TransformException('missing floor TF')
    server._tf_buffer.lookup_transform = missing
    with pytest.raises(PerceptionUnavailable, match='altura da mesa PP'):
        server._work_surface_z_in_arm_frame(.20)


@pytest.mark.parametrize('height_cm, offset_cm, error', [
    (float('nan'), -1.25, ConfigurationError),
    (float('inf'), -1.25, ConfigurationError),
    (15.0, None, FeatureUnavailable),
])
def test_precision_table_rejects_invalid_height_or_missing_offset_before_motion(
    height_cm, offset_cm, error,
):
    server = _operation_only_server()
    server._profiles.placements['precision_table'] = replace(
        _cartesian_profile(), name='precision_table', strategy='tag_relative',
        calibrated_reference=True, tcp_release_offset_cm=offset_cm,
    )
    server._arm_state = lambda *_: pytest.fail('Não mover com altura inválida.')
    server._release_at_pose = lambda *_: pytest.fail('Não soltar com altura inválida.')
    with pytest.raises(error):
        server._execute_place_on_precision_table(SimpleNamespace(
            request=PlaceOnPrecisionTable.Goal(reference_tag_id=42, ws_height_cm=height_cm)))


def test_precision_table_requires_calibrated_reference():
    from interfaces.action import PlaceOnPrecisionTable
    server = _operation_only_server()
    server._profiles.placements['precision_table'] = replace(
        _cartesian_profile(), name='precision_table', strategy='tag_relative', tcp_release_offset_cm=-1.25,
        calibrated_reference=False,
    )
    with pytest.raises(FeatureUnavailable, match='precision_table'):
        server._execute_place_on_precision_table(SimpleNamespace(
            request=PlaceOnPrecisionTable.Goal(reference_tag_id=42)))


def test_precision_missing_reference_never_releases():
    from interfaces.action import PlaceOnPrecisionTable
    server = _operation_only_server()
    phases = []
    server._feedback = lambda _handle, _action, phase, *_: phases.append(phase)
    server._profiles.placements['precision_table'] = replace(
        _cartesian_profile(), name='precision_table', strategy='tag_relative', tcp_release_offset_cm=-1.25,
        calibrated_reference=True,
    )
    server._profiles.pickup_profile = lambda _: SimpleNamespace(observation_state='detect_apriltags')
    server._arm_state = lambda *_: None
    server.get_parameter = lambda _: SimpleNamespace(value=2.0)
    server._analyze_for_operation = lambda *args, **kwargs: ([], [], None)

    def missing(*args):
        raise RuntimeError('AprilTag 42 não encontrada')

    server._motion = SimpleNamespace(pose_da_april_tag=missing)
    server._release_at_pose = lambda *_: pytest.fail('Não soltar sem referência.')
    with pytest.raises(ObjectNotFound):
        server._execute_place_on_precision_table(SimpleNamespace(
            request=PlaceOnPrecisionTable.Goal(reference_tag_id=42)))
    assert phases == [ManipulationFeedback.OBSERVING]


@pytest.mark.parametrize('blocked', [False, True])
@pytest.mark.parametrize('tag_yaw, target_xy', [
    (0.0, (.1, -.16)), (90.0, (.04, -.22)),
    (-90.0, (.04, -.22)), (180.0, (.1, -.16)),
])
def test_pp_distinct_ids_never_confuse_release_target(blocked, tag_yaw, target_xy):
    from interfaces.action import PlaceOnPrecisionTable
    server = _operation_only_server()
    phases = []
    server._feedback = lambda _handle, _action, phase, *_: phases.append(phase)
    profile = replace(_cartesian_profile(), name='precision_table', strategy='tag_relative', tcp_release_offset_cm=-1.25,
                      calibrated_reference=True, reference_offset_xyz=(0.0, .06, 0.0))
    server._profiles = SimpleNamespace(placements={'precision_table': profile},
                  pickup_profile=lambda _: SimpleNamespace(observation_state='detect_apriltags'))
    server._arm_state = lambda *_: None
    server.get_parameter = lambda _: SimpleNamespace(value=2.0)
    ref = AprilTagStampedDetection()
    ref.id = 1
    ref.header.frame_id = 'arm_base_link'
    ref.pose.position.x = .1
    ref.pose.position.y = -.22
    ref.pose.position.z = .02
    obj = AprilTagStampedDetection()
    obj.id = 3
    obj.header.frame_id = 'arm_base_link'
    obj.pose.position.x = target_xy[0] if blocked else .2
    obj.pose.position.y = target_xy[1] if blocked else .2
    obj.pose.position.z = .02
    server._analyze_for_operation = lambda *args, **kwargs: ([obj, ref], [], None)
    def pose(tags, tag, duration):
        assert tags == [obj, ref]
        assert tag == ref.id
        p = next(item for item in tags if item.id == tag).pose.position
        return p.x, p.y, p.z, tag_yaw
    server._motion = SimpleNamespace(pose_da_april_tag=pose)
    releases = []
    server._release_at_pose = lambda *args: releases.append(args[2])
    goal = PlaceOnPrecisionTable.Goal(reference_tag_id=1,
              require_empty_slot=True, occupancy_radius_m=.025, held_tag_id=2)
    if blocked:
        with pytest.raises(NoFreeSpace, match='ocupada'):
            server._execute_place_on_precision_table(SimpleNamespace(request=goal))
        assert not releases
        assert phases == [ManipulationFeedback.OBSERVING]
    else:
        server._execute_place_on_precision_table(SimpleNamespace(request=goal))
        assert releases[0].pose.position.x == pytest.approx(target_xy[0])
        assert releases[0].pose.position.y == pytest.approx(target_xy[1])
        assert releases[0].pose.position.z == pytest.approx(-0.097 - .0125)
        assert phases == [ManipulationFeedback.OBSERVING, ManipulationFeedback.APPROACHING]


@pytest.mark.parametrize('use_cube_tag', [True, False])
@pytest.mark.parametrize('has_previous, visible', [(False, False), (False, True), (True, False), (True, True)])
def test_stack_missing_tag_uses_only_supplied_previous_pose(has_previous, visible, use_cube_tag):
    server = _operation_only_server()
    phases = []
    server._feedback = lambda _handle, _action, phase, *_: phases.append(phase)
    profile = replace(_cartesian_profile(), name='stack', strategy='tag_relative',
                      calibrated_reference=True, reference_offset_xyz=(0.0, 0.0, 0.02),
                      missing_tag_offset_xyz=(0.01, -0.02, 0.042))
    server._profiles = SimpleNamespace(placements={'stack': profile},
        pickup_profile=lambda _: SimpleNamespace(observation_state='detect_apriltags'))
    server._arm_state = lambda *_: None
    server.get_parameter = lambda name: SimpleNamespace(
        value=use_cube_tag if name == 'stack_use_previous_cube_tag' else 2.0)
    server._analyze_for_operation = lambda *args, **kwargs: ([], [], None)
    def detect(*args):
        assert not has_previous or use_cube_tag
        if not visible:
            raise RuntimeError('AprilTag 5 não encontrada')
        return (0.03, -0.24, 0.15, 0.0)
    server._motion = SimpleNamespace(pose_da_april_tag=detect)
    releases = []
    server._release_at_pose = lambda *args: releases.append(args[2])
    goal = StackObject.Goal(support_tag_id=5, has_previous_placed_pose=has_previous)
    goal.previous_placed_pose = _pose()
    if not has_previous and not visible:
        with pytest.raises(ObjectNotFound):
            server._execute_stack(SimpleNamespace(request=goal))
        assert not releases
        assert phases == [ManipulationFeedback.OBSERVING]
    else:
        server._execute_stack(SimpleNamespace(request=goal))
        pos = releases[0].pose.position
        expected = ((0.03, -0.24, 0.17) if visible and (use_cube_tag or not has_previous)
                    else (0.01, -0.02, 0.142))
        assert (pos.x, pos.y, pos.z) == pytest.approx(expected)
        assert goal.previous_placed_pose.pose.position.z == 0.10
        assert phases == [ManipulationFeedback.OBSERVING, ManipulationFeedback.APPROACHING]


@pytest.mark.parametrize('retreat_failed', [False, True])
def test_confirmed_fallback_pose_is_returned_for_next_stack_even_after_retreat_failure(retreat_failed):
    server = ManipulationServer.__new__(ManipulationServer)
    server._lock = threading.RLock()
    server._cancel_event = threading.Event()
    server._set_active = lambda _: None
    server._feedback = lambda *_: None
    server._gripper = lambda *_: None
    server.get_logger = lambda: SimpleNamespace(error=lambda *_: None)
    server._motion = SimpleNamespace(executar_objetivo=lambda *_: None)
    def finish():
        if retreat_failed:
            raise RuntimeError('return failed after release')
    server._return_after_placement = finish
    target = _pose()
    target.pose.position.y = -.20
    profile = replace(_cartesian_profile(), approach_height_m=0., retreat_height_m=0.)
    handle = SimpleNamespace(succeed=lambda: None, abort=lambda: None)
    result = server._run(
        PlaceOnTable, handle, 'place_on_table',
        lambda: server._release_at_pose(handle, PlaceOnTable, target, profile, 'fallback'),
        requires_moveit=False)
    assert result.outcome.effect_known
    assert result.outcome.final_object_location == ManipulationResult.LOCATION_DESTINATION
    assert result.placed_pose == target
    assert (result.outcome.code == ManipulationResult.SUCCESS) is (not retreat_failed)
    # A following operation that never releases must not inherit the old pose.
    def fail_before_release():
        raise RuntimeError('planning failed')
    next_result = server._run(PlaceOnTable, handle, 'place_on_table', fail_before_release,
                              requires_moveit=False)
    assert next_result.placed_pose.header.frame_id == ''


@pytest.mark.parametrize('y,valid', [(-0.31, False), (-0.30, True), (-0.10, True), (-0.09, False)])
def test_container_y_bounds_gate_motion(y, valid):
    server = _container_operation_server([_container_detection(PlaceInContainer.Goal.RED, y=y)])
    releases = []
    server._release_in_container = lambda *args: releases.append(args) or ('ok', 4, args[1])
    if valid:
        server._execute_place_in_container(_container_goal(PlaceInContainer.Goal.RED))
    else:
        with pytest.raises(NoFreeSpace, match='faixa Y'):
            server._execute_place_in_container(_container_goal(PlaceInContainer.Goal.RED))
    assert len(releases) == int(valid)


def test_container_selects_reachable_match_before_nearest_distance():
    unreachable = _container_detection(PlaceInContainer.Goal.RED, x=0.0, y=-0.05)
    reachable = _container_detection(PlaceInContainer.Goal.RED, x=0.1, y=-0.20)
    server = _container_operation_server([unreachable, reachable])
    server._release_in_container = lambda *args: ('ok', 4, args[1])
    _, _, pose = server._execute_place_in_container(_container_goal(PlaceInContainer.Goal.RED))
    assert pose.pose.position.y == -0.20


@pytest.mark.parametrize('bounds', [(0.0, 0.0), (-0.1, -0.3), (float('nan'), 0.0), (0.0, float('inf'))])
def test_container_rejects_invalid_y_configuration(bounds):
    server = _container_operation_server([])
    server.get_parameter = lambda name: SimpleNamespace(value=bounds[0] if name.endswith('min_m') else bounds[1])
    with pytest.raises(ConfigurationError):
        server._container_y_bounds()


def test_container_y_filter_includes_release_offset():
    server = _container_operation_server([_container_detection(PlaceInContainer.Goal.RED, y=-0.29)])
    server._profiles.placements['container'] = replace(
        server._profiles.placements['container'], reference_offset_xyz=(0.0, -0.02, 0.07))
    server._release_in_container = lambda *args: pytest.fail('out-of-range target sent')
    with pytest.raises(NoFreeSpace):
        server._execute_place_in_container(_container_goal(PlaceInContainer.Goal.RED))


@pytest.mark.parametrize('left,right,expected_min,expected_max', [
    (0.0, 0.0, -0.28, 0.28),
    (1.0, 1.0, -0.28, 0.28),
    (0.20, 0.0, -0.28, 0.10),
    (0.0, 0.25, -0.15, 0.28),
    (0.20, 0.25, -0.15, 0.10),
    (0.05, 1.0, -0.28, -0.05),
])
def test_table_wall_limits_only_shrink_search(left, right, expected_min, expected_max):
    profile = _search_profile(
        search_x_min_m=-0.28, search_x_max_m=0.28, lateral_wall_margin_m=0.10)
    request = SimpleNamespace(left_wall_distance_m=left, right_wall_distance_m=right)
    bounded = ManipulationServer._table_profile_with_wall_limits(profile, request)
    assert bounded.search_x_min_m == pytest.approx(expected_min)
    assert bounded.search_x_max_m == pytest.approx(expected_max)
    assert profile.search_x_min_m == -0.28
    assert profile.search_x_max_m == 0.28
    candidates = ManipulationServer._table_search_candidates(bounded)
    assert all(expected_min - 1e-9 <= x <= expected_max + 1e-9 for x, _y in candidates)


def test_table_wall_limits_can_be_disabled():
    profile = _search_profile(lateral_wall_margin_m=0.0)
    request = SimpleNamespace(left_wall_distance_m=0.01, right_wall_distance_m=0.01)
    assert ManipulationServer._table_profile_with_wall_limits(profile, request) is profile


def test_table_wall_limits_reject_empty_region():
    with pytest.raises(NoFreeSpace):
        ManipulationServer._table_profile_with_wall_limits(
            _search_profile(lateral_wall_margin_m=0.10),
            SimpleNamespace(left_wall_distance_m=0.05, right_wall_distance_m=0.05))


def test_table_fallback_cannot_bypass_wall_margin():
    server = _operation_only_server()
    server._profiles = SimpleNamespace(placements={
        'table': _search_profile(lateral_wall_margin_m=0.10)})
    server._release_at_pose = lambda *_args: pytest.fail('unsafe release')
    goal = PlaceOnTable.Goal()
    goal.ws_height_cm = 12.5
    goal.use_fallback_pose = True
    goal.left_wall_distance_m = 0.05
    with pytest.raises(NoFreeSpace, match='fallback'):
        server._execute_place_on_table(SimpleNamespace(request=goal))
