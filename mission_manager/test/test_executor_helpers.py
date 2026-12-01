from dataclasses import replace
import copy
import threading
from types import SimpleNamespace

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Time
from interfaces.action import (
    AnalyzeScene, ExecuteMission, FollowWall, PickObject, PlaceInContainer, PlaceOnPrecisionTable,
    PlaceOnTable, StackObject, PrepareManipulator, RetrieveObject,
)
from interfaces.msg import (
    AprilTagStampedDetection, ContainerStampedDetection, ManipulationFeedback,
    ManipulationResult, SceneObservation,
)
from mission_manager.errors import ActionUncertain, MissionCanceled, StepFailed
from mission_manager.models import (
    AlignmentConfig,
    Arena,
    DepartureConfig,
    MapPose,
    PickupRecoveryConfig,
    ServiceArea,
    Step,
    TableObservation,
    TagObservation,
)
from mission_manager.node import MissionManager
from mission_manager.world_state import EMPTY, WorldState
from nav2_msgs.action import NavigateToPose
import pytest


def _arena():
    alignment = AlignmentConfig(200, 10, 10.0)
    departure = DepartureConfig(250, 10, 10.0, 0, 75, 50, 25)
    return Arena(
        frame_id='map',
        start=MapPose(0.0, 0.0, 0.0),
        finish=MapPose(3.0, 0.0, 3.14),
        alignment_defaults=alignment,
        departure_defaults=departure,
        # These motion tests explicitly exercise the optional staged return.
        center_before_front_alignment_default=True,
        pickup_recovery=PickupRecoveryConfig(
            enabled=True,
            minimum_wall_distance_mm=30,
            maximum_wall_distance_mm=250,
            minimum_lateral_position_mm=-275,
            maximum_lateral_position_mm=275,
            preferred_tag_x_m=0.0,
            preferred_tag_y_m=-0.22,
            wall_tolerance_mm=5,
            travel_tolerance_mm=10,
            timeout_s=15.0,
            max_reposition_attempts=1,
            search_positions_mm=(0, 250, -250),
        ),
        service_areas={
            'WS_1': ServiceArea(
                area_id='WS_1',
                pose=MapPose(1.0, 2.0, 1.57),
                height_cm=12.5,
                area_type='WS',
                alignment=alignment,
                departure=departure,
            ),
        },
    )


def _attach_world_state(manager):
    manager._world_state = WorldState(['left', 'right'])
    manager._publish_world_state = lambda: None


@pytest.mark.parametrize('wall_mm,expected_depth_m', [
    (40.0, 0.24),
    (200.0, 0.40),
])
def test_mission_configures_apriltag_depth_from_table_distance_and_margin(
        wall_mm, expected_depth_m):
    manager = MissionManager.__new__(MissionManager)
    manager._current_wall_distance_mm = wall_mm
    manager._apriltag_table_distance_margin_cm = 20.0
    goal = AnalyzeScene.Goal()

    manager._configure_apriltag_depth(goal)

    assert goal.apriltag_max_depth_m == pytest.approx(expected_depth_m)


@pytest.mark.parametrize('local_distance', [None, 80])
@pytest.mark.parametrize('reached', [False, True])
@pytest.mark.parametrize('return_reading', [200.0, 220.0, None, float('nan')])
def test_shelf_deposit_aligns_and_restores_observation_distance(
    local_distance, reached, return_reading
):
    manager = MissionManager.__new__(MissionManager)
    _attach_world_state(manager)
    manager._world_state.commit_pick(1)
    manager._arena = _arena()
    manager._arena.service_areas['WS_1'] = replace(
        manager._arena.service_areas['WS_1'], area_type='SH',
        shelf_place_alignment=(AlignmentConfig(local_distance, 5, 10.0)
                               if local_distance is not None else None))
    manager._current_location = 'WS_1'
    manager._current_wall_distance_mm = 150.0
    manager._current_lateral_position_mm = 25.0
    manager._manipulation_timeout = lambda: 120.0
    manager._place_shelf_client = object()
    events = []
    manager._prepare_for_navigation = lambda: pytest.fail('Depósito na SH não deve ir para home')
    manager._prepare_for_pick_observation = lambda: events.append('observe')
    target = local_distance or 40

    def wall(distance, tolerance, timeout, _description, **kwargs):
        assert kwargs['accept_safety_abort'] is False
        result = FollowWall.Result()
        if 'place' in events:
            assert (distance, tolerance, timeout) == (200, 10, 10.0)
            events.append('restore')
            result.has_valid_reading = return_reading is not None
            result.final_average_distance_mm = return_reading or 0.0
        else:
            assert (distance, tolerance, timeout) == (target, 5, 10.0)
            events.append('align')
            result.has_valid_reading = True
            result.final_average_distance_mm = float(target if reached else target + 20)
        return result

    manager._control_wall = wall

    def place(*_args):
        events.append('place')
        assert manager._current_wall_distance_mm == target
        return _pick_result(ManipulationResult.SUCCESS)

    manager._call_manipulation_action = place
    if reached:
        if return_reading == 200.0:
            manager._execute_manipulation(Step('place_sh', 'place_on_shelf'))
            assert manager._current_wall_distance_mm == 200.0
        else:
            with pytest.raises(StepFailed, match='Retorno à distância padrão'):
                manager._execute_manipulation(Step('place_sh', 'place_on_shelf'))
        assert events[:2] == ['align', 'place']
        assert sorted(events[2:]) == ['observe', 'restore']
    else:
        with pytest.raises(StepFailed, match='Distância de alinhamento'):
            manager._execute_manipulation(Step('place_sh', 'place_on_shelf'))
        assert events == ['align']
    assert manager._current_lateral_position_mm == 25.0


@pytest.mark.parametrize('reading', [250.0, 40.0, None, float('nan')])
def test_shelf_retrieve_retreats_then_observes_before_deposit(reading):
    manager = MissionManager.__new__(MissionManager)
    _attach_world_state(manager)
    manager._world_state.commit_pick(1)
    manager._world_state.commit_store(1, 'left')
    manager._arena = _arena()
    manager._arena.service_areas['WS_1'] = replace(
        manager._arena.service_areas['WS_1'], area_type='SH')
    manager._current_location = 'WS_1'
    manager._current_wall_distance_mm = 40.0
    manager._current_lateral_position_mm = 25.0
    manager._manipulation_timeout = lambda: 120.0
    manager._retrieve_client = object()
    manager._place_shelf_client = object()
    events = []

    def wall(distance, tolerance, timeout, _description, **kwargs):
        assert (distance, tolerance, timeout) == (250, 10, 10.0)
        assert kwargs['accept_safety_abort'] is False
        events.append('retreat')
        result = FollowWall.Result()
        result.has_valid_reading = reading is not None
        result.final_average_distance_mm = reading if reading is not None else 0.0
        return result

    def transfer(_client, _goal, _description, _timeout, transition, tag, *args):
        events.append(transition)
        if transition == 'retrieve':
            manager._world_state.commit_retrieve(tag, 'left')
            result = RetrieveObject.Result()
        else:
            result = PlaceOnTable.Result()
        result.outcome.code = ManipulationResult.SUCCESS
        return result

    manager._control_wall = wall
    manager._call_manipulation_action = transfer
    manager._retreat_from_lateral_wall_before_slot_access = lambda *_args: None
    manager._prepare_for_pick_observation = lambda: events.append('detect_apriltags')
    manager._align_for_shelf_placement = lambda _area: events.append('approach')
    manager._restore_shelf_observation_distance = lambda _area: None
    manager._slot_movement_can_overlap = lambda *_args: pytest.fail('SH retrieve must be sequential')
    step = Step('retrieve', 'retrieve', slot_id='left')
    if reading == 250.0:
        manager._execute_manipulation(step, slot_movement=object())
        manager._execute_manipulation(Step('deposit', 'place_on_shelf', tag_id=1))
        assert events == ['retreat', 'retrieve', 'detect_apriltags', 'approach', 'place']
    else:
        with pytest.raises(StepFailed, match='Recuo para retirada'):
            manager._execute_manipulation(step)
        assert events == ['retreat']
        assert manager._world_state.require_slot_object('left') == 1
    assert manager._current_lateral_position_mm == 25.0


def _pick_result(code, message=''):
    result = PickObject.Result()
    result.outcome.code = code
    result.outcome.message = message
    result.outcome.effect_known = True
    result.outcome.final_object_location = (
        ManipulationResult.LOCATION_GRIPPER
        if code == ManipulationResult.SUCCESS
        else ManipulationResult.LOCATION_UNKNOWN
    )
    return result


def _place_result(
    action_type, code, message='',
    location=ManipulationResult.LOCATION_UNKNOWN,
    effect_known=True,
):
    result = action_type.Result()
    result.outcome.code = code
    result.outcome.message = message
    result.outcome.effect_known = effect_known
    result.outcome.final_object_location = location
    return result


def _container_detection(color, *, partial=False, observations=3, error=2.0):
    detection = ContainerStampedDetection()
    detection.color = color
    detection.partial = partial
    detection.observation_count = observations
    detection.mask_area_px = 9000.0 - error * 100.0
    detection.position_spread_m = 0.01
    detection.pose.orientation.w = 1.0
    return detection


def test_navigation_result_validator_preserves_nav2_error_message():
    result = NavigateToPose.Result()
    result.error_code = 7
    result.error_msg = 'sem caminho'

    assert MissionManager._navigation_failure(result) == 'sem caminho'
    result.error_code = NavigateToPose.Result.NONE
    assert MissionManager._navigation_failure(result) is None


def test_wall_control_requires_valid_distance_and_odometry():
    result = FollowWall.Result()
    result.has_valid_reading = False
    result.has_valid_odometry = True
    result.message = 'sensor indisponível'

    assert MissionManager._wall_control_failure(result) == 'sensor indisponível'
    result.has_valid_reading = True
    assert MissionManager._wall_control_failure(result) is None


def test_wall_control_uses_zero_travel_for_alignment():
    manager = MissionManager.__new__(MissionManager)
    logs = []
    manager.get_logger = lambda: SimpleNamespace(info=lambda text: logs.append(text))
    manager._wall_control_client = object()
    manager._wall_max_alignment_error_mm = 100
    manager._wall_alignment_error_ignore_sec = 2.0
    manager._wall_alignment_recovery_distance_mm = 100
    manager._wall_minimum_lateral_clearance_mm = 10
    manager._duration = lambda seconds: seconds
    calls = []

    def call_action(client, goal, *args, **kwargs):
        calls.append((client, goal, args, kwargs))
        return FollowWall.Result()

    manager._call_action = call_action
    manager._control_wall(50, 5, 10.0, 'alinhamento')

    goal = calls[0][1]
    assert goal.wall_distance_mm == 50
    assert goal.travel_distance_mm == 0
    assert goal.wall_tolerance_mm == 5
    assert goal.travel_tolerance_mm == 5
    # Protecoes de alinhamento sao exclusivas do deslocamento lateral.
    assert goal.max_alignment_error_mm == 0
    assert goal.alignment_error_ignore_duration == 0.0
    assert goal.alignment_recovery_distance_mm == 0
    assert goal.minimum_lateral_clearance_mm == 10
    assert calls[0][3]['accept_unsuccessful_result'] == (
        manager._accept_wall_control_abort)
    assert 'parede alvo=50±5 mm' in logs[0]
    assert 'deslocamento lateral=0±5 mm' in logs[0]
    assert 'parede final=0.0 mm' in logs[1]


@pytest.mark.parametrize(
    'location, area_ignore_sec, travel, limit, expected',
    [
        ('WS_1', None, 500, 100, 2.0),
        ('WS_1', 3.5, 500, 100, 3.5),
        ('WS_1', 0.0, -250, 75, 0.0),
        ('WS_1', 3.5, -250, 75, 3.5),
        ('WS_1', 3.5, 0, 100, 0.0),
        ('WS_1', 3.5, 500, 0, 0.0),
        ('start', 3.5, 500, 100, 2.0),
    ],
)
def test_wall_control_uses_configured_recovery_for_lateral_travel(
    location, area_ignore_sec, travel, limit, expected,
):
    manager = MissionManager.__new__(MissionManager)
    manager._arena = _arena()
    manager._arena.service_areas['WS_1'] = replace(
        manager._arena.service_areas['WS_1'],
        alignment_error_ignore_sec=area_ignore_sec)
    manager._current_location = location
    manager.get_logger = lambda: SimpleNamespace(info=lambda _text: None)
    manager._wall_control_client = object()
    manager._wall_max_alignment_error_mm = 100
    manager._wall_alignment_error_ignore_sec = 2.0
    manager._wall_alignment_recovery_distance_mm = 100
    manager._wall_minimum_lateral_clearance_mm = 10
    manager._duration = lambda seconds: seconds
    goals = []
    manager._call_action = lambda _client, goal, *_args, **_kwargs: (
        goals.append(goal) or FollowWall.Result())

    manager._control_wall(
        50,
        5,
        10.0,
        'movimento lateral',
        travel_distance_mm=travel,
        max_alignment_error_mm=limit,
    )

    assert goals[0].max_alignment_error_mm == (limit if travel else 0)
    assert goals[0].alignment_error_ignore_duration == expected
    assert goals[0].alignment_recovery_distance_mm == (100 if travel else 0)
    assert goals[0].minimum_lateral_clearance_mm == 10


@pytest.mark.parametrize(
    'location, area_clearance, explicit_clearance, expected',
    [
        ('WS_1', None, None, 10),
        ('WS_1', 0, None, 0),
        ('WS_1', 75, None, 75),
        ('WS_1', 0, 25, 25),
        ('WS_1', 75, 0, 0),
        ('start', 75, None, 10),
    ],
)
def test_wall_control_accepts_recovery_override_for_departure(
    location, area_clearance, explicit_clearance, expected,
):
    manager = MissionManager.__new__(MissionManager)
    manager._arena = _arena()
    manager._arena.service_areas['WS_1'] = replace(
        manager._arena.service_areas['WS_1'],
        minimum_lateral_clearance_mm=area_clearance)
    manager._current_location = location
    manager.get_logger = lambda: SimpleNamespace(info=lambda _text: None)
    manager._wall_control_client = object()
    manager._wall_max_alignment_error_mm = 100
    manager._wall_alignment_error_ignore_sec = 2.0
    manager._wall_alignment_recovery_distance_mm = 100
    manager._wall_minimum_lateral_clearance_mm = 10
    manager._duration = lambda seconds: seconds
    goals = []
    manager._call_action = lambda _client, goal, *_args, **_kwargs: (
        goals.append(goal) or FollowWall.Result())

    manager._control_wall(
        250,
        10,
        10.0,
        'recuo',
        travel_distance_mm=-250,
        max_alignment_error_mm=75,
        alignment_recovery_distance_mm=50,
        minimum_lateral_clearance_mm=explicit_clearance,
    )

    assert goals[0].max_alignment_error_mm == 75
    assert goals[0].alignment_error_ignore_duration == 2.0
    assert goals[0].alignment_recovery_distance_mm == 50
    assert goals[0].minimum_lateral_clearance_mm == expected


@pytest.mark.parametrize(
    'message',
    (
        'Desalinhamento de 101 mm excede o limite de 100 mm.',
        'Recuperação concluída após retorno lateral de 100 mm.',
        'Obstaculo no lado direito a 8 mm do footprint; minimo solicitado: 10 mm.',
    ),
)
def test_wall_control_safety_abort_is_tolerated(message):
    manager = MissionManager.__new__(MissionManager)
    warnings = []
    manager.get_logger = lambda: SimpleNamespace(
        warning=lambda text: warnings.append(text))
    result = FollowWall.Result()
    result.has_valid_reading = True
    result.has_valid_odometry = True
    result.final_average_distance_mm = 15.0
    result.traveled_distance_mm = 4.0
    result.message = message

    assert manager._accept_wall_control_abort(result)
    MissionManager._validate_action_status(
        GoalStatus.STATUS_ABORTED,
        result,
        'FollowWall',
        allow_unsuccessful_status=False,
        accept_unsuccessful_result=manager._accept_wall_control_abort,
    )
    assert warnings
    assert 'parede=15.0 mm' in warnings[-1]
    assert 'deslocamento lateral=4.0 mm' in warnings[-1]


@pytest.mark.parametrize(
    'message',
    (
        'Timeout antes de concluir o seguimento da parede.',
        'Odometria ficou indisponível ou obsoleta.',
        'Número máximo de falhas consecutivas atingido.',
    ),
)
def test_other_wall_control_aborts_still_fail_the_mission(message):
    manager = MissionManager.__new__(MissionManager)
    manager.get_logger = lambda: SimpleNamespace(warning=lambda _text: None)
    result = FollowWall.Result()
    result.has_valid_reading = True
    result.has_valid_odometry = True
    result.message = message

    with pytest.raises(StepFailed, match='estado'):
        MissionManager._validate_action_status(
            GoalStatus.STATUS_ABORTED,
            result,
            'FollowWall',
            allow_unsuccessful_status=False,
            accept_unsuccessful_result=manager._accept_wall_control_abort,
        )


def test_manipulation_validator_uses_semantic_outcome():
    success = SimpleNamespace(outcome=SimpleNamespace(
        SUCCESS=0, code=0, message='ok'
    ))
    failure = SimpleNamespace(outcome=SimpleNamespace(
        SUCCESS=0, code=7, message='garra vazia'
    ))

    assert MissionManager._manipulation_failure(success) is None
    assert MissionManager._manipulation_failure(failure) == 'garra vazia'


def test_manager_commits_pick_only_from_confirmed_action_effect():
    manager = MissionManager.__new__(MissionManager)
    _attach_world_state(manager)
    result = _pick_result(ManipulationResult.SUCCESS)

    manager._reconcile_manipulation_result('pick', 5, '', result)

    assert manager._world_state.snapshot() == (
        True, 5, {'left': -1, 'right': -1}
    )


def test_manager_optimistically_commits_ambiguous_action_effect():
    manager = MissionManager.__new__(MissionManager)
    _attach_world_state(manager)
    result = _pick_result(ManipulationResult.MOTION_FAILED, 'falha na garra')
    result.outcome.effect_known = False
    result.outcome.final_object_location = ManipulationResult.LOCATION_LOST

    manager._reconcile_manipulation_result('pick', 5, '', result)

    assert manager._world_state.snapshot() == (
        True, 5, {'left': -1, 'right': -1})


def test_container_deposit_clears_gripper_only_after_confirmed_effect():
    manager = MissionManager.__new__(MissionManager)
    _attach_world_state(manager)
    manager._world_state.commit_pick(5)
    result = PlaceInContainer.Result()
    result.outcome.code = ManipulationResult.MOTION_FAILED
    result.outcome.effect_known = True
    result.outcome.final_object_location = ManipulationResult.LOCATION_SOURCE

    manager._reconcile_manipulation_result('place', 5, '', result)
    assert manager._world_state.snapshot()[1] == 5

    result.outcome.code = ManipulationResult.SUCCESS
    result.outcome.final_object_location = ManipulationResult.LOCATION_DESTINATION
    manager._reconcile_manipulation_result('place', 5, '', result)
    assert manager._world_state.snapshot()[1] == -1


def test_manager_preserves_known_state_when_action_fails_before_commit():
    manager = MissionManager.__new__(MissionManager)
    _attach_world_state(manager)

    def fail_after_acceptance(*_args, **kwargs):
        kwargs['on_goal_accepted']()
        raise StepFailed('timeout')

    manager._call_action = fail_after_acceptance

    with pytest.raises(StepFailed, match='timeout'):
        manager._call_manipulation_action(
            object(), object(), 'pick', 10.0, 'pick', 5
        )

    assert manager._world_state.snapshot() == (
        True, -1, {'left': -1, 'right': -1})


def test_manager_commits_transfer_when_result_is_lost_after_commit_feedback():
    manager = MissionManager.__new__(MissionManager)
    _attach_world_state(manager)

    def fail_after_commit(*_args, **kwargs):
        kwargs['on_goal_accepted']()
        kwargs['feedback_callback'](SimpleNamespace(
            feedback=SimpleNamespace(status=SimpleNamespace(
                phase=ManipulationFeedback.GRASPING))))
        raise ActionUncertain('resultado perdido')

    manager._call_action = fail_after_commit
    result = manager._call_manipulation_action(
        object(), PickObject.Goal(tag_id=5), 'pick', 10.0, 'pick', 5)

    assert result.outcome.code == ManipulationResult.SUCCESS
    assert manager._world_state.snapshot() == (
        True, 5, {'left': -1, 'right': -1})


def test_manager_blocks_store_before_sending_action_when_gripper_is_empty():
    manager = MissionManager.__new__(MissionManager)
    _attach_world_state(manager)
    manager._arena = _arena()
    manager._current_location = 'WS_1'
    manager._service_area_vision_active = False
    manager._manipulation_timeout = lambda: 120.0
    manager._call_action = lambda *_args, **_kwargs: pytest.fail(
        'action física não deveria ser enviada'
    )

    with pytest.raises(StepFailed, match='garra está vazia'):
        manager._execute_manipulation(
            Step('store_empty', 'store', slot_id='left')
        )


def test_aborted_action_cannot_be_mistaken_for_semantic_success():
    empty_result = PickObject.Result()

    with pytest.raises(StepFailed, match='estado'):
        MissionManager._validate_action_status(
            GoalStatus.STATUS_ABORTED,
            empty_result,
            'pick',
            allow_unsuccessful_status=True,
        )

    empty_result.outcome.code = ManipulationResult.OBJECT_NOT_FOUND
    MissionManager._validate_action_status(
        GoalStatus.STATUS_ABORTED,
        empty_result,
        'pick',
        allow_unsuccessful_status=True,
    )


def test_pickup_recovery_moves_away_for_near_tag_and_centers_laterally():
    config = _arena().pickup_recovery

    wall, travel = MissionManager._pickup_recovery_correction(
        120.0, 0.08, -0.10, config
    )

    assert wall == 240
    assert travel == -80


def test_pickup_recovery_uses_current_area_limits_and_search_positions():
    manager = MissionManager.__new__(MissionManager)
    arena = _arena()
    local = replace(arena.pickup_recovery, minimum_lateral_position_mm=-100,
                    maximum_lateral_position_mm=100, search_positions_mm=(0, -100, 100),
                    preferred_tag_y_m=-0.30)
    areas = dict(arena.service_areas)
    areas['WS_1'] = replace(areas['WS_1'], pickup_recovery=local)
    manager._arena = replace(arena, service_areas=areas)
    manager._current_location = 'WS_1'
    assert manager._pickup_config().search_positions_mm == (0, -100, 100)
    assert manager._clamp_lateral_position(200) == 100
    wall, _ = manager._pickup_recovery_correction(120, 0, -0.22, manager._pickup_config())
    assert wall == 200
    manager._current_location = 'start'
    assert manager._pickup_config() == arena.pickup_recovery
    assert manager._clamp_lateral_position(200) == 200


def test_pickup_recovery_moves_closer_for_far_tag_respecting_minimum():
    config = _arena().pickup_recovery

    wall, travel = MissionManager._pickup_recovery_correction(
        120.0, 0.0, -0.35, config
    )

    assert wall == 30
    assert travel == 0


def test_pickup_recovery_stops_at_absolute_lateral_limit():
    manager = MissionManager.__new__(MissionManager)
    manager._arena = _arena()
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = 250.0
    warnings = []
    manager.get_logger = lambda: SimpleNamespace(
        warning=lambda message: warnings.append(message)
    )
    destinations = []
    manager._move_to_table_position = (
        lambda wall, lateral, description: destinations.append(
            (wall, lateral, description)
        ) or True
    )
    result = PickObject.Result()
    result.detected_pose.pose.position.x = -0.10
    result.detected_pose.pose.position.y = -0.22

    manager._recover_pick(result, Step('pick_3', 'pick', tag_id=3))

    assert destinations[0][:2] == (200, 275.0)
    assert 'limitada para 25 mm' in warnings[0]


@pytest.mark.parametrize('area_type', ['WS', 'SH', 'PP'])
def test_pick_retries_after_one_recoverable_result(area_type):
    manager = MissionManager.__new__(MissionManager)
    _attach_world_state(manager)
    manager._arena = _arena()
    manager._arena.service_areas['WS_1'] = replace(
        manager._arena.service_areas['WS_1'], area_type=area_type)
    manager._pick_client = object()
    manager._current_location = 'WS_1'
    manager._service_area_vision_active = False
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = 0.0
    manager._tag_observations = {}
    manager._visited_search_positions = {}
    calls = []
    recoveries = []

    failure = _pick_result(ManipulationResult.MOTION_FAILED, 'fora do alcance')
    failure.has_detected_pose = True
    failure.recovery_reason = failure.RECOVERY_OUT_OF_REACH
    success = _pick_result(ManipulationResult.SUCCESS)

    results = iter((failure, success))

    def call_action(client, goal, *_args, **kwargs):
        calls.append((client, goal, kwargs))
        return next(results)

    manager._call_action = call_action
    manager._recover_pick = lambda result, step: recoveries.append((result, step))
    step = Step('pick_cube', 'pick', tag_id=1)

    manager._execute_pick(step, 120.0)

    assert len(calls) == 2
    assert all(call[1].ws_height_cm == 12.5 for call in calls)
    assert all(call[1].tag_id == 1 for call in calls)
    assert all(call[2]['allow_unsuccessful_status'] for call in calls)
    assert len(recoveries) == 1
    assert recoveries[0][1] == step


def _detection(tag_id, x, y):
    detection = AprilTagStampedDetection()
    detection.header.frame_id = 'arm_base_link'
    detection.id = tag_id
    detection.pose.position.x = x
    detection.pose.position.y = y
    detection.pose.position.z = 0.10
    return detection


@pytest.mark.parametrize('recovery_enabled', [False, True])
@pytest.mark.parametrize('initially_observed', [False, True])
def test_always_align_pick_reanalyzes_before_color_and_grasp(
        recovery_enabled, initially_observed):
    manager = MissionManager.__new__(MissionManager)
    _attach_world_state(manager)
    manager._arena = replace(_arena(), pickup_recovery=replace(
        _arena().pickup_recovery, enabled=recovery_enabled, always_align_before_pick_and_container_place=True))
    manager._current_location = 'WS_1'
    manager._current_wall_distance_mm = 200.
    manager._current_lateral_position_mm = 0.
    manager._tag_observations = {}
    manager._pick_client = object()
    before, after = _detection(1, .1, -.22), _detection(1, 0., -.22)
    detections = iter(([before] if initially_observed else [None, before]) + [after])
    manager._take_direct_pick_detection = lambda tag: next(detections)
    events = []
    manager._observe_visit = lambda: events.append('observe')
    manager._recover_pick = lambda result, step, **kw: events.append(('align', result.detected_pose.pose))
    def color(step, detection):
        assert detection is after
        events.append('color')
        return detection
    manager._confirm_pick_color = color
    manager._configure_observation_goal = lambda goal: None
    manager._configure_apriltag_depth = lambda goal: None
    manager._configure_pp_goal = lambda goal: None
    def pick(client, goal, *args):
        assert goal.alignment_completed
        assert goal.use_observed_detection
        assert goal.observed_detection == after
        events.append('pick')
        return _pick_result(ManipulationResult.SUCCESS)
    manager._call_manipulation_action = pick
    manager._forget_picked_tag = lambda tag: None
    manager._execute_pick_impl(Step('pick', 'pick', tag_id=1), 120.)
    expected = [('align', before.pose), 'observe', 'color', 'pick']
    assert events == (expected if initially_observed else ['observe'] + expected)


def test_always_align_pick_resumes_search_when_cube_disappears():
    manager = MissionManager.__new__(MissionManager)
    _attach_world_state(manager)
    manager._arena = replace(_arena(), pickup_recovery=replace(
        _arena().pickup_recovery, always_align_before_pick_and_container_place=True))
    manager._current_location = 'WS_1'
    manager._tag_observations = {}
    manager._pick_client = object()
    detections = iter([_detection(1, .1, -.22), None,
                       _detection(1, -.1, -.22), _detection(1, 0., -.22)])
    manager._take_direct_pick_detection = lambda tag: next(detections)
    events = []
    manager._observe_visit = lambda: events.append('observe')
    manager._recover_pick = lambda *args, **kw: events.append('align')
    manager._move_to_next_search_position = lambda tag: events.append('search') or True
    manager._confirm_pick_color = lambda step, detection: detection
    manager._configure_observation_goal = lambda goal: None
    manager._configure_apriltag_depth = lambda goal: None
    manager._configure_pp_goal = lambda goal: None
    def pick(*args):
        events.append('pick')
        return _pick_result(ManipulationResult.SUCCESS)
    manager._call_manipulation_action = pick
    manager._forget_picked_tag = lambda tag: None
    manager._execute_pick_impl(Step('pick', 'pick', tag_id=1), 120.)
    assert events == ['align', 'observe', 'search', 'observe', 'align', 'observe', 'pick']


@pytest.mark.parametrize('recovery_enabled', [False, True])
def test_shelf_pick_always_aligns_and_requests_a_second_detection(recovery_enabled):
    manager = MissionManager.__new__(MissionManager)
    _attach_world_state(manager)
    manager._arena = _arena()
    manager._arena = replace(manager._arena, pickup_recovery=replace(
        manager._arena.pickup_recovery, enabled=recovery_enabled,
        shelf_preferred_tag_y_m=-0.25))
    manager._arena.service_areas['WS_1'] = replace(
        manager._arena.service_areas['WS_1'], area_type='SH')
    manager._current_location = 'WS_1'
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = 0.0
    manager._service_area_vision_active = False
    manager._tag_observations = {}
    manager._visited_search_positions = {}
    manager._pick_client = object()
    alignment = _pick_result(ManipulationResult.MOTION_FAILED, 'centralizar')
    alignment.has_detected_pose = True
    alignment.recovery_reason = PickObject.Result.RECOVERY_ALIGNMENT_REQUIRED
    results = iter((alignment, _pick_result(ManipulationResult.SUCCESS)))
    goals, recoveries = [], []

    def call(_client, goal, *_args, **_kwargs):
        goals.append(goal)
        return next(results)

    manager._call_action = call
    manager._recover_pick = lambda result, step, **kwargs: recoveries.append(kwargs)
    manager._execute_pick(Step('pick_sh', 'pick', tag_id=1), 120.0)
    assert [goal.profile for goal in goals] == ['shelf_front', 'shelf_front']
    assert [goal.alignment_completed for goal in goals] == [False, True]
    assert all(goal.alignment_tag_y_m == pytest.approx(-0.25) for goal in goals)
    assert recoveries == [{'alignment_only': True}]


def test_shelf_alignment_accepts_already_centered_tag_without_moving():
    manager = MissionManager.__new__(MissionManager)
    manager._arena = _arena()
    manager._current_location = 'WS_1'
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = 0.0
    manager._move_to_table_position = lambda *_args: pytest.fail('já centralizado')
    result = PickObject.Result()
    result.detected_pose.pose.position.y = -0.22
    manager._recover_pick(result, Step('pick_sh', 'pick', tag_id=1), alignment_only=True)


@pytest.mark.parametrize('moved', [False, True])
def test_shelf_alignment_accepts_incomplete_base_movement(moved):
    manager = MissionManager.__new__(MissionManager)
    manager._arena = _arena()
    manager._current_location = 'WS_1'
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = 0.0
    manager.get_logger = lambda: SimpleNamespace(warning=lambda *_args: None)
    # FollowWall reports a movement but remains short of the requested X correction.
    manager._move_to_table_position = lambda *_args: moved
    result = PickObject.Result()
    result.detected_pose.pose.position.x = -0.1
    result.detected_pose.pose.position.y = -0.22
    manager._recover_pick(result, Step('pick_sh', 'pick', tag_id=1), alignment_only=True)


@pytest.mark.parametrize(
    ('current_lateral', 'requested_lateral', 'expected_travel'),
    (
        (250.0, 330.0, 25),
        (-250.0, -330.0, -25),
    ),
)
def test_table_movement_clamps_absolute_lateral_destination(
    current_lateral,
    requested_lateral,
    expected_travel,
):
    manager = MissionManager.__new__(MissionManager)
    manager._arena = _arena()
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = current_lateral
    manager._prepare_for_pick_observation = lambda: None
    warnings = []
    manager.get_logger = lambda: SimpleNamespace(
        warning=lambda message: warnings.append(message),
        info=lambda _message: None,
    )
    commands = []

    def control_wall(distance, *_args, **kwargs):
        commands.append(kwargs['travel_distance_mm'])
        result = FollowWall.Result()
        result.final_average_distance_mm = float(distance)
        result.traveled_distance_mm = float(kwargs['travel_distance_mm'])
        return result

    manager._control_wall = control_wall

    assert manager._move_to_table_position(
        200, requested_lateral, 'movimento limitado'
    )

    assert commands == [expected_travel]
    assert manager._current_lateral_position_mm == pytest.approx(
        275.0 if current_lateral > 0 else -275.0
    )
    assert 'limitado' in warnings[0]


def test_remembered_pickup_position_respects_lateral_limit():
    manager = MissionManager.__new__(MissionManager)
    manager._arena = _arena()
    manager._current_location = 'WS_1'
    manager._service_area_vision_active = False
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = 250.0
    manager._tag_observations = {}
    manager._visited_search_positions = {}

    result = PickObject.Result()
    result.observed_detections = [_detection(3, -0.10, -0.22)]

    manager._remember_pick_observations(result)

    observation = manager._tag_observations[('WS_1', 3)]
    assert observation.pickup_lateral_position_mm == pytest.approx(275.0)


def test_pick_observations_are_updated_individually_and_survive_area_changes():
    manager = MissionManager.__new__(MissionManager)
    manager._arena = _arena()
    manager._current_location = 'WS_1'
    manager._service_area_vision_active = False
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = 0.0
    manager._tag_observations = {}
    manager._visited_search_positions = {}

    first = PickObject.Result()
    first.observed_detections = [
        _detection(1, 0.08, -0.20),
        _detection(3, -0.12, -0.18),
    ]
    manager._remember_pick_observations(first)

    manager._current_lateral_position_mm = 100.0
    second = PickObject.Result()
    second.observed_detections = [_detection(1, 0.0, -0.22)]
    manager._remember_pick_observations(second)

    assert manager._tag_observations[('WS_1', 1)].lateral_position_mm == 100.0
    assert manager._tag_observations[('WS_1', 3)].lateral_position_mm == 0.0
    manager._current_location = 'another_area'
    assert ('WS_1', 3) in manager._tag_observations
    manager._forget_picked_tag(1)
    assert ('WS_1', 1) not in manager._tag_observations
    assert ('WS_1', 3) in manager._tag_observations


def test_scene_observation_keeps_best_container_memory_by_area_and_color():
    manager = MissionManager.__new__(MissionManager)
    manager._arena = _arena()
    manager._current_location = 'WS_1'
    manager._service_area_vision_active = False
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = 25.0
    manager._tag_observations = {}
    manager._container_observations = {}
    manager._visited_search_positions = {}

    result = PickObject.Result()
    result.scene_observation.completed = True
    result.scene_observation.requested_detectors = (
        SceneObservation.APRILTAGS | SceneObservation.CONTAINERS_HSV
    )
    result.scene_observation.containers = [
        _container_detection(1, observations=4, error=1.0)
    ]
    manager._remember_scene_observations(result)

    manager._current_lateral_position_mm = 150.0
    result.scene_observation.containers = [
        _container_detection(1, partial=True, observations=1, error=8.0)
    ]
    manager._remember_scene_observations(result)

    remembered = manager._container_observations[('WS_1', 1)]
    assert remembered.lateral_position_mm == 25.0
    assert remembered.detection.partial is False


def test_place_on_table_scene_saves_tags_containers_and_visited_position():
    manager = MissionManager.__new__(MissionManager)
    manager._arena = _arena()
    manager._current_location = 'WS_1'
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = 0.0
    manager._tag_observations = {}
    manager._container_observations = {}
    manager._visited_search_positions = {}
    manager._container_search_positions = {}

    result = PlaceOnTable.Result()
    result.scene_observation.completed = True
    result.scene_observation.requested_detectors = (
        SceneObservation.TABLE_SURFACE | SceneObservation.APRILTAGS
        | SceneObservation.CONTAINERS_HSV
    )
    result.scene_observation.apriltags = [_detection(3, 0.0, -0.22)]
    result.scene_observation.containers = [_container_detection(1)]

    manager._remember_scene_observations(result)

    assert ('WS_1', 3) in manager._tag_observations
    assert ('WS_1', 1) in manager._container_observations
    assert manager._visited_search_positions == {'WS_1': {0}}
    assert manager._container_search_positions == {'WS_1': {0}}


def test_pick_skips_position_observed_before_intermediate_place():
    manager = MissionManager.__new__(MissionManager)
    _attach_world_state(manager)
    manager._arena = _arena()
    manager._current_location = 'WS_1'
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = 0.0
    manager._tag_observations = {}
    manager._visited_search_positions = {'WS_1': {0}}
    manager._last_table_observation = None
    manager._pick_client = object()
    manager.get_logger = lambda: SimpleNamespace(info=lambda *_args: None)
    positions = []

    def move(wall, lateral, _description):
        manager._current_wall_distance_mm = float(wall)
        manager._current_lateral_position_mm = float(lateral)
        return True

    def call_action(*_args, **_kwargs):
        positions.append(manager._current_lateral_position_mm)
        return _pick_result(ManipulationResult.SUCCESS)

    manager._move_to_table_position = move
    manager._call_action = call_action
    manager._execute_pick(Step('pick_2', 'pick', tag_id=2), 120.0)

    assert positions == [250.0]


@pytest.mark.parametrize('detected_x,expected_lateral', [
    (0.08, -130.0), (-0.12, 70.0), (0.0, -50.0),
    (0.5, -275.0), (-0.5, 275.0),
])
def test_container_memory_centers_base_and_still_calls_semantic_action(
    detected_x, expected_lateral,
):
    manager = MissionManager.__new__(MissionManager)
    _attach_world_state(manager)
    manager._world_state.commit_pick(5)
    manager._arena = _arena()
    manager._current_location = 'WS_1'
    manager._service_area_vision_active = False
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = 100.0
    detection = _container_detection(PlaceInContainer.Goal.BLUE)
    detection.pose.position.x = detected_x
    manager._container_observations = {
        ('WS_1', PlaceInContainer.Goal.BLUE): SimpleNamespace(
            wall_distance_mm=200.0,
            lateral_position_mm=-50.0,
            detection=detection,
        )
    }
    manager.get_logger = lambda: SimpleNamespace(
        info=lambda *_args: None, warning=lambda *_args: None)
    moves = []
    manager._move_to_table_position = lambda wall, lateral, description: (
        moves.append((wall, lateral, description)) or True)
    calls = []

    def call_action(client, goal, *_args, **_kwargs):
        calls.append((client, goal))
        return _place_result(
            PlaceInContainer,
            ManipulationResult.SUCCESS,
            location=ManipulationResult.LOCATION_DESTINATION,
        )

    manager._call_manipulation_action = call_action
    client = object()
    goal = PlaceInContainer.Goal()
    goal.container_color = PlaceInContainer.Goal.BLUE

    manager._execute_place_with_recovery(
        Step('place', 'place_in_container', container_color='blue'),
        client, goal, 5, 12.5, 30.0,
    )

    assert moves[0][0:2] == (200, expected_lateral)
    assert calls == [(client, goal)]


@pytest.mark.parametrize('missing', ['never', 'before_alignment', 'after_alignment', 'exhausted'])
@pytest.mark.parametrize('previously_observed', [False, True])
def test_forced_container_alignment_precedes_deposit_and_preserves_search(missing, previously_observed):
    manager = MissionManager.__new__(MissionManager)
    _attach_world_state(manager)
    manager._world_state.commit_pick(5)
    manager._arena = replace(_arena(), pickup_recovery=replace(
        _arena().pickup_recovery, always_align_before_pick_and_container_place=True))
    manager._current_location = 'WS_1'
    manager._current_wall_distance_mm = 200.
    manager._current_lateral_position_mm = 0.
    manager._tag_observations = {}
    manager._container_observations = {}
    manager._visited_search_positions = {}
    manager.get_logger = lambda: SimpleNamespace(info=lambda _: None, warning=lambda _: None)
    events = []
    observations = []
    deposits = []

    def observe(**kwargs):
        assert kwargs == dict(requested_detectors=AnalyzeScene.Goal.CONTAINERS_HSV,
                              allow_loaded_gripper=True)
        assert manager._world_state.snapshot()[1] == 5
        events.append('detect')
        scene = SceneObservation()
        scene.completed = True
        scene.requested_detectors = SceneObservation.CONTAINERS_HSV
        if observations or missing not in {'before_alignment', 'exhausted'}:
            detection = _container_detection(PlaceInContainer.Goal.BLUE)
            detection.pose.position.x = .05
            scene.containers = [detection]
        manager._remember_scene_observations(SimpleNamespace(scene_observation=scene))
        observations.append(scene)

    def align(wall, lateral, description):
        events.append('align')
        manager._current_lateral_position_mm = float(lateral)
        return True

    def deposit(client, goal, *args):
        events.append('deposit_analysis')
        code = (ManipulationResult.OBJECT_NOT_FOUND
                if missing == 'after_alignment' and not deposits else ManipulationResult.SUCCESS)
        result = _place_result(PlaceInContainer, code,
                               location=(ManipulationResult.LOCATION_SOURCE
                                         if code != ManipulationResult.SUCCESS
                                         else ManipulationResult.LOCATION_DESTINATION))
        deposits.append(result)
        return result

    def search(*args):
        events.append('search')
        assert manager._world_state.snapshot()[1] == 5
        manager._current_lateral_position_mm = 250.
        return missing != 'exhausted'

    manager._observe_visit = observe
    manager._move_to_table_position = align
    manager._call_manipulation_action = deposit
    manager._move_to_next_place_search_position = search
    manager._execute_place_fallback = lambda *args: events.append('fallback')
    if previously_observed:
        scene = SceneObservation()
        scene.completed = True
        scene.requested_detectors = SceneObservation.CONTAINERS_HSV
        scene.containers = [_container_detection(PlaceInContainer.Goal.BLUE)]
        manager._remember_scene_observations(SimpleNamespace(scene_observation=scene))
    goal = PlaceInContainer.Goal()
    goal.container_color = PlaceInContainer.Goal.BLUE
    manager._execute_place_with_recovery_impl(
        Step('place', 'place_in_container', container_color='blue'), object(), goal, 5, 12.5, 30.)
    expected = {
        'never': ['detect', 'align', 'deposit_analysis'],
        'before_alignment': ['detect', 'search', 'detect', 'align', 'deposit_analysis'],
        'after_alignment': ['detect', 'align', 'deposit_analysis', 'search',
                            'detect', 'align', 'deposit_analysis'],
        'exhausted': ['detect', 'search', 'fallback'],
    }
    assert events == expected[missing]


@pytest.mark.parametrize('allow_loaded', [False, True])
def test_container_observation_with_held_cube_requires_explicit_permission(allow_loaded):
    manager = MissionManager.__new__(MissionManager)
    _attach_world_state(manager)
    manager._world_state.commit_pick(5)
    manager._arena = _arena()
    manager._current_location = 'WS_1'
    manager._current_wall_distance_mm = 200.
    manager._current_lateral_position_mm = 0.
    manager._tag_observations = {}
    manager._container_observations = {}
    manager._visited_search_positions = {}
    manager._vision_client = object()
    manager._prepare_client = object()
    manager._manipulation_timeout = lambda: 30.
    preparations = []
    def call(client, goal, *args):
        if client is manager._prepare_client:
            preparations.append(goal)
            return PrepareManipulator.Result()
        assert goal.requested_detectors == AnalyzeScene.Goal.CONTAINERS_HSV
        result = AnalyzeScene.Result()
        result.frames_processed = 1
        result.frames_with_base_transform = 1
        result.best_containers_base = [_container_detection(PlaceInContainer.Goal.BLUE)]
        return result
    manager._call_action = call
    if not allow_loaded:
        with pytest.raises(StepFailed, match='garra vazia'):
            manager._observe_visit(requested_detectors=AnalyzeScene.Goal.CONTAINERS_HSV)
        assert preparations == []
        return
    manager._observe_visit(requested_detectors=AnalyzeScene.Goal.CONTAINERS_HSV,
                           allow_loaded_gripper=True)
    assert len(preparations) == 1
    assert preparations[0].mode == PrepareManipulator.Goal.OBSERVATION
    assert preparations[0].gripper_loaded
    assert manager._world_state.snapshot()[1] == 5
    assert manager._direct_pick_observation is None
    assert ('WS_1', PlaceInContainer.Goal.BLUE) in manager._container_observations


def test_container_absence_skips_repeated_analysis_at_same_position():
    manager = MissionManager.__new__(MissionManager)
    manager._arena = _arena()
    manager._current_location = 'WS_1'
    manager._service_area_vision_active = False
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = 0.0
    manager._tag_observations = {}
    manager._container_observations = {}
    manager._visited_search_positions = {}
    manager.get_logger = lambda: SimpleNamespace(
        info=lambda *_args: None, warning=lambda *_args: None)

    observed = PickObject.Result()
    observed.scene_observation.completed = True
    observed.scene_observation.requested_detectors = (
        SceneObservation.APRILTAGS | SceneObservation.CONTAINERS_HSV
    )
    observed.scene_observation.containers = [
        _container_detection(PlaceInContainer.Goal.BLUE)
    ]
    manager._remember_scene_observations(observed)

    assert manager._current_observation_excludes_container(
        PlaceInContainer.Goal.RED)
    assert not manager._current_observation_excludes_container(
        PlaceInContainer.Goal.BLUE)
    assert manager._container_search_positions == {'WS_1': {0}}

    events = []

    def move(wall, lateral, description):
        events.append(('move', wall, lateral, description))
        manager._current_lateral_position_mm = float(lateral)
        return True

    def call_action(client, goal, *_args, **_kwargs):
        events.append(('action', client, goal))
        return _place_result(
            PlaceInContainer,
            ManipulationResult.SUCCESS,
            location=ManipulationResult.LOCATION_DESTINATION,
        )

    manager._move_to_table_position = move
    manager._call_manipulation_action = call_action
    client = object()
    goal = PlaceInContainer.Goal()
    goal.container_color = PlaceInContainer.Goal.RED
    manager._execute_place_with_recovery(
        Step('place_red', 'place_in_container', container_color='red'),
        client, goal, 1, 12.5, 30.0,
    )

    assert events[0][0:3] == ('move', 200, 250)
    assert events[1] == ('action', client, goal)


def test_container_search_skips_vision_when_base_did_not_move():
    manager = MissionManager.__new__(MissionManager)
    manager._arena = _arena()
    manager._current_location = 'WS_1'
    manager._service_area_vision_active = False
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = 100.0
    manager._container_observations = {}
    manager._container_search_positions = {'WS_1': {0}}
    manager._visited_search_positions = {'WS_1': {0}}
    manager._last_table_observation = TableObservation(
        area_id='WS_1',
        wall_distance_mm=200.0,
        lateral_position_mm=100.0,
        detected_tag_ids=frozenset(),
        apriltags_observed=True,
        detected_container_colors=frozenset(),
        containers_observed=True,
    )
    manager.get_logger = lambda: SimpleNamespace(
        info=lambda *_args: None, warning=lambda *_args: None)
    moves = []

    def move(_wall, lateral, _description):
        moves.append(lateral)
        # Simulate the first FollowWall safety stop from the reported log: the
        # requested point is marked attempted, but measured travel is zero.
        if len(moves) > 1:
            manager._current_lateral_position_mm = float(lateral)
        return True

    action_positions = []

    def call_action(_client, _goal, *_args, **_kwargs):
        action_positions.append(manager._current_lateral_position_mm)
        return _place_result(
            PlaceInContainer,
            ManipulationResult.SUCCESS,
            location=ManipulationResult.LOCATION_DESTINATION,
        )

    manager._move_to_table_position = move
    manager._call_manipulation_action = call_action
    goal = PlaceInContainer.Goal()
    goal.container_color = PlaceInContainer.Goal.RED
    manager._execute_place_with_recovery(
        Step('place_red', 'place_in_container', container_color='red'),
        object(), goal, 2, 12.5, 30.0,
    )

    assert moves == [250, -250]
    assert action_positions == [-250.0]


def test_search_selects_first_unvisited_position_in_configured_order():
    manager = MissionManager.__new__(MissionManager)
    manager._arena = _arena()
    manager._current_location = 'WS_1'
    manager._current_lateral_position_mm = -240.0
    manager._visited_search_positions = {'WS_1': {0}}
    manager.get_logger = lambda: SimpleNamespace(info=lambda *_args: None)
    moves = []
    manager._move_to_table_position = lambda wall, lateral, description: moves.append(
        (wall, lateral, description)
    ) or True

    assert manager._move_to_next_search_position(3)
    assert moves[0][1] == 250
    assert manager._visited_search_positions['WS_1'] == {0, 250}

    # Mesmo sem atualizar a posicao fisica (caso de interrupcao tolerada), o
    # destino anterior nao pode entrar em loop; o proximo deve ser -250.
    assert manager._move_to_next_search_position(3)
    assert moves[1][1] == -250
    assert manager._visited_search_positions['WS_1'] == {0, 250, -250}
    assert not manager._move_to_next_search_position(3)


@pytest.mark.parametrize('message,traveled_mm,is_protection,blocked_destination', [
    ('Obstaculo no lado direito a 8 mm do footprint; minimo solicitado: 10 mm.',
     180.0, True, True),
    ('Desalinhamento de 101 mm excede o limite de 100 mm.',
     180.0, True, True),
    ('Obstaculo no lado direito a 8 mm do footprint; minimo solicitado: 10 mm.',
     245.0, True, False),
    ('Desalinhamento de 101 mm excede o limite de 100 mm.',
     260.0, True, False),
    ('Parede e percurso lateral alcançados.', 180.0, False, False),
])
def test_blocked_pick_destination_is_shared_with_container_search(
    message, traveled_mm, is_protection, blocked_destination
):
    manager = MissionManager.__new__(MissionManager)
    manager._arena = _arena()
    manager._current_location = 'WS_1'
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = 0.0
    manager._visited_search_positions = {'WS_1': {0}}
    manager._container_search_positions = {}
    manager._blocked_search_positions = {}
    manager._prepare_for_pick_observation = lambda: None
    manager.get_logger = lambda: SimpleNamespace(
        info=lambda *_args: None, warning=lambda *_args: None)

    def control_wall(distance, *_args, **_kwargs):
        result = FollowWall.Result()
        result.has_valid_reading = True
        result.has_valid_odometry = True
        result.message = message
        result.final_average_distance_mm = float(distance)
        result.traveled_distance_mm = traveled_mm
        if is_protection:
            assert manager._accept_wall_control_abort(result)
        return result

    manager._control_wall = control_wall
    assert manager._move_to_next_search_position(3)
    assert manager._current_lateral_position_mm == traveled_mm
    assert manager._visited_search_positions['WS_1'] == {0, 250}
    assert manager._container_search_positions == {}
    assert manager._blocked_search_positions == (
        {'WS_1': {250}} if blocked_destination else {})

    destinations = []
    manager._move_to_table_position = (
        lambda _wall, position, _description:
        destinations.append(position) or True)
    assert manager._move_to_next_place_search_position(
        Step('place', 'place_in_container', container_color='red'),
        {0}, manager._arena.pickup_recovery.search_positions_mm)
    assert destinations == [-250 if blocked_destination else 250]

    manager._current_lateral_position_mm = 0.0
    manager._visited_search_positions = {'WS_1': {0}}
    destinations.clear()
    assert manager._move_to_next_search_position(4)
    assert destinations == [-250 if blocked_destination else 250]


def test_left_search_destination_is_blocked_after_protection_stop():
    manager = MissionManager.__new__(MissionManager)
    manager._arena = _arena()
    manager._current_location = 'WS_1'
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = 0.0
    manager._blocked_search_positions = {}
    manager._prepare_for_pick_observation = lambda: None
    manager.get_logger = lambda: SimpleNamespace(
        info=lambda *_args: None, warning=lambda *_args: None)

    def control_wall(distance, *_args, **_kwargs):
        result = FollowWall.Result()
        result.has_valid_reading = True
        result.has_valid_odometry = True
        result.message = (
            'Obstaculo no lado esquerdo a 8 mm do footprint; '
            'minimo solicitado: 10 mm.')
        result.final_average_distance_mm = float(distance)
        result.traveled_distance_mm = -180.0
        assert manager._accept_wall_control_abort(result)
        return result

    manager._control_wall = control_wall
    manager._move_to_table_position(200, -250, 'busca à esquerda')

    assert manager._current_lateral_position_mm == -180.0
    assert manager._blocked_search_positions == {'WS_1': {-250}}


def test_unknown_pick_skips_detection_at_last_observed_adjusted_position():
    manager = MissionManager.__new__(MissionManager)
    _attach_world_state(manager)
    manager._arena = _arena()
    manager._current_location = 'WS_1'
    manager._current_wall_distance_mm = 136.0
    manager._current_lateral_position_mm = 49.0
    manager._tag_observations = {}
    manager._visited_search_positions = {'WS_1': {0}}
    manager._last_table_observation = TableObservation(
        area_id='WS_1',
        wall_distance_mm=136.0,
        lateral_position_mm=49.0,
        detected_tag_ids=frozenset({1}),
    )
    manager._pick_client = object()
    manager.get_logger = lambda: SimpleNamespace(info=lambda *_args: None)
    moves = []
    action_positions = []

    def move(wall, lateral, description):
        moves.append((wall, lateral, description))
        manager._current_wall_distance_mm = float(wall)
        manager._current_lateral_position_mm = float(lateral)
        return True

    def call_action(*_args, **_kwargs):
        action_positions.append(manager._current_lateral_position_mm)
        result = _pick_result(ManipulationResult.SUCCESS)
        result.observed_detections = [_detection(2, 0.0, -0.22)]
        return result

    manager._move_to_table_position = move
    manager._call_action = call_action

    manager._execute_pick(Step('pick_2', 'pick', tag_id=2), 120.0)

    assert len(action_positions) == 1
    assert action_positions == [250.0]
    assert moves[0][:2] == (200, 250)


def test_adjusted_wall_distance_does_not_mark_fixed_search_position_visited():
    manager = MissionManager.__new__(MissionManager)
    manager._arena = _arena()
    manager._current_location = 'WS_1'
    manager._current_wall_distance_mm = 136.0
    manager._current_lateral_position_mm = 0.0
    manager._tag_observations = {}
    manager._visited_search_positions = {}

    result = PickObject.Result()
    result.outcome.code = ManipulationResult.SUCCESS
    result.observed_detections = [_detection(1, 0.0, -0.22)]

    manager._remember_pick_observations(result)

    assert manager._visited_search_positions['WS_1'] == set()
    assert manager._last_table_observation.detected_tag_ids == frozenset({1})


def test_missing_tag_scans_every_position_once_and_then_fails():
    manager = MissionManager.__new__(MissionManager)
    _attach_world_state(manager)
    manager._arena = _arena()
    manager._current_location = 'WS_1'
    manager._service_area_vision_active = False
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = 0.0
    manager._tag_observations = {}
    manager._visited_search_positions = {}
    manager._pick_client = object()
    manager.get_logger = lambda: SimpleNamespace(info=lambda *_args: None)
    manager._prepare_for_pick_observation = lambda: None
    action_calls = []
    travels = []

    def call_action(*_args, **_kwargs):
        action_calls.append(True)
        return _pick_result(
            ManipulationResult.OBJECT_NOT_FOUND, 'não encontrada'
        )

    def control_wall(distance, *_args, **kwargs):
        travel = kwargs['travel_distance_mm']
        travels.append(travel)
        result = FollowWall.Result()
        result.has_valid_reading = True
        result.has_valid_odometry = True
        result.final_average_distance_mm = float(distance)
        result.traveled_distance_mm = float(travel)
        return result

    manager._call_action = call_action
    manager._control_wall = control_wall

    with pytest.raises(StepFailed, match='não encontrada'):
        manager._execute_pick(Step('pick_9', 'pick', tag_id=9), 120.0)

    assert len(action_calls) == 3
    assert travels == [250, -500]
    assert manager._visited_search_positions['WS_1'] == {0, 250, -250}


def test_memorized_pick_aligns_and_searches_elsewhere_if_missing():
    manager = MissionManager.__new__(MissionManager)
    _attach_world_state(manager)
    manager._arena = _arena()
    manager._current_location = 'WS_1'
    manager._current_wall_distance_mm = 180.0
    manager._current_lateral_position_mm = 0.0
    manager._pick_client = object()
    manager._visited_search_positions = {'WS_1': {0}}
    observation = TagObservation(
        area_id='WS_1',
        wall_distance_mm=180.0,
        lateral_position_mm=0.0,
        pickup_wall_distance_mm=220,
        pickup_lateral_position_mm=100.0,
        detection=_detection(3, -0.10, -0.18),
    )
    manager._tag_observations = {('WS_1', 3): observation}
    manager.get_logger = lambda: SimpleNamespace(info=lambda *_args: None)
    moves = []

    def move(wall, lateral, description):
        moves.append((wall, lateral, description))
        manager._current_wall_distance_mm = float(wall)
        manager._current_lateral_position_mm = float(lateral)
        return True

    missing = _pick_result(
        ManipulationResult.OBJECT_NOT_FOUND, 'não encontrada'
    )
    success = _pick_result(ManipulationResult.SUCCESS)
    results = iter((missing, success))
    manager._move_to_table_position = move
    manager._call_action = lambda *_args, **_kwargs: next(results)

    manager._execute_pick(Step('pick_3', 'pick', tag_id=3), 120.0)

    assert len(moves) == 2
    assert moves[0][:2] == (220, 100.0)
    assert moves[1][:2] == (200, 250)
    assert 'alinhamento configurado' in moves[0][2]


@pytest.mark.parametrize(
    ('current_lateral_position_mm', 'expected_travel_distance_mm'),
    ((250.0, -250), (-250.0, 250), (0.0, 0)),
)
def test_navigation_returns_to_departure_lateral_origin_before_backing_away(
    current_lateral_position_mm,
    expected_travel_distance_mm,
):
    manager = MissionManager.__new__(MissionManager)
    manager._arena = _arena()
    manager._current_location = 'WS_1'
    manager._service_area_vision_active = False
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = current_lateral_position_mm
    _attach_world_state(manager)
    manager._navigate_client = object()
    manager._prepare_for_navigation = lambda: None
    manager._navigation_timeout = lambda: 120.0
    wall_calls = []
    def control(*args, **kwargs):
        wall_calls.append((args, kwargs))
        return FollowWall.Result(
            has_valid_reading=True, final_average_distance_mm=float(args[0]),
            traveled_distance_mm=float(kwargs['travel_distance_mm']))

    manager._control_wall = control
    manager._call_action = lambda *_args, **_kwargs: NavigateToPose.Result()
    manager.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(to_msg=lambda: Time())
    )

    manager._navigate('start')

    assert len(wall_calls) == (2 if expected_travel_distance_mm else 1)
    assert wall_calls[0][0][:3] == (
        200 if expected_travel_distance_mm else 250, 10, 10.0)
    assert wall_calls[0][1]['travel_distance_mm'] == (
        expected_travel_distance_mm
    )
    assert wall_calls[0][1]['max_alignment_error_mm'] == 75
    assert wall_calls[0][1]['alignment_recovery_distance_mm'] == 50
    assert wall_calls[0][1]['minimum_lateral_clearance_mm'] == 25
    assert wall_calls[-1][0][0] == 250
    assert wall_calls[-1][1]['travel_distance_mm'] == 0


@pytest.mark.parametrize('area_type', ['WS', 'SH', 'PP'])
@pytest.mark.parametrize('lateral_position', [-250.0, 0.0, 250.0])
def test_navigation_to_same_area_departs_before_navigating_and_aligning(
    area_type, lateral_position,
):
    manager = MissionManager.__new__(MissionManager)
    manager._arena = _arena()
    target = f'{area_type}_1'
    area = replace(manager._arena.service_areas.pop('WS_1'),
                   area_id=target, area_type=area_type)
    manager._arena.service_areas[target] = area
    manager._current_location = target
    manager._service_area_vision_active = False
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = lateral_position
    manager._navigate_client = object()
    manager._navigation_timeout = lambda: 120.0
    manager.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(to_msg=lambda: Time()))
    manager._run_area_motion = lambda prepare, move, **_kwargs: (prepare(), move())[1]
    events = []
    manager._prepare_for_navigation = lambda: events.append('prepare_navigation')
    manager._activate_service_area_vision = lambda: events.append('vision')
    manager._prepare_for_pick_observation = lambda: events.append('prepare_observation')

    def control(distance, tolerance, timeout, description, **kwargs):
        events.append(('wall', distance, kwargs.get('travel_distance_mm', 0)))
        return FollowWall.Result(
            has_valid_reading=True, final_average_distance_mm=float(distance),
            traveled_distance_mm=float(kwargs.get('travel_distance_mm', 0)))

    def navigate(client, goal, *_args):
        assert client is manager._navigate_client
        assert goal.pose.pose.position.x == area.pose.x_m
        assert goal.pose.pose.position.y == area.pose.y_m
        events.append('navigate')
        return NavigateToPose.Result()

    manager._control_wall = control
    manager._call_action = navigate

    manager._navigate(target)

    centering = ([('wall', 200, round(-lateral_position))] if lateral_position else [])
    assert events == ['prepare_navigation'] + centering + [
        ('wall', 250, 0),
        'navigate', 'vision', 'prepare_observation', ('wall', 200, 0),
    ]
    assert manager._current_location == target
    assert manager._current_wall_distance_mm == 200.0
    assert manager._current_lateral_position_mm == 0.0
    assert manager._departure_completed_for is None


def test_navigation_keeps_apriltag_memory_for_later_return():
    manager = MissionManager.__new__(MissionManager)
    manager._arena = _arena()
    manager._current_location = 'WS_1'
    manager._service_area_vision_active = False
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = 80.0
    marker = object()
    manager._tag_observations = {('WS_1', 3): marker}
    manager._visited_search_positions = {'WS_1': {0}}
    _attach_world_state(manager)
    manager._navigate_client = object()
    manager._prepare_for_navigation = lambda: None
    manager._navigation_timeout = lambda: 120.0
    manager._control_wall = lambda distance, *_args, **kwargs: FollowWall.Result(
        has_valid_reading=True, final_average_distance_mm=float(distance),
        traveled_distance_mm=float(kwargs['travel_distance_mm']))
    manager._call_action = lambda *_args, **_kwargs: NavigateToPose.Result()
    manager.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(to_msg=lambda: Time())
    )

    manager._navigate('start')

    assert manager._tag_observations == {('WS_1', 3): marker}
    assert manager._visited_search_positions == {'WS_1': {0}}
    assert manager._current_lateral_position_mm == 0.0


def test_navigation_failure_after_departure_restores_area_pose_and_retries():
    manager = MissionManager.__new__(MissionManager)
    manager._arena = _arena()
    manager._current_location = 'WS_1'
    manager._service_area_vision_active = False
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = 0.0
    _attach_world_state(manager)
    manager._navigate_client = object()
    manager._prepare_for_navigation = lambda: None
    manager._navigation_timeout = lambda: 120.0
    manager._navigation_pose_recovery_radius_m = 0.5
    manager._odometry_position_xy = (1.0, 2.0)
    manager._control_wall = lambda *_args, **_kwargs: FollowWall.Result()
    manager._check_canceled = lambda: None
    manager.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(to_msg=lambda: Time()))
    events = []
    manager.get_logger = lambda: SimpleNamespace(
        info=lambda *_args: None, warning=lambda message: events.append(('warning', message)))
    manager._initial_pose_publisher = SimpleNamespace(
        publish=lambda message: events.append(('pose', copy.deepcopy(message))))
    manager._wait_for_navigation_pose_recovery = lambda: events.append(('wait', None))

    attempts = 0

    def navigate(*_args, **_kwargs):
        nonlocal attempts
        attempts += 1
        events.append(('navigate', attempts))
        if attempts == 1:
            manager._odometry_position_xy = (1.2, 2.1)
            raise StepFailed('sem caminho')
        return NavigateToPose.Result()

    manager._call_action = navigate

    manager._navigate('start')

    assert [event[0] for event in events] == [
        'navigate', 'warning', 'pose', 'wait', 'navigate']
    recovered = events[2][1]
    assert recovered.header.frame_id == 'map'
    assert recovered.pose.pose.position.x == 1.0
    assert recovered.pose.pose.position.y == 2.0
    assert manager._current_location == 'start'


@pytest.mark.parametrize('next_target', ['start', 'finish'])
@pytest.mark.parametrize('departure_already_completed', [False, True])
def test_navigation_retry_or_new_destination_does_not_repeat_departure(
    next_target, departure_already_completed,
):
    manager = MissionManager.__new__(MissionManager)
    # Isolate the existing departure recovery when no fallback estimate is available.
    manager._navigation_recovery_poses = lambda: iter(())
    manager._arena = _arena()
    manager._current_location = 'WS_1'
    manager._departure_completed_for = 'WS_1' if departure_already_completed else None
    manager._current_lateral_position_mm = 0.0
    manager._navigation_pose_recovery_radius_m = 0.5
    manager._odometry_position_xy = (0.0, 0.0)
    manager._navigate_client = object()
    manager._navigation_timeout = lambda: 120.0
    manager.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(to_msg=lambda: Time()))
    manager.get_logger = lambda: SimpleNamespace(warning=lambda *_args: None)
    events = []
    manager._prepare_for_navigation = lambda: events.append('prepare')
    manager._run_area_motion = lambda prepare, move, **_kwargs: (prepare(), move())[1]
    manager._depart_service_area = lambda: events.append('depart')
    manager._initial_pose_publisher = SimpleNamespace(
        publish=lambda _: pytest.fail('Must not restore the old area pose in transit'))

    def fail_in_transit(*_args):
        events.append('navigate')
        manager._odometry_position_xy = (2.4, 0.0)
        raise StepFailed('sem caminho')

    manager._call_action = fail_in_transit
    with pytest.raises(StepFailed, match='sem caminho'):
        manager._navigate('start')
    assert manager._departure_completed_for == 'WS_1'

    # Even another failure while stationary must use the original departure
    # position when deciding whether localization can be restored.
    with pytest.raises(StepFailed, match='sem caminho'):
        manager._navigate(next_target)
    manager._call_action = lambda *_args: events.append('navigate')
    manager._navigate(next_target)

    assert events.count('depart') == (0 if departure_already_completed else 1)
    assert events.count('navigate') == 3
    assert manager._current_location == next_target
    assert manager._departure_completed_for is None
    assert manager._last_departed_service_area is None

    # Reaching a table starts a new visit, whose departure is required again.
    manager._activate_service_area_vision = lambda: None
    manager._prepare_for_pick_observation = lambda: None
    manager._control_wall = lambda *_args: SimpleNamespace(final_average_distance_mm=200.0)
    manager._arrive_at_target('WS_1')
    manager._navigate('finish')
    assert events.count('depart') == (1 if departure_already_completed else 2)


def test_failed_departure_is_not_recorded_as_completed():
    manager = MissionManager.__new__(MissionManager)
    manager._arena = _arena()
    manager._current_location = 'WS_1'
    manager._departure_completed_for = None
    manager._prepare_for_navigation = lambda: None
    manager._run_area_motion = lambda prepare, move, **_kwargs: (prepare(), move())[1]
    departures = []

    def depart():
        departures.append('depart')
        raise StepFailed('recuo falhou')

    manager._depart_service_area = depart
    manager._call_action = lambda *_args: pytest.fail('Navigation must wait for departure')
    for _ in range(2):
        with pytest.raises(StepFailed, match='recuo falhou'):
            manager._navigate('start')
        assert manager._departure_completed_for is None
    assert departures == ['depart', 'depart']


def test_navigation_failure_without_service_area_departure_is_not_retried():
    manager = MissionManager.__new__(MissionManager)
    # Isolate the existing departure recovery when no fallback estimate is available.
    manager._navigation_recovery_poses = lambda: iter(())
    manager._arena = _arena()
    manager._current_location = 'start'
    manager._current_wall_distance_mm = None
    manager._current_lateral_position_mm = 0.0
    _attach_world_state(manager)
    manager._navigate_client = object()
    manager._prepare_for_navigation = lambda: None
    manager._navigation_timeout = lambda: 120.0
    manager.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(to_msg=lambda: Time()))
    manager._call_action = lambda *_args, **_kwargs: (
        _ for _ in ()).throw(StepFailed('sem caminho'))

    with pytest.raises(StepFailed, match='sem caminho'):
        manager._navigate('WS_1')


def test_navigation_failure_from_start_uses_last_departed_service_area():
    manager = MissionManager.__new__(MissionManager)
    manager._arena = _arena()
    manager._current_location = 'start'
    manager._last_departed_service_area = 'WS_1'
    manager._current_wall_distance_mm = None
    manager._current_lateral_position_mm = 0.0
    _attach_world_state(manager)
    manager._navigate_client = object()
    manager._prepare_for_navigation = lambda: None
    manager._navigation_timeout = lambda: 120.0
    manager._navigation_pose_recovery_radius_m = 0.5
    manager._odometry_position_xy = (0.0, 0.0)
    manager._check_canceled = lambda: None
    manager.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(to_msg=lambda: Time()))
    manager.get_logger = lambda: SimpleNamespace(
        info=lambda *_args: None, warning=lambda *_args: None)
    recovered = []
    manager._initial_pose_publisher = SimpleNamespace(
        publish=lambda message: recovered.append(copy.deepcopy(message)))
    manager._wait_for_navigation_pose_recovery = lambda: None
    attempts = 0

    def navigate(*_args, **_kwargs):
        nonlocal attempts
        attempts += 1
        if attempts == 1:
            manager._odometry_position_xy = (0.3, 0.0)
            raise StepFailed('sem caminho')
        return NavigateToPose.Result()

    manager._call_action = navigate

    manager._navigate('finish')

    assert attempts == 2
    assert len(recovered) == 1
    assert recovered[0].pose.pose.position.x == 1.0
    assert recovered[0].pose.pose.position.y == 2.0


def test_navigation_failure_outside_recovery_radius_does_not_reset_pose():
    manager = MissionManager.__new__(MissionManager)
    # Isolate the existing departure recovery when no fallback estimate is available.
    manager._navigation_recovery_poses = lambda: iter(())
    manager._arena = _arena()
    manager._current_location = 'start'
    manager._last_departed_service_area = 'WS_1'
    manager._current_wall_distance_mm = None
    manager._current_lateral_position_mm = 0.0
    manager._navigation_pose_recovery_radius_m = 0.5
    manager._odometry_position_xy = (0.0, 0.0)
    _attach_world_state(manager)
    manager._navigate_client = object()
    manager._prepare_for_navigation = lambda: None
    manager._navigation_timeout = lambda: 120.0
    manager.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(to_msg=lambda: Time()))
    manager.get_logger = lambda: SimpleNamespace(warning=lambda *_args: None)
    published = []
    manager._initial_pose_publisher = SimpleNamespace(
        publish=lambda message: published.append(message))

    def navigate(*_args, **_kwargs):
        manager._odometry_position_xy = (0.6, 0.0)
        raise StepFailed('sem caminho')

    manager._call_action = navigate

    with pytest.raises(StepFailed, match='sem caminho'):
        manager._navigate('finish')

    assert published == []


def test_pick_recovery_prepares_arm_in_apriltag_observation_pose():
    manager = MissionManager.__new__(MissionManager)
    manager._prepare_client = object()
    manager._manipulation_timeout = lambda: 120.0
    calls = []
    manager._call_action = lambda client, goal, *_args: calls.append(
        (client, goal)
    )

    manager._prepare_for_pick_observation()

    assert calls[0][0] is manager._prepare_client
    assert calls[0][1].mode == PrepareManipulator.Goal.OBSERVATION
    assert calls[0][1].profile == 'tabletop'


@pytest.mark.parametrize('area_type, expected', [('SH', 'shelf_front'), ('WS', 'tabletop'), ('PP', 'tabletop')])
def test_observation_preparation_selects_profile_and_state_for_current_area(area_type, expected):
    manager = MissionManager.__new__(MissionManager)
    manager._arena = SimpleNamespace(
        apriltag_observation_state_default='detect_apriltags',
        service_areas={'AREA': SimpleNamespace(
            area_type=area_type,
            apriltag_observation_state='detect_apriltags_shelf',
        )},
    )
    manager._current_location = 'AREA'
    manager._prepare_client = object()
    manager._manipulation_timeout = lambda: 120.0
    goals = []
    manager._call_action = lambda _client, goal, *_args: goals.append(goal)

    manager._prepare_for_pick_observation()

    assert goals[0].mode == PrepareManipulator.Goal.OBSERVATION
    assert goals[0].profile == expected
    assert goals[0].observation_state == 'detect_apriltags_shelf'


@pytest.mark.parametrize('goal_type', [
    PrepareManipulator.Goal,
    PickObject.Goal,
    PlaceOnTable.Goal,
    PlaceInContainer.Goal,
    StackObject.Goal,
    PlaceOnPrecisionTable.Goal,
])
def test_perception_goals_receive_current_area_observation_state(goal_type):
    manager = MissionManager.__new__(MissionManager)
    manager._arena = SimpleNamespace(
        apriltag_observation_state_default='detect_apriltags',
        service_areas={'WS_1': SimpleNamespace(
            apriltag_observation_state='detect_apriltags_inclined',
        )},
    )
    manager._current_location = 'WS_1'
    goal = goal_type()

    manager._configure_observation_goal(goal)

    assert goal.observation_state == 'detect_apriltags_inclined'



@pytest.mark.parametrize('phase', [0, 1, 2])
@pytest.mark.parametrize('global_state, area_state, safety_expected', [
    (None, None, 'detect_apriltags_shelf'),
    ('detect_apriltags', None, 'detect_apriltags'),
    ('detect_apriltags', 'detect_apriltags_inclined', 'detect_apriltags_inclined'),
    (None, 'detect_apriltags_inclined', 'detect_apriltags_inclined'),
])
@pytest.mark.parametrize('goal_type', [
    PrepareManipulator.Goal, PickObject.Goal, PlaceOnTable.Goal,
    PlaceInContainer.Goal, StackObject.Goal, PlaceOnPrecisionTable.Goal,
])
def test_safety_goals_select_observation_state_by_phase(
    phase, global_state, area_state, safety_expected, goal_type,
):
    manager = MissionManager.__new__(MissionManager)
    manager._arena = SimpleNamespace(
        apriltag_observation_state_default='detect_apriltags',
        apriltag_safety_observation_state_default=global_state,
        service_areas={'SH_1': SimpleNamespace(
            area_type='SH',
            apriltag_observation_state='detect_apriltags_shelf',
            apriltag_safety_observation_state=area_state,
        )},
    )
    manager._current_location = 'SH_1'
    manager._search_phase = phase
    goal = goal_type()
    manager._configure_observation_goal(goal)
    expected = safety_expected if phase else 'detect_apriltags_shelf'
    assert goal.observation_state == expected

    manager._prepare_client = object()
    manager._manipulation_timeout = lambda: 120.0
    goals = []
    manager._call_action = lambda _client, goal, *_args: goals.append(goal)
    manager._prepare_for_pick_observation()
    assert goals[0].observation_state == expected
    assert goals[0].profile == 'shelf_front'

    # Ending the safety phase restores the area's regular state.
    manager._search_phase = 0
    manager._configure_observation_goal(goal)
    assert goal.observation_state == 'detect_apriltags_shelf'


def test_navigation_preparation_explicitly_reports_loaded_gripper():
    manager = MissionManager.__new__(MissionManager)
    _attach_world_state(manager)
    manager._world_state.commit_pick(5)
    manager._prepare_client = object()
    manager._manipulation_timeout = lambda: 120.0
    calls = []
    manager._call_action = lambda client, goal, *_args: calls.append(
        (client, goal)
    )

    manager._prepare_for_navigation()

    assert calls[0][1].mode == PrepareManipulator.Goal.NAVIGATION
    assert calls[0][1].gripper_loaded is True


@pytest.mark.parametrize('previous_pick_positions', [
    set(), {0, 250, -250},
])
@pytest.mark.parametrize('free_at_second_point', [False, True])
def test_table_place_ignores_apriltag_visits_and_falls_back_after_search(
    previous_pick_positions, free_at_second_point,
):
    manager = MissionManager.__new__(MissionManager)
    _attach_world_state(manager)
    manager._world_state.commit_pick(5)
    manager._arena = _arena()
    manager._current_location = 'WS_1'
    manager._service_area_vision_active = False
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = 0.0
    manager._visited_search_positions = {'WS_1': previous_pick_positions}
    manager._place_table_client = object()
    manager._manipulation_timeout = lambda: 120.0
    manager._prepare_for_pick_observation = lambda: None
    manager.get_logger = lambda: SimpleNamespace(
        info=lambda _text: None, warning=lambda _text: None)
    travels = []
    action_calls = []

    def control_wall(distance, *_args, **kwargs):
        travel = kwargs['travel_distance_mm']
        travels.append(travel)
        result = FollowWall.Result()
        result.final_average_distance_mm = float(distance)
        result.traveled_distance_mm = float(travel)
        return result

    def call_action(client, goal, *_args, **_kwargs):
        action_calls.append((client, goal))
        if (
            goal.use_fallback_pose
            or (free_at_second_point
                and manager._current_lateral_position_mm == 250.0)
        ):
            return _place_result(
                PlaceOnTable,
                ManipulationResult.SUCCESS,
                location=ManipulationResult.LOCATION_DESTINATION,
            )
        return _place_result(
            PlaceOnTable,
            ManipulationResult.NO_FREE_SPACE,
            'sem espaço livre',
        )

    manager._control_wall = control_wall
    manager._call_action = call_action

    manager._execute_manipulation(Step('place_table', 'place_on_table'))

    assert travels == ([250] if free_at_second_point else [250, -500])
    assert len(action_calls) == (2 if free_at_second_point else 4)
    assert all(client is manager._place_table_client
               for client, _ in action_calls)
    assert action_calls[-1][1].use_fallback_pose is not free_at_second_point
    assert action_calls[-1][1].ws_height_cm == pytest.approx(12.5)
    assert all(
        not goal.use_fallback_pose for _, goal in action_calls[:-1]
    )
    assert manager._world_state.snapshot()[1] == EMPTY



@pytest.mark.parametrize('per_area', [False, True])
def test_table_place_tries_five_configured_positions_before_fallback(per_area):
    manager = MissionManager.__new__(MissionManager)
    _attach_world_state(manager)
    manager._world_state.commit_pick(5)
    arena = _arena()
    manager._arena = replace(
        arena,
        pickup_recovery=replace(
            arena.pickup_recovery, minimum_lateral_position_mm=-350,
            maximum_lateral_position_mm=350,
        ),
        table_place_search_positions_mm=(0, 160, 325, -160, -325),
    )
    if per_area:
        areas = dict(manager._arena.service_areas)
        areas['WS_1'] = replace(areas['WS_1'],
                                table_place_search_positions_mm=(0, 160, 325, -160, -325))
        manager._arena = replace(manager._arena, service_areas=areas,
                                 table_place_search_positions_mm=(0, 250, -250))
    manager._current_location = 'WS_1'
    manager._service_area_vision_active = False
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = 0.0
    manager._place_table_client = object()
    manager._manipulation_timeout = lambda: 120.0
    manager._prepare_for_pick_observation = lambda: None
    manager.get_logger = lambda: SimpleNamespace(
        info=lambda _text: None, warning=lambda _text: None)
    travels = []
    calls = []

    def control_wall(distance, *_args, **kwargs):
        travel = kwargs['travel_distance_mm']
        travels.append(travel)
        result = FollowWall.Result()
        result.final_average_distance_mm = float(distance)
        result.traveled_distance_mm = float(travel)
        return result

    def call_action(client, goal, *_args, **_kwargs):
        calls.append(goal)
        if goal.use_fallback_pose:
            return _place_result(
                PlaceOnTable, ManipulationResult.SUCCESS,
                location=ManipulationResult.LOCATION_DESTINATION,
            )
        return _place_result(
            PlaceOnTable, ManipulationResult.NO_FREE_SPACE,
            'sem espaço livre',
        )

    manager._control_wall = control_wall
    manager._call_action = call_action

    manager._execute_manipulation(Step('place_table', 'place_on_table'))

    assert travels == [160, 165, -485, -165]
    assert len(calls) == 6
    assert all(not goal.use_fallback_pose for goal in calls[:5])
    assert calls[-1].use_fallback_pose
    assert manager._world_state.snapshot()[1] == EMPTY


def test_container_place_retries_after_apriltag_search():
    manager = MissionManager.__new__(MissionManager)
    _attach_world_state(manager)
    manager._world_state.commit_pick(8)
    manager._arena = _arena()
    manager._current_location = 'WS_1'
    manager._service_area_vision_active = False
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = 0.0
    manager._visited_search_positions = {'WS_1': {0, 250, -250}}
    manager._container_search_positions = {}
    manager._place_container_client = object()
    manager._manipulation_timeout = lambda: 120.0
    manager._prepare_for_pick_observation = lambda: None
    manager.get_logger = lambda: SimpleNamespace(
        info=lambda _text: None, warning=lambda _text: None)
    calls = []

    def control_wall(distance, *_args, **kwargs):
        result = FollowWall.Result()
        result.final_average_distance_mm = float(distance)
        result.traveled_distance_mm = float(kwargs['travel_distance_mm'])
        return result

    results = iter((
        _place_result(
            PlaceInContainer,
            ManipulationResult.OBJECT_NOT_FOUND,
            'contêiner não encontrado',
        ),
        _place_result(
            PlaceInContainer,
            ManipulationResult.SUCCESS,
            location=ManipulationResult.LOCATION_DESTINATION,
        ),
    ))
    manager._control_wall = control_wall
    manager._call_action = lambda client, goal, *_args, **_kwargs: (
        calls.append((client, goal)) or next(results)
    )

    manager._execute_manipulation(
        Step('place_blue', 'place_in_container', container_color='blue')
    )

    assert len(calls) == 2
    assert all(
        client is manager._place_container_client for client, _ in calls
    )
    assert manager._current_lateral_position_mm == pytest.approx(250.0)
    assert manager._world_state.snapshot()[1] == EMPTY


def test_container_place_uses_table_fallback_after_all_search_positions():
    manager = MissionManager.__new__(MissionManager)
    _attach_world_state(manager)
    manager._world_state.commit_pick(8)
    manager._arena = _arena()
    manager._current_location = 'WS_1'
    manager._service_area_vision_active = False
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = 0.0
    manager._place_container_client = object()
    manager._place_table_client = object()
    manager._manipulation_timeout = lambda: 120.0
    manager._prepare_for_pick_observation = lambda: None
    manager.get_logger = lambda: SimpleNamespace(
        info=lambda _text: None, warning=lambda _text: None)
    calls = []

    def control_wall(distance, *_args, **kwargs):
        result = FollowWall.Result()
        result.final_average_distance_mm = float(distance)
        result.traveled_distance_mm = float(kwargs['travel_distance_mm'])
        return result

    def call_action(client, goal, *_args, **_kwargs):
        calls.append((client, goal))
        if client is manager._place_table_client:
            return _place_result(
                PlaceOnTable,
                ManipulationResult.SUCCESS,
                location=ManipulationResult.LOCATION_DESTINATION,
            )
        return _place_result(
            PlaceInContainer,
            ManipulationResult.OBJECT_NOT_FOUND,
            'contêiner não encontrado',
        )

    manager._control_wall = control_wall
    manager._call_action = call_action

    manager._execute_manipulation(
        Step('place_blue', 'place_in_container', container_color='blue')
    )

    assert len(calls) == 4
    assert all(
        client is manager._place_container_client for client, _ in calls[:3]
    )
    fallback_client, fallback_goal = calls[-1]
    assert fallback_client is manager._place_table_client
    assert fallback_goal.use_fallback_pose is True
    assert fallback_goal.ws_height_cm == pytest.approx(12.5)
    assert manager._world_state.snapshot()[1] == EMPTY


def test_place_does_not_retry_after_confirmed_release_cleanup_failure():
    manager = MissionManager.__new__(MissionManager)
    _attach_world_state(manager)
    manager._world_state.commit_pick(5)
    manager._arena = _arena()
    manager._current_location = 'WS_1'
    manager._service_area_vision_active = False
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = 0.0
    manager._place_table_client = object()
    manager._manipulation_timeout = lambda: 120.0
    manager.get_logger = lambda: SimpleNamespace(
        info=lambda _text: None, warning=lambda _text: None)
    calls = []
    result = _place_result(
        PlaceOnTable,
        ManipulationResult.MOTION_FAILED,
        'falha no recuo',
        location=ManipulationResult.LOCATION_DESTINATION,
    )
    manager._call_action = lambda client, goal, *_args, **_kwargs: (
        calls.append((client, goal)) or result
    )

    manager._execute_manipulation(Step('place_table', 'place_on_table'))

    assert len(calls) == 1
    assert manager._world_state.snapshot()[1] == EMPTY


def test_executor_maps_sequential_steps_to_semantic_action_goals():
    manager = MissionManager.__new__(MissionManager)
    manager._placed_tag_viewpoints = {}
    manager._verify_first_stack_placement = lambda *_args: None
    _attach_world_state(manager)
    manager._arena = _arena()
    manager._current_location = 'WS_1'
    manager._service_area_vision_active = False
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = 0.0
    manager._tag_observations = {}
    manager._visited_search_positions = {}
    manager._manipulation_timeout = lambda: 120.0
    manager._pick_client = object()
    manager._store_client = object()
    manager._retrieve_client = object()
    manager._place_table_client = object()
    manager._place_container_client = object()
    manager._stack_client = object()
    manager._place_shelf_client = object()
    manager.get_logger = lambda: SimpleNamespace(info=lambda _text: None)
    calls = []

    def call_action(client, goal, *_args, **_kwargs):
        calls.append((client, goal))
        locations = {
            manager._pick_client: ManipulationResult.LOCATION_GRIPPER,
            manager._store_client: ManipulationResult.LOCATION_CARGO,
            manager._retrieve_client: ManipulationResult.LOCATION_GRIPPER,
            manager._place_table_client: ManipulationResult.LOCATION_DESTINATION,
            manager._place_container_client: ManipulationResult.LOCATION_DESTINATION,
            manager._stack_client: ManipulationResult.LOCATION_DESTINATION,
            manager._place_shelf_client: ManipulationResult.LOCATION_DESTINATION,
        }
        return SimpleNamespace(
            outcome=SimpleNamespace(
                SUCCESS=0,
                code=0,
                message='ok',
                effect_known=True,
                final_object_location=locations[client],
            ),
            observed_detections=[],
        )

    manager._call_action = call_action
    retreat_sides = []
    manager._retreat_from_lateral_wall_before_slot_access = (
        lambda side, operation: retreat_sides.append((side, operation)))

    manager._execute_manipulation(Step('pick', 'pick', tag_id=7))
    manager._execute_manipulation(Step('store', 'store', slot_id='left'))
    manager._execute_manipulation(Step('retrieve', 'retrieve', slot_id='left'))
    manager._execute_manipulation(Step('table', 'place_on_table'))
    # This test verifies goal mapping with synthetic results, not scene search.
    manager._visited_search_positions.clear()
    for tag_id, step in (
        (8, Step('container', 'place_in_container', container_color='blue')),
        (9, Step('stack', 'stack', support_tag_id=3)),
        (10, Step('shelf', 'place_on_shelf')),
    ):
        manager._world_state.reset()
        manager._world_state.commit_pick(tag_id)
        manager._visited_search_positions.clear()
        manager._last_table_observation = None
        manager._execute_manipulation(step)
    manager._visited_search_positions.clear()
    manager._world_state.reset()
    manager._world_state.commit_pick(11)
    manager._execute_manipulation(
        Step('red_container', 'place_in_container', container_color='red')
    )

    assert retreat_sides == [('left', 'store'), ('left', 'retrieve')]
    assert calls[0][1].tag_id == 7
    assert calls[0][1].profile == ''
    assert calls[1][1].slot_id == 'left'
    assert calls[2][1].slot_id == 'left'
    assert calls[3][1].ws_height_cm == 12.5
    assert not hasattr(calls[3][1], 'analyze_apriltags')
    assert not hasattr(calls[3][1], 'analyze_containers')
    assert calls[4][1].ws_height_cm == 12.5
    assert calls[4][1].container_color == calls[4][1].BLUE
    assert calls[7][1].ws_height_cm == 12.5
    assert calls[7][1].container_color == calls[7][1].RED
    assert calls[5][1].support_tag_id == 3
    assert calls[5][1].ws_height_cm == 12.5


@pytest.mark.parametrize('area_type', ['WS', 'SH', 'PP'])
def test_service_area_vision_is_enabled_after_navigation_and_before_alignment(area_type):
    manager = MissionManager.__new__(MissionManager)
    manager._arena = _arena()
    manager._arena.service_areas['WS_1'] = replace(
        manager._arena.service_areas['WS_1'], area_type=area_type)
    manager._current_location = 'start'
    manager._current_lateral_position_mm = 0.0
    manager._current_wall_distance_mm = None
    _attach_world_state(manager)
    manager._navigate_client = object()
    manager._prepare_for_navigation = lambda: None
    manager._navigation_timeout = lambda: 120.0
    manager.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(to_msg=lambda: Time()))
    events = []
    manager._prepare_for_pick_observation = lambda: events.append('observe')
    manager._call_action = lambda *_args, **_kwargs: events.append('navigate')
    manager._activate_service_area_vision = lambda: events.append('on')
    manager._control_wall = lambda *_args, **_kwargs: (
        events.append('align') or FollowWall.Result())

    manager._navigate('WS_1')

    assert events[:2] == ['navigate', 'on']
    assert sorted(events[2:]) == ['align', 'observe']


@pytest.mark.parametrize('area_type', ['PP', 'WS'])
@pytest.mark.parametrize('failure_stage', [None, 'navigation', 'vision'])
def test_pp_arrival_clears_table_memory_before_vision(area_type, failure_stage):
    manager = MissionManager.__new__(MissionManager)
    manager._navigation_recovery_poses = lambda: iter(())
    manager._arena = _arena()
    manager._arena.service_areas['WS_1'] = replace(
        manager._arena.service_areas['WS_1'], area_type=area_type)
    manager._current_location = 'start'
    manager._service_area_vision_active = False
    _attach_world_state(manager)
    manager._world_state.commit_pick(7)
    manager._world_state.commit_store(7, 'left')
    cargo_before = manager._world_state.snapshot()
    manager._navigate_client = object()
    manager._prepare_for_navigation = lambda: None
    manager._prepare_for_pick_observation = lambda: None
    manager._navigation_timeout = lambda: 120.0
    manager.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(to_msg=lambda: Time()))
    manager._control_wall = lambda *_args, **_kwargs: FollowWall.Result()
    observations = (
        '_tag_observations', '_pp_reference_observations', '_pp_reference_views',
        '_placed_tag_viewpoints', '_container_observations', '_scene_observations',
    )

    def fail_at(stage):
        if failure_stage == stage:
            raise StepFailed(stage)

    manager._call_action = lambda *_args, **_kwargs: fail_at('navigation')

    def activate():
        for attribute in observations:
            assert (('WS_1', 1) in getattr(manager, attribute)) == (area_type != 'PP')
        fail_at('vision')

    manager._activate_service_area_vision = activate
    # Repeat the arrival to prove that observations from each visit are discarded.
    for _ in range(2):
        for attribute in observations:
            setattr(manager, attribute, {('WS_1', 1): object(), ('WS_2', 1): object()})
        manager._blocked_search_positions = {'WS_1': {0}, 'WS_2': {250}}
        manager._last_pp_scene = object()
        manager._pp_aligned_reference = object()
        manager._pp_expected_occupancy = {1: 2}
        if failure_stage:
            with pytest.raises(StepFailed, match=failure_stage):
                manager._navigate('WS_1')
        else:
            manager._navigate('WS_1')
        cleared = area_type == 'PP' and failure_stage != 'navigation'
        for attribute in observations:
            assert (('WS_1', 1) in getattr(manager, attribute)) == (not cleared)
            assert ('WS_2', 1) in getattr(manager, attribute)
        assert ('WS_1' in manager._blocked_search_positions) == (not cleared)
        assert manager._blocked_search_positions['WS_2'] == {250}
        assert (manager._last_pp_scene is None) == cleared
        assert (manager._pp_aligned_reference is None) == cleared
        assert manager._pp_expected_occupancy == ({} if cleared else {1: 2})
        assert manager._world_state.snapshot() == cargo_before


@pytest.mark.parametrize('area_type', ['WS', 'SH', 'PP'])
def test_service_area_vision_is_disabled_before_departure_alignment(area_type):
    manager = MissionManager.__new__(MissionManager)
    manager._arena = _arena()
    manager._arena.service_areas['WS_1'] = replace(
        manager._arena.service_areas['WS_1'], area_type=area_type)
    manager._current_location = 'WS_1'
    manager._current_lateral_position_mm = 0.0
    manager._current_wall_distance_mm = 200.0
    _attach_world_state(manager)
    manager._navigate_client = object()
    manager._prepare_for_navigation = lambda: None
    manager._navigation_timeout = lambda: 120.0
    manager.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(to_msg=lambda: Time()))
    events = []
    manager._deactivate_service_area_vision = lambda: events.append('off')
    manager._control_wall = lambda *_args, **_kwargs: (
        events.append('departure') or FollowWall.Result())
    manager._call_action = lambda *_args, **_kwargs: events.append('navigate')

    manager._navigate('start')

    assert events == ['off', 'departure', 'navigate']


@pytest.mark.parametrize('direction,side,expected_travel', [
    (1, 'right', -50),
    (-1, 'left', 50),
])
def test_store_retreat_uses_lidar_side_of_last_travel(
    direction, side, expected_travel
):
    manager = MissionManager.__new__(MissionManager)
    manager._arena = _arena()
    manager._current_wall_distance_mm = 40.0
    manager._current_lateral_position_mm = 0.0
    manager._deposit_lateral_retreat_threshold_mm = 100
    manager._deposit_lateral_retreat_distance_mm = 50
    manager._last_lateral_travel_direction = direction
    result = FollowWall.Result()
    result.has_fresh_lateral_scan = True
    setattr(result, f'has_valid_{side}_lateral_clearance', True)
    setattr(result, f'final_{side}_lateral_clearance_mm', 80.0)
    manager._last_follow_wall_result = result
    manager.get_logger = lambda: SimpleNamespace(warning=lambda _text: None)
    calls = []

    def control_wall(*args, **kwargs):
        calls.append((args, kwargs))
        retreat = FollowWall.Result()
        retreat.final_average_distance_mm = 40.0
        retreat.traveled_distance_mm = float(expected_travel)
        return retreat

    manager._control_wall = control_wall
    manager._retreat_from_lateral_wall_before_slot_access(side, 'store')

    assert len(calls) == 1
    assert calls[0][1]['travel_distance_mm'] == expected_travel
    assert calls[0][1]['accept_safety_abort'] is False
    assert manager._current_lateral_position_mm == expected_travel
    assert manager._last_lateral_travel_direction == 0


@pytest.mark.parametrize('clearance,expected_calls', [(99.0, 1), (100.0, 0)])
def test_store_retreat_threshold(clearance, expected_calls):
    manager = MissionManager.__new__(MissionManager)
    manager._arena = _arena()
    manager._current_wall_distance_mm = 40.0
    manager._current_lateral_position_mm = 0.0
    manager._deposit_lateral_retreat_threshold_mm = 100
    manager._deposit_lateral_retreat_distance_mm = 50
    manager._last_lateral_travel_direction = 1
    result = FollowWall.Result()
    result.has_fresh_lateral_scan = True
    result.has_valid_right_lateral_clearance = True
    result.final_right_lateral_clearance_mm = clearance
    manager._last_follow_wall_result = result
    manager.get_logger = lambda: SimpleNamespace(warning=lambda _text: None)
    calls = []
    def control_wall(*args, **kwargs):
        calls.append((args, kwargs))
        retreat = FollowWall.Result()
        retreat.final_average_distance_mm = 40.0
        retreat.traveled_distance_mm = -50.0
        return retreat
    manager._control_wall = control_wall
    manager._retreat_from_lateral_wall_before_slot_access('right', 'store')
    assert len(calls) == expected_calls


def test_store_blocks_without_fresh_lidar_after_lateral_travel():
    manager = MissionManager.__new__(MissionManager)
    manager._last_lateral_travel_direction = 1
    manager._last_follow_wall_result = FollowWall.Result()
    manager._deposit_lateral_retreat_threshold_mm = 100
    manager._deposit_lateral_retreat_distance_mm = 50
    with pytest.raises(StepFailed, match='LiDAR lateral indisponivel'):
        manager._retreat_from_lateral_wall_before_slot_access('right', 'store')


@pytest.mark.parametrize('storage_side,expected_calls', [
    ('right', 1),
    ('left', 0),
])
def test_storage_retreat_requires_matching_side(storage_side, expected_calls):
    manager = MissionManager.__new__(MissionManager)
    manager._arena = _arena()
    manager._current_wall_distance_mm = 40.0
    manager._current_lateral_position_mm = 0.0
    manager._deposit_lateral_retreat_threshold_mm = 100
    manager._deposit_lateral_retreat_distance_mm = 50
    manager._last_lateral_travel_direction = 1
    result = FollowWall.Result()
    result.has_fresh_lateral_scan = True
    result.has_valid_right_lateral_clearance = True
    result.final_right_lateral_clearance_mm = 80.0
    manager._last_follow_wall_result = result
    manager.get_logger = lambda: SimpleNamespace(warning=lambda _text: None)
    calls = []
    def control_wall(*args, **kwargs):
        calls.append((args, kwargs))
        retreat = FollowWall.Result()
        retreat.final_average_distance_mm = 40.0
        retreat.traveled_distance_mm = -50.0
        return retreat
    manager._control_wall = control_wall
    manager._retreat_from_lateral_wall_before_slot_access(storage_side, 'store')
    assert len(calls) == expected_calls


@pytest.mark.parametrize('side,expected_travel', [('right', -50), ('left', 50)])
@pytest.mark.parametrize('last_direction', [0, 1, -1])
@pytest.mark.parametrize('clearance', [80.0, 100.0, None])
def test_retrieve_uses_alignment_clearance_before_moving_arm(
    side, expected_travel, last_direction, clearance
):
    manager = MissionManager.__new__(MissionManager)
    _attach_world_state(manager)
    manager._world_state.commit_pick(7)
    manager._world_state.commit_store(7, side)
    manager._arena = _arena()
    manager._current_location = 'WS_1'
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = 0.0
    manager._deposit_lateral_retreat_threshold_mm = 100
    manager._deposit_lateral_retreat_distance_mm = 50
    manager._last_lateral_travel_direction = last_direction
    alignment = FollowWall.Result()
    alignment.has_fresh_lateral_scan = True
    setattr(alignment, f'has_valid_{side}_lateral_clearance', clearance is not None)
    setattr(alignment, f'final_{side}_lateral_clearance_mm', clearance or 0.0)
    manager._last_follow_wall_result = alignment
    manager._manipulation_timeout = lambda: 120.0
    manager._retrieve_client = object()
    manager.get_logger = lambda: SimpleNamespace(warning=lambda _text: None)
    events = []

    def control_wall(distance, *_args, **kwargs):
        assert distance == 200
        assert kwargs['travel_distance_mm'] == expected_travel
        assert kwargs['accept_safety_abort'] is False
        assert manager._world_state.require_slot_object(side) == 7
        events.append('retreat')
        result = FollowWall.Result()
        result.final_average_distance_mm = 200.0
        result.traveled_distance_mm = float(expected_travel)
        return result

    def retrieve(client, goal, *_args):
        assert client is manager._retrieve_client
        assert goal.slot_id == side
        events.append('retrieve')
        return _pick_result(ManipulationResult.SUCCESS)

    manager._control_wall = control_wall
    manager._call_manipulation_action = retrieve
    manager._execute_manipulation(Step('retrieve', 'retrieve', slot_id=side))

    needs_retreat = clearance is not None and clearance < 100
    assert events == (['retreat', 'retrieve'] if needs_retreat else ['retrieve'])
    assert manager._current_lateral_position_mm == (
        expected_travel if needs_retreat else 0.0)


@pytest.mark.parametrize('failure', ['stale_scan', 'position_limit', 'control_failed'])
def test_retrieve_blocks_arm_when_retreat_is_unsafe_or_fails(failure):
    manager = MissionManager.__new__(MissionManager)
    _attach_world_state(manager)
    manager._world_state.commit_pick(7)
    manager._world_state.commit_store(7, 'right')
    manager._arena = _arena()
    manager._current_location = 'WS_1'
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = -275.0 if failure == 'position_limit' else 0.0
    manager._deposit_lateral_retreat_threshold_mm = 100
    manager._deposit_lateral_retreat_distance_mm = 50
    manager._last_lateral_travel_direction = 0
    alignment = FollowWall.Result()
    alignment.has_fresh_lateral_scan = failure != 'stale_scan'
    alignment.has_valid_right_lateral_clearance = True
    alignment.final_right_lateral_clearance_mm = 80.0
    manager._last_follow_wall_result = alignment
    manager._manipulation_timeout = lambda: 120.0
    manager._retrieve_client = object()
    manager.get_logger = lambda: SimpleNamespace(warning=lambda _text: None)

    def control_wall(*_args, **_kwargs):
        assert failure == 'control_failed'
        raise StepFailed('falha no recuo')

    def retrieve(*_args):
        pytest.fail('O braço não deve retirar o cubo antes de concluir o recuo.')

    manager._control_wall = control_wall
    manager._call_manipulation_action = retrieve
    with pytest.raises(StepFailed):
        manager._execute_manipulation(Step('retrieve', 'retrieve', slot_id='right'))
    assert manager._world_state.require_slot_object('right') == 7


def _stack_search_manager():
    manager = MissionManager.__new__(MissionManager)
    # These tests isolate destination search/alignment. Post-release correction
    # is exercised through child actions in test_precision_placement_recovery.
    manager._verify_precision_placement = lambda *_args, **_kwargs: None
    manager._verify_first_stack_placement = lambda *_args, **_kwargs: None
    _attach_world_state(manager)
    manager._world_state.commit_pick(5)
    arena = _arena()
    manager._arena = replace(
        arena,
        pickup_recovery=replace(
            arena.pickup_recovery,
            minimum_lateral_position_mm=-350,
            maximum_lateral_position_mm=350,
            search_positions_mm=(0, 325, -325),
        ),
    )
    manager._current_location = 'WS_1'
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = 0.0
    manager._visited_search_positions = {}
    manager._tag_observations = {}
    manager._placed_tag_viewpoints = {}
    manager._blocked_search_positions = {}
    manager._stack_client = object()
    manager._place_table_client = object()
    manager._manipulation_timeout = lambda: 120.0
    manager._prepare_for_pick_observation = lambda: None
    manager.get_logger = lambda: SimpleNamespace(
        info=lambda _text: None, warning=lambda _text: None)
    return manager


@pytest.mark.parametrize('enabled', [False, True])
@pytest.mark.parametrize('area_type', ['WS', 'SH'])
def test_stack_aligns_first_cube_with_own_targets_and_reuses_alignment(enabled, area_type):
    manager = _stack_search_manager()
    manager._arena = replace(manager._arena, pickup_recovery=replace(
        manager._arena.pickup_recovery, enabled=enabled,
        stack_preferred_tag_x_m=0.02, stack_preferred_tag_y_m=-0.25,
    ))
    manager._arena.service_areas['WS_1'] = replace(
        manager._arena.service_areas['WS_1'], area_type=area_type,
    )
    manager._align_for_shelf_placement = lambda *_args: pytest.fail('Stack alinha pela tag.')
    goals = []
    moves = []

    def move(wall, lateral, _description):
        if (wall, lateral) == (manager._current_wall_distance_mm, manager._current_lateral_position_mm):
            return False
        moves.append((wall, lateral))
        manager._current_wall_distance_mm = float(wall)
        manager._current_lateral_position_mm = float(lateral)
        return True

    def call(_client, goal, *_args, **_kwargs):
        goals.append((goal.support_tag_id, goal.require_alignment))
        if goal.require_alignment:
            result = _place_result(StackObject, ManipulationResult.MOTION_FAILED)
            result.recovery_reason = StackObject.Result.RECOVERY_ALIGNMENT_REQUIRED
            result.has_detected_pose = True
            result.detected_pose.pose.position.x = 0.04
            result.detected_pose.pose.position.y = -0.30
            return result
        return _place_result(StackObject, ManipulationResult.SUCCESS,
                             location=ManipulationResult.LOCATION_DESTINATION)

    manager._move_to_table_position = move
    manager._call_action = call
    manager._execute_manipulation(Step('stack_5', 'stack', support_tag_id=4))
    manager._position_from_placed_tag_memory = lambda *_args: pytest.fail('Pilha já alinhada.')
    manager._position_from_memory = lambda *_args: pytest.fail('Pilha já alinhada.')
    manager._world_state.commit_pick(11)  # Cubo seguinte retirado da carga.
    manager._execute_manipulation(Step('stack_11', 'stack', support_tag_id=5))
    manager._world_state.commit_pick(12)
    manager._execute_manipulation(Step('stack_12', 'stack', support_tag_id=4))

    assert goals == [(4, True), (4, False), (5, False), (4, False)]
    assert moves == [(150, -20.0)]
    assert manager._stack_is_aligned(12)
    assert not manager._stack_is_aligned(99)


@pytest.mark.parametrize('change', ['wall', 'lateral', 'area', 'navigation', 'pick'])
def test_stack_alignment_is_invalidated_when_context_changes(change):
    manager = _stack_search_manager()
    manager._remember_stack_alignment(5, 4)
    assert manager._stack_is_aligned(5)
    if change == 'wall':
        manager._current_wall_distance_mm += 1
    elif change == 'lateral':
        manager._current_lateral_position_mm += 1
    elif change == 'area':
        manager._current_location = 'WS_2'
    elif change == 'navigation':
        manager._navigate = lambda *_args: None
        manager._execute_step(Step('move', 'navigate', target='WS_1'))
    else:
        manager._execute_pick = lambda *_args: None
        manager._execute_manipulation(Step('pick', 'pick', tag_id=11))
    assert not manager._stack_is_aligned(5)


def test_stack_alignment_rejects_repeated_handshake():
    manager = _stack_search_manager()
    manager._arena = replace(manager._arena, pickup_recovery=replace(
        manager._arena.pickup_recovery, enabled=False))
    result = _place_result(StackObject, ManipulationResult.MOTION_FAILED)
    result.recovery_reason = StackObject.Result.RECOVERY_ALIGNMENT_REQUIRED
    result.has_detected_pose = True
    manager._call_action = lambda *_args, **_kwargs: result
    manager._recover_pick = lambda *_args, **_kwargs: None
    with pytest.raises(StepFailed, match='repetida'):
        manager._execute_manipulation(Step('stack', 'stack', support_tag_id=4))


@pytest.mark.parametrize('failure', ['missing_pose', 'alignment_failure'])
def test_stack_alignment_failure_preserves_the_loaded_cube(failure):
    manager = _stack_search_manager()
    manager._arena = replace(manager._arena, pickup_recovery=replace(
        manager._arena.pickup_recovery, enabled=False))
    result = _place_result(StackObject, ManipulationResult.MOTION_FAILED)
    result.recovery_reason = StackObject.Result.RECOVERY_ALIGNMENT_REQUIRED
    result.has_detected_pose = failure != 'missing_pose'
    manager._call_action = lambda *_args, **_kwargs: result

    def align(*_args, **_kwargs):
        raise StepFailed('Alinhamento falhou.')

    manager._recover_pick = align
    with pytest.raises(StepFailed):
        manager._execute_manipulation(Step('stack', 'stack', support_tag_id=4))
    assert manager._world_state.snapshot()[0:2] == (True, 5)
    assert not manager._stack_is_aligned(4)


def test_base_update_invalidates_stack_alignment_even_after_returning_to_same_position():
    manager = _stack_search_manager()
    manager._remember_stack_alignment(5, 4)
    result = FollowWall.Result()
    result.final_average_distance_mm = 200
    result.traveled_distance_mm = 0
    manager._update_table_position(result)
    assert not manager._stack_is_aligned(5)


def test_stack_searches_all_apriltag_positions_after_support_tag_is_missing():
    manager = _stack_search_manager()
    travels = []
    goals = []

    def control_wall(distance, *_args, **kwargs):
        travel = kwargs['travel_distance_mm']
        travels.append(travel)
        result = FollowWall.Result()
        result.has_valid_reading = True
        result.has_valid_odometry = True
        result.final_average_distance_mm = float(distance)
        result.traveled_distance_mm = float(travel)
        return result

    def call_action(_client, goal, *_args, **_kwargs):
        goals.append(goal)
        return _place_result(
            StackObject, ManipulationResult.OBJECT_NOT_FOUND,
            'AprilTag 4 não encontrada',
        )

    manager._control_wall = control_wall
    manager._call_action = call_action

    with pytest.raises(StepFailed, match='AprilTag 4 não encontrada'):
        manager._execute_manipulation(
            Step('stack', 'stack', support_tag_id=4))

    assert travels == [325, -650]
    assert len(goals) == 4
    assert all(goal.support_tag_id == 4 for goal in goals[:-1])
    assert goals[-1].use_fallback_pose
    assert manager._world_state.snapshot()[1] == 5


def test_stack_stops_search_when_support_tag_is_found():
    manager = _stack_search_manager()
    travels = []
    codes = iter((
        ManipulationResult.OBJECT_NOT_FOUND,
        ManipulationResult.SUCCESS,
    ))

    def control_wall(distance, *_args, **kwargs):
        travel = kwargs['travel_distance_mm']
        travels.append(travel)
        result = FollowWall.Result()
        result.has_valid_reading = True
        result.has_valid_odometry = True
        result.final_average_distance_mm = float(distance)
        result.traveled_distance_mm = float(travel)
        return result

    def call_action(_client, _goal, *_args, **_kwargs):
        code = next(codes)
        return _place_result(
            StackObject, code, 'AprilTag 4 não encontrada'
            if code == ManipulationResult.OBJECT_NOT_FOUND else '',
            location=(
                ManipulationResult.LOCATION_DESTINATION
                if code == ManipulationResult.SUCCESS
                else ManipulationResult.LOCATION_UNKNOWN
            ),
        )

    manager._control_wall = control_wall
    manager._call_action = call_action

    manager._execute_manipulation(Step('stack', 'stack', support_tag_id=4))

    assert travels == [325]
    assert manager._world_state.snapshot()[1] == EMPTY


def test_stack_does_not_search_after_motion_failure():
    manager = _stack_search_manager()
    manager._move_to_table_position = lambda *_args: pytest.fail(
        'não deve mover a base após falha de movimento')
    manager._call_action = lambda *_args, **_kwargs: _place_result(
        StackObject, ManipulationResult.MOTION_FAILED, 'falha no braço')

    with pytest.raises(StepFailed, match='falha no braço'):
        manager._execute_manipulation(
            Step('stack', 'stack', support_tag_id=4))

    assert manager._world_state.snapshot()[1] == 5


def test_stack_goes_to_remembered_apriltag_before_analyzing():
    manager = _stack_search_manager()
    manager._visited_search_positions = {'WS_1': {0, 325}}
    manager._tag_observations[('WS_1', 4)] = TagObservation(
        area_id='WS_1',
        wall_distance_mm=200.0,
        lateral_position_mm=325.0,
        pickup_wall_distance_mm=200,
        pickup_lateral_position_mm=325.0,
        detection=_detection(4, 0.0, -0.22),
    )
    moves = []
    calls = []

    def move(wall, lateral, _description):
        moves.append((wall, lateral))
        manager._current_wall_distance_mm = float(wall)
        manager._current_lateral_position_mm = float(lateral)
        return True

    manager._move_to_table_position = move
    manager._call_action = lambda _client, goal, *_args, **_kwargs: (
        calls.append(goal) or _place_result(
            StackObject, ManipulationResult.SUCCESS,
            location=ManipulationResult.LOCATION_DESTINATION,
        )
    )

    manager._execute_manipulation(Step('stack', 'stack', support_tag_id=4))

    assert moves == [(200, 325.0)]
    assert len(calls) == 1
    assert manager._placed_tag_viewpoints[('WS_1', 5)] == (200, 325.0)


def test_stack_rechecks_other_positions_before_fallback():
    manager = _stack_search_manager()
    manager._visited_search_positions = {'WS_1': {0, 325}}
    moves = []
    calls = []

    def move(wall, lateral, _description):
        moves.append((wall, lateral))
        manager._current_wall_distance_mm = float(wall)
        manager._current_lateral_position_mm = float(lateral)
        return True

    manager._move_to_table_position = move
    manager._call_action = lambda _client, goal, *_args, **_kwargs: (
        calls.append(goal) or _place_result(
            StackObject, ManipulationResult.OBJECT_NOT_FOUND,
            'AprilTag 4 não encontrada',
        )
    )

    with pytest.raises(StepFailed, match='AprilTag 4 não encontrada'):
        manager._execute_manipulation(
            Step('stack', 'stack', support_tag_id=4))

    assert moves == [(200, 325), (200, -325)]
    assert len(calls) == 3
    assert calls[-1].use_fallback_pose


def test_second_stack_uses_first_stacks_placement_viewpoint():
    manager = _stack_search_manager()
    manager._call_action = lambda _client, _goal, *_args, **_kwargs: (
        _place_result(
            StackObject, ManipulationResult.SUCCESS,
            location=ManipulationResult.LOCATION_DESTINATION,
        )
    )
    manager._execute_manipulation(
        Step('stack_6', 'stack', support_tag_id=14))
    assert manager._placed_tag_viewpoints[('WS_1', 5)] == (200, 0.0)

    manager._world_state.commit_pick(11)
    manager._current_lateral_position_mm = 325.0
    manager._visited_search_positions = {'WS_1': {0, 325, -325}}
    manager._tag_observations[('WS_1', 5)] = TagObservation(
        area_id='WS_1',
        wall_distance_mm=200.0,
        lateral_position_mm=325.0,
        pickup_wall_distance_mm=200,
        pickup_lateral_position_mm=325.0,
        detection=_detection(5, 0.0, -0.22),
    )
    moves = []

    def move(wall, lateral, _description):
        moves.append((wall, lateral))
        manager._current_wall_distance_mm = float(wall)
        manager._current_lateral_position_mm = float(lateral)
        return True

    manager._move_to_table_position = move
    manager._execute_manipulation(
        Step('stack_11', 'stack', support_tag_id=5))

    assert moves == [(200, 0.0)]


@pytest.mark.parametrize('area_type', ['WS', 'SH', 'PP'])
@pytest.mark.parametrize('ending', ['success', 'failure', 'cancel'])
def test_initial_service_area_enables_vision_and_cleans_up(area_type, ending):
    manager = MissionManager.__new__(MissionManager)
    manager._clear_navigation_costmaps = lambda: None
    arena = _arena()
    arena.service_areas['WS_1'] = replace(
        arena.service_areas['WS_1'], area_type=area_type)
    plan = SimpleNamespace(
        initial_location='WS_1', plan_id='test',
        visits=(SimpleNamespace(tasks=(Step('collect', 'pick', tag_id=1),)),))
    manager._load_goal_files = lambda _plan_id: (arena, plan)
    for attribute in (
        '_tag_observations', '_placed_tag_viewpoints', '_container_observations',
        '_container_search_positions', '_visited_search_positions',
        '_blocked_search_positions',
    ):
        setattr(manager, attribute, {})
    manager._cancel_event = threading.Event()
    manager._lock = threading.Lock()
    _attach_world_state(manager)
    manager._feedback = lambda *_args: None
    events = []
    manager._camera_capture_client = object()
    manager._vision_led_client = object()
    manager._set_vision_resource = lambda _client, name, enabled: (
        events.append((name, enabled)))

    def execute(_step):
        assert manager._service_area_vision_active
        events.append(('pick', True))
        if ending == 'failure':
            raise StepFailed('test failure')
        if ending == 'cancel':
            raise MissionCanceled('test cancel')

    def run_plan(_handle, _plan):
        execute(_plan.visits[0].tasks[0])
        manager._completed_steps += 1

    manager._run_plan = run_plan
    handle = SimpleNamespace(
        request=SimpleNamespace(plan_id='test'),
        succeed=lambda: None, abort=lambda: None, canceled=lambda: None)

    result = manager._execute_callback(handle)

    assert result.code == {
        'success': ExecuteMission.Result.SUCCESS,
        'failure': ExecuteMission.Result.STEP_FAILED,
        'cancel': ExecuteMission.Result.CANCELED,
    }[ending]
    assert events == [
        ('câmera', True), ('LED', True), ('pick', True),
        ('câmera', False), ('LED', False),
    ]
    assert not manager._service_area_vision_active


def _safety_manager():
    manager = MissionManager.__new__(MissionManager)
    _attach_world_state(manager)
    manager._arena = replace(_arena(), pickup_recovery=replace(
        _arena().pickup_recovery,
        minimum_lateral_position_mm=-900,
        maximum_lateral_position_mm=900,
        safety_search_distance_mm=60,
        safety_search_positions_mm=(-375, -250, -125, 0, 125, 250, 375),
    ))
    manager._current_location = 'WS_1'
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = 0.0
    manager._service_area_vision_active = False
    manager._tag_observations = {}
    manager._container_observations = {}
    manager._visited_search_positions = {}
    manager._container_search_positions = {}
    manager._pick_client = object()
    manager._vision_led_client = 'led'
    manager._vision_led_hold_off_client = 'hold'
    manager.get_logger = lambda: SimpleNamespace(
        info=lambda *_args: None, warning=lambda *_args: None)
    manager._prepare_for_pick_observation = lambda: None
    manager._set_vision_resource = lambda *_args: None

    def move(wall, lateral, *_args):
        manager._current_wall_distance_mm = float(wall)
        manager._current_lateral_position_mm = float(lateral)
        return True

    manager._move_to_table_position = move
    return manager


@pytest.mark.parametrize('failure_stage', [None, 'navigation', 'vision'])
def test_navigation_arrival_reopens_regular_and_safety_positions(failure_stage):
    manager = _safety_manager()
    manager._navigation_recovery_poses = lambda: iter(())
    manager._navigation_pose_recovery_radius_m = 0.5
    positions = set(manager._arena.pickup_recovery.safety_search_positions_mm)
    regular_positions = set(manager._arena.pickup_recovery.search_positions_mm)
    for history in (manager._visited_search_positions, manager._container_search_positions):
        history.update({area: set(regular_positions) for area in ('WS_1', 'WS_2')})
    manager._safety_search_history = {
        (area, 60, dark, detector): set(positions)
        for area in ('WS_1', 'WS_2')
        for dark in (False, True)
        for detector in ('apriltags', 'containers', 'table')
    }
    manager._safety_search_attempts = {(1, 'apriltags'): set(positions)}
    manager._search_phase = 0
    manager._navigate_client = object()
    manager._prepare_for_navigation = lambda: None
    manager._navigation_timeout = lambda: 120.0
    manager.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(to_msg=lambda: Time()))
    manager._control_wall = lambda distance, *_args, **_kwargs: FollowWall.Result(
        final_average_distance_mm=float(distance))

    def fail_at(stage):
        if failure_stage == stage:
            raise StepFailed(stage)

    manager._call_action = lambda *_args, **_kwargs: fail_at('navigation')
    manager._activate_service_area_vision = lambda: fail_at('vision')

    if failure_stage:
        with pytest.raises(StepFailed, match=failure_stage):
            manager._navigate('WS_1')
    else:
        manager._navigate('WS_1')

    for history in (manager._visited_search_positions, manager._container_search_positions):
        assert history.get('WS_1', set()) == (
            regular_positions if failure_stage == 'navigation' else set())
        assert history['WS_2'] == regular_positions

    if failure_stage is None:
        assert not manager._current_search_position_visited()
        assert not manager._current_search_position_visited(manager._container_search_positions)
        assert manager._move_to_next_search_position(3)
        assert manager._current_wall_distance_mm == 200.0
        assert manager._current_lateral_position_mm == 0.0
        assert manager._search_phase == 0

    for dark in (False, True):
        manager._search_phase = 2 if dark else 1
        for detector in ('apriltags', 'containers', 'table'):
            assert manager._safety_visited(detector) == (
                positions if failure_stage == 'navigation' else set())
            assert manager._safety_search_history[
                ('WS_2', 60, dark, detector)] == positions

    if failure_stage != 'navigation':
        manager._search_phase = 0
        assert manager._move_to_next_safety_position('apriltags')
        assert manager._current_wall_distance_mm == 60.0
        assert manager._current_lateral_position_mm == -375.0
        assert manager._search_phase == 1


@pytest.mark.parametrize('finish', ['missing', 'success', 'cancel'])
def test_safety_pick_scans_seven_lit_then_seven_dark_and_restores_led(finish):
    manager = _safety_manager()
    commands = []
    viewpoints = []
    manager._set_vision_resource = lambda client, _name, enabled: commands.append((client, enabled))

    def action(*_args, **_kwargs):
        viewpoints.append((manager._current_wall_distance_mm,
                           manager._current_lateral_position_mm,
                           getattr(manager, '_search_led_off', False)))
        if len(viewpoints) == 17:
            if finish == 'cancel':
                raise MissionCanceled('cancelada')
            if finish == 'success':
                return _pick_result(ManipulationResult.SUCCESS, 'ok')
        return _pick_result(ManipulationResult.OBJECT_NOT_FOUND, 'não encontrada')

    manager._call_action = action
    if finish == 'success':
        manager._execute_pick(Step('pick_9', 'pick', tag_id=9), 120.0)
    else:
        with pytest.raises(MissionCanceled if finish == 'cancel' else StepFailed):
            manager._execute_pick(Step('pick_9', 'pick', tag_id=9), 120.0)
    assert len(viewpoints) == 17
    assert [p for wall, p, dark in viewpoints if wall == 60 and not dark] == list(
        manager._arena.pickup_recovery.safety_search_positions_mm)
    assert [p for wall, p, dark in viewpoints if dark] == list(
        manager._arena.pickup_recovery.safety_search_positions_mm)
    assert commands == [('hold', True), ('led', False), ('led', True), ('hold', False)]


@pytest.mark.parametrize('lit,dark,expected_phases', [
    (True, True, [False, True]),
    (True, False, [False]),
    (False, True, [True]),
    (False, False, []),
])
def test_safety_search_led_phases_are_independently_configurable(
        lit, dark, expected_phases):
    manager = _safety_manager()
    manager._arena = replace(manager._arena, pickup_recovery=replace(
        manager._arena.pickup_recovery,
        safety_search_led_on_enabled=lit,
        safety_search_led_off_enabled=dark))
    commands = []
    manager._set_vision_resource = lambda client, _name, enabled: commands.append(
        (client, enabled))
    observations = []

    with manager._search_session():
        while manager._move_to_next_safety_position('apriltags'):
            observations.append(bool(getattr(manager, '_search_led_off', False)))

    count = len(manager._arena.pickup_recovery.safety_search_positions_mm)
    assert observations == [phase for phase in expected_phases for _ in range(count)]
    assert commands == (
        [('hold', True), ('led', False), ('led', True), ('hold', False)]
        if dark else [])


@pytest.mark.parametrize('direction', [-1, 1])
@pytest.mark.parametrize('detector', ['apriltags', 'containers', 'table'])
def test_safety_protected_point_stays_exhausted_after_moving_and_new_search(direction, detector):
    manager = _safety_manager()
    manager._arena = replace(manager._arena, pickup_recovery=replace(
        manager._arena.pickup_recovery,
        safety_search_positions_mm=(direction * 450, -direction * 125, -direction * 250),
        safety_search_led_off_enabled=False))
    manager._current_wall_distance_mm = 60.0
    manager._current_lateral_position_mm = direction * 361.0
    manager._last_search_protection_limit = ('WS_1', 60, direction * 361.0, direction)

    with manager._search_session():
        assert manager._move_to_next_safety_position(detector)
        assert manager._current_lateral_position_mm == -direction * 125
        assert direction * 450 in manager._safety_visited(detector)
        # Leaving the stop makes the geometric protection inapplicable.
        assert not manager._search_position_blocked(60, direction * 450)
        assert manager._move_to_next_safety_position(detector)
        assert manager._current_lateral_position_mm == -direction * 250

    # A retry or a different tag must also retain the skipped point.
    with manager._search_session():
        assert manager._move_to_next_safety_position(detector)
        assert manager._current_lateral_position_mm == -direction * 125
        assert direction * 450 in manager._safety_visited(detector)


def test_second_tag_reuses_lit_safety_observations_and_saves_other_tags():
    manager = _safety_manager()
    manager._visited_search_positions = {'WS_1': {0, 250, -250}}
    with manager._search_session():
        for _ in range(4):
            assert manager._move_to_next_search_position(1)
            result = _pick_result(ManipulationResult.OBJECT_NOT_FOUND, 'missing')
            result.observed_detections = [_detection(8, 0.0, -0.22)]
            manager._remember_scene_observations(result)
    assert ('WS_1', 8) in manager._tag_observations
    assert manager._tag_observations[('WS_1', 8)].wall_distance_mm == 60
    assert manager._current_search_position_visited()
    lit_remaining = []
    with manager._search_session():
        while manager._move_to_next_search_position(2):
            if manager._search_phase == 2:
                break
            lit_remaining.append(manager._current_lateral_position_mm)
            manager._remember_scene_observations(
                _pick_result(ManipulationResult.OBJECT_NOT_FOUND, 'missing'))
    assert len(lit_remaining) == 3


def test_safety_container_history_requires_container_detector():
    manager = _safety_manager()
    manager._search_phase = 1
    manager._current_wall_distance_mm = 60
    result = _pick_result(ManipulationResult.OBJECT_NOT_FOUND, 'missing')
    manager._remember_scene_observations(result)
    assert manager._safety_visited('apriltags') == {0}
    assert manager._safety_visited('containers') == set()
    result.scene_observation.completed = True
    result.scene_observation.requested_detectors = SceneObservation.CONTAINERS_HSV
    result.scene_observation.containers = [_container_detection(1)]
    manager._remember_scene_observations(result)
    assert manager._safety_visited('containers') == {0}
    assert manager._container_observations[('WS_1', 1)].wall_distance_mm == 60


@pytest.mark.parametrize('action', ['stack', 'place_in_container', 'place_on_table'])
def test_safety_search_is_used_by_other_perception_actions(action):
    manager = _safety_manager()
    manager._world_state.commit_pick(5)
    manager._stack_client = object()
    manager._placed_tag_viewpoints = {}
    manager._place_table_client = object()
    views = []

    def call_action(*_args, **_kwargs):
        views.append((manager._current_wall_distance_mm,
                      getattr(manager, '_search_led_off', False)))
        if action == 'stack':
            result = StackObject.Result()
        elif action == 'place_in_container':
            result = PlaceInContainer.Result()
        else:
            result = PlaceOnTable.Result()
        result.outcome.code = ManipulationResult.OBJECT_NOT_FOUND
        result.outcome.message = 'missing'
        result.outcome.effect_known = True
        result.outcome.final_object_location = ManipulationResult.LOCATION_SOURCE
        result.scene_observation.completed = True
        result.scene_observation.requested_detectors = (
            SceneObservation.APRILTAGS | SceneObservation.CONTAINERS_HSV)
        return result

    manager._call_action = call_action
    step = Step('search', action, tag_id=5, support_tag_id=9, container_color='red')
    with pytest.raises(StepFailed):
        if action == 'stack':
            goal = StackObject.Goal()
            goal.support_tag_id = 9
            manager._execute_stack_with_search(step, goal, 5, 120)
        else:
            goal = PlaceInContainer.Goal() if action == 'place_in_container' else PlaceOnTable.Goal()
            manager._execute_place_with_recovery(step, object(), goal, 5, 12.5, 120)
    # Placement adds one final table fallback after the complete search.
    assert views[:3] == [(200.0, False)] * 3
    assert views[3:10] == [(60.0, False)] * 7
    assert views[10:17] == [(60.0, True)] * 7
    assert len(views) == 18


def test_cached_pick_result_preserves_other_tags_and_scene_history():
    manager = _safety_manager()
    result = _pick_result(ManipulationResult.OBJECT_NOT_FOUND)
    result.observed_detections = [_detection(1, 0.12, -0.18), _detection(2, -0.12, -0.18)]
    manager._remember_scene_observations(result)
    snapshot = manager._last_table_observation
    cached = _pick_result(ManipulationResult.SUCCESS)
    cached.used_observed_detection = True
    manager._remember_scene_observations(cached)
    assert manager._last_table_observation is snapshot
    manager._forget_picked_tag(1)
    assert ('WS_1', 2) in manager._tag_observations
    assert manager._last_table_observation.detected_tag_ids == frozenset({2})
    assert manager._current_scene_observed()


def test_hsv_only_scene_does_not_erase_tag_snapshot_or_mark_apriltag_search():
    manager = _safety_manager()
    seen = _pick_result(ManipulationResult.OBJECT_NOT_FOUND)
    seen.observed_detections = [_detection(1, 0.12, -0.18)]
    manager._remember_scene_observations(seen)
    hsv = PlaceInContainer.Result()
    hsv.scene_observation.completed = True
    hsv.scene_observation.requested_detectors = SceneObservation.CONTAINERS_HSV
    manager._remember_scene_observations(hsv)
    assert manager._last_table_observation.apriltags_observed
    assert manager._last_table_observation.detected_tag_ids == frozenset({1})
    manager._current_lateral_position_mm = 250.0
    manager._remember_scene_observations(hsv)
    assert not manager._last_table_observation.apriltags_observed
    assert manager._visited_search_positions['WS_1'] == {0}
    assert manager._container_search_positions['WS_1'] == {0, 250}


def test_return_to_previously_analyzed_adjusted_viewpoint_reuses_snapshot():
    manager = _safety_manager()
    manager._current_wall_distance_mm = 136.0
    manager._current_lateral_position_mm = 49.0
    first = _pick_result(ManipulationResult.OBJECT_NOT_FOUND)
    first.observed_detections = [_detection(1, 0.12, -0.18), _detection(2, -0.12, -0.18)]
    manager._remember_scene_observations(first)
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = 250.0
    manager._remember_scene_observations(_pick_result(ManipulationResult.OBJECT_NOT_FOUND))
    manager._forget_picked_tag(1)
    manager._current_wall_distance_mm = 136.0
    manager._current_lateral_position_mm = 49.0
    assert manager._current_scene_observed()
    assert manager._scene_at_current_position().detected_tag_ids == frozenset({2})
    manager._search_led_off = True
    assert not manager._current_scene_observed()


def _pp_reference_detection(tag_id, x, y):
    detection = _detection(tag_id, x, y)
    detection.pose.position.z = 0.02
    return detection


@pytest.mark.parametrize('missing_first', [False, True])
def test_precision_search_uses_reference_memory_then_aligns(missing_first):
    from interfaces.action import PlaceOnPrecisionTable
    manager = _stack_search_manager()
    manager._arena.service_areas['WS_1'] = replace(
        manager._arena.service_areas['WS_1'], area_type='PP')
    manager._place_precision_client = object()
    manager._pp_reference_observations = getattr(manager, "_pp_reference_observations", {})
    manager._pp_reference_observations[('WS_1', 42)] = TagObservation(
        'WS_1', 200.0, 325.0, 200, 325.0, _pp_reference_detection(42, 0, -0.22))
    manager._arena = replace(manager._arena, pickup_recovery=replace(
        manager._arena.pickup_recovery, precision_preferred_tag_x_m=0.03,
        precision_preferred_tag_y_m=-0.25))
    moves = []
    calls = []
    recoveries = []

    def move(wall, lateral, _description):
        moves.append((wall, lateral))
        manager._current_wall_distance_mm = float(wall)
        manager._current_lateral_position_mm = float(lateral)
        return True

    def call(client, goal, *_args, **_kwargs):
        assert client is manager._place_precision_client
        calls.append((goal.reference_tag_id, goal.require_alignment))
        if missing_first and len(calls) == 1:
            return _place_result(PlaceOnPrecisionTable, ManipulationResult.OBJECT_NOT_FOUND)
        if goal.require_alignment:
            result = _place_result(PlaceOnPrecisionTable, ManipulationResult.MOTION_FAILED)
            result.has_detected_pose = True
            result.recovery_reason = PlaceOnPrecisionTable.Result.RECOVERY_ALIGNMENT_REQUIRED
            result.scene_observation.completed = True
            result.scene_observation.requested_detectors = SceneObservation.APRILTAGS
            result.scene_observation.apriltags = [_pp_reference_detection(42, 0.03, -0.25)]
            return result
        result = _place_result(PlaceOnPrecisionTable, ManipulationResult.SUCCESS,
                               location=ManipulationResult.LOCATION_DESTINATION)
        result.scene_observation.completed = True
        result.scene_observation.requested_detectors = SceneObservation.APRILTAGS
        result.scene_observation.apriltags = [_pp_reference_detection(42, 0.03, -0.25)]
        return result

    manager._move_to_table_position = move
    manager._call_action = call
    manager._recover_pick = lambda result, step, **kwargs: recoveries.append(kwargs)
    manager._execute_manipulation(Step('pp', 'place_on_precision_table', tag_id=5,
                                       reference_tag_id=42))
    assert moves[0] == (230, 350.0)
    assert calls == ([(42, False), (42, True)] if missing_first else []) + [(42, False)]
    assert len(recoveries) == int(missing_first)
    if missing_first:
        assert recoveries[0]['alignment_only'] is True
        assert recoveries[0]['config'].preferred_tag_x_m == pytest.approx(0.03)
        assert recoveries[0]['config'].preferred_tag_y_m == pytest.approx(-0.25)
    assert manager._world_state.snapshot()[1] == EMPTY
    assert not manager._stack_is_aligned(42)
    assert manager._pp_reference_observations[('WS_1', 42)].detection.pose.position.x == pytest.approx(0.03)


@pytest.mark.parametrize('complete_move', [True, False])
def test_precision_returns_from_cube_to_reference_in_one_preferred_move(complete_move):
    from interfaces.action import PlaceOnPrecisionTable
    manager = _stack_search_manager()
    manager._arena.service_areas['WS_1'] = replace(
        manager._arena.service_areas['WS_1'], area_type='PP')
    manager._arena = replace(manager._arena, pickup_recovery=replace(
        manager._arena.pickup_recovery, precision_preferred_tag_x_m=0.02,
        precision_preferred_tag_y_m=-0.25))
    manager._current_lateral_position_mm = 325.0  # Cube picked at search point.
    manager._pp_reference_observations = {}
    manager._pp_reference_observations[('WS_1', 4)] = TagObservation(
        'WS_1', 200.0, 0.0, 180, -40.0, _pp_reference_detection(4, 0.04, -0.30))
    manager._place_precision_client = object()
    manager._pp_reference_observations = getattr(manager, "_pp_reference_observations", {})
    moves, calls = [], []

    def move(wall, lateral, _description):
        moves.append((wall, lateral))
        manager._current_wall_distance_mm = float(wall if complete_move else 200)
        manager._current_lateral_position_mm = float(lateral if complete_move else 100)
        return True

    def call(client, goal, *_args, **_kwargs):
        calls.append(goal.require_alignment)
        if goal.require_alignment:
            result = _place_result(PlaceOnPrecisionTable, ManipulationResult.MOTION_FAILED)
            result.recovery_reason = PlaceOnPrecisionTable.Result.RECOVERY_ALIGNMENT_REQUIRED
            result.has_detected_pose = True
            result.detected_pose.pose.position.x = 0.04
            result.detected_pose.pose.position.y = -0.30
            return result
        return _place_result(PlaceOnPrecisionTable, ManipulationResult.SUCCESS,
                             location=ManipulationResult.LOCATION_DESTINATION)

    manager._move_to_table_position = move
    manager._call_action = call
    manager._execute_manipulation(Step('pp', 'place_on_precision_table', tag_id=5,
                                       reference_tag_id=4))
    assert moves[0] == (150, -20.0)  # Measured point + PP correction, not pickup target.
    assert len(moves) == (1 if complete_move else 2)
    assert calls == ([False] if complete_move else [True, False])
    assert manager._world_state.snapshot()[1] == EMPTY


@pytest.mark.parametrize('cargo_moved_base', [False, True])
def test_pp_place_reuses_alignment_unless_cargo_access_moved_base(cargo_moved_base):
    from interfaces.action import PlaceOnPrecisionTable
    manager = _stack_search_manager()
    manager._arena.service_areas['WS_1'] = replace(manager._arena.service_areas['WS_1'], area_type='PP')
    manager._arena = replace(manager._arena, pickup_recovery=replace(
        manager._arena.pickup_recovery, precision_preferred_tag_x_m=0., precision_preferred_tag_y_m=-.22))
    manager._place_precision_client = object()
    manager._pp_aligned_reference = ('WS_1', 4, 200., 0.)
    # Fresh detection noise must not cause another alignment after the occupancy snapshot.
    manager._pp_reference_observations = {('WS_1', 4): TagObservation(
        'WS_1', 200., 0., 200, 0., _pp_reference_detection(4, .02, -.22))}
    manager._current_lateral_position_mm = 50. if cargo_moved_base else 0.
    moves, alignments = [], []
    def move(wall, lateral, _description):
        moves.append((wall, lateral))
        manager._current_wall_distance_mm = float(wall)
        manager._current_lateral_position_mm = float(lateral)
        return True
    def place(_client, goal, *_args, **_kwargs):
        alignments.append(goal.require_alignment)
        return _place_result(PlaceOnPrecisionTable, ManipulationResult.SUCCESS,
                             location=ManipulationResult.LOCATION_DESTINATION)
    manager._move_to_table_position = move
    manager._call_action = place
    manager._execute_manipulation(Step('place', 'place_on_precision_table', tag_id=5, reference_tag_id=4))
    assert alignments == [False]
    assert moves == ([(200, -20.)] if cargo_moved_base else [])


def test_pp_final_place_searches_even_when_all_object_viewpoints_were_visited():
    from interfaces.action import PlaceOnPrecisionTable
    manager = _stack_search_manager()
    manager._check_canceled = lambda: None
    manager._arena.service_areas['WS_1'] = replace(manager._arena.service_areas['WS_1'], area_type='PP')
    manager._place_precision_client = object()
    manager._pp_aligned_reference = ('WS_1', 4, 200., 0.)
    manager._visited_search_positions = {'WS_1': set(manager._arena.pickup_recovery.search_positions_mm)}
    views = []
    def move(wall, lateral, _description):
        manager._current_wall_distance_mm, manager._current_lateral_position_mm = float(wall), float(lateral)
        return True
    def call(_client, goal, *_args, **_kwargs):
        views.append((manager._current_lateral_position_mm, goal.require_alignment))
        if manager._current_lateral_position_mm == 0:
            return _place_result(PlaceOnPrecisionTable, ManipulationResult.OBJECT_NOT_FOUND)
        if goal.require_alignment:
            result = _place_result(PlaceOnPrecisionTable, ManipulationResult.MOTION_FAILED)
            result.has_detected_pose = True
            result.recovery_reason = PlaceOnPrecisionTable.Result.RECOVERY_ALIGNMENT_REQUIRED
            return result
        return _place_result(PlaceOnPrecisionTable, ManipulationResult.SUCCESS,
                             location=ManipulationResult.LOCATION_DESTINATION)
    manager._move_to_table_position, manager._call_action = move, call
    manager._recover_pick = lambda *_args, **_kwargs: None
    manager._execute_manipulation(Step('pp', 'place_on_precision_table', tag_id=5, reference_tag_id=4))
    assert views == [(0., False), (325., True), (325., False)]
    assert manager._world_state.snapshot()[1] == EMPTY


def test_pp_pick_missing_tag_searches_again_despite_previous_visit_history():
    manager = _stack_search_manager()
    manager._check_canceled = lambda: None
    manager._pick_client = object()
    manager._world_state.reset()
    manager._arena.service_areas['WS_1'] = replace(manager._arena.service_areas['WS_1'], area_type='PP')
    manager._visited_search_positions = {'WS_1': set(manager._arena.pickup_recovery.search_positions_mm)}
    manager._flexible_pick = True
    manager._last_table_observation = None
    views = []
    def move(wall, lateral, _description):
        manager._current_wall_distance_mm, manager._current_lateral_position_mm = float(wall), float(lateral)
        return True
    def call(_client, goal, *_args, **_kwargs):
        views.append(manager._current_lateral_position_mm)
        return _pick_result(ManipulationResult.SUCCESS if manager._current_lateral_position_mm == -325
                            else ManipulationResult.OBJECT_NOT_FOUND)
    manager._move_to_table_position, manager._call_action = move, call
    manager._execute_pick(Step('pick', 'pick', tag_id=3), 120.)
    assert views == [0., 325., -325.]
    assert manager._world_state.snapshot()[1] == 3


def test_pp_occupied_final_snapshot_with_known_held_cube_is_recoverable():
    from interfaces.action import PlaceOnPrecisionTable
    from mission_manager.errors import PrecisionSlotOccupied
    manager = _stack_search_manager()
    manager._arena.service_areas['WS_1'] = replace(manager._arena.service_areas['WS_1'], area_type='PP')
    manager._place_precision_client = object()
    manager._pp_aligned_reference = ('WS_1', 4, 200., 0.)
    manager._pp_organizing = True
    result = _place_result(PlaceOnPrecisionTable, ManipulationResult.NO_FREE_SPACE,
                           location=ManipulationResult.LOCATION_GRIPPER)
    result.outcome.effect_known = True
    manager._call_action = lambda *_args, **_kwargs: result
    with pytest.raises(PrecisionSlotOccupied):
        manager._execute_manipulation(Step('pp', 'place_on_precision_table', tag_id=5, reference_tag_id=4))
    assert manager._world_state.snapshot()[0]
    assert manager._world_state.snapshot()[1] == 5


def test_pp_ambiguous_effect_is_optimistically_committed():
    from interfaces.action import PlaceOnPrecisionTable
    manager = _stack_search_manager()
    manager._arena.service_areas['WS_1'] = replace(
        manager._arena.service_areas['WS_1'], area_type='PP')
    manager._place_precision_client = object()
    manager._pp_aligned_reference = ('WS_1', 4, 200., 0.)
    manager._pp_organizing = True
    result = _place_result(
        PlaceOnPrecisionTable, ManipulationResult.NO_FREE_SPACE,
        location=ManipulationResult.LOCATION_GRIPPER)
    result.outcome.effect_known = False
    manager._call_action = lambda *_args, **_kwargs: result

    manager._execute_manipulation(
        Step('pp', 'place_on_precision_table', tag_id=5, reference_tag_id=4))

    assert manager._world_state.snapshot() == (
        True, -1, {'left': -1, 'right': -1})


@pytest.mark.parametrize('code', [ManipulationResult.PERCEPTION_UNAVAILABLE,
                                  ManipulationResult.MOTION_FAILED,
                                  ManipulationResult.BUSY,
                                  ManipulationResult.SERVER_UNAVAILABLE])
def test_pp_transient_place_failure_retries_with_known_held_cube(code):
    from interfaces.action import PlaceOnPrecisionTable
    manager = _stack_search_manager()
    manager._check_canceled = lambda: None
    manager._arena.service_areas['WS_1'] = replace(manager._arena.service_areas['WS_1'], area_type='PP')
    manager._place_precision_client = object()
    manager._pp_aligned_reference = ('WS_1', 4, 200., 0.)
    calls = []
    def action(_client, goal, *_args, **_kwargs):
        calls.append(goal.require_alignment)
        assert manager._world_state.snapshot()[:2] == (True, 5)
        return _place_result(PlaceOnPrecisionTable,
                             code if len(calls) < 3 else ManipulationResult.SUCCESS,
                             location=(ManipulationResult.LOCATION_GRIPPER if len(calls) < 3 else
                                       ManipulationResult.LOCATION_DESTINATION))
    manager._call_action = action
    manager._execute_manipulation(Step('pp', 'place_on_precision_table', tag_id=5, reference_tag_id=4))
    assert calls == [False, False, False]
    assert manager._world_state.snapshot()[:2] == (True, EMPTY)


def test_pp_persistent_place_failure_exhausts_bounded_retries_with_cube_held():
    from interfaces.action import PlaceOnPrecisionTable
    manager = _stack_search_manager()
    manager._check_canceled = lambda: None
    manager._arena.service_areas['WS_1'] = replace(manager._arena.service_areas['WS_1'], area_type='PP')
    manager._place_precision_client = object()
    manager._pp_aligned_reference = ('WS_1', 4, 200., 0.)
    calls = []
    def action(*_args, **_kwargs):
        calls.append(True)
        return _place_result(PlaceOnPrecisionTable, ManipulationResult.PERCEPTION_UNAVAILABLE,
                             location=ManipulationResult.LOCATION_GRIPPER)
    manager._call_action = action
    with pytest.raises(StepFailed):
        manager._execute_manipulation(Step('pp', 'place_on_precision_table', tag_id=5, reference_tag_id=4))
    assert len(calls) == 3
    assert manager._world_state.snapshot()[:2] == (True, 5)


def test_pp_pick_refresh_recognizes_correct_pair_before_calling_physical_action():
    from mission_manager.errors import PrecisionObjectAlreadyCorrect
    manager = _stack_search_manager()
    manager._world_state.commit_place()
    manager._arena.service_areas['WS_1'] = replace(manager._arena.service_areas['WS_1'], area_type='PP')
    manager._pp_organizing = True
    manager._pp_final_state = {4: 5}
    manager._pp_verified = set()
    manager._pp_direct_pick_tag = manager._pp_skip_correct_pick_tag = 5
    manager._last_pp_scene = None
    manager._take_direct_pick_detection = lambda _tag: None
    reference = _pp_reference_detection(4, 0., -.267)
    obj = _detection(5, 0., -.267 + manager._arena.precision_perception.slot_offset_y_m)
    def observe():
        manager._last_pp_scene = ('WS_1', 200., 0., {4: reference}, {5: obj})
    manager._observe_visit = observe
    def action(*_args, **_kwargs):
        pytest.fail('An already-correct cube must not invoke a physical pick.')
    manager._call_manipulation_action = action
    with pytest.raises(PrecisionObjectAlreadyCorrect):
        manager._execute_pick_impl(Step('pick', 'pick', tag_id=5), 120.)
    assert manager._pp_verified == {4}
    assert manager._world_state.snapshot()[:2] == (True, EMPTY)


@pytest.mark.parametrize('already_correct', [True, False])
def test_pp_reach_recovery_rechecks_slot_before_retrying_pick(already_correct):
    from mission_manager.errors import PrecisionObjectAlreadyCorrect
    manager = _stack_search_manager()
    manager._world_state.commit_place()
    manager._arena.service_areas['WS_1'] = replace(manager._arena.service_areas['WS_1'], area_type='PP')
    manager._pp_organizing = True
    manager._pp_final_state, manager._pp_verified = {2: 2}, set()
    manager._pp_direct_pick_tag = manager._pp_skip_correct_pick_tag = 2
    manager._pick_client = object()
    old = _detection(2, .4, -.179)
    manager._last_pp_scene = ('WS_1', 200., 0., {}, {2: old})
    manager._take_direct_pick_detection = lambda identifier: (
        manager._last_pp_scene[4].get(identifier) if manager._last_pp_scene else None)
    calls, observations = [], []
    def action(_client, goal, *_args, **_kwargs):
        calls.append(goal)
        if len(calls) == 1:
            result = _pick_result(ManipulationResult.MOTION_FAILED, 'fora do alcance')
            result.has_detected_pose = True
            result.recovery_reason = PickObject.Result.RECOVERY_OUT_OF_REACH
            return result
        assert goal.use_observed_detection
        assert goal.observed_detection.pose.position.x == pytest.approx(.15)
        manager._world_state.commit_pick(2)
        return _pick_result(ManipulationResult.SUCCESS)
    def recover(*_args, **_kwargs):
        manager._current_lateral_position_mm = 50.
        manager._last_pp_scene = None
    def observe():
        observations.append(True)
        reference = _pp_reference_detection(2, -.011, -.240)
        obj = _detection(2, -.008 if already_correct else .15, -.179)
        manager._last_pp_scene = ('WS_1', 200., 50., {2: reference}, {2: obj})
    manager._call_manipulation_action, manager._recover_pick = action, recover
    manager._observe_visit = observe
    step = Step('pick_2', 'pick', tag_id=2)
    if already_correct:
        with pytest.raises(PrecisionObjectAlreadyCorrect):
            manager._execute_pick_impl(step, 120.)
        assert len(calls) == 1 and manager._pp_verified == {2}
        assert manager._world_state.snapshot()[:2] == (True, EMPTY)
    else:
        manager._execute_pick_impl(step, 120.)
        assert len(calls) == 2
        assert manager._world_state.snapshot()[:2] == (True, 2)
    assert len(observations) == 1


def test_stack_passes_previous_pose_only_for_confirmed_top_at_same_base_position():
    manager = _stack_search_manager()
    captured = []
    verified = []
    manager._verify_first_stack_placement = lambda step, *_args: verified.append(step.support_tag_id)
    def call(_client, goal, *_args, **_kwargs):
        captured.append(copy.deepcopy(goal))
        result = _place_result(StackObject, ManipulationResult.SUCCESS,
                               location=ManipulationResult.LOCATION_DESTINATION)
        result.placed_pose.header.frame_id = 'arm_base_link'
        result.placed_pose.pose.position.z = 0.12 if len(captured) == 1 else 0.162
        result.placed_pose.pose.orientation.w = 1.0
        return result
    manager._call_action = call
    manager._stack_alignment = ('WS_1', frozenset({4}),
        manager._current_wall_distance_mm, manager._current_lateral_position_mm)
    manager._execute_manipulation(Step('first', 'stack', support_tag_id=4))
    manager._world_state.commit_pick(11)
    manager._execute_manipulation(Step('second', 'stack', support_tag_id=5))
    assert not captured[0].has_previous_placed_pose
    assert captured[1].has_previous_placed_pose
    assert captured[1].previous_placed_pose.pose.position.z == pytest.approx(0.12)
    assert verified == [4]
    assert manager._stack_previous_pose(5) is None
    assert manager._stack_previous_pose(11).pose.position.z == pytest.approx(0.162)
    manager._current_lateral_position_mm += 10
    assert manager._stack_previous_pose(11) is None


@pytest.mark.parametrize('direction', [-1, 1])
@pytest.mark.parametrize('message,traveled', [
    ('Desalinhamento de 101 mm excede o limite de 100 mm.', 60),
    ('Recuperação concluída após retorno lateral de 100 mm.', -20),
    ('Obstaculo no lado direito a 8 mm do footprint; minimo solicitado: 10 mm.', 0),
    ('Obstaculo no lado direito a 8 mm do footprint; minimo solicitado: 10 mm.', 100),
])
@pytest.mark.parametrize('detector', ['pick', 'place_in_container', 'place_on_table', 'safety', 'pp'])
def test_consecutive_searches_skip_protected_direction(direction, message, traveled, detector):
    manager = MissionManager.__new__(MissionManager)
    manager._arena = _arena()
    positions = (0, direction * 100, direction * 200, direction * 250, -direction * 100)
    manager._arena = replace(manager._arena, pickup_recovery=replace(
        manager._arena.pickup_recovery, search_positions_mm=positions,
        safety_search_positions_mm=positions, safety_search_distance_mm=200))
    manager._current_location = 'WS_1'
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = 0.0
    manager._visited_search_positions = {'WS_1': {0}}
    manager._prepare_for_pick_observation = lambda: None
    manager.get_logger = lambda: SimpleNamespace(info=lambda *_: None, warning=lambda *_: None)

    def protected_motion(distance, *_args, **_kwargs):
        result = FollowWall.Result()
        result.has_valid_reading = result.has_valid_odometry = True
        result.final_average_distance_mm = float(distance)
        result.final_average_distance_mm += 20.0
        result.traveled_distance_mm = float(direction * traveled)
        result.message = message
        assert manager._accept_wall_control_abort(result)
        return result

    manager._control_wall = protected_motion
    manager._move_to_table_position(200, direction * 100, 'primeira busca')
    manager._visited_search_positions['WS_1'].add(direction * 100)
    moves = []
    manager._move_to_table_position = lambda wall, lateral, _: moves.append((wall, lateral))
    if detector == 'pick':
        assert manager._move_to_next_search_position(3)
    elif detector == 'safety':
        manager._search_phase = 1
        manager._safety_search_history = {('WS_1', 200, False, 'apriltags'): {0, direction * 100}}
        assert manager._move_to_next_safety_position('apriltags')
    elif detector == 'pp':
        manager._pp_search_points = lambda: [(200, p) for p in positions]
        manager._check_canceled = lambda: None
        assert manager._pp_move_to_next_search_point(3, reference=True,
                                                   attempted={(200, 0), (200, direction * 100)})
    else:
        assert manager._move_to_next_place_search_position(
            Step('place', detector), {0, direction * 100}, positions)
    assert moves == [(200, -direction * 100)]
    # A new frontal search distance can expose another portion of the table.
    assert not manager._search_position_blocked(150, direction * 200)
    manager._current_location = 'WS_2'
    assert not manager._search_position_blocked(200, direction * 200)


def test_successful_search_does_not_skip_further_points():
    manager = MissionManager.__new__(MissionManager)
    manager._arena = _arena()
    manager._arena = replace(manager._arena, pickup_recovery=replace(
        manager._arena.pickup_recovery, search_positions_mm=(0, 100, 200, -100)))
    manager._current_location = 'WS_1'
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = 0.0
    manager._visited_search_positions = {'WS_1': {0}}
    manager._prepare_for_pick_observation = lambda: None
    manager.get_logger = lambda: SimpleNamespace(info=lambda *_: None, warning=lambda *_: None)
    moves = []

    def motion(distance, *_args, **kwargs):
        moves.append(kwargs['travel_distance_mm'])
        result = FollowWall.Result()
        result.has_valid_reading = result.has_valid_odometry = True
        result.final_average_distance_mm = float(distance)
        result.traveled_distance_mm = float(kwargs['travel_distance_mm'])
        return result

    manager._control_wall = motion
    assert manager._move_to_next_search_position(3)
    assert manager._move_to_next_search_position(3)
    assert moves == [100, 100]
    assert manager._current_lateral_position_mm == 200
    # A new movement clears the previous direction limit.
    manager._last_search_protection_limit = ('WS_1', 200, 200, 1)
    manager._move_to_table_position(200, 100, 'volta para o outro lado')
    assert not manager._search_position_blocked(200, 250)


@pytest.mark.parametrize('slot_overlap', [False, True])
@pytest.mark.parametrize('side,travel', [('left', 50), ('right', -50), (None, 0)])
def test_departure_checks_lidar_after_centering(side, travel, slot_overlap):
    manager = MissionManager.__new__(MissionManager)
    manager._arena = _arena()
    area = manager._arena.service_areas['WS_1']
    manager._arena.service_areas['WS_1'] = replace(
        area, departure=replace(area.departure,
                               lateral_retreat_threshold_mm=100,
                               lateral_retreat_distance_mm=50))
    manager._current_location = 'WS_1'
    manager._service_area_vision_active = False
    manager._current_lateral_position_mm = 150.0
    manager._current_wall_distance_mm = 200.0
    centered = FollowWall.Result()
    centered.has_valid_reading = True
    centered.has_fresh_lateral_scan = True
    centered.final_average_distance_mm = 250.0
    centered.traveled_distance_mm = -150.0
    lateral_result = FollowWall.Result(
        has_valid_reading=True, final_average_distance_mm=200.0,
        traveled_distance_mm=-150.0)
    centered.traveled_distance_mm = 0.0
    if side is not None:
        setattr(centered, f'has_valid_{side}_lateral_clearance', True)
        setattr(centered, f'final_{side}_lateral_clearance_mm', 80.0)
    corrected = FollowWall.Result()
    corrected.final_average_distance_mm = 250.0
    corrected.traveled_distance_mm = float(travel)
    results = iter((lateral_result, centered, corrected))
    calls = []

    def control(*args, **kwargs):
        calls.append((args, kwargs))
        return next(results)

    manager._control_wall = control
    manager._depart_service_area(slot_overlap=slot_overlap)

    assert calls[0][1]['travel_distance_mm'] == -150
    assert calls[0][1]['accept_safety_abort'] is True
    assert calls[0][0][0] == 200
    assert calls[1][0][0] == 250
    assert calls[1][1]['travel_distance_mm'] == 0
    assert len(calls) == (3 if travel else 2)
    assert manager._current_lateral_position_mm == travel
    if travel:
        assert calls[2][0][0] == 250
        assert calls[2][1]['travel_distance_mm'] == travel
        assert calls[2][1]['accept_safety_abort'] is False
    if slot_overlap:
        assert manager._departure_completed_for == 'WS_1'


@pytest.mark.parametrize('failure', ['stale', 'both_close', 'limit', 'invalid_front',
                                      'invalid_side', 'action'])
def test_departure_blocks_navigation_when_lateral_correction_is_unsafe(failure):
    manager = MissionManager.__new__(MissionManager)
    _attach_world_state(manager)
    manager._arena = _arena()
    area = manager._arena.service_areas['WS_1']
    manager._arena.service_areas['WS_1'] = replace(
        area, departure=replace(area.departure,
                               lateral_retreat_threshold_mm=100,
                               lateral_retreat_distance_mm=500 if failure == 'limit' else 50))
    manager._current_location = 'WS_1'
    manager._service_area_vision_active = False
    manager._current_lateral_position_mm = 0.0
    manager._current_wall_distance_mm = 200.0
    manager._prepare_for_navigation = lambda: None
    manager._call_action = lambda *_a, **_kw: pytest.fail('Nav2 iniciado sem folga verificada')
    result = FollowWall.Result()
    result.has_valid_reading = failure != 'invalid_front'
    result.final_average_distance_mm = 250.0
    result.has_fresh_lateral_scan = failure != 'stale'
    result.has_valid_right_lateral_clearance = True
    result.final_right_lateral_clearance_mm = float('nan') if failure == 'invalid_side' else 80.0
    result.has_valid_left_lateral_clearance = failure == 'both_close'
    result.final_left_lateral_clearance_mm = 80.0
    calls = []

    def control(*_args, **_kwargs):
        calls.append(True)
        if len(calls) > 1:
            raise StepFailed('falha na correcao')
        return result

    manager._control_wall = control
    with pytest.raises(StepFailed):
        manager._navigate('start')
    assert len(calls) == (2 if failure == 'action' else 1)


@pytest.mark.parametrize('clearance', [100.0, 150.0])
def test_departure_does_not_correct_at_or_above_threshold(clearance):
    manager = MissionManager.__new__(MissionManager)
    result = FollowWall.Result()
    result.has_fresh_lateral_scan = True
    result.has_valid_left_lateral_clearance = True
    result.final_left_lateral_clearance_mm = clearance
    manager._control_wall = lambda *_a, **_kw: pytest.fail('Correcao desnecessaria')
    departure = replace(_arena().departure_defaults,
                        lateral_retreat_threshold_mm=100, lateral_retreat_distance_mm=50)
    manager._correct_departure_lateral_clearance(departure, result)


@pytest.mark.parametrize('yaw', [0.0, 1.5707963267948966, -1.1])
@pytest.mark.parametrize('ending', ['success', 'failure', 'exception'])
def test_shelf_pick_updates_wall_distance_from_actual_odometry(yaw, ending):
    import math

    manager = MissionManager.__new__(MissionManager)
    _attach_world_state(manager)
    manager._arena = _arena()
    manager._arena = replace(manager._arena, pickup_recovery=replace(
        manager._arena.pickup_recovery, enabled=False))
    manager._arena.service_areas['WS_1'] = replace(
        manager._arena.service_areas['WS_1'], area_type='SH')
    manager._current_location = 'WS_1'
    manager._current_wall_distance_mm = 200.0
    manager._current_lateral_position_mm = 0.0
    manager._service_area_vision_active = False
    manager._tag_observations = {}
    manager._pick_client = object()
    state = {'pose': (10.0, 20.0, yaw)}
    manager._base_odometry_snapshot = lambda: state['pose']

    def align(*_args, **_kwargs):
        assert manager._current_wall_distance_mm == 200.0
        manager._current_wall_distance_mm = 80.0

    manager._recover_pick = align

    def pick(_client, goal, *_args):
        if not goal.alignment_completed:
            result = _pick_result(ManipulationResult.MOTION_FAILED)
            result.recovery_reason = PickObject.Result.RECOVERY_ALIGNMENT_REQUIRED
            result.has_detected_pose = True
            return result
        # The net retreat can differ from the configured movement. Include
        # lateral drift to verify that only the frontal projection is used.
        state['pose'] = (
            10.0 - 0.1 * math.cos(yaw) - 0.002 * math.sin(yaw),
            20.0 - 0.1 * math.sin(yaw) + 0.002 * math.cos(yaw), yaw)
        if ending == 'exception':
            raise StepFailed('movimento interrompido')
        return _pick_result(ManipulationResult.SUCCESS if ending == 'success'
                            else ManipulationResult.MOTION_FAILED)

    manager._call_manipulation_action = pick
    if ending == 'success':
        manager._execute_pick(Step('pick_sh', 'pick', tag_id=1), 120.0)
    else:
        with pytest.raises(StepFailed):
            manager._execute_pick(Step('pick_sh', 'pick', tag_id=1), 120.0)
    assert manager._current_wall_distance_mm == pytest.approx(180.0)

    if ending == 'success':
        manager._deposit_lateral_retreat_threshold_mm = 100
        manager._deposit_lateral_retreat_distance_mm = 50
        manager._last_lateral_travel_direction = 1
        clearance = FollowWall.Result()
        clearance.has_fresh_lateral_scan = True
        clearance.has_valid_right_lateral_clearance = True
        clearance.final_right_lateral_clearance_mm = 80.0
        manager._last_follow_wall_result = clearance
        manager.get_logger = lambda: SimpleNamespace(warning=lambda _text: None)

        def retreat(distance, *_args, **kwargs):
            assert distance == 180
            assert kwargs['travel_distance_mm'] == -50
            return FollowWall.Result(final_average_distance_mm=180.0,
                                     traveled_distance_mm=-50.0)

        manager._control_wall = retreat
        manager._retreat_from_lateral_wall_before_slot_access('right', 'store')
        assert manager._current_wall_distance_mm == 180.0


@pytest.mark.parametrize('initial,final', [
    (None, (1.0, 0.0, 0.0)), ((1.0, 0.0, 0.0), None), (None, None),
])
def test_shelf_pick_invalidates_distance_without_odometry(initial, final):
    manager = MissionManager.__new__(MissionManager)
    manager._current_wall_distance_mm = 80.0
    manager._base_odometry_snapshot = lambda: final
    manager._update_wall_distance_after_pick(initial)
    assert manager._current_wall_distance_mm is None


def test_pick_odometry_snapshot_requires_fresh_valid_pose(monkeypatch):
    import math
    import mission_manager.node as node_module
    from nav_msgs.msg import Odometry

    manager = MissionManager.__new__(MissionManager)
    now = [10.0]
    monkeypatch.setattr(node_module.time, 'monotonic', lambda: now[0])
    assert manager._base_odometry_snapshot() is None
    message = Odometry()
    message.pose.pose.position.x = 1.0
    message.pose.pose.position.y = 2.0
    message.pose.pose.orientation.z = math.sin(math.pi / 4)
    message.pose.pose.orientation.w = math.cos(math.pi / 4)
    manager._on_odometry(message)
    assert manager._base_odometry_snapshot() == pytest.approx((1, 2, math.pi / 2))
    now[0] += 0.6
    assert manager._base_odometry_snapshot() is None
    message.pose.pose.position.x = math.nan
    manager._on_odometry(message)
    assert manager._base_odometry_snapshot() is None


@pytest.mark.parametrize('slot_overlap', [False, True])
@pytest.mark.parametrize('ending', ['success', 'short', 'invalid', 'failure'])
def test_departure_backward_waits_for_follow_wall(slot_overlap, ending):
    manager = MissionManager.__new__(MissionManager)
    manager._arena = _arena()
    area = manager._arena.service_areas['WS_1']
    manager._arena.service_areas['WS_1'] = replace(
        area, departure=replace(area.departure, distance_mm=100,
                               backward_distance_mm=100))
    manager._current_location = 'WS_1'
    manager._current_lateral_position_mm = 150.0
    manager._current_wall_distance_mm = 40.0
    manager._service_area_vision_active = False
    events = []

    def control(distance, *_args, **kwargs):
        if not events:
            events.append('center')
            assert distance == 40
            assert kwargs['travel_distance_mm'] == -150
            assert kwargs['accept_safety_abort'] is True
            return FollowWall.Result(
                has_valid_reading=True, final_average_distance_mm=40.0,
                traveled_distance_mm=-150.0)
        events.append('wall')
        assert distance == 100
        assert kwargs['travel_distance_mm'] == 0
        assert kwargs['accept_safety_abort'] is False
        return FollowWall.Result(
            has_valid_reading=ending != 'invalid',
            final_average_distance_mm=50.0 if ending == 'short' else 100.0,
            traveled_distance_mm=0.0)

    def backward(departure):
        events.append('backward')
        assert manager._current_wall_distance_mm == 100
        assert manager._current_lateral_position_mm == 0
        assert departure.backward_distance_mm == 100
        if ending == 'failure':
            raise StepFailed('recuo falhou')

    manager._control_wall = control
    manager._backward_departure = backward
    if ending == 'success':
        manager._depart_service_area(slot_overlap=slot_overlap)
    else:
        with pytest.raises(StepFailed):
            manager._depart_service_area(slot_overlap=slot_overlap)
    assert events == (['center', 'wall'] if ending in ('short', 'invalid')
                      else ['center', 'wall', 'backward'])
    assert getattr(manager, '_departure_completed_for', None) == (
        'WS_1' if slot_overlap and ending == 'success' else None)


@pytest.mark.parametrize('ending', ['success', 'odometry', 'cancel', 'drift'])
def test_backward_departure_uses_shelf_function_and_stops(monkeypatch, ending):
    import mission_manager.node as node_module

    manager = MissionManager.__new__(MissionManager)
    manager._cancel_event = threading.Event()
    manager._current_location = 'WS_1'
    manager._current_wall_distance_mm = 100.0
    manager.get_logger = lambda: SimpleNamespace(info=lambda _text: None)
    state = {'time': 0.0, 'x': 0.0, 'vx': 0.0}
    commands = []
    monkeypatch.setattr(node_module.time, 'monotonic', lambda: state['time'])
    monkeypatch.setattr(node_module.rclpy, 'ok', lambda: True)

    def pose():
        if state['time'] > 0 and ending == 'odometry':
            return None
        return state['x'], 0.02 if state['time'] > 0 and ending == 'drift' else 0.0, 0.0

    def publish(vx, vy, wz):
        commands.append((vx, vy, wz))
        state['vx'] = vx

    def wait(dt):
        state['time'] += dt
        state['x'] += state['vx'] * dt
        if ending == 'cancel':
            manager._cancel_event.set()

    manager._base_odometry_snapshot = pose
    manager._publish_departure_velocity = publish
    manager._cancel_event.wait = wait
    manager._cancel_active_child = lambda: None
    departure = replace(_arena().departure_defaults, backward_distance_mm=100,
                        backward_max_speed_m_s=0.08)
    if ending == 'success':
        manager._backward_departure(departure)
        assert state['x'] == pytest.approx(-0.1, abs=0.001)
        assert manager._current_wall_distance_mm == pytest.approx(200, abs=1)
    else:
        with pytest.raises(MissionCanceled if ending == 'cancel' else StepFailed):
            manager._backward_departure(departure)
    assert commands[-1] == (0.0, 0.0, 0.0)
    assert all(-0.08 <= vx <= 0 and vy == wz == 0 for vx, vy, wz in commands)
    if ending == 'odometry':
        assert manager._current_wall_distance_mm is None


@pytest.mark.parametrize('fresh,left_valid,right_valid', [
    (True, True, True), (True, False, True), (False, True, True),
])
def test_table_goal_receives_only_valid_aligned_wall_distances(fresh, left_valid, right_valid):
    manager = MissionManager.__new__(MissionManager)
    result = FollowWall.Result()
    result.has_fresh_lateral_scan = fresh
    result.has_valid_left_lateral_clearance = left_valid
    result.has_valid_right_lateral_clearance = right_valid
    result.final_left_wall_distance_m = 0.23
    result.final_right_wall_distance_m = 0.41
    manager._last_follow_wall_result = result
    goal = PlaceOnTable.Goal()
    manager._configure_table_wall_distances(goal)
    assert goal.left_wall_distance_m == pytest.approx(0.23 if fresh and left_valid else 0.0)
    assert goal.right_wall_distance_m == pytest.approx(0.41 if fresh and right_valid else 0.0)


@pytest.mark.parametrize('action', ['place_on_table', 'place_in_container', 'stack', 'place_on_precision_table'])
def test_destination_search_follows_list_even_when_later_point_is_closer(action):
    manager = _safety_manager()
    manager._current_lateral_position_mm = -240.0
    visited = {0}
    positions = (0, 250, -250)
    step = Step('destination', action)
    moves = []
    manager._move_to_table_position = lambda wall, lateral, *_: moves.append(lateral)
    while manager._move_to_next_place_search_position(step, visited, positions):
        if len(moves) == 2:
            break
    assert moves == [250, -250]
    assert visited == {0, 250, -250}


@pytest.mark.parametrize('cached', [False, True])
def test_front_pp_search_uses_independent_reference_alignment(cached):
    from interfaces.action import PlaceOnPrecisionTable
    manager = _stack_search_manager()
    manager._arena.service_areas['WS_1'] = replace(
        manager._arena.service_areas['WS_1'], area_type='PP')
    manager._arena.service_areas['SH_source'] = replace(
        manager._arena.service_areas['WS_1'], area_id='SH_source', area_type='SH')
    manager._world_state.commit_pick(5, 'SH_source')
    manager._arena = replace(manager._arena, pickup_recovery=replace(
        manager._arena.pickup_recovery,
        precision_preferred_tag_x_m=-.05, precision_preferred_tag_y_m=-.18,
        precision_front_preferred_tag_x_m=.03, precision_front_preferred_tag_y_m=-.25,
        precision_front_wall_tolerance_mm=3, precision_front_travel_tolerance_mm=4,
        precision_front_timeout_s=9.,
    ))
    manager._place_precision_client = object()
    manager._pp_reference_observations = {}
    if cached:
        manager._pp_reference_observations[('WS_1', 42)] = TagObservation(
            'WS_1', 200., 325., 200, 325., _pp_reference_detection(42, 0., -.22))
    manager._pp_aligned_reference = ('WS_1', 42, 200., 0.)
    moves, recoveries, goals = [], [], []

    def move(wall, lateral, _description):
        moves.append((wall, lateral))
        manager._current_wall_distance_mm = float(wall)
        manager._current_lateral_position_mm = float(lateral)
        return True

    def call(_client, goal, *_args, **_kwargs):
        goals.append((goal.use_front_place, goal.require_alignment))
        if goal.require_alignment:
            result = _place_result(PlaceOnPrecisionTable, ManipulationResult.MOTION_FAILED)
            result.has_detected_pose = True
            result.recovery_reason = PlaceOnPrecisionTable.Result.RECOVERY_ALIGNMENT_REQUIRED
            return result
        return _place_result(PlaceOnPrecisionTable, ManipulationResult.SUCCESS,
                             location=ManipulationResult.LOCATION_DESTINATION)

    manager._move_to_table_position = move
    manager._call_action = call
    manager._recover_pick = lambda _result, _step, **kwargs: recoveries.append(kwargs['config'])
    manager._execute_manipulation(Step('pp', 'place_on_precision_table', tag_id=5, reference_tag_id=42))
    assert all(front for front, _ in goals)
    assert manager._pp_aligned_reference is None
    if cached:
        assert moves == [(230, 350.)]
        assert goals == [(True, False)]
    else:
        assert goals == [(True, True), (True, False)]
        config, = recoveries
        assert (config.preferred_tag_x_m, config.preferred_tag_y_m) == pytest.approx((.03, -.25))
        assert (config.wall_tolerance_mm, config.travel_tolerance_mm, config.timeout_s) == (3, 4, 9.)
