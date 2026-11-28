"""Return to lateral zero before changing the distance to the table."""
import math
from dataclasses import replace

from interfaces.action import FollowWall
import pytest

from mission_manager.errors import StepFailed
from mission_manager.models import Step
from mission_manager.node import MissionManager
from test_executor_helpers import _safety_manager


def manager_with_motion(lateral, wall):
    manager = _safety_manager()
    manager._current_lateral_position_mm = lateral
    manager._current_wall_distance_mm = wall
    manager._move_to_table_position = MissionManager._move_to_table_position.__get__(manager)
    manager._run_area_motion = lambda prepare, move, **_kwargs: (prepare(), move())[1]
    calls = []

    def control(distance, _tolerance, _timeout, description, **kwargs):
        travel = kwargs['travel_distance_mm']
        calls.append((distance, travel))
        return FollowWall.Result(
            has_valid_reading=True, final_average_distance_mm=float(distance),
            traveled_distance_mm=float(travel))

    manager._control_wall = control
    return manager, calls


@pytest.mark.parametrize('lateral', [-375.0, 375.0])
def test_next_tag_search_returns_to_zero_at_safety_distance_first(lateral):
    manager, calls = manager_with_motion(lateral, 60.0)
    manager._visited_search_positions = {'WS_1': {0, 250, -250}}
    manager._refresh_failed_step(Step('first_pick', 'pick', tag_id=1))

    assert manager._move_to_next_search_position(2)

    assert calls == [(60, round(-lateral)), (200, 0)]
    assert manager._current_lateral_position_mm == 0
    assert manager._current_wall_distance_mm == 200


@pytest.mark.parametrize('lateral', [-375.0, 375.0])
@pytest.mark.parametrize('wall', [60.0, 300.0])
def test_departure_centers_before_front_alignment(lateral, wall):
    manager, calls = manager_with_motion(lateral, wall)

    manager._depart_service_area(slot_overlap=True)

    assert calls == [(round(wall), round(-lateral)), (250, 0)]
    assert manager._current_lateral_position_mm == 0
    assert manager._current_wall_distance_mm == 250
    assert manager._departure_completed_for == 'WS_1'


@pytest.mark.parametrize('global_value,area_value,enabled', [
    (False, None, False), (True, None, True),
    (False, True, True), (True, False, False),
])
@pytest.mark.parametrize('departure', [False, True])
def test_motion_respects_global_flag_and_area_override(global_value, area_value, enabled, departure):
    manager, calls = manager_with_motion(375.0, 60.0)
    manager._arena = replace(
        manager._arena, center_before_front_alignment_default=global_value)
    manager._arena.service_areas['WS_1'] = replace(
        manager._arena.service_areas['WS_1'], center_before_front_alignment=area_value)

    if departure:
        manager._depart_service_area(slot_overlap=True)
    else:
        manager._move_to_table_position(200, 0, 'busca da próxima tag')

    target = 250 if departure else 200
    assert calls == ([(60, -375), (target, 0)] if enabled else [(target, -375)])
    assert manager._current_lateral_position_mm == 0
    assert manager._current_wall_distance_mm == target


@pytest.mark.parametrize('lateral,wall,expected', [
    (0.0, 60.0, [(200, 0)]),
    (5.0, 60.0, [(200, 0)]),
    (375.0, 200.0, [(200, -375)]),
    (0.0, 200.0, []),
])
def test_centering_omits_unnecessary_movements(lateral, wall, expected):
    manager, calls = manager_with_motion(lateral, wall)

    manager._move_to_table_position(200, 0, 'retorno ao centro')

    assert calls == expected


@pytest.mark.parametrize('failure', ['short', 'invalid', 'nan', 'distance', 'action'])
@pytest.mark.parametrize('departure', [False, True])
def test_unconfirmed_centering_blocks_frontal_motion(failure, departure):
    manager, calls = manager_with_motion(375.0, 60.0)

    def control(distance, _tolerance, _timeout, _description, **kwargs):
        calls.append((distance, kwargs['travel_distance_mm']))
        if failure == 'action':
            raise StepFailed('falha na centralização')
        return FollowWall.Result(
            has_valid_reading=failure != 'invalid',
            final_average_distance_mm=(math.nan if failure == 'nan' else
                                       100.0 if failure == 'distance' else 60.0),
            traveled_distance_mm=-300.0 if failure == 'short' else -375.0)

    manager._control_wall = control
    with pytest.raises(StepFailed):
        if departure:
            manager._depart_service_area(slot_overlap=True)
        else:
            manager._move_to_table_position(200, 0, 'retorno ao centro')

    assert calls == [(60, -375)]
    assert getattr(manager, '_departure_completed_for', None) is None
