"""All active areas participate in the route, including areas without work."""
from itertools import permutations
from pathlib import Path

import pytest
import yaml

from mission_manager.errors import ConfigurationError
from mission_manager.generate_plan import write_validated
from mission_manager.loaders import load_arena
from mission_manager.plan_optimizer import Mission, Transport, import_commander, optimize


PACKAGE = Path(__file__).parents[1]


def test_import_keeps_active_empty_and_stationary_areas(tmp_path):
    arena = load_arena(PACKAGE / 'config/arena.yaml')
    raw = {
        'task_id': 'BMT', 'active_service_areas': ['WS_1', 'WS_2', 'WS_3', 'SH_1'],
        'objects': [{'id': 1, 'color': 'BLUE'}, {'id': 2, 'color': 'RED'}],
        'start_state': {
            'WS_1': {'obj_ids': [1], 'table': [1]},
            'WS_2': {'obj_ids': [], 'table': []},
            'WS_3': {'obj_ids': [2], 'table': [2]},
            'SH_1': {'obj_ids': [], 'levels': {'BOTTOM': [], 'TOP': []}},
        },
        'finish_state': {
            'WS_1': {'obj_ids': [], 'table': []},
            'WS_2': {'obj_ids': [1], 'table': [1]},
            'WS_3': {'obj_ids': [2], 'table': [2]},
            'SH_1': {'obj_ids': [], 'levels': {'BOTTOM': [], 'TOP': []}},
        },
    }
    mission = import_commander(raw, arena)
    assert set(mission.targets) == set(raw['active_service_areas'])
    assert len(mission.transports) == 1
    result = optimize(mission, lambda a, b: float(a != b), plan_id='all_areas', objective='distance')
    path = tmp_path / 'all_areas.yaml'
    plan = write_validated(result.document, path, arena, ['left', 'right'], source_task=raw)
    assert {v.target for v in plan.visits} == set(raw['active_service_areas'])
    assert 'WS_5' not in {v.target for v in plan.visits}
    entries = yaml.safe_load(path.read_text())['visits']
    assert [v for v in entries if v['target'] == 'WS_3'] == [{'target': 'WS_3'}]
    assert [v for v in entries if v['target'] == 'SH_1'] == [{'target': 'SH_1'}]
    assert all(not v.tasks for v in plan.visits if v.target in {'WS_3', 'SH_1'})


@pytest.mark.parametrize('route', [
    ('X', 'A', 'B', 'Y'),  # Visit before pickup and after delivery.
    ('A', 'X', 'B', 'Y'),  # Visit while carrying the object, before its delivery.
    ('A', 'B', 'Y', 'X'),  # Both visits belong after the work.
])
@pytest.mark.parametrize('objective', ['distance', 'visits', 'visits_then_distance'])
def test_required_visits_are_jointly_optimized_not_appended(route, objective):
    mission = Mission((Transport(1, 'A', 'B', 'place_on_table'),), active_areas=('A', 'B', 'X', 'Y'))
    chain = ('start', *route, 'finish')
    cheap = set(zip(chain, chain[1:]))

    def distance(a, b):
        return 1.0 if (a, b) in cheap else 20.0

    result = optimize(mission, distance, plan_id='route', objective=objective)
    assert [v['target'] for v in result.document['visits']] == list(route)
    candidates = []
    for candidate in permutations(mission.targets):
        if candidate.index('A') < candidate.index('B'):
            points = ('start', *candidate, 'finish')
            candidates.append(sum(distance(a, b) for a, b in zip(points, points[1:])))
    assert result.distance_m == min(candidates) == 5
    assert all(v == {'target': v['target']} for v in result.document['visits'] if v['target'] in {'X', 'Y'})


def test_unreachable_active_empty_area_prevents_partial_plan():
    mission = Mission((Transport(1, 'A', 'B', 'place_on_table'),), active_areas=('A', 'B', 'X'))
    with pytest.raises(ConfigurationError, match='Nenhuma rota viável'):
        optimize(mission, lambda a, b: float('inf') if b == 'X' else 1., plan_id='route')


def test_navigation_only_mission_visits_all_areas():
    mission = Mission((), active_areas=('A', 'B'))
    result = optimize(mission, lambda a, b: 1., plan_id='route', objective='distance')
    assert {v['target'] for v in result.document['visits']} == {'A', 'B'}
    assert all(set(v) == {'target'} for v in result.document['visits'])
    assert result.distance_m == 3
