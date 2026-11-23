"""Reference tags are unique within a PP; multiple PPs may share their IDs."""
from pathlib import Path

import pytest

from mission_manager.commander_task import Position, parse_commander
from mission_manager.errors import ConfigurationError
from mission_manager.generate_plan import write_validated
from mission_manager.loaders import load_arena
from mission_manager.plan_optimizer import import_commander, optimize


PACKAGE = Path(__file__).parents[1]


def task():
    return {
        'task_id': 'BTT1', 'active_service_areas': ['WS_1', 'PP_1', 'PP_2'],
        'objects': [{'id': 1, 'color': 'BLUE'}, {'id': 2, 'color': 'RED'}],
        'precision_tables': {area: {'slot_tags': [101, 102]} for area in ('PP_1', 'PP_2')},
        'start_state': {
            'WS_1': {'obj_ids': [1, 2], 'table': [1, 2]},
            'PP_1': {'obj_ids': [], 'slots': {101: None, 102: None}},
            'PP_2': {'obj_ids': [], 'slots': {101: None, 102: None}},
        },
        'finish_state': {
            'WS_1': {'obj_ids': [], 'table': []},
            'PP_1': {'obj_ids': [2], 'slots': {101: 2, 102: None}},
            'PP_2': {'obj_ids': [1], 'slots': {101: 1, 102: None}},
        },
    }


def test_reused_references_keep_distinct_positions_and_plan_targets(tmp_path):
    arena = load_arena(PACKAGE / 'config/arena.yaml')
    raw = task()
    parsed = parse_commander(raw, arena)
    assert parsed.start[1] == Position('WS_1', 'table')
    assert parsed.finish[1] == Position('PP_2', 'slot', 101)
    assert parsed.finish[2] == Position('PP_1', 'slot', 101)
    result = optimize(import_commander(raw, arena), lambda a, b: float(a != b), plan_id='two_pps')
    plan = write_validated(result.document, tmp_path / 'two_pps.yaml', arena,
                           ['left', 'right'], source_task=raw)
    deliveries = {(visit.target, step.tag_ids, step.reference_tag_id)
                  for visit in plan.visits for step in visit.tasks
                  if step.action == 'place_on_precision_table'}
    assert deliveries == {('PP_1', (2,), 101), ('PP_2', (1,), 101)}


@pytest.mark.parametrize('area', ['PP_1', 'PP_2'])
@pytest.mark.parametrize('tags', [[101, 101], [101, 1], [101, -1], [101, True], [101, '102']])
def test_duplicates_within_table_and_invalid_tags_remain_rejected(area, tags):
    raw = task()
    raw['precision_tables'][area]['slot_tags'] = tags
    with pytest.raises(ConfigurationError, match=rf'precision_tables\.{area}\.slot_tags'):
        parse_commander(raw, load_arena(PACKAGE / 'config/arena.yaml'))
