"""Contract v3 regressions and real exports from Commander 4b4a0b1, seed 42."""
from copy import deepcopy
import json
from pathlib import Path

import pytest
import yaml

from mission_manager.errors import ConfigurationError
from mission_manager.generate_plan import parser, serialize_plan, write_validated
from mission_manager.loaders import load_arena
from mission_manager.plan_optimizer import import_commander, optimize
from mission_manager.scheduler import Scheduler


PACKAGE = Path(__file__).parents[1]
FIXTURES = PACKAGE / 'test/fixtures/commander'


@pytest.fixture
def arena():
    return load_arena(PACKAGE / 'config/arena.yaml')


def read_task(prova='FINAL'):
    return yaml.safe_load((FIXTURES / f'{prova}_seed42_equipe.yaml').read_text())


def generate(raw, arena, tmp_path):
    result = optimize(import_commander(raw, arena), lambda a, b: float(a != b), plan_id='test')
    plan = write_validated(result.document, tmp_path / 'test.yaml', arena,
                           ['left', 'right'], source_task=raw)
    return result, plan


@pytest.mark.parametrize('prova', ['BMT', 'BTT1', 'BTT2', 'AMT', 'ATT1', 'ATT2', 'FINAL'])
def test_real_exports_optimize_and_validate_all_seven_missions(prova, arena, tmp_path):
    raw = read_task(prova)
    result, plan = generate(raw, arena, tmp_path)
    assert plan.finish and plan.initial_location == 'start'
    assert 'possible_tag_ids' not in yaml.safe_dump(result.document)
    if prova == 'AMT':
        assert dict(plan.visits[0].pp_final_state) == raw['finish_state']['PP']['slots']
    else:
        tasks = [t for visit in plan.visits for t in visit.tasks]
        for area, entry in raw['finish_state'].items():
            for color, tags in entry.get('containers', {}).items():
                assert {tag for t in tasks if t.action == 'place_in_container'
                        and t.container_color == color.lower() for tag in t.tag_ids} == set(tags)
            for reference, cube in (entry.get('slots') or {}).items():
                if cube is not None:
                    assert any(t.action == 'place_on_precision_table' and t.tag_ids == (cube,)
                               and t.reference_tag_id == reference for t in tasks)


def test_table_and_each_container_are_distinct_destinations(arena, tmp_path):
    raw = read_task('BTT1')
    raw.update(active_service_areas=['WS_1', 'WS_2'], objects=[{'id': i, 'color': 'BLUE' if i % 2 else 'RED'} for i in [1, 2, 3, 4]],
               containers=[{'at': 'WS_2', 'color': 'RED'}, {'at': 'WS_2', 'color': 'BLUE'}],
               start_state={'WS_1': {'obj_ids': [1, 2, 3], 'table': [3, 1, 2]},
                            'WS_2': {'obj_ids': [4], 'table': [4],
                                     'containers': {'RED': [], 'BLUE': []}}},
               finish_state={'WS_1': {'obj_ids': [], 'table': []},
                             'WS_2': {'obj_ids': [1, 2, 3, 4], 'table': [4, 3],
                                      'containers': {'RED': [2], 'BLUE': [1]}}})
    _, plan = generate(raw, arena, tmp_path)
    deliveries = [t for v in plan.visits for t in v.tasks if t.action != 'pick']
    assert {(t.action, t.container_color, t.tag_ids) for t in deliveries} == {
        ('place_on_table', None, (3,)), ('place_in_container', 'red', (2,)),
        ('place_in_container', 'blue', (1,))}
    assert all(4 not in t.tag_ids for v in plan.visits for t in v.tasks)


def test_table_to_container_in_same_workstation_is_still_work(arena, tmp_path):
    raw = read_task('BMT')
    raw.update(active_service_areas=['WS_1'], objects=[{'id': 1, 'color': 'RED'}],
               containers=[{'at': 'WS_1', 'color': 'RED'}],
               start_state={'WS_1': {'obj_ids': [1], 'table': [1], 'containers': {'RED': []}}},
               finish_state={'WS_1': {'obj_ids': [1], 'table': [], 'containers': {'RED': [1]}}})
    _, plan = generate(raw, arena, tmp_path)
    assert [t.action for t in plan.visits[0].tasks] == ['pick', 'place_in_container']


def test_same_container_color_can_exist_at_multiple_workstations(arena):
    raw = read_task('ATT2')
    raw['containers'].append({'at': 'WS_1', 'color': 'RED'})
    for name in ('start_state', 'finish_state'):
        raw[name]['WS_1']['containers'] = {'RED': []}
    import_commander(raw, arena)


def test_stack_group_uses_declared_reference_and_confirmed_top(arena, tmp_path):
    raw = read_task()
    raw['stacking_areas']['WS_4']['reference_tag'] = 41
    # The exported layer order does not constrain the grouped stack task.
    _, plan = generate(raw, arena, tmp_path)
    visit = next(v for v in plan.visits if v.target == 'WS_4')
    assert len(visit.tasks) == 1
    assert set(visit.tasks[0].tag_ids) == set(raw['finish_state']['WS_4']['stack'])
    assert visit.tasks[0].support_tag_id == 41
    scheduler = Scheduler(plan, ('left', 'right'))
    state = scheduler.initial_state
    seen = []
    for _ in range(100):
        if scheduler.complete(state):
            break
        choice = scheduler.select(state, {}, allow_unobserved=True)
        assert choice is not None
        if choice.step.action == 'stack':
            seen.append((choice.step.tag_id, choice.step.support_tag_id))
        state = choice.next_state
    assert scheduler.complete(state)
    assert len(seen) == 2
    assert {tag for tag, _support in seen} == set(raw['finish_state']['WS_4']['stack'])
    assert seen[0][1] == 41 and seen[1][1] == seen[0][0]


def test_amt_keeps_explicit_start_and_non_numeric_order_of_slot_references(arena, tmp_path):
    raw = read_task('AMT')
    refs = [107, 104, 102, 105, 101, 103, 106]
    raw['precision_tables']['PP']['slot_tags'] = refs
    start = dict(zip(refs, [6, 5, 4, 3, 2, 1, None]))
    final = dict(zip(refs, [1, 2, 3, 4, 5, 6, None]))
    raw['start_state']['PP']['slots'] = start
    raw['finish_state']['PP']['slots'] = final
    result, plan = generate(raw, arena, tmp_path)
    assert result.document['visits'][0]['tasks'] == [{'start_state': start}, {'final_state': final}]
    assert dict(plan.visits[0].pp_start_state) == start
    assert dict(plan.visits[0].pp_final_state) == final
    assert plan.visits[0].tasks


@pytest.mark.parametrize('mutate', [
    lambda r: r['start_state']['WS_1'].pop('table'),
    lambda r: r['start_state']['WS_1'].update(cont_colors=['RED']),
    lambda r: r['finish_state']['WS_5']['containers'].update(BLUE=[]),
    lambda r: r['finish_state']['WS_5']['table'].append(2),
    lambda r: r['finish_state']['WS_4'].update(stack=[3, 3]),
    lambda r: r['precision_tables']['PP'].update(slot_tags=[101] * 7),
    lambda r: r['stacking_areas']['WS_4'].update(reference_tag=101),
    lambda r: r['stacking_areas']['WS_4'].update(reference_tag=3),
    lambda r: r.pop('stacking_areas'),
    lambda r: r.pop('precision_tables'),
    lambda r: r['finish_state']['PP'].update(slots=None),
    lambda r: r['start_state']['PP'].update(slots=None),
    lambda r: r['finish_state']['PP']['slots'].update({True: None}),
    lambda r: r['finish_state']['PP']['slots'].update({101: True}),
    lambda r: r['finish_state']['SH_1']['levels'].pop('TOP'),
    lambda r: r['containers'].append(deepcopy(r['containers'][0])),
    lambda r: r['containers'][0].update(at='PP'),
    lambda r: r['objects'][0].update(color='GREEN'),
])
def test_inconsistent_or_old_team_contract_rejected(arena, mutate):
    raw = read_task()
    mutate(raw)
    with pytest.raises(ConfigurationError):
        import_commander(raw, arena)


def test_header_reports_explicit_placements_and_cli_has_no_reference_override(arena):
    raw = read_task()
    result = optimize(import_commander(raw, arena), lambda a, b: 1., plan_id='test')
    text = serialize_plan(result.document, source_task=raw)
    assert f"stack: inicial=[]; final={raw['finish_state']['WS_4']['stack']}" in text
    area = raw['containers'][0]['at']
    assert f"containers: inicial={raw['start_state'][area]['containers']}; final={raw['finish_state'][area]['containers']}" in text
    assert 'slots: inicial=' in text
    assert '--pp-reference' not in parser().format_help()


def test_versioned_metaarena_retains_local_inventory_and_areas(arena):
    meta = json.loads((PACKAGE / 'config/metaarena.json').read_text())
    assert meta['schema_version'] == 6
    assert {a['id'] for a in meta['areas']} == {
        *(f'WS_{i}' for i in range(1, 11)),
        *(f'SH_{i}' for i in range(1, 5)), 'PP_1', 'PP_2'}
    assert set(arena.service_areas) == {a['id'] for a in meta['areas']}
    types = {'WS': 'WORKSTATION', 'SH': 'SHELF', 'PP': 'PRECISION'}
    for area in meta['areas']:
        source = arena.service_areas[area['id']]
        assert area['tipo'] == types[source.area_type]
        assert area['altura_cm'] == (source.height_cm if source.area_type == 'WS' else None)
        if source.area_type == 'PP':
            assert area['slot_tags'] == list(range(101, 108))
    assert next(a for a in meta['areas'] if a['id'] == 'WS_4')['tag_referencia'] == 200
    assert len(meta['cubos']) == 14
    assert meta['containers'] == {'BLUE': 2, 'RED': 2}


@pytest.mark.parametrize('area', ['WS_1', 'WS_4', 'WS_7'])
@pytest.mark.parametrize('prova', ['ATT1', 'FINAL'])
def test_stacking_zone_follows_task_workstation(arena, tmp_path, area, prova):
    from dataclasses import replace
    raw = read_task(prova)
    # Swap the zone and a normal table; WS_7 also proves no fixed zone ID is required.
    arena.service_areas['WS_7'] = replace(arena.service_areas['WS_4'])
    renames = {'WS_4': area, area: 'WS_4'}
    raw['active_service_areas'] = [renames.get(a, a) for a in raw['active_service_areas']]
    for name in ('start_state', 'finish_state', 'stacking_areas'):
        raw[name] = {renames.get(a, a): entry for a, entry in raw[name].items()}
    for container in raw.get('containers', []):
        container['at'] = renames.get(container['at'], container['at'])
    _, plan = generate(raw, arena, tmp_path)
    visits = [v for v in plan.visits if any(t.action == 'stack' for t in v.tasks)]
    assert len(visits) == 1 and visits[0].target == area
    assert visits[0].tasks[0].support_tag_id == raw['stacking_areas'][area]['reference_tag']


@pytest.mark.parametrize('prova', ['BMT', 'BTT1', 'BTT2', 'ATT2'])
def test_local_stacking_table_is_normal_workstation_without_zone(arena, tmp_path, prova):
    raw = {'task_id': prova, 'active_service_areas': ['WS_1', 'WS_4'],
           'objects': [{'id': 1, 'color': 'BLUE'}],
           'start_state': {'WS_1': {'obj_ids': [1], 'table': [1]},
                           'WS_4': {'obj_ids': [], 'table': []}},
           'finish_state': {'WS_1': {'obj_ids': [], 'table': []},
                            'WS_4': {'obj_ids': [1], 'table': [1]}}}
    _, plan = generate(raw, arena, tmp_path)
    assert plan.visits[-1].target == 'WS_4'
    assert plan.visits[-1].tasks[0].action == 'place_on_table'
    raw['containers'] = [{'color': 'BLUE', 'at': 'WS_4'}]
    raw['start_state']['WS_4']['containers'] = {'BLUE': []}
    raw['finish_state']['WS_4'].update(table=[], containers={'BLUE': [1]})
    (tmp_path / 'test.yaml').unlink()
    _, plan = generate(raw, arena, tmp_path)
    assert plan.visits[-1].tasks[0].action == 'place_in_container'


@pytest.mark.parametrize('mutate', [
    lambda r: r.update(task_id='ATT2'),
    lambda r: r['stacking_areas'].update(WS_1={'reference_tag': 201}),
    lambda r: r['stacking_areas'].update(SH_1=r['stacking_areas'].pop('WS_4')),
    lambda r: r['stacking_areas'].update(WS_99=r['stacking_areas'].pop('WS_4')),
    lambda r: r['containers'].append({'at': 'WS_4', 'color': 'BLUE'}),
    lambda r: r['finish_state']['WS_4']['table'].append(r['finish_state']['WS_4']['stack'][0]),
    lambda r: r['finish_state']['WS_1'].update(stack=[]),
    lambda r: r['objects'][0].pop('color'),
    lambda r: r['objects'][0].update(color=[]),
    lambda r: [o.update(color='BLUE' if o['color'] == 'RED' else 'RED') for o in r['objects']],
])
def test_v3_rejects_invalid_zone_and_colors(arena, mutate):
    raw = read_task()
    mutate(raw)
    with pytest.raises(ConfigurationError):
        import_commander(raw, arena)
