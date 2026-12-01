from pathlib import Path

import pytest

from mission_manager.errors import ConfigurationError
from mission_manager.loaders import load_arena, load_plan, validate_plan


PACKAGE = Path(__file__).parents[1]


@pytest.mark.parametrize('global_value', [None, False, True])
@pytest.mark.parametrize('area_value', [None, False, True])
def test_center_before_front_alignment_inherits_and_overrides(tmp_path, global_value, area_value):
    import yaml
    raw = yaml.safe_load(VALID_ARENA)
    if global_value is not None:
        raw['center_before_front_alignment_default'] = global_value
    if area_value is not None:
        raw['service_areas']['WS_1']['center_before_front_alignment'] = area_value

    arena = load_arena(_write(tmp_path, 'arena.yaml', yaml.safe_dump(raw)))

    expected_default = global_value if global_value is not None else False
    assert arena.center_before_front_alignment_default is expected_default
    assert arena.service_areas['WS_1'].center_before_front_alignment is (
        area_value if area_value is not None else expected_default)
    assert arena.service_areas['WS_3'].center_before_front_alignment is expected_default


@pytest.mark.parametrize('value', [None, 0, 1, 'true', 'false'])
@pytest.mark.parametrize('local', [False, True])
def test_center_before_front_alignment_requires_boolean(tmp_path, value, local):
    import yaml
    raw = yaml.safe_load(VALID_ARENA)
    if local:
        raw['service_areas']['WS_1']['center_before_front_alignment'] = value
    else:
        raw['center_before_front_alignment_default'] = value
    with pytest.raises(ConfigurationError, match='center_before_front_alignment'):
        load_arena(_write(tmp_path, 'arena.yaml', yaml.safe_dump(raw)))


def test_shipped_arena_enables_center_before_front_alignment_only_for_ws6():
    arena = load_arena(PACKAGE / 'config' / 'arena.yaml')
    assert arena.center_before_front_alignment_default is False
    assert {area_id for area_id, area in arena.service_areas.items()
            if area.center_before_front_alignment} == {'WS_6'}


def test_apriltag_observation_state_uses_default_and_area_override(tmp_path):
    import yaml
    raw = yaml.safe_load(VALID_ARENA)
    raw['apriltag_observation_state_default'] = 'detect_apriltags'
    raw['service_areas']['WS_1']['apriltag_observation_state'] = 'detect_apriltags_inclined'
    arena = load_arena(_write(tmp_path, 'arena.yaml', yaml.safe_dump(raw)))
    assert arena.apriltag_observation_state_default == 'detect_apriltags'
    assert arena.service_areas['WS_1'].apriltag_observation_state == 'detect_apriltags_inclined'
    assert arena.service_areas['WS_3'].apriltag_observation_state == 'detect_apriltags'


@pytest.mark.parametrize('value', ['', '   ', None, 1, True])
def test_apriltag_observation_state_rejects_invalid_values(tmp_path, value):
    import yaml
    raw = yaml.safe_load(VALID_ARENA)
    raw['service_areas']['WS_1']['apriltag_observation_state'] = value
    with pytest.raises(ConfigurationError, match='apriltag_observation_state'):
        load_arena(_write(tmp_path, 'arena.yaml', yaml.safe_dump(raw)))



def test_safety_observation_state_uses_global_and_area_override(tmp_path):
    import yaml
    raw = yaml.safe_load(VALID_ARENA)
    raw['apriltag_safety_observation_state_default'] = 'detect_apriltags_inclined'
    raw['service_areas']['WS_1']['apriltag_safety_observation_state'] = 'detect_apriltags_shelf'
    arena = load_arena(_write(tmp_path, 'arena.yaml', yaml.safe_dump(raw)))
    assert arena.apriltag_safety_observation_state_default == 'detect_apriltags_inclined'
    assert arena.service_areas['WS_1'].apriltag_safety_observation_state == 'detect_apriltags_shelf'
    assert arena.service_areas['WS_3'].apriltag_safety_observation_state == 'detect_apriltags_inclined'
    legacy = load_arena(_write(tmp_path, 'legacy.yaml', VALID_ARENA))
    assert legacy.apriltag_safety_observation_state_default is None
    assert legacy.service_areas['WS_1'].apriltag_safety_observation_state is None


@pytest.mark.parametrize('value', ['', '   ', None, 1, True])
@pytest.mark.parametrize('scope', ['global', 'area'])
def test_safety_observation_state_rejects_invalid_values(tmp_path, value, scope):
    import yaml
    raw = yaml.safe_load(VALID_ARENA)
    if scope == 'global':
        raw['apriltag_safety_observation_state_default'] = value
    else:
        raw['service_areas']['WS_1']['apriltag_safety_observation_state'] = value
    with pytest.raises(ConfigurationError, match='apriltag_safety_observation_state'):
        load_arena(_write(tmp_path, 'arena.yaml', yaml.safe_dump(raw)))


def test_lateral_clearance_is_individual_per_area(tmp_path):
    import yaml
    raw = yaml.safe_load(VALID_ARENA)
    raw['service_areas']['WS_1']['minimum_lateral_clearance_mm'] = 0
    raw['service_areas']['WS_3']['minimum_lateral_clearance_mm'] = 75
    arena = load_arena(_write(tmp_path, 'arena.yaml', yaml.safe_dump(raw)))
    assert arena.service_areas['WS_1'].minimum_lateral_clearance_mm == 0
    assert arena.service_areas['WS_3'].minimum_lateral_clearance_mm == 75
    legacy = load_arena(_write(tmp_path, 'legacy.yaml', VALID_ARENA))
    assert legacy.service_areas['WS_1'].minimum_lateral_clearance_mm is None


@pytest.mark.parametrize('value', [-1, 1.5, True, '40', None])
def test_lateral_clearance_rejects_invalid_area_values(tmp_path, value):
    import yaml
    raw = yaml.safe_load(VALID_ARENA)
    raw['service_areas']['WS_1']['minimum_lateral_clearance_mm'] = value
    with pytest.raises(ConfigurationError, match='minimum_lateral_clearance_mm'):
        load_arena(_write(tmp_path, 'arena.yaml', yaml.safe_dump(raw)))


def test_alignment_ignore_duration_is_individual_per_area(tmp_path):
    import yaml
    raw = yaml.safe_load(VALID_ARENA)
    raw['service_areas']['WS_1']['alignment_error_ignore_sec'] = 0
    raw['service_areas']['WS_3']['alignment_error_ignore_sec'] = 3.5
    arena = load_arena(_write(tmp_path, 'arena.yaml', yaml.safe_dump(raw)))
    assert arena.service_areas['WS_1'].alignment_error_ignore_sec == 0.0
    assert arena.service_areas['WS_3'].alignment_error_ignore_sec == 3.5
    legacy = load_arena(_write(tmp_path, 'legacy.yaml', VALID_ARENA))
    assert legacy.service_areas['WS_1'].alignment_error_ignore_sec is None


@pytest.mark.parametrize('value', [-1, float('nan'), float('inf'), True, '1', None])
def test_alignment_ignore_duration_rejects_invalid_values(tmp_path, value):
    import yaml
    raw = yaml.safe_load(VALID_ARENA)
    raw['service_areas']['WS_1']['alignment_error_ignore_sec'] = value
    with pytest.raises(ConfigurationError, match='alignment_error_ignore_sec'):
        load_arena(_write(tmp_path, 'arena.yaml', yaml.safe_dump(raw)))


def test_stack_alignment_targets_are_independent(tmp_path):
    import yaml
    raw = yaml.safe_load(VALID_ARENA)
    raw['pickup_recovery'].update({
        'stack_preferred_tag_x_m': 0.03, 'stack_preferred_tag_y_m': -0.27,
        'shelf_preferred_tag_y_m': -0.32,
    })
    arena = load_arena(_write(tmp_path, 'arena.yaml', yaml.safe_dump(raw)))
    assert arena.pickup_recovery.stack_preferred_tag_x_m == pytest.approx(0.03)
    assert arena.pickup_recovery.stack_preferred_tag_y_m == pytest.approx(-0.27)
    assert arena.pickup_recovery.shelf_preferred_tag_y_m == pytest.approx(-0.32)
    assert arena.pickup_recovery.preferred_tag_y_m == pytest.approx(-0.22)


def test_area_recovery_merges_partial_overrides_and_keeps_global_defaults(tmp_path):
    import yaml
    raw = yaml.safe_load(VALID_ARENA)
    raw['table_place_search_positions_mm'] = [0, 250, -250]
    raw['service_areas']['WS_1'].update({
        'pickup_recovery': {'enabled': False, 'search_positions_mm': [0, -100, 100],
                            'max_reposition_attempts': 3},
        'table_place_search_positions_mm': [0, 100, -100],
    })
    arena = load_arena(_write(tmp_path, 'arena.yaml', yaml.safe_dump(raw)))
    local = arena.service_areas['WS_1'].pickup_recovery
    assert not local.enabled and local.max_reposition_attempts == 3
    assert local.search_positions_mm == (0, -100, 100)
    assert local.timeout_s == arena.pickup_recovery.timeout_s
    assert local.preferred_tag_y_m == arena.pickup_recovery.preferred_tag_y_m
    assert arena.service_areas['WS_1'].table_place_search_positions_mm == (0, 100, -100)
    assert arena.pickup_recovery.enabled
    assert arena.pickup_recovery.search_positions_mm == (0, 250, -250)
    assert arena.table_place_search_positions_mm == (0, 250, -250)
    assert arena.service_areas['WS_3'].pickup_recovery is None
    assert arena.service_areas['WS_3'].table_place_search_positions_mm is None


@pytest.mark.parametrize('override, field', [
    ({'pickup_recovery': {'enabled': 'false'}}, 'enabled'),
    ({'pickup_recovery': {'unknown': 1}}, 'unknown'),
    ({'pickup_recovery': {'search_positions_mm': [0, 400]}}, 'search_positions_mm'),
    ({'pickup_recovery': {'minimum_lateral_position_mm': -100}}, 'search_positions_mm'),
    ({'pickup_recovery': {'safety_search_positions_mm': [400]}}, 'safety_search_positions_mm'),
    ({'pickup_recovery': {'safety_search_led_on_enabled': 1}}, 'safety_search_led_on_enabled'),
    ({'pickup_recovery': {'safety_search_led_off_enabled': 'false'}}, 'safety_search_led_off_enabled'),
    ({'table_place_search_positions_mm': []}, 'table_place_search_positions_mm'),
    ({'table_place_search_positions_mm': [0, 0]}, 'table_place_search_positions_mm'),
    ({'table_place_search_positions_mm': [100]}, 'table_place_search_positions_mm'),
    ({'table_place_search_positions_mm': [0, 400]}, 'table_place_search_positions_mm'),
])
def test_invalid_area_search_settings_are_rejected(tmp_path, override, field):
    import yaml
    raw = yaml.safe_load(VALID_ARENA)
    raw['service_areas']['WS_1'].update(override)
    with pytest.raises(ConfigurationError, match=f'arena.service_areas.WS_1.*{field}'):
        load_arena(_write(tmp_path, 'arena.yaml', yaml.safe_dump(raw)))


def test_inherited_table_positions_must_fit_area_limits(tmp_path):
    import yaml
    raw = yaml.safe_load(VALID_ARENA)
    raw['table_place_search_positions_mm'] = [0, 250, -250]
    raw['service_areas']['WS_1']['pickup_recovery'] = {
        'minimum_lateral_position_mm': -100, 'maximum_lateral_position_mm': 100,
        'search_positions_mm': [0, 100, -100],
    }
    with pytest.raises(ConfigurationError, match='WS_1.table_place_search_positions_mm'):
        load_arena(_write(tmp_path, 'arena.yaml', yaml.safe_dump(raw)))


@pytest.mark.parametrize('field', ['stack_preferred_tag_x_m', 'stack_preferred_tag_y_m'])
@pytest.mark.parametrize('value', [float('nan'), True, '0.1'])
def test_stack_alignment_rejects_invalid_targets(tmp_path, field, value):
    import yaml
    raw = yaml.safe_load(VALID_ARENA)
    raw['pickup_recovery'][field] = value
    with pytest.raises(ConfigurationError, match=field):
        load_arena(_write(tmp_path, 'arena.yaml', yaml.safe_dump(raw)))


VALID_ARENA = """
schema_version: 1
frame_id: map
alignment_defaults:
  distance_mm: 200
  tolerance_mm: 10
  timeout_s: 10.0
departure_defaults:
  distance_mm: 250
  tolerance_mm: 15
  timeout_s: 8.0
  lateral_position_mm: 0
  max_alignment_error_mm: 100
  alignment_recovery_distance_mm: 80
  minimum_lateral_clearance_mm: 20
pickup_recovery:
  enabled: true
  minimum_wall_distance_mm: 30
  maximum_wall_distance_mm: 250
  minimum_lateral_position_mm: -275
  maximum_lateral_position_mm: 275
  preferred_tag_x_m: 0.0
  preferred_tag_y_m: -0.22
  wall_tolerance_mm: 5
  travel_tolerance_mm: 10
  timeout_s: 15.0
  max_reposition_attempts: 1
  search_positions_mm: [0, 250, -250]
start: {x_m: 0.0, y_m: 0.0, yaw_rad: 0.0}
finish: {x_m: 3.0, y_m: 0.0, yaw_rad: 3.14}
service_areas:
  WS_1:
    x_m: 1.0
    y_m: 2.0
    yaw_rad: 1.57
    height_cm: 10.0
    type: WS
  WS_3:
    x_m: 2.0
    y_m: 2.0
    yaw_rad: 1.57
    height_cm: 15.0
    type: SH
    alignment:
      distance_mm: 180
    departure:
      distance_mm: 300
      lateral_position_mm: -20
      max_alignment_error_mm: 75
      minimum_lateral_clearance_mm: 15
"""


def _write(tmp_path, name, content):
    path = tmp_path / name
    path.write_text(content, encoding='utf-8')
    return path


@pytest.mark.parametrize('global_value,local_value', [(True, False), (False, True)])
def test_always_align_before_pick_and_container_place_inherits_and_overrides(tmp_path, global_value, local_value):
    import yaml
    raw = yaml.safe_load(VALID_ARENA)
    legacy = load_arena(_write(tmp_path, 'legacy.yaml', VALID_ARENA))
    assert legacy.pickup_recovery.always_align_before_pick_and_container_place is False
    raw['pickup_recovery']['always_align_before_pick_and_container_place'] = global_value
    raw['service_areas']['WS_1']['pickup_recovery'] = {
        'always_align_before_pick_and_container_place': local_value}
    arena = load_arena(_write(tmp_path, 'arena.yaml', yaml.safe_dump(raw)))
    assert arena.pickup_recovery.always_align_before_pick_and_container_place is global_value
    assert arena.service_areas['WS_1'].pickup_recovery.always_align_before_pick_and_container_place is local_value
    assert (arena.service_areas['WS_3'].pickup_recovery or
            arena.pickup_recovery).always_align_before_pick_and_container_place is global_value


@pytest.mark.parametrize('value', ['true', 1, None])
@pytest.mark.parametrize('local', [False, True])
def test_always_align_before_pick_and_container_place_requires_boolean(tmp_path, value, local):
    import yaml
    raw = yaml.safe_load(VALID_ARENA)
    target = (raw['service_areas']['WS_1'].setdefault('pickup_recovery', {})
              if local else raw['pickup_recovery'])
    target['always_align_before_pick_and_container_place'] = value
    with pytest.raises(ConfigurationError, match='always_align_before_pick_and_container_place'):
        load_arena(_write(tmp_path, 'arena.yaml', yaml.safe_dump(raw)))


def test_arena_merges_partial_alignment_override(tmp_path):
    arena = load_arena(_write(tmp_path, 'arena.yaml', VALID_ARENA))

    assert arena.service_areas['WS_1'].alignment.distance_mm == 200
    right = arena.service_areas['WS_3'].alignment
    assert right.distance_mm == 180
    assert right.tolerance_mm == 10
    assert right.timeout_s == pytest.approx(10.0)
    assert arena.service_areas['WS_1'].departure.distance_mm == 250
    departure = arena.service_areas['WS_3'].departure
    assert departure.distance_mm == 300
    assert departure.tolerance_mm == 15
    assert departure.timeout_s == pytest.approx(8.0)
    assert arena.service_areas['WS_1'].departure.lateral_position_mm == 0
    assert departure.lateral_position_mm == -20
    assert departure.max_alignment_error_mm == 75
    assert departure.alignment_recovery_distance_mm == 80
    assert departure.minimum_lateral_clearance_mm == 15
    assert arena.pickup_recovery.minimum_wall_distance_mm == 30
    assert arena.pickup_recovery.minimum_lateral_position_mm == -275
    assert arena.pickup_recovery.maximum_lateral_position_mm == 275
    assert arena.pickup_recovery.preferred_tag_y_m == pytest.approx(-0.22)
    assert arena.pickup_recovery.search_positions_mm == (0, 250, -250)


def test_shelf_place_alignment_has_independent_defaults_and_local_override(tmp_path):
    import yaml

    raw = yaml.safe_load(VALID_ARENA)
    arena = load_arena(_write(tmp_path, 'arena.yaml', yaml.safe_dump(raw)))
    assert arena.service_areas['WS_3'].shelf_place_alignment.distance_mm == 40
    raw['shelf_place_alignment_defaults'] = {'distance_mm': 65, 'tolerance_mm': 7}
    arena = load_arena(_write(tmp_path, 'arena.yaml', yaml.safe_dump(raw)))
    assert arena.service_areas['WS_3'].shelf_place_alignment.distance_mm == 65
    raw['service_areas']['WS_3']['shelf_place_alignment'] = {'distance_mm': 90}
    arena = load_arena(_write(tmp_path, 'arena.yaml', yaml.safe_dump(raw)))
    alignment = arena.service_areas['WS_3'].shelf_place_alignment
    assert alignment.distance_mm == 90
    assert alignment.tolerance_mm == 7
    assert alignment.timeout_s == 10.0
    assert arena.service_areas['WS_3'].alignment.distance_mm == 180
    assert arena.service_areas['WS_1'].shelf_place_alignment is None


@pytest.mark.parametrize('distance', [0, -1])
def test_shelf_place_alignment_rejects_invalid_distance(tmp_path, distance):
    import yaml

    raw = yaml.safe_load(VALID_ARENA)
    raw['service_areas']['WS_3']['shelf_place_alignment'] = {'distance_mm': distance}
    with pytest.raises(ConfigurationError):
        load_arena(_write(tmp_path, 'arena.yaml', yaml.safe_dump(raw)))



def test_table_place_positions_are_separate_from_pickup_positions(tmp_path):
    source = VALID_ARENA.replace(
        'start: {x_m:',
        'table_place_search_positions_mm: [0, 160, 250, -160, -250]\n'
        'start: {x_m:',
    )
    arena = load_arena(_write(tmp_path, 'arena.yaml', source))

    assert arena.table_place_search_positions_mm == (0, 160, 250, -160, -250)
    assert arena.pickup_recovery.search_positions_mm == (0, 250, -250)


def test_arena_refuses_uncalibrated_poses(tmp_path):
    source = VALID_ARENA.replace('x_m: 1.0', 'x_m: null')
    with pytest.raises(ConfigurationError, match='deve ser numérico'):
        load_arena(_write(tmp_path, 'arena.yaml', source))


def test_arena_rejects_unknown_fields(tmp_path):
    source = VALID_ARENA.replace('height_cm: 10.0', 'height_cm: 10.0\n    typo: 1')

    with pytest.raises(ConfigurationError, match='campos desconhecidos'):
        load_arena(_write(tmp_path, 'arena.yaml', source))


def test_arena_rejects_non_integer_departure_lateral_position(tmp_path):
    source = VALID_ARENA.replace(
        'lateral_position_mm: 0', 'lateral_position_mm: 0.5'
    )

    with pytest.raises(ConfigurationError, match='deve ser inteiro'):
        load_arena(_write(tmp_path, 'arena.yaml', source))


def test_arena_rejects_departure_recovery_without_alignment_limit(tmp_path):
    source = VALID_ARENA.replace(
        'max_alignment_error_mm: 100', 'max_alignment_error_mm: 0'
    )

    with pytest.raises(ConfigurationError, match='requer'):
        load_arena(_write(tmp_path, 'arena.yaml', source))


def test_arena_allows_legacy_departure_without_safety_overrides(tmp_path):
    source = VALID_ARENA.replace(
        '  max_alignment_error_mm: 100\n'
        '  alignment_recovery_distance_mm: 80\n'
        '  minimum_lateral_clearance_mm: 20\n',
        '',
    ).replace(
        '      max_alignment_error_mm: 75\n'
        '      minimum_lateral_clearance_mm: 15\n',
        '',
    )

    arena = load_arena(_write(tmp_path, 'arena.yaml', source))

    departure = arena.service_areas['WS_1'].departure
    assert departure.max_alignment_error_mm is None
    assert departure.alignment_recovery_distance_mm is None
    assert departure.minimum_lateral_clearance_mm is None


def test_arena_rejects_search_position_outside_lateral_limits(tmp_path):
    source = VALID_ARENA.replace(
        'search_positions_mm: [0, 250, -250]',
        'search_positions_mm: [0, 300, -250]',
    )

    with pytest.raises(ConfigurationError, match='fora dos limites laterais'):
        load_arena(_write(tmp_path, 'arena.yaml', source))


def _plan_yaml(task=''):
    return f"""schema_version: 2
plan_id: test
initial_location: WS_1
finish: false
visits:
  - id: visit_1
    target: WS_1
    tasks:
      - {{id: collect, action: pick, tag_ids: [1]}}
      - {{id: deliver, action: place_in_container, tag_ids: [1], container_color: red}}
{task}
"""


@pytest.mark.parametrize('area_type', ['WS', 'SH', 'PP'])
def test_stack_requires_workstation(tmp_path, area_type):
    arena = load_arena(_write(
        tmp_path, 'arena.yaml', VALID_ARENA.replace('type: WS', f'type: {area_type}')))
    source = _plan_yaml().replace(
        'action: place_in_container, tag_ids: [1], container_color: red',
        'action: stack, tag_ids: [1], support_tag_id: 14')
    plan = load_plan(_write(tmp_path, 'plan.yaml', source))
    if area_type == 'WS':
        validate_plan(plan, arena)
        area = arena.service_areas['WS_1']
        assert area.area_type == 'WS'
        assert area.height_cm == 10.0
        assert area.alignment.distance_mm == 200
        assert area.departure.distance_mm == 250
        assert area.async_motion == arena.async_motion_defaults
    else:
        with pytest.raises(ConfigurationError, match='stack exige área WS'):
            validate_plan(plan, arena)


def test_shipped_stacks_use_workstation():
    arena = load_arena(PACKAGE / 'config/arena.yaml')
    stacks = []
    for path in sorted((PACKAGE / 'config/plans').glob('*.yaml')):
        plan = load_plan(path)
        for visit in plan.visits:
            for task in visit.tasks:
                if task.action == 'stack':
                    assert visit.target == 'WS_4'
                    assert arena.service_areas[visit.target].area_type == 'WS'
                    stacks.append((path.name, task.tag_ids))
    expected_sources = {
        '5_advanced_transportation_test_i.yaml': PACKAGE / 'test/fixtures/commander/ATT1_seed42_equipe.yaml',
        '7_final_test.yaml': PACKAGE / 'test/fixtures/commander/FINAL_seed42_equipe.yaml',
        'final_otimizado.yaml': PACKAGE.parent / 'tools/robot_test_dashboard/tests/fixtures/FINAL_seed8_equipe.yaml',
    }
    import yaml
    assert {name: set(tags) for name, tags in stacks} == {
        name: set(yaml.safe_load(source.read_text())['finish_state']['WS_4']['stack'])
        for name, source in expected_sources.items()
    }
    final = load_plan(PACKAGE / 'config/plans/7_final_test.yaml')
    validate_plan(final, arena)
    assert all(task.action == 'stack' for visit in final.visits if visit.target == 'WS_4'
               for task in visit.tasks)



@pytest.mark.parametrize('path', sorted((PACKAGE / 'config' / 'plans').glob('*.yaml')))
def test_installed_plans_are_complete_and_feasible(path):
    arena = load_arena(PACKAGE / 'config' / 'arena.yaml')
    plan = load_plan(path)
    validate_plan(plan, arena)
    assert plan.visits
    assert plan.total_steps >= len(plan.visits)


@pytest.mark.parametrize('color', ['red', 'blue'])
def test_plan_accepts_container_deposit_by_color(tmp_path, color):
    arena = load_arena(_write(tmp_path, 'arena.yaml', VALID_ARENA))
    plan = load_plan(_write(tmp_path, 'plan.yaml', _plan_yaml().replace('color: red', f'color: {color}')))
    validate_plan(plan, arena)
    assert plan.visits[0].tasks[1].container_color == color


def test_plan_rejects_v1_with_migration_message(tmp_path):
    with pytest.raises(ConfigurationError, match='Migre steps para visits'):
        load_plan(_write(tmp_path, 'plan.yaml', 'schema_version: 1\nplan_id: old\nsteps: []'))


@pytest.mark.parametrize('old,new,match', [
    ('color: red', 'color: green', 'red ou blue'),
    ('target: WS_1', 'target: missing', 'target desconhecido'),
    ('initial_location: WS_1', 'initial_location: missing', 'initial_location'),
    ('id: deliver', 'id: collect', 'IDs duplicados'),
    ('tag_ids: [1], container_color', 'tag_ids: [2], container_color', 'inviável'),
    ('action: pick, tag_ids: [1]', 'action: store, slot_id: left', 'action desconhecida'),
    ('action: pick, tag_ids: [1]', 'action: pick, tag_ids: [1], slot_id: left', 'campos desconhecidos'),
    ('finish: false', 'finish: 1', 'booleano'),
])
def test_plan_validation(tmp_path, old, new, match):
    arena = load_arena(_write(tmp_path, 'arena.yaml', VALID_ARENA))
    with pytest.raises(ConfigurationError, match=match):
        validate_plan(load_plan(_write(tmp_path, 'plan.yaml', _plan_yaml().replace(old, new))), arena)


def test_plan_rejects_support_in_own_stack(tmp_path):
    source = _plan_yaml().replace(
        'action: place_in_container, tag_ids: [1], container_color: red',
        'action: stack, tag_ids: [1], support_tag_id: 1')
    with pytest.raises(ConfigurationError, match='suporte na própria pilha'):
        load_plan(_write(tmp_path, 'plan.yaml', source))


def test_arena_remains_v1(tmp_path):
    with pytest.raises(ConfigurationError, match='schema_version: 1'):
        load_arena(_write(tmp_path, 'arena.yaml', VALID_ARENA.replace('schema_version: 1', 'schema_version: 2')))


def test_empty_navigation_visit_and_finish_default(tmp_path):
    source = 'schema_version: 2\nplan_id: route\nvisits: [{id: route, target: WS_1}]\n'
    plan = load_plan(_write(tmp_path, 'plan.yaml', source))
    validate_plan(plan, load_arena(_write(tmp_path, 'arena.yaml', VALID_ARENA)))
    assert not plan.finish and plan.initial_location == 'start'


def test_generated_ids_include_location_and_normalized_parameters(tmp_path):
    source = '''schema_version: 2
plan_id: generated
visits:
  - target: WS_1
    tasks:
      - {action: pick, tag_ids: [2]}
      - {action: place_in_container, tag_ids: [2], container_color: RED}
      - {action: stack, tag_ids: [5, 4], support_tag_id: 14}
  - target: WS_1
    tasks:
      - {action: pick, tag_ids: [2]}
'''
    path = _write(tmp_path, 'plan.yaml', source)
    plan = load_plan(path)
    assert plan == load_plan(path)
    assert [v.visit_id for v in plan.visits] == ['visit_WS_1', 'visit_WS_1_2']
    assert [t.step_id for t in plan.visits[0].tasks] == [
        'visit_WS_1_pick_2', 'visit_WS_1_place_in_container_2_red',
        'visit_WS_1_stack_4_5_on_14']
    assert plan.visits[1].tasks[0].step_id == 'visit_WS_1_2_pick_2'


def test_generated_ids_reserve_explicit_ids_and_distinguish_grouped_tasks(tmp_path):
    source = '''schema_version: 2
plan_id: generated
visits:
  - target: WS_1
    tasks:
      - {action: pick, tag_ids: [2, 3]}
      - {action: place_on_table, tag_ids: [2, 3]}
  - id: visit_WS_1
    target: WS_1
    tasks: []
'''
    plan = load_plan(_write(tmp_path, 'plan.yaml', source))
    validate_plan(plan, load_arena(_write(tmp_path, 'arena.yaml', VALID_ARENA)))
    assert plan.visits[0].visit_id == 'visit_WS_1_2'
    assert [t.step_id for t in plan.visits[0].tasks] == [
        'visit_WS_1_2_pick_2_3', 'visit_WS_1_2_place_on_table_2_3']
    assert plan.visits[1].visit_id == 'visit_WS_1'


def test_explicit_task_id_is_reserved_before_generating_previous_task(tmp_path):
    source = '''schema_version: 2
plan_id: generated
visits:
  - target: WS_1
    tasks:
      - {action: pick, tag_ids: [1]}
      - {id: visit_WS_1_pick_1, action: place_on_table, tag_ids: [1]}
'''
    plan = load_plan(_write(tmp_path, 'plan.yaml', source))
    assert [t.step_id for t in plan.visits[0].tasks] == [
        'visit_WS_1_pick_1_2', 'visit_WS_1_pick_1']


def test_inconsistent_simples_plan_is_not_installed():
    assert not (PACKAGE / 'config' / 'plans' / 'simples.yaml').exists()


def test_advanced_transportation_v2_preserves_active_route_and_deliveries():
    plan = load_plan(PACKAGE / 'config/plans/advanced_transportation_test_i.yaml')
    validate_plan(plan, load_arena(PACKAGE / 'config/arena.yaml'))
    assert [visit.target for visit in plan.visits] == [
        'WS_3', 'WS_2', 'WS_1', 'WS_5', 'WS_4', 'SH_1', 'WS_1']
    assert [(task.possible_tag_ids, task.tag_color, task.action) for task in plan.visits[1].tasks] == [
        ((1, 2), 'blue', 'place_in_container'), ((1, 2), 'red', 'place_on_table')]
    stack, = plan.visits[3].tasks
    assert stack.action == 'stack' and stack.support_tag_id == 14 and stack.tag_ids == (4, 5)
    assert [(task.action, task.tag_ids) for task in plan.visits[5].tasks] == [
        ('place_on_shelf', (6,)), ('pick', (3,))]
    assert plan.visits[6].tasks[0].tag_ids == (3,)
    assert plan.finish and plan.total_steps == 22



@pytest.mark.parametrize('positions,distance', [
    ([0, 125, -125], 60),
    ([0, 0], 60),
    ([0, 375], 60),
    ([0], 20),
    ([0], True),
    ('invalid', 60),
])
def test_safety_search_configuration_limits(tmp_path, positions, distance):
    import yaml
    raw = yaml.safe_load(VALID_ARENA)
    raw['pickup_recovery'].update({
        'safety_search_positions_mm': positions,
        'safety_search_distance_mm': distance,
    })
    path = _write(tmp_path, 'arena.yaml', yaml.safe_dump(raw))
    if positions == [0, 125, -125]:
        config = load_arena(path).pickup_recovery
        assert config.safety_search_positions_mm == (0, 125, -125)
        assert config.safety_search_distance_mm == 60
    else:
        with pytest.raises(ConfigurationError, match='safety_search'):
            load_arena(path)


def test_safety_search_led_flags_are_loaded_and_inherited(tmp_path):
    import yaml
    raw = yaml.safe_load(VALID_ARENA)
    raw['pickup_recovery'].update({
        'safety_search_led_on_enabled': False,
        'safety_search_led_off_enabled': True,
    })
    raw['service_areas']['WS_1']['pickup_recovery'] = {
        'safety_search_led_off_enabled': False,
    }
    arena = load_arena(_write(tmp_path, 'arena.yaml', yaml.safe_dump(raw)))
    assert not arena.pickup_recovery.safety_search_led_on_enabled
    assert arena.pickup_recovery.safety_search_led_off_enabled
    local = arena.service_areas['WS_1'].pickup_recovery
    assert not local.safety_search_led_on_enabled
    assert not local.safety_search_led_off_enabled


@pytest.mark.parametrize('reference', [42, -1, True, '42', None])
def test_precision_plan_reference_validation(tmp_path, reference):
    import yaml
    raw = {'schema_version': 2, 'plan_id': 'pp', 'visits': [
        {'target': 'WS_1', 'tasks': [{'action': 'pick', 'tag_ids': [5]}]},
        {'target': 'WS_3', 'tasks': [{'action': 'place_on_precision_table',
                                    'tag_ids': [5], 'reference_tag_id': reference}]},
    ]}
    path = _write(tmp_path, 'plan.yaml', yaml.safe_dump(raw))
    if reference != 42 or isinstance(reference, bool):
        with pytest.raises(ConfigurationError, match='reference_tag_id'):
            load_plan(path)
        return
    from dataclasses import replace
    from mission_manager.scheduler import Scheduler
    arena = load_arena(_write(tmp_path, 'arena.yaml', VALID_ARENA))
    plan = load_plan(path)
    with pytest.raises(ConfigurationError, match='área PP'):
        validate_plan(plan, arena)
    arena.service_areas['WS_3'] = replace(arena.service_areas['WS_3'], area_type='PP')
    validate_plan(plan, arena)
    task = plan.visits[1].tasks[0]
    assert task.reference_tag_id == 42
    scheduler = Scheduler(plan, ('left', 'right'))
    assert 42 not in scheduler.tags  # Reference belongs to the table, not cargo.
    assert scheduler._rank(task, {('tag', 42): 300}, 100) == (1, 200)
    assert scheduler._rank(task, {('tag', 5): 300}, 100) is None


def test_async_motion_global_defaults_and_partial_area_overrides(tmp_path):
    import yaml
    raw = yaml.safe_load(VALID_ARENA)
    raw['async_motion_defaults'] = {'table_mode': 'always', 'approach_departure_enabled': False}
    raw['service_areas']['WS_1']['async_motion'] = {'table_mode': 'disabled'}
    raw['service_areas']['WS_3']['async_motion'] = {'approach_departure_enabled': True}
    arena = load_arena(_write(tmp_path, 'arena.yaml', yaml.safe_dump(raw)))
    assert arena.async_motion_defaults.table_mode == 'always'
    assert arena.service_areas['WS_1'].async_motion.table_mode == 'disabled'
    assert arena.service_areas['WS_1'].async_motion.approach_departure_enabled is False
    assert arena.service_areas['WS_3'].async_motion.table_mode == 'always'
    assert arena.service_areas['WS_3'].async_motion.approach_departure_enabled is True
    legacy = load_arena(_write(tmp_path, 'legacy.yaml', VALID_ARENA))
    assert legacy.async_motion_defaults.table_mode == 'opposite_sides'
    assert legacy.service_areas['WS_1'].async_motion.approach_departure_enabled is True


@pytest.mark.parametrize('block', [
    {'table_mode': 'sometimes'}, {'table_mode': False}, {'table_mode': None},
    {'approach_departure_enabled': 'false'}, {'approach_departure_enabled': 1},
    {'approach_departure_enabled': None}, {'unexpected': True},
])
@pytest.mark.parametrize('local', [True, False])
def test_async_motion_rejects_invalid_global_or_area_settings(tmp_path, block, local):
    import yaml
    raw = yaml.safe_load(VALID_ARENA)
    if local:
        raw['service_areas']['WS_1']['async_motion'] = block
    else:
        raw['async_motion_defaults'] = block
    with pytest.raises(ConfigurationError, match='async_motion'):
        load_arena(_write(tmp_path, 'arena.yaml', yaml.safe_dump(raw)))


def test_departure_lateral_retreat_inheritance_and_legacy_defaults(tmp_path):
    import yaml
    legacy = load_arena(_write(tmp_path, 'legacy.yaml', VALID_ARENA))
    assert legacy.departure_defaults.lateral_retreat_threshold_mm == 0
    assert legacy.departure_defaults.lateral_retreat_distance_mm == 0
    raw = yaml.safe_load(VALID_ARENA)
    raw['departure_defaults'].update(lateral_retreat_threshold_mm=100,
                                     lateral_retreat_distance_mm=50)
    raw['service_areas']['WS_1']['departure'] = {'lateral_retreat_distance_mm': 75}
    arena = load_arena(_write(tmp_path, 'arena.yaml', yaml.safe_dump(raw)))
    assert arena.service_areas['WS_1'].departure.lateral_retreat_distance_mm == 75
    assert arena.service_areas['WS_1'].departure.lateral_retreat_threshold_mm == 100
    assert arena.service_areas['WS_3'].departure.lateral_retreat_distance_mm == 50


@pytest.mark.parametrize('field', ['lateral_retreat_threshold_mm', 'lateral_retreat_distance_mm'])
@pytest.mark.parametrize('value', [-1, True, 1.5, None, '50'])
def test_departure_lateral_retreat_rejects_invalid_config(tmp_path, field, value):
    import yaml
    raw = yaml.safe_load(VALID_ARENA)
    raw['departure_defaults'][field] = value
    with pytest.raises(ConfigurationError, match=field):
        load_arena(_write(tmp_path, 'arena.yaml', yaml.safe_dump(raw)))


def test_retired_st_area_type_is_rejected(tmp_path):
    with pytest.raises(ConfigurationError, match='type deve ser WS, SH ou PP'):
        load_arena(_write(tmp_path, 'arena.yaml', VALID_ARENA.replace('type: WS', 'type: ST')))


def test_departure_backward_inherits_and_overrides_per_area(tmp_path):
    import yaml
    raw = yaml.safe_load(VALID_ARENA)
    legacy = load_arena(_write(tmp_path, 'legacy.yaml', VALID_ARENA))
    assert legacy.departure_defaults.backward_distance_mm == 0
    assert legacy.departure_defaults.backward_max_speed_m_s == pytest.approx(0.370)
    raw['departure_defaults'].update(backward_distance_mm=50, backward_max_speed_m_s=0.2)
    raw['service_areas']['WS_1']['departure'] = {'backward_distance_mm': 100}
    raw['service_areas']['WS_3']['departure']['backward_max_speed_m_s'] = 0.1
    arena = load_arena(_write(tmp_path, 'arena.yaml', yaml.safe_dump(raw)))
    assert arena.service_areas['WS_1'].departure.backward_distance_mm == 100
    assert arena.service_areas['WS_1'].departure.backward_max_speed_m_s == pytest.approx(0.2)
    assert arena.service_areas['WS_3'].departure.backward_distance_mm == 50
    assert arena.service_areas['WS_3'].departure.backward_max_speed_m_s == pytest.approx(0.1)


@pytest.mark.parametrize('field,value', [
    ('backward_distance_mm', -1), ('backward_distance_mm', 1.5),
    ('backward_distance_mm', True), ('backward_distance_mm', None),
    ('backward_max_speed_m_s', 0), ('backward_max_speed_m_s', -0.1),
    ('backward_max_speed_m_s', float('inf')), ('backward_max_speed_m_s', float('nan')),
    ('backward_max_speed_m_s', True), ('backward_max_speed_m_s', None),
])
def test_departure_backward_rejects_invalid_values(tmp_path, field, value):
    import yaml
    raw = yaml.safe_load(VALID_ARENA)
    raw['departure_defaults'][field] = value
    with pytest.raises(ConfigurationError, match=field):
        load_arena(_write(tmp_path, 'arena.yaml', yaml.safe_dump(raw)))


def test_shipped_arena_backward_departure_for_low_tables():
    arena = load_arena(PACKAGE / 'config/arena.yaml')
    assert arena.departure_defaults.backward_distance_mm == 0
    for area in arena.service_areas.values():
        assert area.departure.backward_max_speed_m_s == pytest.approx(0.370)
        assert area.departure.backward_distance_mm == (100 if area.height_cm == 5 else 0)
        assert area.departure.distance_mm == (100 if area.height_cm == 5 else 250)


def test_front_pp_alignment_loads_independently_and_supports_area_overrides(tmp_path):
    import yaml
    raw = yaml.safe_load(VALID_ARENA)
    raw['pickup_recovery'].update({
        'precision_front_preferred_tag_x_m': 0.03,
        'precision_front_preferred_tag_y_m': -0.30,
        'precision_front_wall_tolerance_mm': 3,
        'precision_front_travel_tolerance_mm': 4,
        'precision_front_timeout_s': 9.,
    })
    raw['service_areas']['WS_1']['pickup_recovery'] = {'precision_front_preferred_tag_y_m': -0.31}
    arena = load_arena(_write(tmp_path, 'arena.yaml', yaml.safe_dump(raw)))
    config = arena.service_areas['WS_1'].pickup_recovery
    assert config.precision_front_preferred_tag_x_m == pytest.approx(.03)
    assert config.precision_front_preferred_tag_y_m == pytest.approx(-.31)
    assert config.precision_front_wall_tolerance_mm == 3
    assert config.precision_front_travel_tolerance_mm == 4
    assert config.precision_front_timeout_s == 9.
    assert config.precision_preferred_tag_y_m == pytest.approx(-.22)
    assert arena.pickup_recovery.precision_front_preferred_tag_y_m == pytest.approx(-.30)


@pytest.mark.parametrize('field,value', [
    ('precision_front_preferred_tag_x_m', float('nan')),
    ('precision_front_wall_tolerance_mm', 0),
    ('precision_front_travel_tolerance_mm', -1),
    ('precision_front_timeout_s', 0),
])
def test_front_pp_rejects_invalid_alignment_parameters(tmp_path, field, value):
    import yaml
    raw = yaml.safe_load(VALID_ARENA)
    raw['pickup_recovery'][field] = value
    with pytest.raises(ConfigurationError, match=field):
        load_arena(_write(tmp_path, 'arena.yaml', yaml.safe_dump(raw)))
