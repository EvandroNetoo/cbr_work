from copy import deepcopy
import yaml

from domain import add_incident, import_scenario, new_record, score, upgrade_rules
from migrate_worksheet import migrate
from storage import Store
from worksheet_rules import objective_ids


def test_perfect_and_time_outside_navigation(scenario):
    record = new_record(scenario, '8')
    record['attempts'][0].update(completed=True, elapsed_s=1200)
    result = score(record)
    assert result['navigation_bonus'] == 640
    assert result['total'] == 4740


def test_v4_revision_keeps_original_bonus_composition(scenario):
    record = new_record(scenario, '8')
    record['rules'].pop('scoring_policy')
    record['rules']['version'] = 'CBR-2026-local-v4'
    record['attempts'][0].update(completed=True, elapsed_s=1200)
    result = score(record)
    assert result['navigation_bonus'] == 820
    assert result['total'] == 4920


def test_migration_preserves_automatic_perfect_mode(scenario):
    record = new_record(scenario, '8')
    record['rules'].pop('scoring_policy')
    record['rules']['version'] = 'CBR-2026-local-v4'
    upgrade_rules(record)
    assert 'perfect_override' not in record['attempts'][0]


def test_percentages_do_not_reduce_manual_perfect_or_time(scenario):
    record = new_record(scenario, '8')
    attempt = record['attempts'][0]
    attempt.update(elapsed_s=1200, perfect_override=True)
    add_incident(attempt, 'fita')
    add_incident(attempt, 'colisao_grave', decision='encerrar')
    result = score(record)
    assert result['severe_loss'] == 1600
    assert result['tape_loss'] == 80
    assert result['navigation_bonus'] == 304
    assert result['total'] == 2724  # 3200 * .5 * .95 * 1.2 + 300 + 600


def test_rounding_time_and_zero_floor(scenario):
    record = new_record(scenario, '8')
    attempt = record['attempts'][0]
    attempt.update(completed=True, elapsed_s=1799.9, followed_line=True)
    assert score(record)['time_bonus'] == 1
    attempt.update(completed=False, perfect_override=False)
    attempt['objects'][0]['identified'] = False
    add_incident(attempt, 'fita')
    assert score(record)['total'] == 2993  # 3150 * .95 = 2992.5, Excel ROUND
    attempt['adjustments'].append({'id': 'x', 'label': 'Ajuste', 'resolved': True,
                                   'points': -10000, 'reason': 'Teste de piso'})
    assert score(record)['total'] == 0


def test_each_deduced_manipulation_is_counted(scenario):
    record = new_record(scenario, '8')
    for _ in range(2):
        add_incident(record['attempts'][0], 'manipulacao_deduzida', process='captura')
    assert score(record)['penalties'] == 100


def test_objective_locations_and_legacy_fallback():
    raw = {'task_id': 'FINAL', 'objects': [{'id': i} for i in range(1, 7)],
           'start_state': {'WS': {'obj_ids': [1, 2, 3, 4, 5, 6], 'table': [1],
                                 'levels': {'BOTTOM': [2]}, 'containers': {'BLUE': [3]},
                                 'slots': {101: 4}, 'stack': [5, 6]}},
           'finish_state': {'WS': {'obj_ids': [1, 2, 3, 4, 5, 6], 'table': [1],
                                  'levels': {'TOP': [2]}, 'containers': {'RED': [3]},
                                  'slots': {'102': 4}, 'stack': [6, 5]}}}
    assert objective_ids(raw) == {2, 3, 4, 5, 6}
    raw['start_state']['WS']['slots'] = None
    assert objective_ids(raw) == {1, 2, 3, 4, 5, 6}
    for state in ('start_state', 'finish_state'):
        raw[state]['WS'] = {'obj_ids': [1, 2, 3, 4, 5, 6]}
    assert objective_ids(raw) == {1, 2, 3, 4, 5, 6}
    raw['task_id'] = 'BMT'
    assert objective_ids(raw) == set()


def test_bmt_excludes_stationary_object_from_tasks_and_perfect(scenario):
    raw = deepcopy(scenario['raw'])
    raw['task_id'] = 'BMT'
    obj = raw['objects'][0]['id']
    # Set precisely the same complete location in both phases for one object.
    for state in ('start_state', 'finish_state'):
        for block in raw[state].values():
            block.clear()
            block.update(obj_ids=[], table=[])
        area = raw['active_service_areas'][0 if state == 'start_state' else 1]
        raw[state][area]['obj_ids'] = [o['id'] for o in raw['objects'] if o['id'] != obj]
        raw[state][area]['table'] = list(raw[state][area]['obj_ids'])
        same = raw[state][raw['active_service_areas'][2]]
        same['obj_ids'] = same['table'] = [obj]
    imported = import_scenario(yaml.safe_dump(raw), 'BMT_seed8_equipe.yaml')
    record = new_record(imported, '8')
    record['attempts'][0]['completed'] = True
    assert obj not in [o['id'] for o in record['attempts'][0]['objects']]
    assert score(record)['perfect_bonus'] == 9 * 30


def test_migration_is_revisioned_idempotent_and_restorable(tmp_path, record):
    record['attempts'][0].update(followed_line=True, completed=True, elapsed_s=1200)
    source = Store(tmp_path / 'source.sqlite3')
    original = source.save(record, status='finalized', reviewed=True)
    proposal = migrate(source)
    assert proposal['fichas'] == 1
    assert source.latest(record['id']) == original
    result = migrate(source, apply=True)
    assert result['backup']
    latest = source.latest(record['id'])
    assert latest['revision'] == 2 and latest['status'] == 'finalized'
    assert latest['payload']['attempts'][0]['followed_line'] is True
    assert source.history(record['id'])[-1] == original
    assert migrate(source, apply=True)['fichas'] == 0
    restored = Store(tmp_path / 'restored.sqlite3')
    assert restored.restore(source.export_json()) == 2
    assert restored.history(record['id']) == source.history(record['id'])
