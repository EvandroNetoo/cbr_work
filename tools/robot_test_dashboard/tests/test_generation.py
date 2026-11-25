from pathlib import Path
import sys
import time

import pytest
from streamlit.testing.v1 import AppTest

from generation import DEFAULTS, read_status, start_generation
from storage import Store

APP = Path(__file__).resolve().parents[1] / 'app.py'
FIXTURE = Path(__file__).parent / 'fixtures/FINAL_seed8_equipe.yaml'


def fake_settings(tmp_path):
    commander = tmp_path / 'commander with spaces'
    commander.mkdir()
    (commander / 'main.py').write_text('''import pathlib, sys
args = sys.argv
out = pathlib.Path(args[args.index('--saida') + 1])
(out / 'FINAL_seed8_equipe.yaml').write_text(%r)
(out / 'FINAL_seed8_juiz.yaml').write_text('montagem: teste')
''' % FIXTURE.read_text())
    binary = tmp_path / 'ros2'
    binary.write_text('#!/bin/bash\nwhile [ "$#" -gt 0 ]; do\n  if [ "$1" = "--output" ]; then shift; printf \'plan_id: plano\\n\' > "$1"; exit 0; fi\n  shift\ndone\nexit 2\n')
    binary.chmod(0o755)
    setup = tmp_path / 'setup with spaces.bash'
    setup.write_text('export PATH="' + str(tmp_path) + ':$PATH"\n')
    return {**DEFAULTS, 'mission': 'FINAL', 'seed': '8', 'commander': str(commander),
            'python': sys.executable, 'setup': str(setup)}


def wait_job(directory):
    deadline = time.monotonic() + 15
    while time.monotonic() < deadline:
        status = read_status(directory)
        if status['state'] != 'running':
            return status
        time.sleep(.05)
    pytest.fail('Worker did not finish')


def test_background_pipeline_preserves_artifacts_and_unique_runs(tmp_path):
    settings = fake_settings(tmp_path)
    first = start_generation(tmp_path / 'jobs', settings)
    status = wait_job(first)
    assert status['state'] == 'done', status
    assert (first / status['plan']).read_text() == 'plan_id: plano\n'
    assert (first / 'FINAL_seed8_juiz.yaml').is_file()
    assert (first / 'commander.log').is_file()
    second = start_generation(tmp_path / 'jobs', settings)
    assert second != first
    assert wait_job(second)['state'] == 'done'


def test_failed_planner_keeps_scenario_and_log(tmp_path):
    settings = fake_settings(tmp_path)
    (tmp_path / 'ros2').write_text('#!/bin/bash\necho falha_planejamento\nexit 7\n')
    directory = start_generation(tmp_path / 'jobs', settings)
    status = wait_job(directory)
    assert status['state'] == 'error'
    assert '7' in status['message']
    assert (directory / 'FINAL_seed8_equipe.yaml').is_file()
    assert 'falha_planejamento' in (directory / 'planner.log').read_text()


def test_invalid_seed_does_not_start_worker(tmp_path):
    settings = fake_settings(tmp_path)
    settings['seed'] = '8; touch bad'
    with pytest.raises(ValueError, match='seed inteira'):
        start_generation(tmp_path / 'jobs', settings)
    assert not (tmp_path / 'jobs').exists()


def test_generation_fields_survive_new_browser_session(tmp_path, monkeypatch):
    monkeypatch.setenv('ROBOT_TEST_DB', str(tmp_path / 'tests.sqlite3'))
    app = AppTest.from_file(str(APP)).run()
    next(e for e in app.radio if e.label == 'Origem do cenário').set_value('Gerar por seed').run()
    app.text_input(key='generation:seed').input('123').run()
    next(e for e in app.radio if e.label == 'Navegação').set_value('Configurações').run()
    app.text_input(key='generation:commander').input('/tmp/meu commander').run()
    assert not app.exception
    assert Store().generation_settings()['seed'] == '123'
    reopened = AppTest.from_file(str(APP)).run()
    assert reopened.text_input(key='generation:seed').value == '123'
    next(e for e in reopened.radio if e.label == 'Navegação').set_value('Configurações').run()
    assert reopened.text_input(key='generation:commander').value == '/tmp/meu commander'
    assert not reopened.exception


def test_completed_generation_can_create_attached_draft(tmp_path, monkeypatch):
    monkeypatch.setenv('ROBOT_TEST_DB', str(tmp_path / 'tests.sqlite3'))
    settings = fake_settings(tmp_path)
    Store().save_generation_setting('plans_directory', str(tmp_path / 'plans'))
    directory = start_generation(tmp_path / 'generations', settings)
    assert wait_job(directory)['state'] == 'done'
    app = AppTest.from_file(str(APP))
    app.session_state['generation:selected'] = str(directory)
    app.run()
    next(e for e in app.radio if e.label == 'Origem do cenário').set_value('Gerar por seed').run()
    assert not app.exception
    next(e for e in app.button if e.label == 'Salvar plano e registrar teste').click().run()
    assert not app.exception
    assert not app.error
    row = Store().list_latest()[0]
    assert row['payload']['seed'] == '8'
    assert row['payload']['plan']['text'] == 'plan_id: 7_final_test\n'
    assert (tmp_path / 'plans/7_final_test.yaml').read_text() == row['payload']['plan']['text']
    assert app.radio(key='navigation').value == 'Registrar resultado'
    assert row['payload']['scenario']['file']['text'] == FIXTURE.read_text()


def test_interrupted_worker_does_not_block_future_generations(tmp_path):
    from generation import write_json
    write_json(tmp_path / 'status.json', {'state': 'running', 'message': 'aguardando'})
    write_json(tmp_path / 'worker.json', {'pid': 999999999})
    assert read_status(tmp_path)['state'] == 'error'


def test_save_plan_publishes_matching_id_and_keeps_original(tmp_path):
    from generation import save_plan
    import yaml
    directory = start_generation(tmp_path / 'generations', fake_settings(tmp_path))
    assert wait_job(directory)['state'] == 'done'
    original = (directory / 'plano.yaml').read_bytes()
    source, installed = tmp_path / 'source plans', tmp_path / 'installed plans'
    plan_id, paths = save_plan(directory, source, installed_directory=installed)
    assert len(paths) == 2
    assert plan_id == '7_final_test'
    for path in paths:
        assert path.stem == plan_id
        assert yaml.safe_load(path.read_text())['plan_id'] == plan_id
    assert (directory / 'plano.yaml').read_bytes() == original
    assert save_plan(directory, source, installed_directory=installed) == (plan_id, paths)
    paths[0].write_text('outro plano')
    save_plan(directory, source, installed_directory=installed)
    assert paths[0].read_bytes() == paths[1].read_bytes()
    assert yaml.safe_load(paths[0].read_text())['plan_id'] == '7_final_test'


def test_save_plan_button_uses_remembered_destination(tmp_path, monkeypatch):
    monkeypatch.setenv('ROBOT_TEST_DB', str(tmp_path / 'tests.sqlite3'))
    destination = tmp_path / 'meus planos'
    Store().save_generation_setting('plans_directory', str(destination))
    directory = start_generation(tmp_path / 'generations', fake_settings(tmp_path))
    assert wait_job(directory)['state'] == 'done'
    app = AppTest.from_file(str(APP))
    app.session_state['generation:selected'] = str(directory)
    app.run()
    next(e for e in app.radio if e.label == 'Origem do cenário').set_value('Gerar por seed').run()
    assert Store().generation_settings()['plans_directory'] == str(destination)
    next(e for e in app.button if e.label == 'Salvar apenas o plano').click().run()
    assert not app.exception
    assert not app.error
    assert len(list(destination.glob('7_final_test.yaml'))) == 1
    assert any('ID para execução' in message.value for message in app.success)


@pytest.mark.parametrize(('mission', 'expected'), [
    ('BMT', '1_basic_manipulation_test'),
    ('BTT1', '2_basic_transportation_test_i'),
    ('BTT2', '3_basic_transportation_test_ii'),
    ('AMT', '4_advanced_transportation_test'),
    ('ATT1', '5_advanced_transportation_test_i'),
    ('ATT2', '6_advanced_transportation_test_ii'),
    ('FINAL', '7_final_test'),
])
def test_save_plan_uses_mission_filename(tmp_path, mission, expected):
    from generation import save_plan, write_json
    directory = tmp_path / 'generation'
    directory.mkdir()
    write_json(directory / 'status.json', {'state': 'done', 'plan': 'plano.yaml'})
    write_json(directory / 'request.json', {'mission': mission})
    (directory / 'plano.yaml').write_text('# Original preservado\nplan_id: plano\nfinish: true\n')
    destination = tmp_path / 'plans'
    destination.mkdir()
    other = destination / 'outra_missao.yaml'
    other.write_text('preservar')
    existing = destination / (expected + '.yaml')
    existing.write_text('plano anterior')
    plan_id, paths = save_plan(directory, destination)
    assert plan_id == expected
    assert paths == [existing]
    assert existing.read_text() == '# Original preservado\nplan_id: ' + expected + '\nfinish: true\n'
    assert other.read_text() == 'preservar'


def test_persistent_planner_pipeline_shares_cache_and_endpoints(tmp_path):
    import json
    import os
    from generation import write_json
    from planner_service import fingerprint, identity
    settings = fake_settings(tmp_path)
    root = tmp_path / 'generations'
    service = root / 'planner'
    service.mkdir(parents=True)
    write_json(service / 'request.json', {'namespace': '/dashboard_test'})
    write_json(service / 'status.json', {'state': 'ready', 'message': 'ok'})
    write_json(service / 'worker.json', {'pid': os.getpid(), 'identity': identity(os.getpid())})
    binary = tmp_path / 'ros2'
    binary.write_text('#!' + sys.executable + '\nimport json, pathlib, sys\n'
                      'args = sys.argv\n'
                      'out = pathlib.Path(args[args.index("--output") + 1])\n'
                      'out.write_text("plan_id: plano\\n")\n'
                      '(out.parent / "args.json").write_text(json.dumps(args))\n')
    planner = {'directory': str(service), 'key': fingerprint(settings)}
    jobs = [start_generation(root, settings, planner=planner) for _ in range(2)]
    for directory in jobs:
        assert wait_job(directory)['state'] == 'done'
    arguments = [json.loads((directory / 'args.json').read_text()) for directory in jobs]
    caches = [args[args.index('--cache') + 1] for args in arguments]
    assert caches[0] == caches[1]
    assert Path(caches[0]).parent == root / 'cache'
    assert '--external-planner' in arguments[0]
    assert arguments[0][arguments[0].index('--planner-server') + 1] == '/dashboard_test/planner_server'
    write_json(service / 'status.json', {'state': 'error', 'message': 'stopped'})
    with pytest.raises(ValueError, match='servidor'):
        start_generation(root, settings, planner=planner)


def test_generation_button_waits_for_ready_server(tmp_path, monkeypatch):
    monkeypatch.setenv('ROBOT_TEST_DB', str(tmp_path / 'tests.sqlite3'))
    state = {'state': 'starting', 'message': 'Iniciando servidor…'}
    monkeypatch.setattr('generation_ui.ensure_service', lambda *a, **kw: state)
    app = AppTest.from_file(str(APP)).run()
    next(e for e in app.radio if e.label == 'Origem do cenário').set_value('Gerar por seed').run()
    assert next(e for e in app.button if e.label == 'Gerar cenário e plano').disabled
    state.update(state='ready', message='Servidor pronto')
    app.run()
    assert not next(e for e in app.button if e.label == 'Gerar cenário e plano').disabled
    assert not app.exception


def test_defaults_use_new_commander_and_versioned_metaarena():
    from generation import WORKSPACE
    assert Path(DEFAULTS['commander']).expanduser() == WORKSPACE / 'src/atwork_commander'
    assert Path(DEFAULTS['metaarena']).expanduser() == WORKSPACE / 'src/cbr_work/mission_manager/config/metaarena.json'


def test_background_pipeline_expands_paths_in_another_home(tmp_path, monkeypatch):
    settings = fake_settings(tmp_path)
    # File validation still runs before invoking the fake external programs.
    for key in ('arena', 'map', 'planner_params', 'metaarena'):
        path = tmp_path / (key + '.yaml')
        path.write_text('{}')
        settings[key] = str(path)
    for key in ('commander', 'setup', 'arena', 'map', 'planner_params', 'metaarena'):
        settings[key] = str(Path('~') / Path(settings[key]).relative_to(tmp_path))
    monkeypatch.setenv('HOME', str(tmp_path))
    directory = start_generation(tmp_path / 'jobs', settings)
    status = wait_job(directory)
    assert status['state'] == 'done', status
    assert (directory / status['plan']).read_text() == 'plan_id: plano\n'


def test_prepared_mission_shows_explicit_deposit_targets():
    from domain import import_scenario
    from generation_ui import scenario_rows
    rows = scenario_rows(import_scenario(FIXTURE.read_text(), FIXTURE.name))
    deposits = {row['Depósito'] for row in rows}
    assert {'Contêiner azul', 'Contêiner vermelho', 'Prateleira superior'} <= deposits
    assert any(value.startswith('Slot ') for value in deposits)
    assert any(value.startswith('Pilha sobre a tag ') for value in deposits)


def ui_generation(root, name, seed, state):
    from generation import write_json
    directory = root / name
    directory.mkdir(parents=True, exist_ok=True)
    write_json(directory / 'request.json', {'mission': 'FINAL', 'seed': str(seed)})
    status = {'state': state, 'message': 'Gerando cenário…' if state == 'running' else 'Cenário e plano gerados.',
              'seed': str(seed), 'team': f'FINAL_seed{seed}_equipe.yaml', 'plan': 'plano.yaml'}
    if state == 'done':
        (directory / status['team']).write_text(FIXTURE.read_text())
        (directory / status['plan']).write_text('plan_id: plano\n')
    write_json(directory / 'status.json', status)
    return directory


def test_starting_generation_with_history_keeps_path_through_completion(tmp_path, monkeypatch):
    monkeypatch.setenv('ROBOT_TEST_DB', str(tmp_path / 'tests.sqlite3'))
    root = tmp_path / 'generations'
    old = ui_generation(root, '20261106-151113_aaaaaaaa', 32, 'done')
    monkeypatch.setattr('generation_ui.ensure_service', lambda *args, **kwargs: {'state': 'ready'})
    created = root / '20261106-151543_bbbbbbbb'
    monkeypatch.setattr('generation_ui.start_generation', lambda *args, **kwargs:
                        ui_generation(root, created.name, 33, 'running'))
    app = AppTest.from_file(str(APP)).run()
    # The history widget has already been instantiated with only the old run.
    assert app.selectbox(key='generation:history').options
    next(e for e in app.button if e.label == 'Gerar cenário e plano').click().run()
    assert app.session_state['generation:selected'] == str(created)
    assert app.selectbox(key='generation:history').value == str(created)
    assert any('Gerando cenário' in e.value for e in app.info)
    assert not app.exception and not app.error
    before = list(app.selectbox(key='generation:history').options)
    ui_generation(root, created.name, 33, 'done')
    app.run()
    assert app.session_state['generation:selected'] == str(created)
    assert app.selectbox(key='generation:history').value == str(created)
    assert app.selectbox(key='generation:history').options == before
    assert any(e.label == 'Salvar plano e registrar teste' for e in app.button)
    assert not app.exception and not app.error
    app.selectbox(key='generation:history').select(str(old)).run()
    assert app.session_state['generation:selected'] == str(old)
    assert not app.exception and not app.error


def test_previously_corrupted_generation_title_recovers_existing_run(tmp_path, monkeypatch):
    monkeypatch.setenv('ROBOT_TEST_DB', str(tmp_path / 'tests.sqlite3'))
    directory = ui_generation(tmp_path / 'generations', '20261106-151543_1e450226', 33, 'done')
    app = AppTest.from_file(str(APP))
    app.session_state['generation:selected'] = 'FINAL / seed 33 · 06/11 15:15 · Em andamento'
    app.run()
    assert app.session_state['generation:selected'] == str(directory)
    assert app.selectbox(key='generation:history').value == str(directory)
    assert not app.exception and not app.error


def test_unknown_generation_title_is_never_used_as_a_path(tmp_path, monkeypatch):
    monkeypatch.setenv('ROBOT_TEST_DB', str(tmp_path / 'tests.sqlite3'))
    ui_generation(tmp_path / 'generations', '20261106-151543_1e450226', 33, 'done')
    app = AppTest.from_file(str(APP))
    app.session_state['generation:selected'] = 'A label that is not a directory'
    app.run()
    assert app.session_state['generation:selected'] is None
    assert not app.exception and not app.error


def test_imported_scenario_skips_commander_and_publishes_plan(tmp_path):
    from domain import import_scenario
    from generation import save_plan
    settings = fake_settings(tmp_path)
    # Importing requires only the planner environment, not a Commander install.
    settings.update(commander='/missing/commander', python='/missing/python',
                    metaarena='/missing/metaarena', mission='BMT')
    scenario = import_scenario(FIXTURE.read_text(), FIXTURE.name)
    directory = start_generation(tmp_path / 'jobs', settings, scenario=scenario)
    status = wait_job(directory)
    assert status['state'] == 'done', status
    assert (directory / status['team']).read_text() == FIXTURE.read_text()
    assert not (directory / 'commander.log').exists()
    plan_id, paths = save_plan(directory, tmp_path / 'plans')
    assert plan_id == '7_final_test'
    assert paths[0].read_text() == 'plan_id: 7_final_test\n'


@pytest.mark.parametrize('register', [False, True])
def test_import_ui_generates_and_saves_uploaded_scenario(tmp_path, monkeypatch, register):
    from types import SimpleNamespace
    monkeypatch.setenv('ROBOT_TEST_DB', str(tmp_path / 'tests.sqlite3'))
    settings = fake_settings(tmp_path)
    store = Store()
    destination = tmp_path / 'plans'
    for key, value in {**settings, 'plans_directory': str(destination)}.items():
        store.save_generation_setting(key, value)
    upload = SimpleNamespace(name=FIXTURE.name, getvalue=lambda: FIXTURE.read_bytes())
    monkeypatch.setattr('streamlit.file_uploader',
                        lambda label, **kwargs: upload if kwargs.get('key') == 'scenario_upload' else None)
    monkeypatch.setattr('generation_ui.ensure_service', lambda *a, **kw: {'state': 'ready'})
    def start_import(root, selected_settings, *, planner, scenario):
        assert scenario['file']['text'] == FIXTURE.read_text()
        assert selected_settings['mission'] == 'FINAL'
        assert selected_settings['seed'] == '19'
        directory = start_generation(root, selected_settings, scenario=scenario)
        assert wait_job(directory)['state'] == 'done'
        return directory
    monkeypatch.setattr('generation_ui.start_generation', start_import)
    app = AppTest.from_file(str(APP)).run()
    next(e for e in app.radio if e.label == 'Origem do cenário').set_value('Importar cenário').run()
    next(e for e in app.text_input if e.label == 'Confirme a seed testada').input('19').run()
    next(e for e in app.button if e.label == 'Gerar plano do cenário importado').click().run()
    assert not app.exception and not app.error
    action = 'Salvar plano e registrar teste' if register else 'Salvar apenas o plano'
    next(e for e in app.button if e.label == action).click().run()
    assert not app.exception and not app.error
    assert (destination / '7_final_test.yaml').read_text() == 'plan_id: 7_final_test\n'
    rows = store.list_latest()
    assert len(rows) == int(register)
    if register:
        assert rows[0]['payload']['seed'] == '19'
        assert rows[0]['payload']['scenario']['file']['text'] == FIXTURE.read_text()
        assert rows[0]['payload']['plan']['name'] == '7_final_test.yaml'
        assert app.radio(key='navigation').value == 'Registrar resultado'
