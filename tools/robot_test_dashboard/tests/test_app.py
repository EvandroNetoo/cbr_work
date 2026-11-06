from copy import deepcopy
from pathlib import Path

import pytest
from streamlit.testing.v1 import AppTest

from storage import Store
from domain import new_record


APP = Path(__file__).resolve().parents[1] / 'app.py'


def start_app(tmp_path, monkeypatch, record=None):
    monkeypatch.setenv('ROBOT_TEST_DB', str(tmp_path / 'ui.sqlite3'))
    store = Store()
    app = AppTest.from_file(str(APP), default_timeout=20)
    if record:
        row = store.save(record)
        app.session_state['work'] = deepcopy(record)
        app.session_state['work_revision'] = row['revision']
        app.session_state['work_status'] = row['status']
        app.session_state['editor_epoch'] = 1
    app.run()
    assert not app.exception
    assert not app.error
    return app, store


def by_label(elements, text):
    return next(e for e in elements if e.label == text)


def displayed_perfect(app):
    return by_label(app.checkbox, 'Perfect Run').value


def test_empty_pages(tmp_path, monkeypatch):
    app, _ = start_app(tmp_path, monkeypatch)
    by_label(app.radio, 'Navegação').set_value('Histórico').run()
    assert not app.exception
    by_label(app.radio, 'Navegação').set_value('Estatísticas').run()
    assert not app.exception
    assert 'Finalize' in app.info[0].value


def test_edit_autosave_reopen_review_and_finalize(tmp_path, monkeypatch, record):
    app, store = start_app(tmp_path, monkeypatch, record)
    prefix = record['id'] + ':1:1'
    app.checkbox(key=f"{prefix}:captured:{record['scenario']['objects'][0]['id']}").uncheck().run()
    assert not app.exception
    assert not app.error
    latest = store.latest(record['id'])
    assert latest['score']['missing'] == 100
    assert latest['status'] == 'draft'
    assert not displayed_perfect(app)
    reopened = AppTest.from_file(str(APP), default_timeout=20).run()
    by_label(reopened.radio, 'Navegação').set_value('Histórico').run()
    assert not reopened.exception
    by_label(reopened.button, 'Continuar teste').click().run()
    assert not reopened.exception
    assert not reopened.error
    by_label(reopened.checkbox, 'Revisei as tarefas, o tempo, os incidentes e a memória de cálculo').check().run()
    by_label(reopened.button, 'Finalizar teste').click().run()
    assert not reopened.exception
    assert not reopened.error
    assert store.latest(record['id'])['status'] == 'finalized'


def test_bulk_unperformed_and_restart(tmp_path, monkeypatch, record):
    app, store = start_app(tmp_path, monkeypatch, record)
    app.multiselect[0].set_value(['Chegada · WS_2', 'Capturar · objeto 4']).run()
    by_label(app.button, 'Marcar selecionadas como não realizadas').click().run()
    assert not app.exception
    assert not app.error
    assert store.latest(record['id'])['score']['missing'] == 200
    by_label(app.number_input, 'Tempo consumido (segundos)').set_value(120).run()
    by_label(app.checkbox, 'Confirmo o reinício da rodada').check().run()
    by_label(app.button, 'Reiniciar rodada').click().run()
    assert not app.exception
    assert not app.error
    latest = store.latest(record['id'])
    assert len(latest['payload']['attempts']) == 2
    assert latest['score']['elapsed_s'] == 120
    assert latest['score']['missing'] == 0


def test_incident_form_grave_restart_and_pending_adjustment(tmp_path, monkeypatch, record):
    app, store = start_app(tmp_path, monkeypatch, record)
    by_label(app.selectbox, 'Tipo de incidente').set_value('colisao_grave')
    by_label(app.selectbox, 'Decisão para colisão grave').set_value('reiniciar')
    by_label(app.button, 'Adicionar incidente').click().run()
    assert not app.exception
    assert not app.error
    assert len(store.latest(record['id'])['payload']['attempts']) == 2
    by_label(app.selectbox, 'Tipo de incidente').set_value('fita')
    by_label(app.button, 'Adicionar incidente').click().run()
    assert not app.exception
    assert not app.error
    assert store.latest(record['id'])['score']['pending'] == ['Colisão com fita']
    by_label(app.number_input, 'Valor em pontos (+ / −)').set_value(-165)
    by_label(app.text_area, 'Justificativa e base do cálculo').input('5% sobre 3300 pontos')
    by_label(app.checkbox, 'Decisão resolvida').check().run()
    assert not app.exception
    assert not app.error
    assert store.latest(record['id'])['score']['total'] == 3135
    assert not store.latest(record['id'])['score']['pending']


def test_history_correction_void_and_statistics(tmp_path, monkeypatch, record):
    app, store = start_app(tmp_path, monkeypatch, record)
    assert store.latest(record['id'])['score']['completed']
    by_label(app.checkbox, 'Revisei as tarefas, o tempo, os incidentes e a memória de cálculo').check().run()
    by_label(app.button, 'Finalizar teste').click().run()
    by_label(app.radio, 'Navegação').set_value('Estatísticas').run()
    assert not app.exception
    assert not app.error
    assert len(app.metric) == 8
    by_label(app.radio, 'Navegação').set_value('Histórico').run()
    by_label(app.text_input, 'Justificativa para corrigir ou anular o registro').input('Correção da observação').run()
    by_label(app.button, 'Criar revisão para correção').click().run()
    assert not app.exception
    assert not app.error
    assert store.latest(record['id'])['status'] == 'draft'
    by_label(app.checkbox, 'Revisei as tarefas, o tempo, os incidentes e a memória de cálculo').check().run()
    by_label(app.button, 'Finalizar teste').click().run()
    by_label(app.radio, 'Navegação').set_value('Histórico').run()
    by_label(app.text_input, 'Justificativa para corrigir ou anular o registro').input('Teste duplicado').run()
    by_label(app.checkbox, 'Confirmo a anulação deste registro').check().run()
    by_label(app.button, 'Anular registro').click().run()
    assert not app.exception
    assert not app.error
    assert store.latest(record['id'])['status'] == 'void'


def test_incident_requires_new_review(tmp_path, monkeypatch, record):
    app, store = start_app(tmp_path, monkeypatch, record)
    by_label(app.checkbox, 'Revisei as tarefas, o tempo, os incidentes e a memória de cálculo').check().run()
    assert not by_label(app.button, 'Finalizar teste').disabled
    by_label(app.selectbox, 'Tipo de incidente').set_value('queda')
    by_label(app.button, 'Adicionar incidente').click().run()
    assert not app.exception
    assert not app.error
    assert by_label(app.button, 'Finalizar teste').disabled
    assert store.latest(record['id'])['score']['penalties'] == 100


def test_automatic_line_and_tape_without_manual_arbitration(tmp_path, monkeypatch, scenario):
    record = new_record(scenario, '8')
    app, store = start_app(tmp_path, monkeypatch, record)
    assert store.latest(record['id'])['score']['total'] == 6480
    assert not any(e.label == 'Novo ajuste de arbitragem' for e in app.selectbox)
    assert not any(e.label == 'Decisão para colisão grave' for e in app.selectbox)
    by_label(app.checkbox, 'Usou seguidor de linha').check().run()
    assert store.latest(record['id'])['score']['total'] == 5400
    by_label(app.selectbox, 'Tipo de incidente').set_value('fita').run()
    by_label(app.button, 'Adicionar incidente').click().run()
    assert not app.exception
    assert not app.error
    latest = store.latest(record['id'])
    assert latest['score']['total'] == 3135
    assert not latest['score']['pending']
    assert not any(e.label == 'Valor em pontos (+ / −)' for e in app.number_input)
    by_label(app.checkbox, 'Usou seguidor de linha').uncheck().run()
    assert store.latest(record['id'])['score']['total'] == 3762


def test_upgrade_button_keeps_old_revision(tmp_path, monkeypatch, record):
    app, store = start_app(tmp_path, monkeypatch, record)
    by_label(app.button, 'Atualizar ficha para cálculo automático').click().run()
    assert not app.exception
    assert not app.error
    assert store.latest(record['id'])['score']['total'] == 6480
    assert store.history(record['id'])[-1]['score']['total'] == 3300


@pytest.mark.parametrize('incident,penalty', [('colisao_leve', 50), ('queda', 100), ('intervencao_humana', 100), ('fita', 0)])
def test_perfect_automatic_with_deductions_tasks_and_time(tmp_path, monkeypatch, scenario, incident, penalty):
    record = new_record(scenario, '8')
    app, store = start_app(tmp_path, monkeypatch, record)
    assert displayed_perfect(app)
    assert by_label(app.checkbox, 'Perfect Run').disabled
    assert not any('Missão concluída' in e.label for e in app.checkbox)
    by_label(app.selectbox, 'Tipo de incidente').set_value(incident).run()
    by_label(app.button, 'Adicionar incidente').click().run()
    latest = store.latest(record['id'])
    assert not latest['score']['perfect']
    assert latest['score']['perfect_bonus'] == 0
    assert latest['score']['penalties'] == penalty
    if incident == 'fita':
        assert latest['score']['tape_loss'] > 0
    by_label(app.radio, 'Cálculo do Perfect Run').set_value('Manual').run()
    by_label(app.checkbox, 'Perfect Run').check().run()
    assert store.latest(record['id'])['score']['perfect_bonus'] == 300
    assert store.latest(record['id'])['score']['time_bonus'] == 1800
    by_label(app.checkbox, 'Perfect Run').uncheck().run()
    assert store.latest(record['id'])['score']['perfect_bonus'] == 0
    assert store.latest(record['id'])['score']['time_bonus'] == 0
    by_label(app.radio, 'Cálculo do Perfect Run').set_value('Automático').run()
    assert not displayed_perfect(app)
    by_label(app.button, 'Remover').click().run()
    assert displayed_perfect(app)
    key = f"{record['id']}:1:1:delivered:{scenario['objects'][0]['id']}"
    app.checkbox(key=key).uncheck().run()
    assert not displayed_perfect(app)
    assert not store.latest(record['id'])['score']['completed']
    app.checkbox(key=key).check().run()
    assert displayed_perfect(app)
    assert store.latest(record['id'])['score']['perfect_bonus'] == 300
    by_label(app.number_input, 'Tempo consumido (segundos)').set_value(1801).run()
    assert store.latest(record['id'])['score']['completed']
    assert not displayed_perfect(app)
    assert store.latest(record['id'])['score']['perfect_bonus'] == 0
    assert not app.exception
    assert not app.error


def test_manual_perfect_survives_reopening(tmp_path, monkeypatch, scenario):
    record = new_record(scenario, '8')
    app, store = start_app(tmp_path, monkeypatch, record)
    by_label(app.selectbox, 'Tipo de incidente').set_value('queda').run()
    by_label(app.button, 'Adicionar incidente').click().run()
    assert not displayed_perfect(app)
    by_label(app.radio, 'Cálculo do Perfect Run').set_value('Manual').run()
    by_label(app.checkbox, 'Perfect Run').check().run()
    by_label(app.button, 'Fechar ficha salva').click().run()
    by_label(app.radio, 'Navegação').set_value('Histórico').run()
    by_label(app.button, 'Continuar teste').click().run()
    assert displayed_perfect(app)
    assert store.latest(record['id'])['score']['perfect_bonus'] == 300
    by_label(app.radio, 'Cálculo do Perfect Run').set_value('Automático').run()
    assert not displayed_perfect(app)
    assert store.latest(record['id'])['score']['perfect_bonus'] == 0
    assert not app.exception
    assert not app.error


def test_preparation_keeps_technical_settings_off_the_main_flow(tmp_path, monkeypatch):
    app, _ = start_app(tmp_path, monkeypatch)
    assert app.radio(key='navigation').value == 'Preparar missão'
    assert app.text_input(key='generation:seed')
    assert not any(e.label in {'Pasta do Commander', 'Mapa YAML', 'Máximo de estados da busca'}
                   for e in app.text_input)
    assert not any(e.label == 'Salvar plano e registrar teste' for e in app.button)


def test_history_does_not_render_editor_and_navigation_preserves_draft(tmp_path, monkeypatch, record):
    app, store = start_app(tmp_path, monkeypatch, record)
    by_label(app.number_input, 'Tempo consumido (segundos)').set_value(125).run()
    by_label(app.radio, 'Navegação').set_value('Histórico').run()
    assert not any(e.label == 'Tempo consumido (segundos)' for e in app.number_input)
    by_label(app.button, 'Continuar teste aberto').click().run()
    assert by_label(app.number_input, 'Tempo consumido (segundos)').value == 125
    assert store.latest(record['id'])['payload']['attempts'][0]['elapsed_s'] == 125
    assert not app.exception and not app.error


def test_result_link_reopens_saved_draft_after_reload(tmp_path, monkeypatch, record):
    monkeypatch.setenv('ROBOT_TEST_DB', str(tmp_path / 'linked.sqlite3'))
    store = Store()
    store.save(record)
    app = AppTest.from_file(str(APP))
    app.query_params['tela'] = 'resultado'
    app.query_params['teste'] = record['id']
    app.run()
    assert app.radio(key='navigation').value == 'Registrar resultado'
    assert app.session_state['work']['id'] == record['id']
    assert by_label(app.number_input, 'Tempo consumido (segundos)')
    assert not app.exception and not app.error


def test_settings_page_does_not_start_planner(tmp_path, monkeypatch):
    monkeypatch.setenv('ROBOT_TEST_DB', str(tmp_path / 'settings.sqlite3'))
    calls = []
    monkeypatch.setattr('generation_ui.ensure_service', lambda *args, **kwargs: calls.append(args))
    app = AppTest.from_file(str(APP))
    app.query_params['tela'] = 'configuracoes'
    app.run()
    assert app.text_input(key='generation:commander')
    assert not calls
    assert not app.exception and not app.error


@pytest.mark.parametrize('finalized', [False, True])
def test_close_or_next_mission_does_not_reopen_record_from_url(tmp_path, monkeypatch, record, finalized):
    monkeypatch.setenv('ROBOT_TEST_DB', str(tmp_path / 'close.sqlite3'))
    store = Store()
    store.save(record, status='finalized' if finalized else 'draft', reviewed=finalized)
    app = AppTest.from_file(str(APP))
    app.query_params['tela'] = 'resultado'
    app.query_params['teste'] = record['id']
    app.run()
    by_label(app.button, 'Preparar próxima missão' if finalized else 'Fechar ficha salva').click().run()
    assert app.radio(key='navigation').value == 'Preparar missão'
    assert 'work' not in app.session_state
    assert store.latest(record['id'])['status'] == ('finalized' if finalized else 'draft')
    assert not app.exception and not app.error


def test_automatic_perfect_is_on_result_and_tracks_arrivals_and_limit(tmp_path, monkeypatch, scenario):
    record = new_record(scenario, '8')
    app, store = start_app(tmp_path, monkeypatch, record)
    assert any(e.label == 'Perfect Run' for e in app.tabs[0].checkbox)
    assert not any(e.label == 'Perfect Run' for e in app.tabs[2].checkbox)
    assert displayed_perfect(app)
    arrival = next(iter(record['attempts'][0]['arrivals']))
    by_label(app.checkbox, 'Chegou a ' + arrival).uncheck().run()
    assert not displayed_perfect(app)
    by_label(app.checkbox, 'Chegou a ' + arrival).check().run()
    assert displayed_perfect(app)
    by_label(app.number_input, 'Tempo consumido (segundos)').set_value(700).run()
    by_label(app.number_input, 'Limite (minutos)').set_value(10).run()
    assert not displayed_perfect(app)
    by_label(app.number_input, 'Limite (minutos)').set_value(30).run()
    assert displayed_perfect(app)
    assert store.latest(record['id'])['payload']['attempts'][0].get('perfect_override') is None
    assert not app.exception and not app.error


@pytest.mark.parametrize('override', [True, False])
def test_explicit_automatic_mode_releases_saved_manual_perfect(tmp_path, monkeypatch, scenario, override):
    record = new_record(scenario, '8')
    record['attempts'][0]['perfect_override'] = override
    record['attempts'][0]['objects'][0]['delivered'] = False
    app, store = start_app(tmp_path, monkeypatch, record)
    assert by_label(app.radio, 'Cálculo do Perfect Run').value == 'Manual'
    assert displayed_perfect(app) is override
    by_label(app.radio, 'Cálculo do Perfect Run').set_value('Automático').run()
    assert not displayed_perfect(app)
    assert by_label(app.checkbox, 'Perfect Run').disabled
    key = f"{record['id']}:1:1:delivered:{scenario['objects'][0]['id']}"
    app.checkbox(key=key).check().run()
    assert displayed_perfect(app)
    assert store.latest(record['id'])['payload']['attempts'][0].get('perfect_override') is None
    assert not app.exception and not app.error


def test_summary_and_save_status_update_in_the_same_render(tmp_path, monkeypatch, scenario):
    record = new_record(scenario, '8')
    app, store = start_app(tmp_path, monkeypatch, record)
    key = f"{record['id']}:1:1:delivered:{scenario['objects'][0]['id']}"
    app.checkbox(key=key).uncheck().run()
    by_label(app.checkbox, 'Usou seguidor de linha').check().run()
    by_label(app.number_input, 'Tempo consumido (segundos)').set_value(125).run()
    latest = store.latest(record['id'])
    assert app.metric[0].value == f"{latest['score']['total']:g}"
    assert app.metric[1].value == '37/38'
    assert app.metric[2].value == '2.08 min'
    assert any(e.value == f"Salvo automaticamente · revisão {latest['revision']}" for e in app.caption)
    assert not app.exception and not app.error


def test_test_metadata_is_saved_on_its_first_change(tmp_path, monkeypatch, scenario):
    from datetime import date, time
    record = new_record(scenario, '8')
    app, store = start_app(tmp_path, monkeypatch, record)
    by_label(app.text_area, 'Observações do teste').input('Treino com a equipe').run()
    assert store.latest(record['id'])['payload']['notes'] == 'Treino com a equipe'
    by_label(app.date_input, 'Data do teste').set_value(date(2026, 11, 7)).run()
    by_label(app.time_input, 'Hora do teste (São Paulo)').set_value(time(10, 15)).run()
    tested_at = store.latest(record['id'])['payload']['tested_at']
    assert tested_at == '2026-11-07T10:15:00-03:00'
    assert not app.exception and not app.error
