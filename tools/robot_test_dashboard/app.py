"""Painel local de testes. Inicie com bash run.sh."""
from copy import deepcopy
from datetime import datetime
from uuid import uuid4

import pandas as pd
import streamlit as st

from analytics import accumulated_errors, eligible_rows, groups, summarize, summarize_mission
from domain import (INCIDENTS, TZ, add_incident, canonical, import_scenario,
                    new_record, restart, score, upgrade_rules, enable_perfect_selection, perfect_run)
from storage import Store
from generation_ui import generation_form, imported_generation_form, settings_form
from ui import apply_theme, workflow_step
from statistics_chart import score_history_chart
from worksheet_rules import SCORING_POLICY


st.set_page_config(page_title='Bancada de testes · CBR', page_icon='🤖', layout='wide')
apply_theme()

STATUS = {'draft': 'Rascunho', 'finalized': 'Finalizado', 'void': 'Anulado'}


def label(row):
    p = row['payload']
    return f"{p['scenario']['mission']} / seed {p['seed']} — {datetime.fromisoformat(p['tested_at']).strftime('%d/%m/%Y %H:%M:%S')} — {STATUS[row['status']]}"


def activate(row):
    st.session_state['work'] = deepcopy(row['payload'])
    st.session_state['work_revision'] = row['revision']
    st.session_state['work_status'] = row['status']
    st.session_state['editor_epoch'] = st.session_state.get('editor_epoch', 0) + 1
    st.session_state['navigation_next'] = 'Registrar resultado'
    st.session_state['editor_tab'] = 'Resultado'
    st.query_params['teste'] = row['record_id']


def persist(store, payload, status='draft', reason='', reviewed=False):
    row = store.save(payload, status=status,
                     expected_revision=st.session_state['work_revision'],
                     reason=reason, reviewed=reviewed)
    st.session_state['work_revision'] = row['revision']
    st.session_state['work_status'] = row['status']
    if status == 'draft':
        key = f"{payload['id']}:{st.session_state['editor_epoch']}:{len(payload['attempts'])}:reviewed"
        st.session_state[key] = False
    return row


def score_view(calculated):
    a, b, c, d = st.columns(4)
    a.metric('Pontuação provisória' if calculated['pending'] else 'Pontuação calculada', f"{calculated['total']:g}")
    b.metric('Pontos não conquistados', f"−{calculated['missing']:g}")
    c.metric('Penalidades fixas', f"−{calculated['penalties']:g}")
    d.metric('Tempo acumulado', f"{calculated['elapsed_s'] / 60:.2f} min")
    worksheet = calculated.get('scoring_policy') == SCORING_POLICY
    st.caption((
        f"Execução: base {calculated['base']:g} − tarefas {calculated['missing']:g} "
        f"− penalidades {calculated['penalties']:g} + ajustes ({calculated['adjustments']:g}) "
        f"− colisão grave {calculated['severe_loss']:g} − fita {calculated['tape_loss']:g} "
        f"+ navegação {calculated['navigation_bonus']:g}; "
        f"+ Perfect Run {calculated['perfect_bonus']:g} + tempo {calculated['time_bonus']:g}; "
        f"arredondado com piso zero = {calculated['total']:g}"
    ) if worksheet else (
        f"Base {calculated['base']:g} − tarefas {calculated['missing']:g} "
        f"− penalidades {calculated['penalties']:g} + perfeição {calculated['perfect_bonus']:g} "
        f"+ tempo {calculated['time_bonus']:g} + ajustes ({calculated['adjustments']:g}) "
        + (f"+ navegação {calculated['navigation_bonus']:g} − fita {calculated['tape_loss']:g} " if 'navigation_bonus' in calculated else '') +
        f"− colisão grave {calculated['severe_loss']:g} = {calculated['total']:g}"
    ))
    if calculated['disqualified']:
        st.warning('Desclassificação: pontuação final zerada.')
    if calculated['pending']:
        st.warning('Resultado provisório. Resolva as decisões de arbitragem: ' + ', '.join(calculated['pending']))
    if calculated['losses']:
        with st.expander('Ver deduções por tarefa e incidente'):
            st.dataframe(pd.DataFrame(calculated['losses']).rename(columns={
                'kind': 'Tipo', 'cause': 'Causa', 'area': 'Área', 'object': 'Objeto', 'points': 'Pontos perdidos'}), hide_index=True)


def import_form(store):
    st.title('Preparar missão')
    mode = st.radio('Origem do cenário', ['Gerar por seed', 'Importar cenário'], horizontal=True)
    if mode == 'Gerar por seed':
        generation_form(store, activate)
        return
    workflow_step(1)
    st.caption('Use o arquivo de equipe para gerar e salvar o plano ou registrar um teste já executado.')
    upload = st.file_uploader('Cenário do Commander (*_equipe.yaml)', type=['yaml', 'yml'], key='scenario_upload')
    if upload is None:
        return
    try:
        scenario = import_scenario(upload.getvalue().decode('utf-8-sig'), upload.name)
    except (ValueError, UnicodeError) as exc:
        st.error(str(exc))
        return
    st.caption(f"{scenario['mission']} · {len(scenario['objects'])} objetos · {len(scenario['areas'])} áreas · {scenario['duration_s']/60:g} minutos")
    seed = st.text_input('Confirme a seed testada', value=scenario['seed'], key=f"seed:{scenario['hash']}")
    imported_generation_form(store, activate, scenario, seed)
    with st.expander('Registrar teste já executado, sem gerar plano'):
        plan = st.file_uploader('Plano otimizado usado (opcional)', type=['yaml', 'yml'], key='plan_upload')
        current = st.session_state.get('work')
        if current:
            st.info('A ficha atual permanece salva. Criar outro teste fecha a edição atual.')
        if st.button('Registrar teste com estes arquivos', type='primary'):
            try:
                attachment = {'name': plan.name, 'text': plan.getvalue().decode('utf-8-sig')} if plan else None
                payload = new_record(scenario, seed, attachment)
                activate(store.save(payload))
                st.rerun()
            except (ValueError, UnicodeError) as exc:
                st.error(str(exc))


def incident_editor(store, payload, attempt, prefix):
    st.subheader('Incidentes')
    automatic = payload['rules'].get('automatic_percentages', False)
    areas = payload['scenario']['areas']
    objects = [o['id'] for o in payload['scenario']['objects']]
    with st.container(border=True):
        kind = st.selectbox('Tipo de incidente', list(INCIDENTS), format_func=INCIDENTS.get, key=prefix + ':incident_kind')
        with st.form(prefix + ':incident', clear_on_submit=True):
            a, b = st.columns(2)
            area = a.selectbox('Área do incidente', [''] + areas, format_func=lambda x: x or 'Não informada')
            obj = b.selectbox('Objeto do incidente', [None] + objects, format_func=lambda x: 'Não informado' if x is None else str(x))
            cause = st.text_input('Causa / observação')
            process = ''
            if not automatic or kind == 'manipulacao_deduzida':
                process = st.text_input('Identificador do processo (obrigatório para manipulação deduzida)',
                                    help='Ex.: captura_objeto4_WS2_tentativa1. Na regra atual, cada ocorrência registrada é cobrada. Registre cada captura ou entrega uma única vez; fichas antigas mantêm sua regra.')
            decision = 'encerrar'
            if not automatic or kind == 'colisao_grave':
                decision = st.selectbox('Decisão para colisão grave', ['encerrar', 'reiniciar'],
                                    format_func=lambda x: 'Encerrar com redução de 50%' if x == 'encerrar' else 'Reiniciar a rodada')
            if st.form_submit_button('Adicionar incidente'):
                try:
                    if kind == 'colisao_grave' and any(i['type'] == kind for i in attempt['incidents']):
                        raise ValueError('Esta tentativa já tem uma colisão grave.')
                    if kind == 'colisao_grave' and len(payload['attempts']) == 2 and decision == 'reiniciar':
                        raise ValueError('O reinício já foi utilizado. A segunda colisão grave encerra a rodada.')
                    if kind == 'manipulacao_deduzida' and not process.strip():
                        raise ValueError('Informe o identificador do processo.')
                    if kind == 'colisao_grave' and decision == 'reiniciar' and any(i['type'] == 'desclassificacao' for i in attempt['incidents']):
                        raise ValueError('Uma desclassificação não permite reinício.')
                    add_incident(attempt, kind, area=area, obj=obj, cause=cause, process=process, decision=decision)
                    if kind in ('colisao_grave', 'desclassificacao'):
                        attempt['completed'] = False
                        st.session_state[prefix + ':completed'] = False
                    if kind == 'colisao_grave' and decision == 'reiniciar':
                        restart(payload)
                        st.session_state['editor_epoch'] += 1
                    # Persistir antes do rerun evita perder incidentes no recarregamento.
                    persist(store, payload)
                    st.rerun()
                except ValueError as exc:
                    st.error(str(exc))
    for item in list(attempt['incidents']):
        cols = st.columns([8, 1])
        cols[0].write(f"{INCIDENTS[item['type']]} | área: {item['area'] or '—'} | objeto: {item['object'] or '—'} | {item['cause']}")
        if item['process']:
            cols[0].caption('Processo: ' + item['process'])
        if cols[1].button('Remover', key=prefix + ':remove:' + item['id']):
            attempt['incidents'].remove(item)
            attempt['adjustments'] = [a for a in attempt['adjustments'] if a['id'] != item['id']]
            persist(store, payload)
            st.rerun()
    if automatic:
        count = sum(i['type'] == 'fita' for i in attempt['incidents'])
        rate = payload['rules']['tape_rates'][min(count, 3) - 1] if count else 0
        st.caption(f'Colisões com fita: {count}. Desconto automático: {rate:.0%}. As faixas não são somadas.')
    with st.expander('Simplificações e exceções (opcional)'):
        st.caption('Use somente para uma decisão específica sem valor fixado no regulamento. Navegação, fita e demais penalidades são calculadas automaticamente nas fichas novas.')
        with st.form(prefix + ':adjustment', clear_on_submit=True):
            category = st.selectbox('Exceção aplicada', ['Simplificação', 'Outra decisão excepcional'])
            points = st.number_input('Ajuste excepcional em pontos (+ / −)', value=0.0)
            reason = st.text_input('Motivo da exceção')
            if st.form_submit_button('Aplicar exceção'):
                if not reason.strip():
                    st.error('Descreva a decisão excepcional.')
                else:
                    attempt['adjustments'].append({'id': str(uuid4()), 'label': category, 'resolved': True, 'points': points, 'reason': reason})
                    persist(store, payload)
                    st.rerun()
        adjustment_editor(store, payload, attempt, prefix)


def adjustment_editor(store, payload, attempt, prefix):
    for adjustment in list(attempt['adjustments']):
        key = prefix + ':adj:' + adjustment['id']
        with st.expander(adjustment['label'], expanded=not adjustment['resolved']):
            st.number_input('Valor em pontos (+ / −)', value=float(adjustment['points']), key=key + ':points',
                            on_change=update_adjustment, args=(payload, adjustment, key))
            st.text_area('Justificativa e base do cálculo', value=adjustment['reason'], key=key + ':reason',
                         on_change=update_adjustment, args=(payload, adjustment, key))
            checked = st.checkbox('Decisão resolvida', value=adjustment['resolved'], key=key + ':resolved',
                                  on_change=update_adjustment, args=(payload, adjustment, key))
            if checked and not adjustment['reason'].strip():
                st.warning('Preencha a justificativa para resolver a decisão.')
            if not any(i['id'] == adjustment['id'] for i in attempt['incidents']):
                if st.button('Remover ajuste', key=key + ':remove'):
                    attempt['adjustments'].remove(adjustment)
                    persist(store, payload)
                    st.rerun()


def update_completion(payload):
    attempt = payload['attempts'][-1]
    all_tasks = all(attempt['arrivals'].values()) and all(
        obj[field] for obj in attempt['objects'] for field in ('identified', 'captured', 'delivered'))
    fatal = any(i['type'] in ('colisao_grave', 'desclassificacao') for i in attempt['incidents'])
    attempt['completed'] = all_tasks and not fatal


def update_result_field(payload, target, field, widget_key, multiplier=1):
    value = st.session_state[widget_key]
    target[field] = value if multiplier == 1 else value * multiplier
    update_completion(payload)


def update_test_datetime(payload, prefix):
    current = datetime.fromisoformat(payload['tested_at']).astimezone(TZ)
    day = st.session_state.get(prefix + ':day', current.date())
    clock = st.session_state.get(prefix + ':clock', current.time().replace(microsecond=0))
    payload['tested_at'] = datetime.combine(day, clock, tzinfo=TZ).isoformat()


def update_adjustment(payload, adjustment, key):
    adjustment['points'] = st.session_state.get(key + ':points', adjustment['points'])
    adjustment['reason'] = st.session_state.get(key + ':reason', adjustment['reason'])
    checked = st.session_state.get(key + ':resolved', adjustment['resolved'])
    adjustment['resolved'] = checked and bool(adjustment['reason'].strip())
    update_completion(payload)


def perfect_editor(payload, prefix):
    attempt = payload['attempts'][-1]
    mode_key = prefix + ':perfect_mode'
    perfect_key = prefix + ':perfect'
    manual = attempt.get('perfect_override') is not None
    st.session_state[mode_key] = 'Manual' if manual else 'Automático'

    def select_mode():
        if st.session_state[mode_key] == 'Automático':
            attempt.pop('perfect_override', None)
        else:
            attempt['perfect_override'] = perfect_run(payload)

    def select_perfect():
        if st.session_state[mode_key] == 'Manual':
            attempt['perfect_override'] = st.session_state[perfect_key]

    st.radio('Cálculo do Perfect Run', ['Automático', 'Manual'], horizontal=True,
             key=mode_key, on_change=select_mode,
             help='Automático acompanha tarefas, incidentes e tempo. Manual libera o checkbox para fixar sua escolha.')
    st.session_state[perfect_key] = perfect_run(payload)
    st.checkbox('Perfect Run', key=perfect_key, disabled=not manual, on_change=select_perfect)


def task_editor(store, payload, attempt, prefix):
    st.subheader('Resultado por objeto')
    st.caption('As tarefas começam marcadas. Desmarque o que não foi realizado; cada resultado é independente.')
    stationary = {o['id'] for o in payload['scenario']['objects']} - {o['id'] for o in attempt['objects']}
    if stationary:
        st.caption('Devem permanecer no local, sem pontuar: ' + ', '.join(map(str, sorted(stationary))) + '.')
    with st.container(key='task_grid'):
        headers = st.columns([3, 2, 2, 2])
        for col, title in zip(headers, ['Transporte', 'Identificado', 'Capturado', 'Entrega correta']):
            col.markdown('**' + title + '**')
        for obj in attempt['objects']:
            cols = st.columns([3, 2, 2, 2])
            cols[0].write(f"**Cubo {obj['id']}** · {obj['source']} → {obj['destination']}")
            for col, key, text in zip(cols[1:], ['identified', 'captured', 'delivered'],
                                      ['Identificado', 'Capturado', 'Entrega correta']):
                col.checkbox(text + f" · cubo {obj['id']}", value=obj[key],
                                       key=f"{prefix}:{key}:{obj['id']}", label_visibility='collapsed',
                                       on_change=update_result_field,
                                       args=(payload, obj, key, f"{prefix}:{key}:{obj['id']}"))
    reached = sum(attempt['arrivals'].values())
    with st.expander(f"Chegadas às áreas · {reached}/{len(attempt['arrivals'])} realizadas"):
        cols = st.columns(4)
        for n, area in enumerate(attempt['arrivals']):
            cols[n % 4].checkbox(
                'Chegou a ' + area, value=attempt['arrivals'][area], key=prefix + ':arrival:' + area,
                on_change=update_result_field,
                args=(payload, attempt['arrivals'], area, prefix + ':arrival:' + area))
    with st.expander('Marcar várias tarefas como não realizadas'):
        choices = {f'Chegada · {area}': ('arrival', area) for area in attempt['arrivals']}
        for obj in attempt['objects']:
            for name, title in [('identified', 'Identificar'), ('captured', 'Capturar'), ('delivered', 'Entregar')]:
                choices[f"{title} · objeto {obj['id']}"] = (name, obj['id'])
        remaining = st.multiselect('Tarefas que ficaram sem realizar ao interromper', list(choices), key=prefix + ':remaining')
        def mark_remaining():
            for selected in remaining:
                kind, identifier = choices[selected]
                if kind == 'arrival':
                    attempt['arrivals'][identifier] = False
                    st.session_state[prefix + ':arrival:' + identifier] = False
                else:
                    next(o for o in attempt['objects'] if o['id'] == identifier)[kind] = False
                    st.session_state[f'{prefix}:{kind}:{identifier}'] = False
            attempt['completed'] = False
            persist(store, payload)
        st.button('Marcar selecionadas como não realizadas', key=prefix + ':mark_remaining',
                  disabled=not remaining, on_click=mark_remaining)


def go_to(page):
    st.session_state['navigation_next'] = page
    st.rerun()


@st.fragment
def render_editor(store):
    payload = st.session_state.get('work')
    if not payload:
        st.title('Registrar resultado')
        st.info('Prepare uma missão ou abra um rascunho do Histórico para registrar o resultado.')
        if st.button('Preparar missão', type='primary'):
            go_to('Preparar missão')
        return
    st.title(f"{payload['scenario']['mission']} / seed {payload['seed']}")
    if st.session_state['work_status'] != 'draft':
        workflow_step(3)
        if st.session_state['work_status'] == 'finalized':
            st.success('Teste finalizado e salvo no Histórico.')
        else:
            st.warning('Este registro está anulado. Consulte as revisões no Histórico.')
        score_view(store.latest(payload['id'])['score'])
        if st.button('Preparar próxima missão', type='primary'):
            st.session_state.pop('work', None)
            go_to('Preparar missão')
        if st.button('Consultar no Histórico'):
            go_to('Histórico')
        return
    workflow_step(3 if st.session_state.get('editor_tab') == 'Revisão' else 2)
    st.caption('Rascunho salvo automaticamente. Registre as falhas e o tempo; depois abra Revisão para finalizar.')
    prefix = f"{payload['id']}:{st.session_state['editor_epoch']}:{len(payload['attempts'])}"
    enable_perfect_selection(payload)
    update_completion(payload)
    # Callbacks update the model before this render. Compute and save first,
    # then emit the same metric/caption elements once, in their screen order.
    saved = store.latest(payload['id'])
    save_error = None
    try:
        calculated = score(payload)
        if canonical(saved['payload']) != canonical(payload):
            persist(store, payload)
    except ValueError as exc:
        calculated = saved['score']
        save_error = str(exc)
    with st.container(key='result_summary'):
        a, b, c = st.columns(3)
        a.metric('Pontuação provisória' if calculated['pending'] else 'Pontuação do rascunho', f"{calculated['total']:g}")
        done = sum(payload['attempts'][-1]['arrivals'].values()) + sum(
            obj[field] for obj in payload['attempts'][-1]['objects']
            for field in ('identified', 'captured', 'delivered'))
        total = len(payload['attempts'][-1]['arrivals']) + 3 * len(payload['attempts'][-1]['objects'])
        b.metric('Tarefas realizadas', f'{done}/{total}')
        c.metric('Tempo acumulado', f"{calculated['elapsed_s']/60:.2f} min")
    with st.container(key='save_status'):
        notice = 'Última revisão salva' if save_error else 'Salvo automaticamente'
        st.caption(f"{notice} · revisão {st.session_state['work_revision']}")
    if save_error:
        st.error(save_error)
    result_tab, incidents_tab, review_tab = st.tabs(['Resultado', 'Incidentes', 'Revisão'], key='editor_tab', on_change='rerun')
    with result_tab:
        if not payload['rules'].get('automatic_percentages', False):
            with st.expander('Cálculo de fichas anteriores'):
                st.caption('A pontuação original foi preservada. Atualize para calcular navegação e fita automaticamente.')
                if st.button('Atualizar ficha para cálculo automático'):
                    upgrade_rules(payload)
                    st.session_state['editor_epoch'] += 1
                    persist(store, payload)
                    st.rerun()
        attempt = payload['attempts'][-1]
        a, b = st.columns(2)
        a.number_input('Tempo consumido (segundos)', min_value=0.0,
            value=float(attempt['elapsed_s']), key=prefix + ':elapsed',
            on_change=update_result_field, args=(payload, attempt, 'elapsed_s', prefix + ':elapsed'),
            help=f"Tempo desta tentativa, a {len(payload['attempts'])}ª do teste.")
        if payload['rules'].get('automatic_percentages', False):
            b.checkbox('Usou seguidor de linha', value=attempt['followed_line'],
                       key=prefix + ':followed_line', on_change=update_result_field,
                       args=(payload, attempt, 'followed_line', prefix + ':followed_line'))
            b.caption('Sem bônus de navegação.' if attempt['followed_line'] else 'Bônus de navegação: +20%.')
        perfect_editor(payload, prefix)
        fatal = any(i['type'] in ('colisao_grave', 'desclassificacao') for i in attempt['incidents'])
        if len(payload['attempts']) == 2:
            previous = payload['attempts'][0]
            st.info(f"Tentativa 2. O reinício descartou os pontos da primeira; seus {previous['elapsed_s']:g} s continuam consumidos.")
            with st.expander('Primeira tentativa preservada'):
                st.number_input('Tempo consumido na primeira tentativa (segundos)',
                    min_value=0.0, value=float(previous['elapsed_s']), key=prefix + ':previous_elapsed',
                    on_change=update_result_field,
                    args=(payload, previous, 'elapsed_s', prefix + ':previous_elapsed'))
                st.json(previous)
                if previous['adjustments']:
                    adjustment_editor(store, payload, previous, prefix + ':previous')
        task_editor(store, payload, attempt, prefix)
        with st.expander('Dados do teste e observações'):
            date = datetime.fromisoformat(payload['tested_at']).astimezone(TZ)
            a, b, c = st.columns(3)
            a.date_input('Data do teste', value=date.date(), key=prefix + ':day',
                         on_change=update_test_datetime, args=(payload, prefix))
            b.time_input('Hora do teste (São Paulo)', value=date.time().replace(microsecond=0), key=prefix + ':clock',
                         on_change=update_test_datetime, args=(payload, prefix))
            c.number_input('Limite (minutos)', min_value=1/60,
                value=float(payload['limit_s']/60), key=prefix + ':limit',
                on_change=update_result_field,
                args=(payload, payload, 'limit_s', prefix + ':limit', 60))
            if payload['scenario']['mission'] == 'FINAL' and payload['limit_s'] != 1200:
                st.caption('Este treino usa o limite do cenário. A final do PDF tem 20 minutos; as estatísticas separam limites diferentes.')
            st.text_area('Observações do teste', value=payload['notes'], key=prefix + ':notes',
                         on_change=update_result_field, args=(payload, payload, 'notes', prefix + ':notes'))
        if len(payload['attempts']) == 1 and not fatal:
            with st.expander('Reiniciar tentativa'):
                st.caption('Descarta os pontos desta tentativa e mantém o tempo consumido. Permitido uma vez por teste.')
                confirm = st.checkbox('Confirmo o reinício da rodada', key=prefix + ':confirm_restart')
                if st.button('Reiniciar rodada', disabled=not confirm, key=prefix + ':restart'):
                    attempt['completed'] = False
                    restart(payload)
                    persist(store, payload)
                    st.session_state['editor_epoch'] += 1
                    st.rerun()
    with incidents_tab:
        if not attempt['incidents']:
            st.caption('Nenhum incidente registrado nesta tentativa.')
        incident_editor(store, payload, attempt, prefix)
    with review_tab:
        st.subheader('Conferir pontuação')
        with st.expander('Regras de pontuação'):
            st.caption('O bônus de tempo só é aplicado com Perfect Run.')
            st.json(payload['rules'])
        score_view(calculated)
        reviewed = st.checkbox('Revisei as tarefas, o tempo, os incidentes e a memória de cálculo', key=prefix + ':reviewed')
        if st.button('Finalizar teste', type='primary', disabled=not reviewed, key=prefix + ':finalize'):
            persist(store, payload, status='finalized', reviewed=True)
            st.rerun()


def archive_controls(store):
    with st.expander('Exportar ou restaurar histórico'):
        st.download_button('Exportar histórico completo (JSON)', store.export_json(), 'historico_robo.json', 'application/json')
        for name, data in store.csv_exports().items():
            st.download_button('Exportar ' + name, data, name, 'text/csv', key='export:' + name)
        upload = st.file_uploader('Restaurar exportação JSON', type=['json'], key='restore_upload')
        st.caption('A restauração combina os históricos sem apagar dados. Conflitos cancelam toda a importação; um backup do banco é criado antes.')
        if st.button('Restaurar histórico', disabled=upload is None):
            try:
                added = store.restore(upload.getvalue().decode('utf-8-sig'))
                st.success(f'{added} revisões restauradas.')
            except (ValueError, UnicodeError) as exc:
                st.error(str(exc))


def history_page(store):
    st.title('Histórico')
    st.caption('Consulte resultados ou continue um rascunho. Exportação e backups ficam em Configurações.')
    rows = store.list_latest()
    if not rows:
        st.info('Prepare uma missão para criar o primeiro teste.')
        return
    a, b, c = st.columns(3)
    mission = a.selectbox('Missão', ['Todas'] + sorted({r['payload']['scenario']['mission'] for r in rows}))
    seed = b.selectbox('Seed', ['Todas'] + sorted({r['payload']['seed'] for r in rows}))
    status = c.selectbox('Situação', ['Todas', 'Rascunho', 'Finalizado', 'Provisório', 'Anulado'])
    dates = [datetime.fromisoformat(r['payload']['tested_at']).date() for r in rows]
    period = st.date_input('Período', value=(min(dates), max(dates)))
    rows = [r for r in rows if (mission == 'Todas' or r['payload']['scenario']['mission'] == mission)
            and (seed == 'Todas' or r['payload']['seed'] == seed)
            and (status == 'Todas' or (status == 'Provisório' and r['score']['pending']) or STATUS[r['status']] == status)
            and (len(period) != 2 or period[0] <= datetime.fromisoformat(r['payload']['tested_at']).date() <= period[1])]
    if not rows:
        st.info('Nenhum teste nesse filtro.')
        return
    st.dataframe([{'Prova': r['payload']['scenario']['mission'], 'Seed': r['payload']['seed'],
                   'Data': datetime.fromisoformat(r['payload']['tested_at']).strftime('%d/%m/%Y %H:%M'),
                   'Situação': STATUS[r['status']], 'Pontos': r['score']['total']} for r in rows],
                 hide_index=True, width='stretch')
    selected = st.selectbox('Escolha um teste', [r['record_id'] for r in rows], format_func=lambda x: label(next(r for r in rows if r['record_id'] == x)))
    latest = store.latest(selected)
    if latest['status'] == 'draft' and st.button('Continuar teste', type='primary'):
        activate(latest)
        st.rerun()
    revisions = store.history(selected)
    rev = st.selectbox('Revisão para consultar', [r['revision'] for r in revisions],
                       format_func=lambda x: f"Revisão {x} · {STATUS[next(r for r in revisions if r['revision'] == x)['status']]}")
    row = next(r for r in revisions if r['revision'] == rev)
    st.caption(f"Salvo em {row['saved_at']} | {row['reason'] or 'Sem justificativa adicional'}")
    score_view(row['score'])
    with st.expander('Ficha completa e regras preservadas'):
        st.json(row['payload'])
    for key, title in [('scenario', 'Cenário original'), ('plan', 'Plano original')]:
        attachment = row['payload'][key]
        if key == 'scenario':
            attachment = attachment['file']
        if attachment:
            st.download_button(title, attachment['text'], attachment['name'], 'text/yaml', key=f"file:{selected}:{rev}:{key}")
    if latest['status'] != 'draft':
        reason = st.text_input('Justificativa para corrigir ou anular o registro', key='revision_reason:' + selected)
        a, b = st.columns(2)
        if a.button('Criar revisão para correção', disabled=not reason.strip()):
            try:
                activate(store.save(latest['payload'], expected_revision=latest['revision'], reason=reason))
                st.rerun()
            except ValueError as exc:
                st.error(str(exc))
        confirm_void = st.checkbox('Confirmo a anulação deste registro', key='void:' + selected)
        if b.button('Anular registro', disabled=not reason.strip() or not confirm_void or latest['status'] == 'void'):
            try:
                store.save(latest['payload'], status='void', expected_revision=latest['revision'], reason=reason)
                if st.session_state.get('work', {}).get('id') == selected:
                    st.session_state.pop('work', None)
                st.rerun()
            except ValueError as exc:
                st.error(str(exc))


def statistics_page(store):
    st.title('Estatísticas')
    rows = eligible_rows(store.list_latest())
    if not rows:
        st.info('Finalize um teste revisado e resolva as pendências para começar a comparar os resultados.')
        return
    results_tab, errors_tab = st.tabs(['Resultados por missão', 'Erros acumulados · todas as missões'])
    with results_tab:
        mission_statistics(rows)
    with errors_tab:
        global_errors_view(rows)


def mission_statistics(rows):
    missions = sorted({row['payload']['scenario']['mission'] for row in rows})
    mission = st.selectbox('Missão', missions, key='statistics:mission')
    mission_rows = [row for row in rows if row['payload']['scenario']['mission'] == mission]
    sets = groups(mission_rows)
    keys = list(sets)
    index = st.selectbox('Cenário comparável', [None, *range(len(keys))], format_func=lambda i: (
        'Todos os cenários desta missão' if i is None else
        f'seed {keys[i][1]} · cenário {keys[i][2][:10]} · {keys[i][3]/60:g} min · regras {sets[keys[i]][0]["payload"]["rules"]["version"]} · grupo {i+1}'),
        key='statistics:scenario:' + mission)
    selected = mission_rows if index is None else sets[keys[index]]
    data = summarize_mission(selected) if index is None else summarize(selected)
    st.subheader('Resultados · ' + mission)
    st.caption(f"{data['count']} testes finalizados, sem pendências, somente da missão {mission}.")
    if index is None:
        st.caption('Resumo das seeds e cenários desta missão. Pontuações em valores absolutos; cenários, limites e regras podem variar. Selecione um cenário comparável para acompanhar condições iguais.')
    else:
        st.caption('Cenário, seed, limite e regras iguais.')
    a, b, c, d = st.columns(4)
    for col, title, value in [(a, 'Média', data['mean']), (b, 'Mediana', data['median']),
                               (c, 'Melhor resultado', data['best']), (d, 'Desvio padrão', data['stddev'])]:
        col.metric(title, f'{value:.1f}')
    a, b, c, d = st.columns(4)
    c.metric('Testes finalizados', data['count'])
    d.metric('Missões concluídas', f"{data['completion_rate']:.0%}")
    a.metric('Testes com Perfect Run', f"{data['perfect_rate']:.0%}")
    b.metric('Tempo médio com todas as tarefas realizadas', '—' if data['mean_completed_s'] is None else f"{data['mean_completed_s']/60:.2f} min")
    st.subheader('Evolução da pontuação')
    st.caption('Testes em ordem de realização, com espaçamento igual. Passe o mouse para ver data e seed; clique em um ponto para abrir os detalhes. Duplo clique limpa a seleção.')
    chart_state = st.altair_chart(score_history_chart(data['timeline']), width='stretch',
        key=f'statistics_timeline_{mission}_{index}', on_select='rerun',
        selection_mode='teste_selecionado',
        alt='Evolução da pontuação por número do teste. Passe o mouse ou selecione um ponto para consultar o teste.')
    picked = chart_state.get('selection', {}).get('teste_selecionado', [])
    if picked:
        picked_id = picked[0].get('teste')
        selected_row = next((row for row in selected if row['record_id'] == picked_id), None)
        if selected_row is not None:
            number = next(i for i, item in enumerate(data['timeline'], 1) if item['teste'] == picked_id)
            statistics_test_details(selected_row, number)
    st.subheader('Tempos das missões concluídas')
    completed = [r for r in selected if r['score']['completed']]
    if completed:
        st.dataframe(pd.DataFrame([{'Data': datetime.fromisoformat(r['payload']['tested_at']).astimezone(TZ).strftime('%d/%m/%Y %H:%M'), 'Seed': r['payload']['seed'], 'Tempo (s)': r['score']['elapsed_s']} for r in completed]), hide_index=True)
    else:
        st.caption('Nenhuma missão concluída neste grupo.')
    st.subheader('Perdas acumuladas · ' + mission)
    if data['losses']:
        frame = pd.DataFrame(data['losses']).rename(columns={'area': 'Área', 'object': 'Objeto', 'cause': 'Causa', 'points': 'Pontos perdidos'})
        st.dataframe(frame, hide_index=True)
        st.bar_chart(frame.groupby('Causa', as_index=False)['Pontos perdidos'].sum(), x='Causa', y='Pontos perdidos')
    else:
        st.success('Nenhuma perda registrada nesses testes.')


def statistics_test_details(row, number):
    payload = row['payload']
    tested = datetime.fromisoformat(payload['tested_at']).astimezone(TZ)
    with st.container(border=True):
        st.subheader(f"Teste {number} · {payload['scenario']['mission']} / seed {payload['seed']}")
        st.caption(f"{tested.strftime('%d/%m/%Y %H:%M:%S')} (São Paulo) · "
                   f"{len(payload['attempts'])} tentativa(s) · limite de {payload['limit_s']/60:g} min")
        score_view(row['score'])
        st.markdown('**Resultado por objeto**')
        st.dataframe([{'Objeto': obj['id'], 'Origem': obj['source'], 'Destino': obj['destination'],
                       'Identificado': obj['identified'], 'Capturado': obj['captured'],
                       'Entrega correta': obj['delivered']}
                      for obj in payload['attempts'][-1]['objects']], hide_index=True, width='stretch')
        with st.expander('Incidentes e observações'):
            incidents = [{'Tentativa': i, 'Incidente': INCIDENTS[item['type']],
                          'Área': item['area'] or '—', 'Objeto': item['object'],
                          'Observação': item['cause']}
                         for i, attempt in enumerate(payload['attempts'], 1) for item in attempt['incidents']]
            if incidents:
                st.dataframe(incidents, hide_index=True, width='stretch')
            else:
                st.caption('Nenhum incidente registrado.')
            st.write(payload['notes'] or 'Sem observações.')
        with st.expander('Arquivos deste teste'):
            files = [('scenario', payload['scenario']['file']), ('plan', payload.get('plan'))]
            for kind, attachment in files:
                if attachment:
                    st.download_button('Baixar cenário' if kind == 'scenario' else 'Baixar plano',
                        attachment['text'], file_name=attachment['name'], mime='application/x-yaml',
                        key=f"statistics_file_{row['record_id']}_{kind}")


def global_errors_view(rows):
    data = accumulated_errors(rows)
    st.subheader('Erros acumulados · todas as missões')
    st.caption(f"{data['count']} testes finalizados e sem pendências. Esta visão reúne todas as missões e seeds, independentemente da seleção na outra aba.")
    st.subheader('Incidentes registrados')
    st.caption('Contagem por tipo, incluindo incidentes das tentativas anteriores a um reinício.')
    if data['incidents']:
        frame = pd.DataFrame(data['incidents'])
        st.dataframe(frame, hide_index=True)
        st.bar_chart(frame, x='Tipo', y='Ocorrências')
    else:
        st.success('Nenhum incidente registrado.')
    st.subheader('Tarefas não realizadas e deduções')
    st.caption('Pontos perdidos nas tentativas que compõem a pontuação. Cada registro representa uma perda calculada; o total pode incluir tarefas, penalidades e ajustes.')
    if data['losses']:
        frame = pd.DataFrame(data['losses'])
        st.dataframe(frame, hide_index=True)
        st.bar_chart(frame.groupby('Causa', as_index=False)['Pontos perdidos'].sum(), x='Causa', y='Pontos perdidos')
    else:
        st.success('Nenhuma perda registrada.')


store = Store()
try:
    backup_path = store.backup()
except OSError as exc:
    st.error(f'Não foi possível criar o backup diário: {exc}')
    st.stop()
pages = ['Preparar missão', 'Registrar resultado', 'Histórico', 'Estatísticas', 'Configurações']
page_slugs = dict(zip(pages, ['preparar', 'resultado', 'historico', 'estatisticas', 'configuracoes']))
requested_page = next((p for p in pages if page_slugs[p] == st.query_params.get('tela')), None)
if (requested_page == 'Registrar resultado' and 'work' not in st.session_state
        and 'navigation_next' not in st.session_state):
    row = store.latest(st.query_params.get('teste', ''))
    if row:
        activate(row)
if 'navigation_next' in st.session_state:
    st.session_state['navigation'] = st.session_state.pop('navigation_next')
if 'navigation' not in st.session_state:
    st.session_state['navigation'] = requested_page or ('Registrar resultado' if 'work' in st.session_state else 'Preparar missão')
with st.sidebar:
    st.title('Bancada CBR')
    st.caption('Preparar, testar e comparar')
    def navigation_changed():
        st.query_params['tela'] = page_slugs[st.session_state['navigation']]
    page = st.radio('Navegação', pages, key='navigation', on_change=navigation_changed)
    st.query_params['tela'] = page_slugs[page]
    if 'work' in st.session_state:
        payload = st.session_state['work']
        st.divider()
        st.markdown(f"**{payload['scenario']['mission']} / seed {payload['seed']}**")
        st.caption(STATUS[st.session_state['work_status']])
        if page != 'Registrar resultado' and st.button('Continuar teste aberto'):
            go_to('Registrar resultado')
        if st.button('Fechar ficha salva', type='tertiary'):
            st.session_state.pop('work', None)
            go_to('Preparar missão')
    with st.expander('Armazenamento local'):
        st.caption('Backup diário: ' + backup_path.name)
        st.caption('O painel não envia comandos ao robô.')
try:
    if page == 'Preparar missão':
        import_form(store)
    elif page == 'Registrar resultado':
        render_editor(store)
    elif page == 'Histórico':
        history_page(store)
    elif page == 'Estatísticas':
        statistics_page(store)
    else:
        settings_form(store)
        st.divider()
        st.subheader('Dados e backups')
        archive_controls(store)
except (OSError, ValueError) as exc:
    st.error(str(exc))
