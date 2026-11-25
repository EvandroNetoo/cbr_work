"""Mission preparation with one primary handoff to the result editor."""
import json
from datetime import datetime
from pathlib import Path

import streamlit as st
import yaml

from planner_service import ensure_service, service_status
from domain import MISSIONS, import_scenario, new_record
from generation import (DEFAULTS, INSTALLED_PLANS_DIRECTORY, MISSION_PLAN_IDS, PLANS_DIRECTORY,
                        read_status, save_plan, start_generation)
from ui import workflow_step


MISSION_NAMES = {
    'BMT': 'BMT — Manipulação básica', 'BTT1': 'BTT1 — Transporte básico I',
    'BTT2': 'BTT2 — Transporte básico II', 'AMT': 'AMT — Organização da PP',
    'ATT1': 'ATT1 — Transporte avançado I', 'ATT2': 'ATT2 — Transporte avançado II',
    'FINAL': 'FINAL — Missão completa',
}


def preference_text(store, name, label, help=None):
    saved = {**DEFAULTS, **store.generation_settings()}
    def changed():
        store.save_generation_setting(name, st.session_state['generation:' + name])
    return st.text_input(label, value=saved[name], key='generation:' + name,
                         help=help, on_change=changed)


def settings_form(store):
    st.title('Configurações')
    st.caption('Configure uma vez. As alterações são salvas automaticamente neste computador.')
    paths, search = st.tabs(['Arquivos e workspace', 'Planejamento'])
    with paths:
        st.info('Use ~/ros2_ws nos caminhos para compartilhar a configuração entre PCs.')
        left, right = st.columns(2)
        with left:
            st.subheader('Gerador de missões')
            preference_text(store, 'commander', 'Pasta do Commander')
            preference_text(store, 'python', 'Python do Commander')
            preference_text(store, 'metaarena', 'Metaarena JSON (opcional)',
                            'Vazio usa a configuração pessoal do Commander.')
        with right:
            st.subheader('Workspace do robô')
            preference_text(store, 'setup', 'Setup ROS do workspace')
            preference_text(store, 'arena', 'Arena YAML')
            preference_text(store, 'map', 'Mapa YAML',
                            'A máscara <nome_do_mapa>_keepout.yaml deve estar na mesma pasta.')
        preference_text(store, 'plans_directory', 'Pasta para salvar os planos',
                        'Na pasta padrão, também atualiza os planos instalados do mission_manager.')
    with search:
        saved = {**DEFAULTS, **store.generation_settings()}
        options = ['visits_then_distance', 'distance', 'visits']
        titles = {'visits_then_distance': 'Menos visitas, depois menor distância',
                  'distance': 'Menor distância, depois menos visitas', 'visits': 'Menos visitas'}
        def changed():
            store.save_generation_setting('objective', st.session_state['generation:objective'])
        st.selectbox('Objetivo da otimização', options, format_func=titles.get,
                     index=options.index(saved['objective']) if saved['objective'] in options else 0,
                     key='generation:objective', on_change=changed)
        preference_text(store, 'cargo_slots', 'Compartimentos de carga', 'Exemplo: left right.')
        preference_text(store, 'time_limit', 'Limite da busca (segundos)',
                        'Contado após calcular as distâncias.')
        preference_text(store, 'max_states', 'Máximo de estados da busca',
                        'Aumente apenas quando o otimizador informar que atingiu o limite.')
        with st.expander('Parâmetros do servidor'):
            preference_text(store, 'planner_params', 'Parâmetros do planner YAML')


def generation_label(path):
    directory = Path(path)
    try:
        request = json.loads((directory / 'request.json').read_text())
        date = datetime.strptime(directory.name[:15], '%Y%m%d-%H%M%S').strftime('%d/%m %H:%M:%S')
        # Widget labels must stay stable while the background worker progresses.
        return f"{request['mission']} / seed {request['seed']} · {date}"
    except (OSError, ValueError, KeyError):
        return directory.name


def generation_form(store, activate):
    workflow_step(1)
    st.subheader('Gerar cenário e plano')
    st.caption('Escolha a prova e a seed. O cenário e a rota são gerados juntos.')
    saved = {**DEFAULTS, **store.generation_settings()}
    a, b = st.columns([2, 1])
    def mission_changed():
        store.save_generation_setting('mission', st.session_state['generation:mission'])
    with a:
        mission = st.selectbox('Prova', list(MISSION_NAMES), format_func=MISSION_NAMES.get,
                               index=list(MISSION_NAMES).index(saved['mission'])
                               if saved['mission'] in MISSIONS else 0,
                               key='generation:mission', on_change=mission_changed)
    with b:
        seed = preference_text(store, 'seed', 'Seed desejada')
    with st.expander('Opções desta geração'):
        decoys = preference_text(store, 'decoys', 'Quantidade de decoys (opcional)',
                                 'Vazio usa o padrão do Commander.')
        st.caption('Workspace, caminhos e limites ficam na tela Configurações.')
    settings = {**DEFAULTS, **store.generation_settings(), 'mission': mission, 'seed': seed, 'decoys': decoys}
    generation_jobs(store, activate, settings)


def imported_generation_form(store, activate, scenario, seed):
    st.subheader('Gerar plano do cenário importado')
    st.caption('O planejamento usa os objetos e destinos do YAML enviado.')
    settings = {**DEFAULTS, **store.generation_settings(),
                'mission': scenario['mission'], 'seed': seed, 'decoys': ''}
    generation_jobs(store, activate, settings, scenario=scenario)


def generation_jobs(store, activate, settings, *, scenario=None):
    root = store.path.resolve().parent / 'generations'
    jobs = sorted((p.parent for p in root.glob('*/status.json') if p.parent.name != 'planner'), reverse=True)
    running = any(read_status(path)['state'] == 'running' for path in jobs)
    st.session_state['generation:busy'] = running
    options = [str(path) for path in jobs]
    labels = {path: generation_label(path) for path in options}
    # Distinguish runs created within the same second without changing labels
    # when another run appears. The directory suffix is the unique run ID.
    labels = {path: f'{title} · {Path(path).name.rsplit("_", 1)[-1]}' for path, title in labels.items()}
    selected = st.session_state.get('generation:selected')
    if selected is not None and selected not in options:
        # Recover a selection from the earlier UI without treating its title
        # as a filesystem path. Only accept an unambiguous existing run.
        matches = []
        for path in options:
            title = generation_label(path)
            old_title = title.rsplit(':', 1)[0]
            if isinstance(selected, str) and selected.startswith(old_title + ' · '):
                matches.append(path)
        selected = matches[0] if len(matches) == 1 else None
        st.session_state['generation:selected'] = selected
    has_result = bool(selected and read_status(selected)['state'] == 'done')
    planner_controls(root, settings, has_result=has_result, scenario=scenario)
    if jobs:
        st.divider()
        # This key belongs exclusively to the selectbox. Starting a generation
        # updates only generation:selected, even from a fragment rerun where
        # the selectbox still has the previous run's options.
        st.session_state['generation:history'] = selected
        def select_history():
            value = st.session_state['generation:history']
            st.session_state['generation:selected'] = value if value in options else None
        with st.expander('Gerações anteriores'):
            st.selectbox('Geração', options, index=None, placeholder='Escolha uma geração para conferir…',
                         format_func=labels.__getitem__, key='generation:history', on_change=select_history)
        selected = st.session_state.get('generation:selected')
        if selected in options:
            st.subheader('Conferir missão')
            generation_result(store, activate, selected)


def publish_plan(store, directory):
    destination = store.generation_settings().get('plans_directory', DEFAULTS['plans_directory'])
    if not destination.strip():
        raise ValueError('Informe a pasta para salvar os planos em Configurações.')
    installed = (INSTALLED_PLANS_DIRECTORY
                 if Path(destination).expanduser().resolve() == PLANS_DIRECTORY.resolve()
                 and INSTALLED_PLANS_DIRECTORY.parent.is_dir() else None)
    plan_id, paths = save_plan(directory, destination, installed_directory=installed)
    st.session_state['generation:saved_plan:' + directory.name] = (plan_id, [str(p) for p in paths])
    return plan_id, paths


def scenario_rows(scenario):
    rows = []
    for obj in scenario['objects']:
        area = obj['destination']
        entry = scenario['raw']['finish_state'][area]
        detail = 'Mesa'
        for color, ids in entry.get('containers', {}).items():
            if obj['id'] in ids:
                detail = 'Contêiner ' + {'RED': 'vermelho', 'BLUE': 'azul'}[color]
        for slot, cube in (entry.get('slots') or {}).items():
            if cube == obj['id']:
                detail = f'Slot {slot}'
        for level, ids in entry.get('levels', {}).items():
            if obj['id'] in ids:
                detail = 'Prateleira superior' if level == 'TOP' else 'Prateleira inferior'
        if obj['id'] in entry.get('stack', []):
            ref = scenario['raw'].get('stacking_areas', {}).get(area, {}).get('reference_tag')
            detail = f'Pilha sobre a tag {ref}'
        rows.append({'Objeto': obj['id'], 'Origem': obj['source'], 'Destino': area, 'Depósito': detail})
    return rows


def generation_diagnostics(directory):
    with st.expander('Arquivos e diagnósticos'):
        st.caption('Arquivos desta geração: ' + str(directory))
        for path in sorted(directory.glob('*.yaml')):
            st.download_button('Baixar ' + path.name, path.read_bytes(), file_name=path.name,
                               mime='application/x-yaml', key='generation:download:' + directory.name + path.name)
        for path in sorted(directory.glob('*.log')):
            st.caption(path.name)
            st.code(path.read_text(encoding='utf-8', errors='replace')[-20000:] or 'Aguardando saída…', language='text')


@st.fragment(run_every=2)
def generation_result(store, activate, directory):
    directory = Path(directory)
    try:
        status = read_status(directory)
        running = any(read_status(path.parent)['state'] == 'running'
                      for path in directory.parent.glob('*/status.json') if path.parent.name != 'planner')
        if running != st.session_state.get('generation:busy', False):
            st.rerun()
        if status['state'] == 'running':
            st.info(status['message'] + ' Você pode sair desta tela; a geração continua.')
        elif status['state'] == 'error':
            st.error(status['message'] + ' Confira os diagnósticos abaixo e tente gerar novamente.')
        else:
            team = directory / status['team']
            scenario = import_scenario(team.read_text(encoding='utf-8'), team.name)
            st.markdown(f"**{scenario['mission']} / seed {status['seed']}** — cenário e plano prontos")
            st.caption(f"{len(scenario['objects'])} objetos · {len(scenario['areas'])} áreas · {scenario['duration_s']/60:g} min")
            plan = directory / status['plan']
            document = yaml.safe_load(plan.read_text())
            visits = document.get('visits', []) if isinstance(document, dict) else []
            if visits:
                st.write('Rota: ' + ' → '.join(['start', *[v['target'] for v in visits], 'finish']))
            destination = store.generation_settings().get('plans_directory', DEFAULTS['plans_directory'])
            filename = MISSION_PLAN_IDS[scenario['mission']] + '.yaml'
            st.caption(f'O próximo passo salva {filename} em {destination} e abre o registro do teste. O plano anterior dessa prova será substituído.')
            if st.button('Salvar plano e registrar teste', type='primary', key='generation:create:' + directory.name):
                _plan_id, paths = publish_plan(store, directory)
                payload = new_record(scenario, status['seed'], {'name': paths[0].name,
                                     'text': paths[0].read_text(encoding='utf-8')})
                activate(store.save(payload))
                st.rerun()
            with st.expander('Conferir objetos e destinos'):
                st.dataframe(scenario_rows(scenario), hide_index=True, width='stretch')
            with st.expander('Usar somente o plano, sem registrar teste'):
                st.caption('Salva o plano para execução sem criar uma ficha de pontuação.')
                if st.button('Salvar apenas o plano', key='generation:save_plan:' + directory.name):
                    publish_plan(store, directory)
                saved_key = 'generation:saved_plan:' + directory.name
                if saved_key in st.session_state:
                    plan_id, paths = st.session_state[saved_key]
                    st.success('Plano salvo. ID para execução: ' + plan_id)
                    for path in paths:
                        st.code(path, language='text')
        generation_diagnostics(directory)
    except (OSError, ValueError, KeyError, yaml.YAMLError) as exc:
        st.error(str(exc))


@st.fragment(run_every=2)
def planner_controls(root, settings, *, has_result=False, scenario=None):
    running = any(read_status(path.parent)['state'] == 'running'
                  for path in root.glob('*/status.json') if path.parent.name != 'planner')
    try:
        planner = ensure_service(root, settings, busy=running)
        error = planner['state'] == 'error'
        if running:
            st.info('Geração em andamento. O resultado aparece abaixo automaticamente.')
        elif planner['state'] == 'ready':
            st.caption('Planejamento pronto para gerar. Nenhum comando será enviado ao robô.')
        elif error:
            st.error(planner['message'] + ' Confira Configurações ou tente novamente.')
        else:
            st.caption('Preparando o planejamento… A geração será liberada quando estiver pronto.')
        action = ('Tentar gerar novamente' if error else
                  'Gerar plano do cenário importado' if scenario is not None else 'Gerar cenário e plano')
        if st.button(action, type='secondary' if has_result else 'primary',
                     disabled=running or planner['state'] not in {'ready', 'error'}):
            if error:
                ensure_service(root, settings, busy=False, retry=True)
            else:
                directory = start_generation(root, settings, planner=planner, scenario=scenario)
                st.session_state['generation:selected'] = str(directory)
            st.rerun()
        if error:
            with st.expander('Diagnóstico do planejamento'):
                directory = root / 'planner'
                status = service_status(directory)
                paths = [directory / 'worker.log']
                if status.get('log'):
                    paths.append(Path(status['log']))
                for path in paths:
                    if path.is_file():
                        st.caption(path.name)
                        st.code(path.read_text(errors='replace')[-20000:] or 'Aguardando saída…', language='text')
    except (OSError, ValueError, KeyError) as exc:
        st.error('Não foi possível preparar o planejamento. Confira os caminhos em Configurações. ' + str(exc))
