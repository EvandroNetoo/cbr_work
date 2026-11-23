"""Validate the explicit positions in the Commander 2026 team contract v3."""
from __future__ import annotations

from dataclasses import dataclass

from .errors import ConfigurationError
from .models import Arena


@dataclass(frozen=True)
class Position:
    area: str
    kind: str
    reference: str | int | None = None


@dataclass(frozen=True)
class CommanderTask:
    start: dict[int, Position]
    finish: dict[int, Position]


def _mapping(value, context):
    if not isinstance(value, dict):
        raise ConfigurationError(f'{context} deve ser um mapa.')
    return value


def _keys(value, required, optional, context):
    _mapping(value, context)
    if set(value) - required - optional or required - set(value):
        raise ConfigurationError(f'{context}: campos inválidos; obrigatórios: {sorted(required)}.')


def _ids(value, context):
    if (not isinstance(value, list)
            or any(type(tag) is not int or not 1 <= tag <= 30 for tag in value)
            or len(set(value)) != len(value)):
        raise ConfigurationError(f'{context} deve listar IDs únicos entre 1 e 30.')
    return value


def parse_commander(raw, arena: Arena) -> CommanderTask:
    """Reject ambiguous/old exports before starting any ROS planner process."""
    if not isinstance(raw, dict) or raw.get('task_id') not in {
            'BMT', 'BTT1', 'BTT2', 'AMT', 'ATT1', 'ATT2', 'FINAL'}:
        raise ConfigurationError('Informe um YAML de equipe do Commander (task_id válido).')
    _keys(raw, {'task_id', 'active_service_areas', 'objects', 'start_state', 'finish_state'},
          {'name', 'duration_min', 'containers', 'precision_tables', 'stacking_areas'}, 'task')
    active = raw['active_service_areas']
    if (not isinstance(active, list) or not active
            or any(not isinstance(a, str) or not a for a in active)
            or len(set(active)) != len(active)):
        raise ConfigurationError('active_service_areas inválidas.')
    if set(active) - arena.service_areas.keys():
        raise ConfigurationError(f'Áreas ausentes da arena: {sorted(set(active) - arena.service_areas.keys())}.')
    types = {a: arena.service_areas[a].area_type for a in active}
    objects = raw['objects']
    if not isinstance(objects, list) or not objects:
        raise ConfigurationError('objects deve ser uma lista não vazia.')
    for obj in objects:
        _keys(obj, {'id', 'color'}, set(), 'objects[]')
        if not isinstance(obj['color'], str) or obj['color'] not in {'BLUE', 'RED'}:
            raise ConfigurationError('objects[].color deve ser BLUE ou RED.')
    tags = set(_ids([obj['id'] for obj in objects], 'objects'))
    colors = {obj['id']: obj['color'] for obj in objects}
    if raw['task_id'] == 'AMT' and (len(active) != 1 or types[active[0]] != 'PP'):
        raise ConfigurationError('AMT exige uma única área PP.')

    containers = raw.get('containers', [])
    if not isinstance(containers, list):
        raise ConfigurationError('containers deve ser uma lista.')
    by_area = {area: set() for area in active}
    for container in containers:
        _keys(container, {'color', 'at'}, set(), 'containers[]')
        color, area = container['color'], container['at']
        if (not isinstance(color, str) or color not in {'RED', 'BLUE'}
                or not isinstance(area, str) or types.get(area) != 'WS'
                or color in by_area[area]):
            raise ConfigurationError('Container inválido ou cor duplicada na mesma workstation.')
        by_area[area].add(color)

    references = set()

    def reference(tag, context, seen):
        # The task supplies the IDs. Do not impose the generator's default IDs.
        if type(tag) is not int or tag < 0 or 1 <= tag <= 30 or tag in seen:
            raise ConfigurationError(f'{context}: referência inválida, repetida ou na faixa dos objetos.')
        seen.add(tag)
        references.add(tag)
        return tag

    precision = _mapping(raw.get('precision_tables', {}), 'precision_tables')
    stacking = _mapping(raw.get('stacking_areas', {}), 'stacking_areas')
    if set(precision) != {a for a in active if types[a] == 'PP'}:
        raise ConfigurationError('precision_tables deve declarar exatamente as áreas PP ativas.')
    expected_zones = 1 if raw['task_id'] in {'ATT1', 'FINAL'} else 0
    if len(stacking) != expected_zones or any(types.get(a) != 'WS' for a in stacking):
        raise ConfigurationError('stacking_areas deve indicar uma workstation ativa em ATT1 ou FINAL.')
    if any(by_area[a] for a in stacking):
        raise ConfigurationError('A workstation de empilhamento não pode hospedar containers.')
    for area, entry in precision.items():
        _keys(entry, {'slot_tags'}, set(), f'precision_tables.{area}')
        slots = entry['slot_tags']
        if not isinstance(slots, list) or not 1 <= len(slots) <= 7:
            raise ConfigurationError(f'precision_tables.{area}.slot_tags deve listar de 1 a 7 referências.')
        # Slots are addressed by (area, tag): different precision tables use
        # the same physical tag numbers, but each table must have unique slots.
        local_references = set()
        for tag in slots:
            reference(tag, f'precision_tables.{area}.slot_tags', local_references)
    for area, entry in stacking.items():
        _keys(entry, {'reference_tag'}, set(), f'stacking_areas.{area}')
        reference(entry['reference_tag'], f'stacking_areas.{area}.reference_tag', references)

    states = []
    for name in ('start_state', 'finish_state'):
        state = _mapping(raw[name], name)
        if set(state) != set(active):
            raise ConfigurationError(f'{name} deve declarar exatamente as áreas ativas.')
        positions = {}
        for area, entry in state.items():
            context = f'{name}.{area}'
            kind = types[area]
            required = {'WS': {'table'}, 'SH': {'levels'},
                        'PP': {'slots'}}[kind] | {'obj_ids'}
            if area in stacking:
                required.add('stack')
            if by_area[area]:
                required.add('containers')
            _keys(entry, required, set(), context)
            if area in stacking and (entry['table'] or (name == 'start_state' and entry['stack'])):
                raise ConfigurationError(f'{context}: a mesa de empilhamento começa vazia e só recebe a pilha.')
            expected = _ids(entry['obj_ids'], f'{context}.obj_ids')
            positioned = []

            def place(tag, position):
                if type(tag) is not int or tag not in tags or tag in positions:
                    raise ConfigurationError(f'{context}: objeto inválido ou duplicado: {tag}.')
                positioned.append(tag)
                positions[tag] = position

            if 'table' in entry:
                for tag in _ids(entry['table'], f'{context}.table'):
                    place(tag, Position(area, 'table'))
            if 'containers' in entry:
                content = _mapping(entry['containers'], f'{context}.containers')
                if set(content) != by_area[area]:
                    raise ConfigurationError(f'{context}: containers inconsistentes.')
                for color, values in content.items():
                    for tag in _ids(values, f'{context}.containers.{color}'):
                        if colors.get(tag) != color:
                            raise ConfigurationError(f'{context}: objeto {tag} deve ir ao container da própria cor.')
                        place(tag, Position(area, 'container', color))
            if kind == 'SH':
                levels = entry['levels']
                _keys(levels, {'BOTTOM', 'TOP'}, set(), f'{context}.levels')
                for level, values in levels.items():
                    for tag in _ids(values, f'{context}.levels.{level}'):
                        place(tag, Position(area, 'shelf', level))
            if kind == 'PP':
                slots = entry['slots']
                if slots is None:
                    if name != 'start_state' or raw['task_id'] != 'AMT':
                        raise ConfigurationError(f'{context}: slots null é permitido apenas no início do AMT.')
                    for tag in expected:
                        place(tag, Position(area, 'unknown_slot'))
                else:
                    _mapping(slots, f'{context}.slots')
                    if (any(type(tag) is not int for tag in slots)
                            or list(slots) != precision[area]['slot_tags']):
                        raise ConfigurationError(f'{context}.slots deve seguir as referências de slot_tags.')
                    for slot, tag in slots.items():
                        if tag is not None:
                            place(tag, Position(area, 'slot', slot))
            if area in stacking:
                support = stacking[area]['reference_tag']
                for tag in _ids(entry['stack'], f'{context}.stack'):
                    place(tag, Position(area, 'stack', support))
                    support = tag
            if sorted(positioned) != sorted(expected):
                raise ConfigurationError(f'{context}: posições diferentes de obj_ids.')
        if set(positions) != tags:
            raise ConfigurationError(f'{name}: conjunto de objetos diferente de objects.')
        states.append(positions)
    return CommanderTask(*states)
