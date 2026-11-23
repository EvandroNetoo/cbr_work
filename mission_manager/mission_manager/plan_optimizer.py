"""Commander import and exact route search, independent of ROS.

Search includes manipulation states: a cargo slot cannot substitute for a free
gripper, and a carried gripper object must be delivered at the next work visit.
Only navigation length is optimized; perception and lateral motions are unknown.
"""
from __future__ import annotations

from dataclasses import dataclass
import heapq
import itertools
import math
import time
from typing import Callable

from .commander_task import parse_commander
from .errors import ConfigurationError
from .models import Arena


@dataclass(frozen=True)
class Transport:
    tag: int
    source: str
    destination: str
    action: str
    container_color: str | None = None
    reference_tag_id: int | None = None
    support_tag_id: int | None = None

    def delivery(self):
        task = {'action': self.action, 'tag_ids': [self.tag]}
        for key in ('container_color', 'reference_tag_id', 'support_tag_id'):
            value = getattr(self, key)
            if value is not None:
                task[key] = value
        return task


@dataclass(frozen=True)
class Mission:
    transports: tuple[Transport, ...]
    organization: tuple[str, dict[int, int | None]] | None = None
    single_visit_destinations: tuple[str, ...] = ()
    organization_start: dict[int, int | None] | None = None
    active_areas: tuple[str, ...] = ()

    @property
    def targets(self):
        if self.organization:
            return (self.organization[0],)
        return tuple(sorted(set(self.active_areas) | {t.source for t in self.transports} |
                            {t.destination for t in self.transports}))


def import_commander(raw, arena: Arena) -> Mission:
    """Use explicit team positions and references; colors need no runtime guess."""
    task = parse_commander(raw, arena)
    if raw['task_id'] == 'AMT':
        area = raw['active_service_areas'][0]
        return Mission((), (area, dict(raw['finish_state'][area]['slots'])),
                       organization_start=raw['start_state'][area]['slots'])

    # Stack membership matters, but the requested layer order does not. Cubes
    # already in the destination pile stay there, regardless of list order.
    moving = {tag for tag, source in task.start.items()
              if source != task.finish[tag] and not (
                  source.kind == task.finish[tag].kind == 'stack'
                  and source.area == task.finish[tag].area)}
    transports = []
    for tag in sorted(moving):
        source, destination = task.start[tag], task.finish[tag]
        if source.kind == 'container':
            raise ConfigurationError(f'Tag {tag}: coleta dentro de container não é suportada pelo executor.')
        if source.kind == 'shelf' and source.reference != 'BOTTOM':
            raise ConfigurationError(f'Tag {tag}: coleta em SH exige nível BOTTOM.')
        if source.kind == 'slot':
            raise ConfigurationError('Reorganização de slots PP exige uma missão AMT exclusiva.')
        if source.kind == 'stack' and any(
                p.kind == 'stack' and p.area == source.area and p.reference == tag
                for p in task.start.values()):
            raise ConfigurationError('Desmontagem de pilha inicial não é suportada pelo gerador.')
        parameters = {}
        if destination.kind == 'container':
            action = 'place_in_container'
            parameters['container_color'] = destination.reference.lower()
        elif destination.kind == 'slot':
            action = 'place_on_precision_table'
            parameters['reference_tag_id'] = destination.reference
        elif destination.kind == 'shelf':
            if destination.reference != 'TOP':
                raise ConfigurationError(f'Tag {tag}: entrega em SH exige nível TOP.')
            action = 'place_on_shelf'
        elif destination.kind == 'stack':
            action = 'stack'
            # All incoming cubes share one stack task. The executor updates its
            # support to the confirmed top after each placement, in any order.
            existing = raw['start_state'][destination.area]['stack']
            parameters['support_tag_id'] = next(
                (cube for cube in reversed(existing) if cube not in moving),
                raw['stacking_areas'][destination.area]['reference_tag'])
        else:
            action = 'place_on_table'
        transports.append(Transport(tag, source.area, destination.area, action, **parameters))
    return Mission(tuple(transports), single_visit_destinations=tuple(sorted({
        t.destination for t in transports if t.action == 'stack'})),
        active_areas=tuple(raw['active_service_areas']))


@dataclass(frozen=True)
class SearchState:
    location: str
    picked: int = 0
    delivered: int = 0
    gripper: int = -1
    normalized: int = 0
    visited: int = 0


@dataclass(frozen=True)
class OptimizationResult:
    document: dict
    distance_m: float
    expanded_states: int


def optimize(mission: Mission, distance: Callable[[str, str], float], *,
             plan_id: str, objective='visits_then_distance', cargo_capacity=2,
             time_limit=60.0, max_states=500000) -> OptimizationResult:
    """Dijkstra search; fail explicitly on limits, never label a heuristic optimal."""
    if objective not in {'visits', 'distance', 'visits_then_distance'}:
        raise ConfigurationError('Objetivo desconhecido.')
    if cargo_capacity < 1 or not math.isfinite(time_limit) or time_limit <= 0 or max_states < 1:
        raise ConfigurationError('Capacidade e limites devem ser positivos.')
    base = {'schema_version': 2, 'plan_id': plan_id, 'initial_location': 'start', 'finish': True}
    if mission.organization:
        target, final = mission.organization
        tasks = [{'final_state': final}]
        if mission.organization_start is not None:
            tasks.insert(0, {'start_state': mission.organization_start})
        base['visits'] = [{'target': target, 'tasks': tasks}]
        meters = distance('start', target) + distance(target, 'finish')
        if not math.isfinite(meters) or meters < 0:
            raise ConfigurationError('Rota AMT inacessível pelo Nav2.')
        return OptimizationResult(base, meters, 0)
    items = mission.transports
    count = len(items)
    all_done = (1 << count) - 1
    # Transport endpoints are necessarily visited while doing the work. Track
    # only the additional active areas to avoid redundant search dimensions.
    work_targets = {t.source for t in items} | {t.destination for t in items}
    visit_only = {target: 1 << i for i, target in enumerate(
        sorted(set(mission.active_areas) - work_targets))}
    all_visited = (1 << len(visit_only)) - 1
    by_tag = {t.tag: i for i, t in enumerate(items)}
    single_visit_masks = {
        target: sum(1 << i for i, item in enumerate(items) if item.destination == target)
        for target in mission.single_visit_destinations
    }
    distances = {}

    def length(a, b):
        if (a, b) not in distances:
            value = distance(a, b)
            if math.isnan(value) or value < 0:
                raise ConfigurationError(f'Distância inválida: {a} → {b}.')
            distances[a, b] = value
        return distances[a, b]

    def cost(visits, meters):
        return (meters, visits) if objective == 'distance' else (visits, meters)

    initial = SearchState('start')
    serial = itertools.count()
    pending = [(cost(0, 0.0), next(serial), initial)]
    best = {initial: cost(0, 0.0)}
    parents = {initial: (None, None)}
    deadline = time.monotonic() + time_limit
    expanded = 0
    terminal = None
    while pending:
        if time.monotonic() >= deadline or expanded >= max_states:
            raise ConfigurationError(
                f'Limite de otimização atingido ({expanded} estados). '
                'Aumente --time-limit/--max-states; nenhum plano parcial foi gravado.')
        current_cost, _, state = heapq.heappop(pending)
        if best[state] != current_cost:
            continue
        if state.location == 'finish':
            terminal = state
            break
        expanded += 1
        meters, visits = (current_cost if objective == 'distance' else current_cost[::-1])
        edges = []
        onboard = state.picked & ~state.delivered
        stored = onboard & ~(1 << state.gripper if state.gripper >= 0 else 0)
        if state.delivered == all_done and state.visited == all_visited:
            edges.append((SearchState('finish', state.picked, state.delivered, visited=state.visited),
                          ('finish', None), 0, length(state.location, 'finish')))
        elif state.gripper < 0:
            for i, item in enumerate(items):
                bit = 1 << i
                if item.source == state.location and not state.picked & bit:
                    edges.append((SearchState(state.location, state.picked | bit,
                                              state.delivered, i, state.normalized, state.visited),
                                  ('pick', i), 0, 0.0))
                if stored & bit:
                    normalized = state.normalized | (bit if item.action == 'place_on_precision_table' else 0)
                    edges.append((SearchState(state.location, state.picked,
                                              state.delivered, i, normalized, state.visited),
                                  ('retrieve', i), 0, 0.0))
        else:
            i = state.gripper
            bit = 1 << i
            item = items[i]
            if stored.bit_count() < cargo_capacity:
                edges.append((SearchState(state.location, state.picked, state.delivered,
                                          -1, state.normalized, state.visited), ('store', i), 0, 0.0))
            support = by_tag.get(item.support_tag_id)
            supported = support is None or state.delivered & (1 << support)
            if (item.destination == state.location and supported
                    and (item.action != 'place_on_precision_table' or state.normalized & bit)):
                edges.append((SearchState(state.location, state.picked, state.delivered | bit,
                                          -1, state.normalized & ~bit, state.visited), ('deliver', i), 0, 0.0))
        if state.delivered != all_done or state.visited != all_visited:
            targets = {target for target, bit in visit_only.items() if not state.visited & bit}
            for i, item in enumerate(items):
                bit = 1 << i
                if not state.picked & bit:
                    targets.add(item.source)
                elif not state.delivered & bit:
                    targets.add(item.destination)
            for target in sorted(targets - {state.location}):
                # Complete the entire pile before leaving the stacking workstation; never return to it.
                required = single_visit_masks.get(state.location, 0)
                if state.delivered & required != required:
                    continue
                required = single_visit_masks.get(target, 0)
                if required and state.delivered & required == required:
                    continue
                if (state.gripper >= 0 and items[state.gripper].destination != target
                        and target not in visit_only):
                    continue
                edges.append((SearchState(target, state.picked, state.delivered,
                                          state.gripper, state.normalized,
                                          state.visited | visit_only.get(target, 0)),
                              ('navigate', target), 1, length(state.location, target)))
        for child, operation, add_visits, add_meters in edges:
            if not math.isfinite(add_meters):
                continue
            candidate = cost(visits + add_visits, meters + add_meters)
            if child not in best or candidate < best[child]:
                best[child] = candidate
                parents[child] = (state, operation)
                heapq.heappush(pending, (candidate, next(serial), child))
    if terminal is None:
        constraint = ' O empilhamento exige uma única viagem à workstation de empilhamento.' if single_visit_masks else ''
        raise ConfigurationError(
            'Nenhuma rota viável para a missão e as distâncias disponíveis.' + constraint)
    operations = []
    cursor = terminal
    while parents[cursor][0] is not None:
        cursor, operation = parents[cursor]
        operations.append(operation)
    visits_out = []
    for action, value in reversed(operations):
        if action == 'navigate':
            visits_out.append({'target': value})
        elif action in {'pick', 'deliver'}:
            item = items[value]
            tasks = visits_out[-1].setdefault('tasks', [])
            task = {'action': 'pick', 'tag_ids': [item.tag]} if action == 'pick' else item.delivery()
            group = {k: v for k, v in task.items() if k != 'tag_ids'}
            previous = next((t for t in tasks if {k: v for k, v in t.items()
                                                  if k != 'tag_ids'} == group), None)
            if previous is None:
                tasks.append(task)
            else:
                previous['tag_ids'].extend(task['tag_ids'])
    base['visits'] = visits_out
    total = best[terminal][0 if objective == 'distance' else 1]
    return OptimizationResult(base, total, expanded)
