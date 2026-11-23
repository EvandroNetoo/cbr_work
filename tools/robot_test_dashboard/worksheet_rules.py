"""Objetivos e arredondamento usados pela planilha do Commander.

Compara a posição completa (mesa, container, nível, slot ou altura na pilha).
Não exige instalar/importar o Commander para consultar fichas e backups.
"""
from decimal import Decimal, ROUND_HALF_UP


SCORING_POLICY = 'commander_worksheet_v1'


def objective_ids(raw):
    # Pre-v3 files record only area membership. Keep their original objectives:
    # a shelf level/precision slot change cannot be inferred from that schema.
    detailed = any(any(key in block for key in ('table', 'containers', 'levels', 'slots', 'stack'))
                   for state in ('start_state', 'finish_state') for block in raw[state].values())
    if not detailed:
        if raw['task_id'] != 'BMT':
            return {obj['id'] for obj in raw['objects']}
        start = {obj: area for area, block in raw['start_state'].items() for obj in block['obj_ids']}
        finish = {obj: area for area, block in raw['finish_state'].items() for obj in block['obj_ids']}
        return {obj for obj in start if start[obj] != finish[obj]}

    def locations(state):
        result = {}
        for area, block in raw[state].items():
            if 'slots' in block and block['slots'] is None:
                result.update({obj: (area, 'oculto') for obj in block.get('obj_ids', [])})
                continue
            for obj in block.get('table') or []:
                result[obj] = (area, 'mesa')
            for key, kind in [('containers', 'container'), ('levels', 'nivel')]:
                for detail, objects in (block.get(key) or {}).items():
                    for obj in objects:
                        result[obj] = (area, kind, detail)
            for tag, obj in (block.get('slots') or {}).items():
                if obj is not None:
                    result[obj] = (area, 'slot', str(tag))
            for height, obj in enumerate(block.get('stack') or []):
                result[obj] = (area, 'pilha', height)
        return result

    start, finish = locations('start_state'), locations('finish_state')
    return {obj['id'] for obj in raw['objects']
            if obj['id'] in start and obj['id'] in finish and start[obj['id']] != finish[obj['id']]}


def excel_round(value):
    return int(Decimal(str(value)).quantize(Decimal('1'), rounding=ROUND_HALF_UP))
