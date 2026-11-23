"""Recalcula fichas em novas revisões; simula por padrão, grava com --apply."""
from __future__ import annotations

import argparse
from contextlib import closing
from copy import deepcopy
import csv
import json
from pathlib import Path

from domain import canonical, now, score, upgrade_rules
from storage import Store
from worksheet_rules import SCORING_POLICY


def migrate(store, *, apply=False):
    proposed, changes = [], []
    for row in sorted(store.list_latest(), key=lambda r: r['payload']['tested_at']):
        before = row['payload']
        if before['rules'].get('scoring_policy') == SCORING_POLICY:
            continue
        if canonical(score(before)) != canonical(row['score']):
            raise ValueError(f"Pontuação anterior inconsistente: {row['record_id']}")
        payload = deepcopy(before)
        upgrade_rules(payload)
        calculated = score(payload)
        proposed.append((row, payload, calculated))
        changes.append({
            'id': row['record_id'], 'data': before['tested_at'],
            'task': before['scenario']['mission'], 'seed': before['seed'],
            'status': row['status'], 'revisao_anterior': row['revision'],
            'revisao_nova': row['revision'] + 1,
            'pontos_antes': row['score']['total'], 'pontos_depois': calculated['total'],
            'diferenca': round(calculated['total'] - row['score']['total'], 8),
            'objetivos_antes': len(before['attempts'][-1]['objects']),
            'objetivos_depois': len(payload['attempts'][-1]['objects']),
        })
    backup = None
    if apply and proposed:
        backup = str(store.backup(force=True))
        with closing(store.connect()) as db, db:
            db.execute('BEGIN IMMEDIATE')
            for row, payload, calculated in proposed:
                current = db.execute('SELECT * FROM revisions WHERE record_id=? ORDER BY revision DESC LIMIT 1',
                                     (row['record_id'],)).fetchone()
                if store.decode(current) != row:
                    raise ValueError('Uma ficha mudou durante a migração. Nada foi atualizado; execute novamente.')
                reason = 'Recalcular conforme planilha do Commander (v5); resultados e decisão de Perfect Run preservados.'
                if row['status'] == 'void':
                    reason += ' Anulação original: ' + row['reason']
                db.execute('INSERT INTO revisions VALUES (?,?,?,?,?,?,?)',
                           (row['record_id'], row['revision'] + 1, now(), row['status'], reason,
                            canonical(payload), canonical(calculated)))
    return {'aplicado': apply, 'backup': backup, 'fichas': len(changes),
            'notas_alteradas': sum(c['diferenca'] != 0 for c in changes), 'alteracoes': changes}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--db', type=Path, default=None)
    parser.add_argument('--apply', action='store_true')
    parser.add_argument('--report', type=Path, required=True, help='Relatório JSON; CSV salvo ao lado.')
    args = parser.parse_args()
    result = migrate(Store(args.db), apply=args.apply)
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
    with args.report.with_suffix('.csv').open('w', newline='', encoding='utf-8-sig') as output:
        if result['alteracoes']:
            writer = csv.DictWriter(output, fieldnames=list(result['alteracoes'][0]))
            writer.writeheader()
            writer.writerows(result['alteracoes'])
    print(json.dumps({key: value for key, value in result.items() if key != 'alteracoes'}, ensure_ascii=False))


if __name__ == '__main__':
    main()
