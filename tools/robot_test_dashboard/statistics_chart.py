"""Score by test number, with local dates and a stable record selection."""
from datetime import datetime

import altair as alt
import pandas as pd

from domain import TZ


def score_history_chart(timeline):
    points = pd.DataFrame([
        {**item, 'ordem': number,
         'data_local': datetime.fromisoformat(item['data']).astimezone(TZ).strftime('%d/%m/%Y %H:%M:%S')}
        for number, item in enumerate(timeline, 1)
    ])
    pick = alt.selection_point(name='teste_selecionado', fields=['teste'], toggle=False,
                               clear='dblclick', empty=False)
    base = alt.Chart(points).encode(
        x=alt.X('ordem:Q', title='Teste', axis=alt.Axis(tickMinStep=1, format='d'),
                scale=alt.Scale(zero=False)),
        y=alt.Y('pontos:Q', title='Pontuação'),
        tooltip=[alt.Tooltip('ordem:Q', title='Teste', format='d'),
                 alt.Tooltip('data_local:N', title='Data (São Paulo)'),
                 alt.Tooltip('seed:N', title='Seed'),
                 alt.Tooltip('pontos:Q', title='Pontuação', format='.2f'),
                 alt.Tooltip('tempo_s:Q', title='Tempo (s)', format='.1f')])
    line = base.mark_line(color='#006b60')
    markers = base.mark_circle(cursor='pointer').encode(
        size=alt.condition(pick, alt.value(160), alt.value(90)),
        color=alt.condition(pick, alt.value('#ad5900'), alt.value('#006b60')),
    ).add_params(pick)
    return (line + markers).properties(height=320)
