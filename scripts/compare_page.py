"""The Compare page: recorded benchmark results as plain bars, one sentence above each group.

The numbers are in recorded_benchmark.json. They come from benchmark_sensors.py and run_many.py; nothing here is live.
"""
import json
from pathlib import Path
import textwrap

from matplotlib.figure import Figure

import run_plots as plots

DATA = json.loads(Path(__file__).with_name('recorded_benchmark.json').read_text(encoding='utf-8'))
NOISES = list(DATA['noise'])
BEST, OTHER = plots.FILTER, '#aaa598'
LEFT = -150      # points; the words start above the row names, not above the bars


def _number(value, unit):
    if unit == 'cm' and value >= 100:
        return f'{value / 100:.1f} m'
    return f'{value:.0f}{unit}' if value >= 10 and unit == '°' else f'{value:.1f}{unit}' if unit == '°' else f'{value:.1f} {unit}'


def _bars(ax, group):
    rows, unit = group['rows'], group['unit']
    passes = unit == 'passes'
    for i, (name, value, best) in enumerate(rows):
        ax.barh(i, value, .62, color=BEST if best else OTHER)
        ax.annotate(f'{value} of 5' if passes else _number(value, unit), (value, i), (6, 0), textcoords='offset points', va='center',
                    fontweight='bold' if best else 'normal')
    ax.set_yticks(range(len(rows)), [name for name, *_ in rows])
    ax.invert_yaxis()
    ax.set_xlim(0, 6.2 if passes else 1.22 * max(value for _, value, _ in rows))
    ax.set_xticks([])
    ax.tick_params(length=0)
    ax.spines['bottom'].set_visible(False)
    place = dict(xycoords='axes fraction', textcoords='offset points')
    ax.annotate(textwrap.fill(group['answer'], 44), (0, 1), (LEFT, 22), fontsize=12.5, fontweight='bold', **place)
    ax.annotate(group['question'], (0, 1), (LEFT, 6), color='#5d5a52', fontsize=11, **place)


def figure(noise):
    fig = Figure(figsize=(12, 8.4), layout='constrained')
    fig.get_layout_engine().set(hspace=.09, wspace=.06)
    axes = fig.subplots(3, 2).ravel()
    groups = DATA['noise'][noise]
    for ax, group in zip(axes, groups):
        _bars(ax, group)
    for ax in axes[len(groups):]:
        ax.set_axis_off()
    axes[-1].annotate('\n'.join(textwrap.fill(line, 54) for line in DATA['notes'] + DATA['only'][noise]), (0, 1), (LEFT, 30), va='top', fontsize=11,
                      linespacing=1.45, xycoords='axes fraction', textcoords='offset points')
    return fig
