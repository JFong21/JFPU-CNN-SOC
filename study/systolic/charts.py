#!/usr/bin/env python3
"""Charts for docs/learn/16-systolic-tradeoffs.md, from results/cycles.json and
results/ooc.csv and ooc_v1.csv (the first RTL version), when they exist. Writes SVGs into docs/learn/img/.

    python3 charts.py
"""
import csv
import json
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.normpath(os.path.join(HERE, '..', '..', 'docs', 'learn', 'img'))
# categorical slots 1-3 of the reference palette, in fixed order
COL = {'os': '#257de0', 'os_pipe': '#f47230', 'ws': '#00b894'}
NAME = {'os': 'output-stationary', 'os_pipe': 'output-stationary, pipelined', 'ws': 'weight-stationary'}
INK, INK2, GRID = '#191919', '#666666', '#e6e6e6'
SIZES = [(4, 4), (8, 8), (8, 16), (16, 16), (32, 32)]

plt.rcParams.update({
    'font.family': 'DejaVu Sans', 'font.size': 10, 'text.color': INK,
    'axes.edgecolor': INK2, 'axes.labelcolor': INK2, 'xtick.color': INK2, 'ytick.color': INK2,
    'axes.spines.top': False, 'axes.spines.right': False, 'axes.grid': True,
    'grid.color': GRID, 'grid.linewidth': 0.8, 'axes.axisbelow': True, 'svg.fonttype': 'none',
})


def load():
    return json.load(open(os.path.join(HERE, 'results', 'cycles.json')))


def totals(rows, net, df, R, C):
    sel = [r for r in rows if r['net'] == net and r['dataflow'] == df and (r['R'], r['C']) == (R, C)]
    return sum(r['cycles'] for r in sel), sum(r['macs'] for r in sel)


def fig_cycles(rows):
    fig, axes = plt.subplots(1, 2, figsize=(10, 4.2))
    for ax, net, title in zip(axes, ['mnist', 'detector'], ['MNIST digit classifier', 'Person detector']):
        pes = [R * C for R, C in SIZES]
        macs = totals(rows, net, 'os', 4, 4)[1]
        ax.plot(pes, [macs / p for p in pes], color=INK2, lw=1.2, ls=(0, (4, 3)))
        for df in COL:
            ys = [totals(rows, net, df, R, C)[0] for R, C in SIZES]
            ax.plot(pes, ys, color=COL[df], lw=2, marker='o', ms=6,
                    markeredgecolor='white', markeredgewidth=1.5)
        ax.set_xscale('log', base=2)
        ax.set_yscale('log')
        ax.set_xticks(pes)
        ax.set_xticklabels([f'{R}x{C}\n{R*C} PEs' for R, C in SIZES], fontsize=8.5)
        ax.minorticks_off()
        ax.set_title(title, loc='left', fontsize=11, color=INK)
        ax.set_ylabel('cycles per inference (log scale)')
    # direct labels on the detector panel, at the 8x8 point, plus a shared legend
    handles = [plt.Line2D([], [], color=COL[d], lw=2, marker='o', ms=6, markeredgecolor='white')
               for d in COL]
    handles.append(plt.Line2D([], [], color=INK2, lw=1.2, ls=(0, (4, 3))))
    fig.legend(handles, [NAME[d] for d in COL] + ['ideal: every PE busy every cycle'],
               loc='upper center', ncol=4, frameon=False, bbox_to_anchor=(0.5, 1.0), fontsize=9)
    fig.tight_layout(rect=(0, 0, 1, 0.92))
    fig.savefig(os.path.join(OUT, 'systolic_cycles.svg'))
    plt.close(fig)


def fig_util(rows):
    fig, axes = plt.subplots(1, 2, figsize=(10, 3.8), sharey=True)
    for ax, net, title in zip(axes, ['mnist', 'detector'], ['MNIST digit classifier', 'Person detector']):
        pes = [R * C for R, C in SIZES]
        for df in COL:
            u = [100 * totals(rows, net, df, R, C)[1] / (totals(rows, net, df, R, C)[0] * R * C)
                 for R, C in SIZES]
            ax.plot(pes, u, color=COL[df], lw=2, marker='o', ms=6, markeredgecolor='white',
                    markeredgewidth=1.5)
        ax.set_xscale('log', base=2)
        ax.set_xticks(pes)
        ax.set_xticklabels([f'{R}x{C}' for R, C in SIZES], fontsize=8.5)
        ax.minorticks_off()
        ax.set_ylim(0, 105)
        ax.set_title(title, loc='left', fontsize=11)
    axes[0].set_ylabel('MAC utilization, % (whole network)')
    handles = [plt.Line2D([], [], color=COL[d], lw=2, marker='o', ms=6, markeredgecolor='white')
               for d in COL]
    fig.legend(handles, [NAME[d] for d in COL], loc='upper center', ncol=3, frameon=False)
    fig.tight_layout(rect=(0, 0, 1, 0.9))
    fig.savefig(os.path.join(OUT, 'systolic_util.svg'))
    plt.close(fig)


def fig_layers(rows, net='detector', R=16, C=16):
    layers = [r['layer'] for r in rows if r['net'] == net and r['dataflow'] == 'os' and (r['R'], r['C']) == (R, C)]
    fig, ax = plt.subplots(figsize=(10, 4))
    w = 0.26
    for n, df in enumerate(COL):
        u = []
        for L in layers:
            r = next(x for x in rows if x['net'] == net and x['dataflow'] == df and (x['R'], x['C']) == (R, C)
                     and x['layer'] == L)
            u.append(100 * r['util'])
        xs = [i + (n - 1) * (w + 0.02) for i in range(len(layers))]
        ax.bar(xs, u, width=w, color=COL[df], label=NAME[df], linewidth=0)
    shape = {r['layer']: r for r in rows if r['net'] == net and r['dataflow'] == 'os' and (r['R'], r['C']) == (R, C)}
    ax.set_xticks(range(len(layers)))
    ax.set_xticklabels([f"{L}\nM={shape[L]['M']}\nK={shape[L]['K']}\nN={shape[L]['N']}" for L in layers],
                       fontsize=8)
    ax.set_ylim(0, 105)
    ax.set_ylabel('MAC utilization, %')
    ax.grid(axis='x', visible=False)
    ax.set_title(f'Person detector on a {R}x{C} array: how busy the PEs are, layer by layer',
                 loc='left', fontsize=11)
    ax.legend(frameon=False, ncol=3, loc='upper center', bbox_to_anchor=(0.5, -0.32))
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, f'systolic_layers_{R}x{C}.svg'))
    plt.close(fig)


def fig_resources(csvname='ooc.csv', out='systolic_resources.svg', note=''):
    path = os.path.join(HERE, 'results', csvname)
    if not os.path.exists(path):
        return
    rows = [r for r in csv.DictReader(open(path), fieldnames=
            ['df', 'R', 'C', 'part', 'lut', 'ff', 'bram', 'dsp', 'wns', 'status'])]
    dfn = {'0': 'os', '1': 'os_pipe', '2': 'ws'}
    fig, axes = plt.subplots(1, 3, figsize=(11, 3.8))
    for ax, key, label, limit in zip(axes, ['lut', 'dsp', 'wns'],
                                     ['LUTs', 'DSP48 slices', 'WNS at 100 MHz, ns'],
                                     [63400, 240, None]):
        for df in COL:
            pts = []
            for R, C in SIZES:
                r = [x for x in rows if dfn.get(x['df']) == df and int(x['R']) == R and int(x['C']) == C
                     and x['status'] == 'ok']
                if r:
                    pts.append((R * C, float(r[-1][key])))
            if pts:
                ax.plot(*zip(*pts), color=COL[df], lw=2, marker='o', ms=6,
                        markeredgecolor='white', markeredgewidth=1.5)
        if limit:
            ax.axhline(limit, color=INK2, lw=1, ls=(0, (4, 3)))
            ax.annotate(f'XC7A100T has {limit:,}', (16, limit), xytext=(2, 3), textcoords='offset points',
                        color=INK2, fontsize=8.5)
            ax.set_ylim(0, None)
        if key == 'wns':
            ax.axhline(0, color=INK2, lw=1)
        ax.set_xscale('log', base=2)
        ax.set_xticks([R * C for R, C in SIZES])
        ax.set_xticklabels([f'{R}x{C}' for R, C in SIZES], fontsize=8.5)
        ax.minorticks_off()
        ax.set_title(label, loc='left', fontsize=11)
    handles = [plt.Line2D([], [], color=COL[d], lw=2, marker='o', ms=6, markeredgecolor='white')
               for d in COL]
    fig.legend(handles, [NAME[d] for d in COL], loc='upper center', ncol=3, frameon=False)
    fig.text(0.5, 0.01, 'Vivado 2023.2 out of context, 10 ns clock, XC7A100T; 32x32 points (where it placed) '
             'are the larger XC7A200T.' + note, ha='center', color=INK2, fontsize=8.5)
    fig.tight_layout(rect=(0, 0.04, 1, 0.9))
    fig.savefig(os.path.join(OUT, out))
    plt.close(fig)


if __name__ == '__main__':
    os.makedirs(OUT, exist_ok=True)
    r = load()
    fig_cycles(r)
    fig_util(r)
    fig_layers(r)
    fig_layers(r, 'mnist', 8, 8)
    fig_resources('ooc_v1.csv', 'systolic_resources_v1.svg', ' First version of the RTL.')
    fig_resources(note=' Pipelined and weight-stationary use the same DSP counts, so those lines overlap.')
    print('charts in', OUT)
