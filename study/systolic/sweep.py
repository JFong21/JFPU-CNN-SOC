#!/usr/bin/env python3
"""The systolic array study: cycles per inference for every dataflow and array size.

For each variant (dataflow, R x C) this builds the Verilator model of rtl/systolic/sa_gemm,
runs every layer of the two networks of this repo as a GEMM with random int8 data,
checks every output against a C++ matmul, and records the cycles from start to done.
Each count is also checked against the closed-form cycle model below, so the formulas
in the guide (docs/learn/16-systolic-tradeoffs.md) are exactly what the RTL does.

    python3 sweep.py                    everything, into results/cycles.json and .md
    python3 sweep.py --quick            MNIST only, 8x8 only
    python3 sweep.py --jobs 4

A conv layer becomes a GEMM by im2col: M = output positions (H_out * W_out),
K = C_in * KH * KW, N = C_out. The real accelerator (rtl/accel) does im2col in its
address generator; here the operands are stored pre-arranged, so the numbers isolate
what the array and its dataflow cost.
"""
import argparse
import json
import os
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'ml'))
import netdef        # noqa: E402
import det_netdef    # noqa: E402

DATAFLOWS = {0: 'os', 1: 'os_pipe', 2: 'ws'}
SIZES = [(4, 4), (8, 8), (8, 16), (16, 16), (32, 32)]


def nets():
    mn = [dict(name=L['name'], M=(L['H'] - L['KH'] + 1) * (L['W'] - L['KW'] + 1),
               K=L['C'] * L['KH'] * L['KW'], N=L['Cout']) for L in netdef.LAYERS]
    det = [dict(name=L['name'], M=L['H_out'] * L['W_out'], K=L['K'], N=L['Cout'])
           for L in det_netdef.layout()]
    return {'mnist': mn, 'detector': det}


def cdiv(a, b):
    return (a + b - 1) // b


def model(df, R, C, M, K, N):
    """Cycles from the start pulse to the done pulse, exactly (checked against the RTL)."""
    if df == 0:     # LOAD + FEED K + WAIT (R+C+1) + DRAIN C per tile
        return cdiv(M, R) * cdiv(N, C) * (K + R + 2 * C + 2) + 3
    if df == 1:     # one tile every max(K, R, C) cycles, then the last drain
        return cdiv(M, R) * cdiv(N, C) * max(K, R, C) + R + C + 6
    # ws: one weight tile every max(M, R, C) cycles, the first weights, the drain
    return cdiv(K, R) * cdiv(N, C) * max(M, R, C) + 2 * R + C + 8


def run_variant(df, R, C, layers, seed=1):
    subprocess.run(['make', '-s', 'sim', f'DF={df}', f'R={R}', f'C={C}'], cwd=HERE, check=True)
    exe = os.path.join(HERE, 'build', f'df{df}_{R}x{C}', 'Vsa_gemm')
    args = [str(seed)] + [str(x) for L in layers for x in (L['M'], L['K'], L['N'])]
    p = subprocess.run([exe] + args, capture_output=True, text=True)
    out = []
    for L, line in zip(layers, p.stdout.splitlines()):
        f = line.split()
        cyc = int(f[4].split('=')[1])
        ok = f[5] == 'ok'
        mod = model(df, R, C, L['M'], L['K'], L['N'])
        out.append(dict(L, cycles=cyc, ok=ok, model=mod))
    if p.returncode or len(out) != len(layers):
        sys.exit(f'df{df} {R}x{C}: simulation failed\n{p.stdout}\n{p.stderr}')
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--quick', action='store_true')
    ap.add_argument('--jobs', type=int, default=os.cpu_count() or 2)
    a = ap.parse_args()
    ns = nets()
    sizes = [(8, 8)] if a.quick else SIZES
    if a.quick:
        ns = {'mnist': ns['mnist']}
    jobs = [(df, R, C, net) for df in DATAFLOWS for (R, C) in sizes for net in ns]
    with ThreadPoolExecutor(a.jobs) as ex:
        # build serially first (make in one directory), then simulate in parallel
        for df in DATAFLOWS:
            for R, C in sizes:
                subprocess.run(['make', '-s', 'sim', f'DF={df}', f'R={R}', f'C={C}'], cwd=HERE, check=True)
        res = list(ex.map(lambda j: (j, run_variant(j[0], j[1], j[2], ns[j[3]])), jobs))

    rows, bad = [], 0
    for (df, R, C, net), layers in res:
        for L in layers:
            macs = L['M'] * L['K'] * L['N']
            rows.append(dict(net=net, dataflow=DATAFLOWS[df], R=R, C=C, layer=L['name'],
                             M=L['M'], K=L['K'], N=L['N'], macs=macs, cycles=L['cycles'],
                             model=L['model'], ok=L['ok'],
                             util=macs / (L['cycles'] * R * C)))
            if not L['ok'] or L['cycles'] != L['model']:
                bad += 1
                print(f"MISMATCH {DATAFLOWS[df]} {R}x{C} {net}/{L['name']}: sim {L['cycles']} "
                      f"model {L['model']} {'ok' if L['ok'] else 'WRONG RESULT'}")
    os.makedirs(os.path.join(HERE, 'results'), exist_ok=True)
    with open(os.path.join(HERE, 'results', 'cycles.json'), 'w') as fh:
        json.dump(rows, fh, indent=1)

    # per-network totals
    lines = ['| network | dataflow | array | cycles / inference | MAC utilization |',
             '|---|---|---|---:|---:|']
    for net in ns:
        for df in DATAFLOWS.values():
            for R, C in sizes:
                sel = [r for r in rows if r['net'] == net and r['dataflow'] == df and (r['R'], r['C']) == (R, C)]
                cyc = sum(r['cycles'] for r in sel)
                macs = sum(r['macs'] for r in sel)
                lines.append(f'| {net} | {df} | {R}x{C} | {cyc:,} | {100 * macs / (cyc * R * C):.1f}% |')
    with open(os.path.join(HERE, 'results', 'cycles.md'), 'w') as fh:
        fh.write('\n'.join(lines) + '\n')
    print('\n'.join(lines))
    print(f'\n{len(rows)} GEMMs, {bad} mismatches')
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
