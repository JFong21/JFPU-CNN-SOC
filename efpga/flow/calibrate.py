#!/usr/bin/env python3
"""Fit device.Delays to Vivado's post-route timing of fabric designs.

    python3 efpga/flow/calibrate.py build/*.fabric_ends.csv

Each <name>.fabric_ends.csv (scripts/fabric_sta.tcl) holds Vivado's arrival at every used BLE's
LUT output; the flow's <name>.ends.csv beside it holds what the flow's slowest path to the same
BLE is made of (wire hops, input muxes, LUTs, and whether it starts at a flip-flop or an input
pad). Least squares on wire and ipin + lut (clk_q and pad_in held: they are a small, fixed part
of every path), then the spread: the largest Vivado / estimate ratio is what Device.margin must
cover. Prints the fit and how the current table does; changes nothing.

Only the long paths matter for the divider, so by default only BLEs whose estimate is at least
half their design's slowest are fitted (--min-frac). Short paths (5 to 15 ns: a LUT or two next
to its source) run up to 1.6x the estimate in Vivado, because a fixed part of every path (the
source's clock-to-out and its first net) is larger than the table's clk_q/pad_in; fitted with
everything, they pull the wire delay down and the LUT delay up. Second Vivado run (2026-12-29):
the long paths are 0.74x to 1.15x the estimate and every design's slowest Vivado path is
0.94x to 0.99x its slowest estimate.
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from device import Delays   # noqa: E402


def read_csv(path):
    with open(path) as f:
        lines = [ln.strip() for ln in f if ln.strip()]
    head = lines[0].split(',')
    return [dict(zip(head, ln.split(','))) for ln in lines[1:]]


def rows_for(fabric_ends_path, min_frac=0.0):
    """-> [(vivado_ns, counts dict)] for every BLE that Vivado found a path to whose estimate is
    at least min_frac of the design's slowest."""
    ends_path = fabric_ends_path.replace('.fabric_ends.csv', '.ends.csv')
    flow = {(r['x'], r['y'], r['k']): r for r in read_csv(ends_path)}
    out = []
    top = max((float(f['est_ns']) for f in flow.values()), default=0.0)
    for r in read_csv(fabric_ends_path):
        v = float(r['vivado_ns'])
        f = flow.get((r['x'], r['y'], r['k']))
        if v <= 0 or f is None or float(f['est_ns']) < min_frac * top:
            continue
        out.append((v, {k: int(f[k]) for k in ('clk_q', 'pad_in', 'wire', 'ipin', 'lut')}))
    return out


def estimate(c, d):
    return c['clk_q'] * d.clk_q + c['pad_in'] * d.pad_in + c['wire'] * d.wire + c['ipin'] * d.ipin + c['lut'] * d.lut


def fit(rows, d=Delays()):
    """-> (wire, ipin + lut) minimising the squared error, with clk_q and pad_in from d."""
    sww = swb = sbb = sw = sb = 0.0
    for v, c in rows:
        y = v - c['clk_q'] * d.clk_q - c['pad_in'] * d.pad_in
        w, b = c['wire'], (c['ipin'] + c['lut']) / 2      # ipin and lut come in pairs
        sww += w * w; swb += w * b; sbb += b * b; sw += w * y; sb += b * y
    det = sww * sbb - swb * swb
    if abs(det) < 1e-9:
        raise ValueError('not enough different paths to fit')
    return (sw * sbb - sb * swb) / det, (sb * sww - sw * swb) / det


def ratios(rows, d):
    r = [v / estimate(c, d) for v, c in rows if estimate(c, d) > 0]
    return min(r), max(r)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('csv', nargs='+', help='<name>.fabric_ends.csv files (with <name>.ends.csv beside each)')
    ap.add_argument('--min-frac', type=float, default=0.5,
                    help="fit only BLEs whose estimate is at least this fraction of their design's slowest (default 0.5)")
    a = ap.parse_args()
    rows = []
    for p in a.csv:
        rs = rows_for(p, a.min_frac)
        print(f'{p}: {len(rs)} endpoints')
        rows += rs
    d = Delays()
    lo, hi = ratios(rows, d)
    print(f'current table (wire {d.wire}, ipin {d.ipin}, lut {d.lut}): Vivado / estimate {lo:.3f} .. {hi:.3f}')
    w, b = fit(rows, d)
    print(f'fit: wire {w:.3f}, ipin + lut {b:.3f} ns')
    print('Device.margin must exceed the largest ratio of the table in use.')


if __name__ == '__main__':
    main()
