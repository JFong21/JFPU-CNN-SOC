#!/usr/bin/env python3
"""A fabric bitstream as Vivado case analysis, for scripts/fabric_sta.tcl.

    python3 efpga/flow/casefile.py build/hexcount.jfb [--rpt build/hexcount.rpt] [--ends build/hexcount.ends.csv] -o build/hexcount.case.tcl

The board's XDC can't time a design inside the fabric (setup on fabric-to-fabric paths is a
false path there, because without the bitstream the routing muxes are loops). With one
bitstream fixed, it can: every configuration flip-flop u_fab/cfg_reg[i] is a constant, so
Vivado's case analysis turns the mux graph into exactly the routed design, and the fabric's
paths can be timed against `div` host clocks with Vivado's own post-route delays. This writes
the Tcl that scripts/fabric_sta.tcl sources: the design's name, its div, the loader's settle
time, the chain bits (bit i = cfg[i], the same order as the RTL chain and device.py), from the
flow's report the estimated period (sta.py), and the endpoints to time: every BLE whose
flip-flop the bitstream enables (only those are timed; a BLE used as a plain LUT has a
flip-flop that loads but drives nothing), with the flow's estimate for each from
<name>.ends.csv when it is there. Without it the endpoints come from the bits alone.
"""
import argparse
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import bitstream      # noqa: E402
from device import Device   # noqa: E402


def read_ends(text):
    """<name>.ends.csv (flow/efflow.py) -> {(x, y, k): (ff, est_ns)}"""
    out = {}
    for line in text.splitlines()[1:]:
        if line.strip():
            f = line.split(',')
            out[(int(f[0]), int(f[1]), int(f[2]))] = (f[3] == '1', float(f[4]))
    return out


def endpoints(dev, bits, ends=None):
    """-> [(x, y, k, ff, est_ns or -1)]: every BLE with its flip-flop enabled (ff 1), plus, from
    ends, the used BLEs without one (ff 0: Vivado times them too, for calibration only)."""
    out = []
    for y in range(dev.NY):
        for x in range(dev.NX):
            for k in range(dev.N):
                ff = bits[dev.off_ble(x, y, k) + (1 << dev.K)]
                e = (ends or {}).get((x, y, k))
                if e is not None and bool(e[0]) != bool(ff):
                    raise ValueError(f'BLE ({x},{y}).{k}: flip-flop enable {ff} in the bits, {int(e[0])} in ends')
                if ff or e is not None:
                    out.append((x, y, k, int(bool(ff)), e[1] if e is not None else -1))
    return out


def case_tcl(name, data, period=None, ends=None, dev=None):
    """-> Tcl text for fabric_sta.tcl from the bytes of a .jfb file (raises ValueError)."""
    dev = dev or Device()
    dims, div, bits = bitstream.unpack_file(data)
    eps = endpoints(dev, bits, ends)
    lines = [f'# {name}: fabric case analysis for scripts/fabric_sta.tcl (flow/casefile.py)',
             f'set ef_name {{{name}}}',
             f'set ef_dims {{{" ".join(str(d) for d in dims)}}}',
             f'set ef_div {div}',
             f'set ef_nbits {len(bits)}',
             f'set ef_period {period if period is not None else -1}',
             f'set ef_settle {dev.settle}',
             # x y k ff estimate: the BLE u_fab/g_y[y].g_x[x].u_tile/g_ble[k]; ff 0 = no flip-flop
             'set ef_ends {' + ' '.join(f'{{{x} {y} {k} {f} {e:.3f}}}' for x, y, k, f, e in eps) + '}',
             # one string of 0/1, character i = chain bit i
             'set ef_bits ' + ''.join('1' if b else '0' for b in bits)]
    return '\n'.join(lines) + '\n'


def period_from_rpt(text):
    m = re.search(r'slowest path into a flip-flop: ([0-9.]+) ns', text)
    return float(m.group(1)) if m else None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('jfb')
    ap.add_argument('--rpt', help="the flow's report (default: the .jfb's .rpt, if there)")
    ap.add_argument('--ends', help="the flow's endpoint estimates (default: the .jfb's .ends.csv, if there)")
    ap.add_argument('-o', '--out', help='default: <jfb without .jfb>.case.tcl')
    a = ap.parse_args()
    base = a.jfb[:-4] if a.jfb.endswith('.jfb') else a.jfb
    rpt = a.rpt or base + '.rpt'
    period = None
    if os.path.exists(rpt):
        with open(rpt) as f:
            period = period_from_rpt(f.read())
    ends_f = a.ends or base + '.ends.csv'
    ends = None
    if os.path.exists(ends_f):
        with open(ends_f) as f:
            ends = read_ends(f.read())
    with open(a.jfb, 'rb') as f:
        data = f.read()
    try:
        text = case_tcl(os.path.basename(base), data, period, ends)
    except ValueError as e:
        print(f'ERROR: {a.jfb}: {e}', file=sys.stderr)
        sys.exit(1)
    out = a.out or base + '.case.tcl'
    with open(out, 'w') as f:
        f.write(text)
    div = bitstream.unpack_file(data)[1]
    est = f'{period} ns' if period is not None else 'unknown'
    print(f'{out}: div {div}, estimated period {est}')


if __name__ == '__main__':
    main()
