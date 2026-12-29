#!/usr/bin/env python3
"""A fabric bitstream as Vivado case analysis, for scripts/fabric_sta.tcl.

    python3 efpga/flow/casefile.py build/hexcount.jfb [--rpt build/hexcount.rpt] -o build/hexcount.case.tcl

The board's XDC can't time a design inside the fabric (setup on fabric-to-fabric paths is a
false path there, because without the bitstream the routing muxes are loops). With one
bitstream fixed, it can: every configuration flip-flop u_fab/cfg_reg[i] is a constant, so
Vivado's case analysis turns the mux graph into exactly the routed design, and the fabric's
paths can be timed against `div` host clocks with Vivado's own post-route delays. This writes
the Tcl that scripts/fabric_sta.tcl sources: the design's name, its div, the chain bits (bit i
= cfg[i], the same order as the RTL chain and device.py) and, from the flow's report, the
estimated period (sta.py) to compare with.
"""
import argparse
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import bitstream      # noqa: E402


def case_tcl(name, data, period=None):
    """-> Tcl text for fabric_sta.tcl from the bytes of a .jfb file (raises ValueError)."""
    dims, div, bits = bitstream.unpack_file(data)
    lines = [f'# {name}: fabric case analysis for scripts/fabric_sta.tcl (flow/casefile.py)',
             f'set ef_name {{{name}}}',
             f'set ef_dims {{{" ".join(str(d) for d in dims)}}}',
             f'set ef_div {div}',
             f'set ef_nbits {len(bits)}',
             f'set ef_period {period if period is not None else -1}',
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
    ap.add_argument('-o', '--out', help='default: <jfb without .jfb>.case.tcl')
    a = ap.parse_args()
    base = a.jfb[:-4] if a.jfb.endswith('.jfb') else a.jfb
    rpt = a.rpt or base + '.rpt'
    period = None
    if os.path.exists(rpt):
        with open(rpt) as f:
            period = period_from_rpt(f.read())
    with open(a.jfb, 'rb') as f:
        data = f.read()
    try:
        text = case_tcl(os.path.basename(base), data, period)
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
