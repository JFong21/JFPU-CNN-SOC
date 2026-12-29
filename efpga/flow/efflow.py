#!/usr/bin/env python3
"""The fabric's whole flow: Verilog in, bitstream out.

    python3 efpga/flow/efflow.py design.v --top blinky --pins blinky.pins -o blinky.jfb

Steps, each in its own file (docs/learn/63-fpga-in-an-fpga.md walks through them):
    synth.py      Yosys: Verilog -> 4-input LUTs + D flip-flops
    pack.py       LUT + flip-flop pairs -> basic logic elements (BLEs)
    place.py      simulated annealing: BLEs onto the grid, ports onto their pins
    route.py      PathFinder: a tree of wires for every net
    sta.py        timing: slowest path -> fabric clock divider
    bitstream.py  muxes, LUTs, flip-flops -> configuration bits -> .jfb file
Reports go next to the output: <out>.rpt (utilisation, timing, routing), <out>.ends.csv (each used
BLE's estimated arrival, for scripts/fabric_sta.tcl) and <out>.svg (a picture
of the placed and routed fabric).
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from device import Device, board_pins          # noqa: E402
from synth import synthesize, FlowError        # noqa: E402
from pack import pack                          # noqa: E402
from place import Placement, read_pins         # noqa: E402
from route import RRGraph, route_nets          # noqa: E402
import sta                                     # noqa: E402
import bitstream                               # noqa: E402


class Result:
    pass


def run(srcs, top, pins, out=None, dev=None, seed=1, effort=1.0, quiet=False, workdir=None, div=None, params=None):
    dev = dev or Device()
    say = (lambda s: None) if quiet else print
    r = Result()
    r.dev = dev
    t0 = time.time()
    workdir = workdir or (os.path.dirname(os.path.abspath(out)) if out else None)
    nl = synthesize(srcs, top, workdir, params)
    r.netlist = nl
    say(f'synth:  {len(nl.luts)} LUTs, {len(nl.ffs)} flip-flops, clock "{nl.clock}"')
    pk = pack(nl)
    r.packed = pk
    say(f'pack:   {len(pk.bles)} BLEs of {dev.NX * dev.NY * dev.N} '
        f'({sum(b.ff for b in pk.bles)} with a flip-flop), {len(pk.nets)} nets')
    pl = Placement(dev, pk, read_pins(pins) if isinstance(pins, str) else pins, board_pins(dev), seed)
    lines = []
    cost = pl.anneal(effort, log=lines.append)
    r.place = pl
    say(f'place:  wiring estimate {cost:.1f} after {len(lines)} temperatures')
    rr = RRGraph(dev)
    rlog = []
    trees, iters = route_nets(rr, pl, log=rlog.append)
    r.rr, r.trees = rr, trees
    wires = len({n for t in trees.values() for n in t if rr.kind(n) == 'wire'})
    say(f'route:  {wires} of {rr.nwire} wires in {iters} PathFinder iterations')
    tm = sta.analyze(dev, rr, pl, trees)
    r.timing = tm
    r.div = div if div is not None else tm['div']
    if r.div < dev.div_min:
        raise FlowError(f'div {r.div} below the minimum {dev.div_min}')
    say(f'timing: slowest register path {tm["period_ns"]:.1f} ns x {dev.margin} margin -> divider {r.div}, '
        f'fabric clock {dev.host_mhz / r.div:.2f} MHz')
    r.bits = bitstream.generate(dev, rr, pl, trees)
    r.file = bitstream.pack_file(dev, r.bits, r.div)
    say(f'bits:   {dev.nbits} configuration bits, {len(r.file)} byte file  ({time.time() - t0:.1f} s)')
    r.report = report(r, lines, rlog)
    if out:
        with open(out, 'wb') as f:
            f.write(r.file)
        base = os.path.splitext(out)[0]
        with open(base + '.rpt', 'w') as f:
            f.write(r.report)
        with open(base + '.ends.csv', 'w') as f:
            f.write(ends_csv(tm))
        try:
            import render
            render.svg(r, base + '.svg')
        except ImportError:
            pass
    return r


def ends_csv(tm):
    """Every used BLE's estimated arrival at its LUT output (= its flip-flop's D, before setup)
    and what the slowest path to it is made of: flow/casefile.py hands these to
    scripts/fabric_sta.tcl, which writes Vivado's arrival beside each; flow/calibrate.py fits
    device.Delays to the pairs."""
    L = ['x,y,k,ff,est_ns,clk_q,pad_in,wire,ipin,lut']
    for (x, y, k), (t, ff, c) in sorted(tm['ends'].items()):
        L.append(f'{x},{y},{k},{int(ff)},{t:.3f},' + ','.join(str(v) for v in c))
    return '\n'.join(L) + '\n'


def report(r, plog, rlog):
    dev, pk, pl, tm = r.dev, r.packed, r.place, r.timing
    used_tiles = {(x, y) for x, y, _ in pl.loc}
    L = [f'# {r.netlist.top} on the fabric: {dev.describe()}', '',
         '## Utilisation',
         f'BLEs        {len(pk.bles):5d} / {dev.NX * dev.NY * dev.N}',
         f'  LUT+FF    {sum(1 for b in pk.bles if b.ff and b.table != 0xAAAA):5d}',
         f'  FF only   {sum(1 for b in pk.bles if b.ff and b.table == 0xAAAA):5d}',
         f'  LUT only  {sum(1 for b in pk.bles if not b.ff):5d}',
         f'tiles       {len(used_tiles):5d} / {dev.NX * dev.NY}',
         f'wires       {len({n for t in r.trees.values() for n in t if r.rr.kind(n) == "wire"}):5d} / {r.rr.nwire}',
         f'pads        {len(pl.pad):5d}', '',
         '## Pins']
    for port, pad in sorted(pl.pad.items()):
        L.append(f'{port:16s} pad {pad:3d}')
    L += ['', '## Timing (estimates; device.Delays)',
          f'slowest path into a flip-flop: {tm["period_ns"]:.1f} ns'
          + (f' (fmax {tm["fmax_mhz"]:.1f} MHz)' if tm['fmax_mhz'] else ''),
          f'with margin x{dev.margin}: {tm["budget_ns"]:.1f} ns',
          f'clock divider {r.div}: fabric clock {dev.host_mhz / r.div:.2f} MHz from {dev.host_mhz:.0f} MHz',
          f'longest route: {tm["max_hops"]} wire hops', '', 'critical path:']
    L += ['  ' + s for s in tm['reg_path']]
    L += ['', f'slowest path to an output pad: {tm["out_ns"]:.1f} ns (not clock-limiting)']
    L += ['  ' + s for s in tm['out_path']]
    L += ['', '## Placement (annealing schedule)'] + plog
    L += ['', '## Routing (PathFinder)'] + rlog
    L += ['', '## Placed BLEs']
    for i, b in enumerate(pk.bles):
        x, y, k = pl.loc[i]
        L.append(f'({x},{y}).{k}  {"FF " if b.ff else "   "} lut={b.table:04x}  {b.name}')
    return '\n'.join(L) + '\n'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('src', nargs='+')
    ap.add_argument('--top', required=True)
    ap.add_argument('--pins', required=True, help='pin file: set_io <port bit> <board pin> per line')
    ap.add_argument('-o', '--out', required=True)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--effort', type=float, default=1.0, help='placement moves per temperature x')
    ap.add_argument('--div', type=int, help='force the clock divider (default: from timing)')
    ap.add_argument('-P', '--param', action='append', default=[], metavar='NAME=VALUE',
                    help='set a parameter of the top module')
    a = ap.parse_args()
    try:
        run(a.src, a.top, a.pins, a.out, seed=a.seed, effort=a.effort, div=a.div,
            params=dict(p.split('=', 1) for p in a.param))
    except FlowError as e:
        print(f'ERROR: {e}', file=sys.stderr)
        sys.exit(1)


if __name__ == '__main__':
    main()
