#!/usr/bin/env python3
"""Prove that a bitstream on the RTL fabric is the design: a formal equivalence check.

Tests compare outputs for the inputs they happen to try. This compares them for every input
sequence. Yosys reads two circuits:
    gold  the design's own Verilog
    gate  efpga/rtl/ef_fabric.sv with the bitstream as its configuration's initial value
          (compiled with EF_FORMAL), the shift input tied off, so the configuration can
          never change, and the design's ports on the pads the flow chose
Constant configuration folds the fabric's 17,600 configuration flip-flops and every mux down to
the few gates the bitstream selects. Then `miter -equiv` builds a circuit whose one output is
high when gold and gate ever disagree, and ABC's PDR (property-directed reachability, an
unbounded model checker) shows that output can never go high from the initial state, for any
inputs, in any number of cycles. Initial state = the flip-flops' Verilog initial values in gold,
the bitstream's init bits in gate (what the global set/reset at DONE loads).

    python3 efpga/flow/efprove.py design.v --top blinky --pins blinky.pins
"""
import argparse
import os
import re
import subprocess
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import efflow                     # noqa: E402
from synth import FlowError       # noqa: E402

EF = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def gate_module(r):
    """The fabric configured with r's bitstream, with the design's ports."""
    dev, nl, pad = r.dev, r.netlist, r.place.pad
    nb = dev.nbits
    val = 0
    for i, b in enumerate(r.bits):
        if b:
            val |= 1 << i
    ports, body = [], []
    for pn, (d, w) in nl.ports.items():
        rng = f'[{w - 1}:0] ' if w > 1 else ''
        ports.append(f'{"input" if d == "input" else "output"} wire {rng}{pn}')
        if pn == nl.clock:
            continue
        for i in range(w):
            bn = pn if w == 1 else f'{pn}[{i}]'
            if d == 'input':
                if bn in pad:
                    body.append(f'    assign pin[{pad[bn]}] = {bn};')
            else:
                body.append(f'    assign {bn} = pout[{pad[bn]}];')
    clk = nl.clock if nl.clock else "1'b0"
    return '\n'.join([
        f'module ef_gate ({", ".join(ports)});',
        f'    localparam logic [{nb - 1}:0] CFG = {nb}\'h{val:x};',
        f'    logic [{dev.npad - 1}:0] pin, pout, poe;',
        f'    ef_fabric #(.NX({dev.NX}), .NY({dev.NY}), .W({dev.W}), .N({dev.N}), .CFG_INIT(CFG)) u_fab (',
        f'        .clk({clk}), .ce(1\'b1), .gsr(1\'b0), .ghigh(1\'b0), .cfg_shift(1\'b0), .cfg_din(1\'b0),',
        '        .cfg_dout(), .pad_in(pin), .pad_out(pout), .pad_oe(poe));'] + body +
        ['    // pads that no input drives read 0'] +
        [f'    assign pin[{p}] = 1\'b0;' for p in range(dev.npad) if p not in
         {pad[b] for b in nl.inputs if b in pad}] + ['endmodule', ''])


def prove(srcs, r, workdir, timeout=600):
    nl = r.netlist
    # The miter compares pad values, but the board drives a pin from its pad only when the pad's
    # output-enable bit is set: those bits must be exactly the design's output pads.
    pad = r.place.pad
    want = {pad[b] for b in nl.outputs if b in pad}
    have = {p for p in range(r.dev.npad) if r.bits[r.dev.off_pad(p)]}
    if want != have:
        msg = (f'output enables differ from the design\'s output pads: missing {sorted(want - have)}, '
               f'extra {sorted(have - want)}')
        return {'proved': False, 'oe': msg, 'cex_frame': None, 'gate_cells': None, 'log': msg}
    # A configuration that closes a combinational loop is no circuit at all (it may oscillate);
    # the fabric model finds such loops, and Yosys's AIGER writer can't take them.
    from fabsim import FabSim
    try:
        FabSim(r.dev, r.bits)
    except RuntimeError as e:
        return {'proved': False, 'loop': str(e), 'cex_frame': None, 'gate_cells': None, 'log': str(e)}
    with open(f'{workdir}/ef_gate.sv', 'w') as f:
        f.write(gate_module(r))
    chp = ''.join(f'chparam -set {k} {v} {nl.top}\n' for k, v in getattr(nl, 'params', {}).items())
    rtl = ' '.join(f'{EF}/rtl/{f}' for f in ('ef_tile.sv', 'ef_fabric.sv'))
    ys = f"""
read_verilog -sv {' '.join(srcs)}
{chp}hierarchy -check -top {nl.top}
proc
flatten
opt -full
memory
opt -full
rename {nl.top} gold
design -stash gold
read_verilog -sv -DEF_FORMAL {rtl} {workdir}/ef_gate.sv
hierarchy -check -top ef_gate
proc
flatten
opt -full
opt_dff -sat
opt -full
opt_clean -purge
tee -o {workdir}/gate_stat.txt stat
rename ef_gate gate
design -stash gate
design -copy-from gold -as gold gold
design -copy-from gate -as gate gate
miter -equiv -flatten gold gate miter
hierarchy -top miter
flatten
opt -full
techmap
opt -fast
dffunmap
async2sync
setundef -zero
aigmap
opt_clean
write_aiger -zinit {workdir}/miter.aig
"""
    with open(f'{workdir}/prove.ys', 'w') as f:
        f.write(ys)
    p = subprocess.run(['yosys', '-q', '-l', f'{workdir}/prove.log', '-s', f'{workdir}/prove.ys'],
                       capture_output=True, text=True)
    if p.returncode != 0:
        raise FlowError(f'yosys (exit {p.returncode}): ' + (p.stderr or '') + open(f'{workdir}/prove.log').read()[-2000:])
    stat = open(f'{workdir}/gate_stat.txt').read()
    cells = re.search(r'Number of cells:\s+(\d+)', stat)
    # guard against a vacuous proof: the miter must still hold logic (an output that folded to a
    # constant 0 would be "proved" trivially)
    with open(f'{workdir}/miter.aig', 'rb') as f:
        hdr = f.readline().split()
    n_and = int(hdr[5])
    if n_and == 0:
        raise FlowError('the miter folded to nothing: the proof would be vacuous')
    p = subprocess.run(['yosys-abc', '-c', f'read_aiger {workdir}/miter.aig; fold; strash; pdr; print_status'],
                       capture_output=True, text=True, timeout=timeout)
    out = p.stdout
    with open(f'{workdir}/abc.log', 'w') as f:
        f.write(out)
    # the miter's only output is 'trigger': PDR either proves it stays 0 or finds the frame where it rises
    cex = re.search(r'Output 0 of miter .* was asserted in frame (\d+)', out)
    proved = 'Property proved' in out and not cex
    return {'proved': proved, 'miter_ands': n_and, 'cex_frame': int(cex.group(1)) if cex else None,
            'gate_cells': int(cells.group(1)) if cells else None, 'log': out}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('src', nargs='+')
    ap.add_argument('--top', required=True)
    ap.add_argument('--pins', required=True)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('-P', '--param', action='append', default=[], metavar='NAME=VALUE')
    a = ap.parse_args()
    wd = tempfile.mkdtemp(prefix='efprove_')
    params = dict(p.split('=', 1) for p in a.param)
    r = efflow.run(a.src, a.top, a.pins, seed=a.seed, quiet=True, workdir=wd, params=params)
    res = prove(a.src, r, wd)
    print(f'gate after folding the configuration: {res["gate_cells"]} cells')
    print('EQUIVALENT: the bitstream on the fabric RTL behaves as the Verilog for every input sequence'
          if res['proved'] else 'NOT PROVED (see ' + wd + '/abc.log)')
    sys.exit(0 if res['proved'] else 1)


if __name__ == '__main__':
    main()
