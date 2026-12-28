"""Checking helpers: run the design's own Verilog in Icarus Verilog as the reference, and the
flow's bitstream in the fabric model (or the RTL fabric), with the same input vectors.

One cycle of a trace: set the inputs, let the logic settle, sample the outputs, then one rising
clock edge. Flip-flops start at their Verilog initial values in both.
"""
import os
import random
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'flow'))

from fabsim import FabSim     # noqa: E402


def port_bits(nl, direction):
    out = []
    for pn, (d, w) in nl.ports.items():
        if d != direction or pn == nl.clock:
            continue
        out += [pn if w == 1 else f'{pn}[{i}]' for i in range(w)]
    return out


def random_vectors(nl, n, seed=1, hold=None):
    """n cycles of random inputs. hold: {port bit: probability the bit keeps its value}."""
    rng = random.Random(seed)
    ins = port_bits(nl, 'input')
    cur = {b: 0 for b in ins}
    vecs = []
    for _ in range(n):
        for b in ins:
            p = (hold or {}).get(b, 0.5)
            if rng.random() >= p:
                cur[b] = rng.getrandbits(1)
        vecs.append(dict(cur))
    return vecs


def ref_trace(srcs, nl, vecs, workdir=None):
    """Icarus Verilog run of the original design -> list of {output bit: 0/1} per cycle."""
    wd = workdir or tempfile.mkdtemp(prefix='efref_')
    ins, outs = port_bits(nl, 'input'), port_bits(nl, 'output')
    decl, conn = [], []
    for pn, (d, w) in nl.ports.items():
        rng = f'[{w - 1}:0] ' if w > 1 else ''
        if pn == nl.clock:
            conn.append(f'.{pn}(clk)')
            continue
        decl.append(f'{"reg" if d == "input" else "wire"} {rng}{pn};')
        conn.append(f'.{pn}({pn})')
    nin = max(1, len(ins))
    tb = ['module ef_ref_tb;', 'reg clk = 0;'] + decl + [
        f'{nl.top} dut({", ".join(conn)});'] + [f'defparam dut.{k} = {v};' for k, v in getattr(nl, 'params', {}).items()] + [
        f'reg [{nin - 1}:0] v; integer fi, fo, n, i, r;',
        'initial begin',
        f'  fi = $fopen("{wd}/vec.txt", "r"); fo = $fopen("{wd}/out.txt", "w");',
        '  r = $fscanf(fi, "%d\\n", n);',
        '  for (i = 0; i < n; i = i + 1) begin',
        '    r = $fscanf(fi, "%b\\n", v);']
    tb += [f'    {b} = v[{i}];' for i, b in enumerate(ins)]
    tb += ['    #1;']
    if outs:
        tb += ['    $fwrite(fo, "%b\\n", {' + ', '.join(reversed(outs)) + '});']
    tb += ['    #1 clk = 1; #1 clk = 0;', '  end', '  $fclose(fo); $finish;', 'end', 'endmodule']
    with open(f'{wd}/tb.v', 'w') as f:
        f.write('\n'.join(tb) + '\n')
    with open(f'{wd}/vec.txt', 'w') as f:
        f.write(f'{len(vecs)}\n')
        for v in vecs:
            f.write(''.join(str(v[b]) for b in reversed(ins)) + '\n' if ins else '0\n')
    exe = f'{wd}/ref.vvp'
    subprocess.run(['iverilog', '-g2012', '-o', exe, f'{wd}/tb.v'] + list(srcs), check=True)
    subprocess.run(['vvp', '-n', exe], check=True, capture_output=True)
    res = []
    for ln in open(f'{wd}/out.txt'):
        ln = ln.strip()
        if 'x' in ln or 'z' in ln:
            raise AssertionError(f'reference output has x/z: {ln} (uninitialised register?)')
        res.append({b: int(ln[len(ln) - 1 - i]) for i, b in enumerate(outs)})
    return res


def fab_trace(r, vecs, bits=None):
    """The fabric model running r's bitstream -> list of {output bit: 0/1} per cycle."""
    sim = FabSim(r.dev, bits if bits is not None else r.bits)
    pad = r.place.pad
    outs = port_bits(r.netlist, 'output')
    res = []
    for v in vecs:
        pin = {pad[b]: val for b, val in v.items() if b in pad}
        o = sim.outputs(pin)
        res.append({b: o[pad[b]] for b in outs})
        sim.clock()
    return res


def compare(ref, got, what='fabric'):
    for t, (a, b) in enumerate(zip(ref, got)):
        if a != b:
            diff = {k: (a[k], b[k]) for k in a if a[k] != b[k]}
            raise AssertionError(f'cycle {t}: {what} differs from the Verilog: {diff}')
    assert len(ref) == len(got)


def payload_hex(r, path, bits=None):
    from bitstream import HDR
    data = r.file
    nbytes = (r.dev.nbits + 7) // 8
    with open(path, 'w') as f:
        for b in data[HDR.size:HDR.size + nbytes]:
            f.write(f'{b:02x}\n')


def rtl_trace(r, vecs, exe, wd, readback=False):
    """The RTL fabric (Verilator bench dv/tb/ef_fabric_tb.sv, built as exe) running r's
    bitstream -> list of {output bit: 0/1} per cycle."""
    pad = r.place.pad
    outs = port_bits(r.netlist, 'output')
    npad = r.dev.npad
    payload_hex(r, f'{wd}/bits.hex')
    with open(f'{wd}/rvec.txt', 'w') as f:
        f.write(f'{len(vecs)}\n')
        for v in vecs:
            x = 0
            for b, val in v.items():
                if val and b in pad:
                    x |= 1 << pad[b]
            f.write(f'{x:0{(npad + 3) // 4}x}\n')
    cmd = [exe, f'+bits={wd}/bits.hex', f'+vec={wd}/rvec.txt', f'+out={wd}/rout.txt']
    if readback:
        cmd.append('+readback')
    p = subprocess.run(cmd, capture_output=True, text=True)
    if p.returncode != 0:
        raise AssertionError(f'RTL bench failed: {p.stdout[-2000:]} {p.stderr[-2000:]}')
    res = []
    for ln in open(f'{wd}/rout.txt'):
        x = int(ln, 16)
        res.append({b: (x >> pad[b]) & 1 for b in outs})
    return res
