"""Step 1 of the flow: Verilog -> a netlist of 4-input LUTs and plain D flip-flops.

Yosys does the logic synthesis: it reads the design, flattens it, turns every flip-flop with an
enable or a synchronous reset into a plain D flip-flop plus logic, and maps the logic onto LUTs of
at most four inputs (ABC's LUT mapper). We read its JSON netlist back into a small Python
structure that the rest of the flow uses.

The fabric has one clock (every flip-flop on the same rising edge) and no asynchronous resets;
a flip-flop's power-up value comes from its Verilog initial value (`reg q = 1;`) and is loaded by
the global set/reset when configuration ends.
"""
import json
import os
import subprocess
import tempfile
from dataclasses import dataclass, field


class FlowError(Exception):
    pass


@dataclass
class Lut:
    name: str
    inputs: list          # net ids (after constants are folded out), at most 4
    table: int            # bit i = output for inputs value i (inputs[0] is bit 0)
    out: int              # net id


@dataclass
class Ff:
    name: str
    d: int                # net id
    q: int                # net id
    init: int             # 0/1


@dataclass
class Netlist:
    top: str
    inputs: dict = field(default_factory=dict)     # port bit name -> net id
    outputs: dict = field(default_factory=dict)    # port bit name -> net id, or 'const0'/'const1'
    clock: str = None                              # name of the clock port, if any flip-flop
    luts: list = field(default_factory=list)
    ffs: list = field(default_factory=list)
    net_names: dict = field(default_factory=dict)  # net id -> a readable name
    ports: dict = field(default_factory=dict)      # port name -> (direction, width)

    def stats(self):
        return {'luts': len(self.luts), 'ffs': len(self.ffs), 'inputs': len(self.inputs),
                'outputs': len(self.outputs)}


YOSYS_SCRIPT = """
read_verilog -sv {src}
hierarchy -check -top {top}
{chparam}proc
flatten
synth -top {top} -run :fine
opt -full
memory_map
opt -full
techmap
opt -fast
dfflegalize -cell $_DFF_P_ 01
abc -lut 4
opt_clean -purge
stat
write_json {out}
"""


def run_yosys(srcs, top, workdir, log=None, params=None):
    out = os.path.join(workdir, f'{top}_synth.json')
    chp = ''.join(f'chparam -set {k} {v} {top}\nhierarchy -check -top {top}\n' for k, v in (params or {}).items())
    script = YOSYS_SCRIPT.format(src=' '.join(srcs), top=top, out=out, chparam=chp)
    sf = os.path.join(workdir, f'{top}_synth.ys')
    with open(sf, 'w') as f:
        f.write(script)
    logf = log or os.path.join(workdir, f'{top}_yosys.log')
    r = subprocess.run(['yosys', '-q', '-l', logf, '-s', sf], capture_output=True, text=True)
    if r.returncode != 0 and os.path.exists(logf) and 'cannot be legalized' in open(logf).read():
        raise FlowError('a flip-flop with an asynchronous set or reset: the fabric\'s flip-flops have '
                        'only a clock (use a synchronous reset: if (rst) q <= 0; inside always @(posedge clk))')
    if r.returncode != 0:
        tail = (r.stderr or '') + open(logf).read()[-3000:] if os.path.exists(logf) else r.stderr
        raise FlowError(f'yosys failed:\n{tail}')
    with open(out) as f:
        return json.load(f)


def bit_name(name, i, width):
    return name if width == 1 else f'{name}[{i}]'


def import_json(js, top):
    """Yosys JSON -> Netlist. Constants on LUT inputs are folded into the table."""
    mod = js['modules'].get(top)
    if mod is None:
        raise FlowError(f'top module {top} not in the netlist')
    nl = Netlist(top)
    names = {}
    for n, info in mod.get('netnames', {}).items():
        if info.get('hide_name'):
            continue
        bits = info['bits']
        for i, b in enumerate(bits):
            if isinstance(b, int) and b not in names:
                names[b] = bit_name(n, i, len(bits))
    nl.net_names = names

    ffs, luts = [], []
    for cn, c in mod['cells'].items():
        t = c['type']
        if t == '$_DFF_P_':
            ffs.append((cn, c))
        elif t == '$lut':
            luts.append((cn, c))
        elif t in ('$_BUF_',):
            raise FlowError('unexpected buffer cell')
        else:
            raise FlowError(f'cell {cn} of type {t} is not a LUT or a plain flip-flop: the fabric '
                            f'has no {t} (asynchronous resets, latches and memories with ports are not supported)')

    # clock
    clocks = set()
    for cn, c in ffs:
        cb = c['connections']['C'][0]
        clocks.add(cb)
    port_bits = {}
    for pn, p in mod['ports'].items():
        for i, b in enumerate(p['bits']):
            port_bits.setdefault(b, []).append((pn, i, len(p['bits']), p['direction']))
    clock_bit = None
    if clocks:
        if len(clocks) > 1:
            raise FlowError('more than one clock: the fabric has a single global clock')
        clock_bit = clocks.pop()
        src = [x for x in port_bits.get(clock_bit, []) if x[3] == 'input']
        if not src:
            raise FlowError('the flip-flops are clocked by internal logic; the fabric clock must be an input port')
        nl.clock = bit_name(src[0][0], src[0][1], src[0][2])

    # ports
    for pn, p in mod['ports'].items():
        w = len(p['bits'])
        nl.ports[pn] = (p['direction'], w)
        for i, b in enumerate(p['bits']):
            bn = bit_name(pn, i, w)
            if p['direction'] == 'input':
                if b == clock_bit:
                    continue
                nl.inputs[bn] = b
            elif p['direction'] == 'output':
                if b in ('0', '1'):
                    nl.outputs[bn] = 'const' + b
                elif b == 'x' or b == 'z':
                    nl.outputs[bn] = 'const0'
                else:
                    nl.outputs[bn] = b
            else:
                raise FlowError(f'port {pn}: inout ports are not supported')

    def const_of(b):
        if b in ('0', 'x', 'z'):
            return 0
        if b == '1':
            return 1
        return None

    for cn, c in luts:
        a = c['connections']['A']
        y = c['connections']['Y'][0]
        n = len(a)
        lut = int(c['parameters']['LUT'], 2) if isinstance(c['parameters']['LUT'], str) else int(c['parameters']['LUT'])
        # fold constants and repeated inputs
        ins = []
        for b in a:
            if const_of(b) is None and b not in ins:
                ins.append(b)
        if len(ins) > 4:
            raise FlowError(f'LUT {cn} has {len(ins)} inputs')
        table = 0
        for v in range(1 << len(ins)):
            idx = 0
            for i, b in enumerate(a):
                cv = const_of(b)
                bit = cv if cv is not None else (v >> ins.index(b)) & 1
                idx |= bit << i
            if (lut >> idx) & 1:
                table |= 1 << v
        nl.luts.append(Lut(cn, ins, table, y))

    # power-up values: an 'init' attribute (a binary string, LSB last) on the flip-flop's Q wire
    init_of = {}
    for n, info in mod['netnames'].items():
        iv = info.get('attributes', {}).get('init')
        if iv is None:
            continue
        iv = iv if isinstance(iv, str) else format(int(iv), 'b')
        for pos, b in enumerate(info['bits']):
            if isinstance(b, int) and pos < len(iv) and iv[-1 - pos] in '01':
                init_of[b] = int(iv[-1 - pos])
    for cn, c in ffs:
        d = c['connections']['D'][0]
        q = c['connections']['Q'][0]
        init = init_of.get(q, 0)
        if const_of(d) is not None:
            # a flip-flop loading a constant: make a constant LUT for its D
            cnet = f'const{const_of(d)}_{cn}'
            nl.luts.append(Lut(cnet, [], 0xFFFF if const_of(d) else 0, cnet))
            d = cnet
        nl.ffs.append(Ff(cn, d, q, init))

    # Every LUT input / FF D / output must have a driver
    drivers = set(nl.inputs.values()) | {l.out for l in nl.luts} | {f.q for f in nl.ffs}
    for l in nl.luts:
        for b in l.inputs:
            if b not in drivers:
                raise FlowError(f'LUT {l.name} input net {names.get(b, b)} has no driver')
    for f in nl.ffs:
        if f.d not in drivers:
            raise FlowError(f'flip-flop {f.name} D net {names.get(f.d, f.d)} has no driver')
    for o, b in nl.outputs.items():
        if isinstance(b, int) and b not in drivers:
            if b == clock_bit:
                raise FlowError(f'output {o} is the clock: the global clock can only reach flip-flops')
            raise FlowError(f'output {o} has no driver')
    return nl


def synthesize(srcs, top, workdir=None, params=None):
    workdir = workdir or tempfile.mkdtemp(prefix='ef_')
    js = run_yosys(srcs, top, workdir, params=params)
    nl = import_json(js, top)
    nl.params = dict(params or {})
    return nl
