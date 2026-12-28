"""Step 2: packing. LUTs and flip-flops -> basic logic elements (BLEs).

A BLE is one 4-input LUT followed by one flip-flop, with a single output: the flip-flop's Q when
the flip-flop is used, else the LUT's output. So a LUT and the flip-flop it feeds share a BLE
only when nothing else needs the LUT's output. A flip-flop whose D comes from anything else (an
input pad, another flip-flop, a LUT with other loads) gets a BLE of its own with the LUT set to
pass input 0 straight through.
"""
from dataclasses import dataclass, field

PASS = 0xAAAA         # LUT table that copies input 0


@dataclass
class Ble:
    name: str
    inputs: list                 # nets on LUT inputs 0..len-1
    table: int                   # 16-bit truth table over the 4 LUT inputs
    ff: bool = False
    init: int = 0
    out: object = None           # net driven by the BLE's output


@dataclass
class Packed:
    bles: list = field(default_factory=list)
    inputs: dict = field(default_factory=dict)       # port bit -> net
    outputs: dict = field(default_factory=dict)      # port bit -> net
    nets: dict = field(default_factory=dict)         # net -> {'src': ('ble', i) | ('in', port), 'sinks': [...]}
    net_names: dict = field(default_factory=dict)
    clock: str = None


def widen(table, n):
    """A table over n inputs -> a 16-entry table that ignores inputs n..3."""
    t = 0
    for i in range(16):
        if (table >> (i & ((1 << n) - 1))) & 1:
            t |= 1 << i
    return t


def pack(nl):
    p = Packed(inputs=dict(nl.inputs), net_names=dict(nl.net_names), clock=nl.clock)
    loads = {}
    for l in nl.luts:
        for b in l.inputs:
            loads.setdefault(b, []).append(('lut', l.name))
    for f in nl.ffs:
        loads.setdefault(f.d, []).append(('ff', f.name))
    for o, b in nl.outputs.items():
        loads.setdefault(b, []).append(('out', o))
    lut_by_out = {l.out: l for l in nl.luts}
    absorbed = set()
    count = {}

    def nm(net, kind):
        # a BLE is called after the signal on its output, when Yosys kept that name
        if net in nl.net_names:
            return nl.net_names[net]
        count[kind] = count.get(kind, 0) + 1
        return f'{kind}{count[kind]}'
    for f in nl.ffs:
        l = lut_by_out.get(f.d)
        if l is not None and len(loads.get(f.d, [])) == 1 and l.name not in absorbed:
            absorbed.add(l.name)
            p.bles.append(Ble(nm(f.q, 'ff'), list(l.inputs), widen(l.table, len(l.inputs)), True, f.init, f.q))
        else:
            p.bles.append(Ble(nm(f.q, 'ff'), [f.d], PASS, True, f.init, f.q))
    for l in nl.luts:
        if l.name not in absorbed:
            p.bles.append(Ble(nm(l.out, 'lut'), list(l.inputs), widen(l.table, len(l.inputs)), False, 0, l.out))
    # constant outputs get a constant BLE each value
    consts = {}
    for o, b in nl.outputs.items():
        if isinstance(b, str) and b.startswith('const') and b not in {x.out for x in p.bles}:
            if b not in consts:
                consts[b] = Ble(b, [], 0xFFFF if b == 'const1' else 0, False, 0, b)
                p.bles.append(consts[b])
        p.outputs[o] = b
    # nets
    for i, b in enumerate(p.bles):
        p.nets.setdefault(b.out, {'src': None, 'sinks': []})['src'] = ('ble', i)
    for port, n in p.inputs.items():
        p.nets.setdefault(n, {'src': None, 'sinks': []})['src'] = ('in', port)
    for i, b in enumerate(p.bles):
        for j, n in enumerate(b.inputs):
            p.nets[n]['sinks'].append(('pin', i, j))
    for o, n in p.outputs.items():
        p.nets[n]['sinks'].append(('out', o))
    for n in list(p.nets):
        if not p.nets[n]['sinks']:
            del p.nets[n]                    # an unused input port, or a dangling output
    return p
