"""A model of the fabric that runs a bitstream: what the hardware would do with these bits.

It knows nothing about the design or the flow; it decodes the configuration bits with
device.py's layout, exactly as the RTL wires them, and evaluates the muxes, LUTs and
flip-flops. Tests use it two ways: flow bitstream -> this model vs. the design's Verilog
(is the flow right?), and this model vs. the RTL fabric (is the RTL the architecture?).
"""
from device import Device
from bitstream import get_field


class FabSim:
    def __init__(self, dev: Device, bits):
        self.dev = dev
        self.bits = bits
        d = dev
        self.src = {}           # node -> source node
        for y in range(d.NY):
            for x in range(d.NX):
                for s in range(4):
                    srcs = d.omux_sources(x, y, s)
                    for t in range(d.W):
                        sel = get_field(bits, d.off_omux(x, y, s, t), d.SO)
                        self.src[('wire', x, y, s, t)] = srcs[sel] if sel < len(srcs) else ('const',)
                isrcs = d.imux_sources(x, y)
                for k in range(d.N):
                    for j in range(d.K):
                        sel = get_field(bits, d.off_imux(x, y, k, j), d.SI)
                        self.src[('ipin', x, y, k, j)] = isrcs[sel] if sel < len(isrcs) else ('const',)
        self.ble = {}
        for y in range(d.NY):
            for x in range(d.NX):
                for k in range(d.N):
                    off = d.off_ble(x, y, k)
                    self.ble[(x, y, k)] = (get_field(bits, off, 16), bits[off + 16], bits[off + 17])
        self.oe = [bits[d.off_pad(p)] for p in range(d.npad)]
        # what we need each cycle: every output pad wire and every used flip-flop's D
        self.out_pads = list(range(d.npad))
        self.ffs = [b for b, v in self.ble.items() if v[1]]
        roots = [('wire',) + self._pad_wire(p) for p in self.out_pads]
        roots += [('ipin',) + b + (j,) for b in self.ffs for j in range(d.K)]
        self.order = self._topo(roots)
        self.reset()

    def _pad_wire(self, p):
        s, x, y, t = self.dev.pad_loc(p)
        return (x, y, s, t)

    def deps(self, n):
        if n[0] in ('wire', 'ipin'):
            return [self.src[n]]
        if n[0] == 'ble':
            x, y, k = n[1:]
            if self.ble[(x, y, k)][1]:
                return []           # flip-flop output: a start point
            return [('ipin', x, y, k, j) for j in range(self.dev.K)]
        return []

    def _topo(self, roots):
        order, state = [], {}
        for r in roots:
            if r in state:
                continue
            stack = [(r, iter(self.deps(r)))]
            state[r] = 1
            while stack:
                u, it = stack[-1]
                v = next(it, None)
                if v is None:
                    stack.pop()
                    state[u] = 2
                    order.append(u)
                elif state.get(v) == 1:
                    raise RuntimeError(f'combinational loop in the configured fabric at {v}')
                elif v not in state:
                    state[v] = 1
                    stack.append((v, iter(self.deps(v))))
        return order

    def reset(self):
        """The global set/reset at the end of configuration: every flip-flop to its init bit."""
        self.q = {b: self.ble[b][2] for b in self.ffs}

    def eval(self, pad_in):
        """pad_in: {pad: 0/1}. -> values of every node on the needed cones."""
        v = {('const',): 0}
        for n in self.order:
            k = n[0]
            if k == 'pad':
                v[n] = pad_in.get(n[1], 0) & 1
            elif k in ('wire', 'ipin'):
                v[n] = v[self.src[n]]
            elif k == 'ble':
                b = n[1:]
                tab, ff, _ = self.ble[b]
                if ff:
                    v[n] = self.q[b]
                else:
                    idx = sum(v[('ipin',) + b + (j,)] << j for j in range(self.dev.K))
                    v[n] = (tab >> idx) & 1
            elif k == 'const':
                v[n] = 0
        self._v = v
        return v

    def outputs(self, pad_in):
        v = self.eval(pad_in)
        return {p: v[('wire',) + self._pad_wire(p)] for p in self.out_pads}

    def clock(self):
        """Rising edge of the fabric clock, using the last eval()."""
        v = self._v
        nq = {}
        for b in self.ffs:
            idx = sum(v[('ipin',) + b + (j,)] << j for j in range(self.dev.K))
            nq[b] = (self.ble[b][0] >> idx) & 1
        self.q = nq
