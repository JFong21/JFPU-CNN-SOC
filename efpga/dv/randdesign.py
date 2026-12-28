"""Random synthesizable designs for testing the flow (a fuzzer, as compiler writers use).

Each design has 16 input bits on the switches and 16 output bits on the LEDs, some registers
with random initial values, and random logic between them: +, -, &, |, ^, ~, comparisons,
?:, reductions, constant shifts, part selects and concatenations. Every design is pushed
through the flow and must behave exactly like its own Verilog in Icarus Verilog.
"""
import random


class Gen:
    def __init__(self, seed, n_regs=6, n_wires=10, depth=3):
        self.rng = random.Random(seed)
        self.n_regs, self.n_wires, self.depth = n_regs, n_wires, depth
        self.sigs = []          # (name, width)

    def leaf(self):
        r = self.rng
        if r.random() < 0.12:
            w = r.randint(1, 6)
            return f"{w}'d{r.getrandbits(w)}", w
        n, w = r.choice(self.sigs)
        if w > 1 and r.random() < 0.4:
            hi = r.randint(0, w - 1)
            lo = r.randint(0, hi)
            return f'{n}[{hi}:{lo}]', hi - lo + 1
        return n, w

    def expr(self, d):
        r = self.rng
        if d == 0 or r.random() < 0.25:
            return self.leaf()
        k = r.random()
        a, wa = self.expr(d - 1)
        if k < 0.35:
            b, wb = self.expr(d - 1)
            op = r.choice(['+', '-', '&', '|', '^'])
            return f'({a} {op} {b})', max(wa, wb)
        if k < 0.45:
            b, wb = self.expr(d - 1)
            op = r.choice(['==', '!=', '<', '>', '<=', '>='])
            return f'({a} {op} {b})', 1
        if k < 0.55:
            c, _ = self.expr(d - 1)
            b, wb = self.expr(d - 1)
            return f'(|{c} ? {a} : {b})', max(wa, wb)
        if k < 0.65:
            return f'(~{a})', wa
        if k < 0.72:
            return f'({r.choice("&|^")}{a})', 1
        if k < 0.82:
            s = r.randint(1, 3)
            return f'({a} {r.choice(["<<", ">>"])} {s})', wa
        b, wb = self.expr(d - 1)
        return f'{{{a}, {b}}}', wa + wb

    def module(self, name='rnd'):
        r = self.rng
        L = [f'module {name} (input wire clk, input wire [15:0] sw, output wire [15:0] led);']
        self.sigs = [('sw', 16)]
        regs = []
        for i in range(self.n_regs):
            w = r.randint(1, 6)
            init = r.getrandbits(w)
            L.append(f'    reg [{w - 1}:0] r{i} = {w}\'d{init};')
            regs.append((f'r{i}', w))
        self.sigs += regs
        for i in range(self.n_wires):
            e, we = self.expr(self.depth)
            w = r.randint(1, 6)
            L.append(f'    wire [{w - 1}:0] w{i} = {e};')
            self.sigs.append((f'w{i}', w))
        L.append('    always @(posedge clk) begin')
        for n, w in regs:
            e, _ = self.expr(self.depth)
            if r.random() < 0.3:
                c, _ = self.expr(1)
                L.append(f'        if (|{c}) {n} <= {e};')
            else:
                L.append(f'        {n} <= {e};')
        L.append('    end')
        bits = []
        while len(bits) < 16:
            n, w = r.choice(self.sigs[1:])
            bits.append(f'{n}[{r.randint(0, w - 1)}]')
        L.append(f'    assign led = {{{", ".join(bits)}}};')
        L.append('endmodule')
        return '\n'.join(L) + '\n'


PINS = ''.join(f'set_io sw[{i}] SW{i}\n' for i in range(16)) + ''.join(f'set_io led[{i}] LED{i}\n' for i in range(16))
