"""Gates and an OpenQASM 2.0 reader for the quantum simulator: circuits -> the engine's instructions
(qs_model.Ins). The engine knows one kind of gate, a 2x2 matrix on one qubit with any controls, so
every standard gate is one instruction except swap (3) and cswap (3).

OpenQASM 2.0 subset: OPENQASM 2.0; include "qelib1.inc"; qreg; creg; the qelib1 gates
u3 u2 u1 u p U id x y z h s sdg t tdg sx sxdg rx ry rz cx CX cy cz ch crx cry crz cu1 cp cu3 swap
ccx cswap; plus mcx / mcz (any number of controls, last argument the target); measure; reset;
barrier (ignored); if (creg == value) <one of these>. Whole-register arguments (h q;) expand.
Not supported: user `gate` definitions, opaque.
"""
import ast
import math
import re

import numpy as np

import qs_model as M

I2 = np.eye(2, dtype=complex)
X = np.array([[0, 1], [1, 0]], complex)
Y = np.array([[0, -1j], [1j, 0]], complex)
Z = np.array([[1, 0], [0, -1]], complex)
H = np.array([[1, 1], [1, -1]], complex) / math.sqrt(2)
S = np.diag([1, 1j])
T = np.diag([1, np.exp(1j * math.pi / 4)])
SX = np.array([[1 + 1j, 1 - 1j], [1 - 1j, 1 + 1j]]) / 2


def u3(th, ph, lam):
    c, s = math.cos(th / 2), math.sin(th / 2)
    return np.array([[c, -np.exp(1j * lam) * s], [np.exp(1j * ph) * s, np.exp(1j * (ph + lam)) * c]])


def rx(th):
    return np.array([[math.cos(th / 2), -1j * math.sin(th / 2)], [-1j * math.sin(th / 2), math.cos(th / 2)]])


def ry(th):
    return np.array([[math.cos(th / 2), -math.sin(th / 2)], [math.sin(th / 2), math.cos(th / 2)]], complex)


def rz(th):
    return np.diag([np.exp(-0.5j * th), np.exp(0.5j * th)])


def p1(lam):
    return np.diag([1, np.exp(1j * lam)])


# name -> (number of parameters, number of controls, matrix function)
ONE_Q = {
    "id": (0, lambda: I2), "x": (0, lambda: X), "y": (0, lambda: Y), "z": (0, lambda: Z),
    "h": (0, lambda: H), "s": (0, lambda: S), "sdg": (0, lambda: S.conj()), "t": (0, lambda: T),
    "tdg": (0, lambda: T.conj()), "sx": (0, lambda: SX), "sxdg": (0, lambda: SX.conj().T),
    "rx": (1, rx), "ry": (1, ry), "rz": (1, rz), "u1": (1, p1), "p": (1, p1),
    "u2": (2, lambda ph, lam: u3(math.pi / 2, ph, lam)), "u3": (3, u3), "u": (3, u3), "U": (3, u3),
}
CTRL = {"cx": "x", "CX": "x", "cy": "y", "cz": "z", "ch": "h", "crx": "rx", "cry": "ry", "crz": "rz",
        "cu1": "u1", "cp": "p", "cu3": "u3", "ccx": "x"}
NCTRL = {"ccx": 2}


class QasmError(Exception):
    pass


_FUNCS = {"sin": math.sin, "cos": math.cos, "tan": math.tan, "exp": math.exp, "ln": math.log,
          "sqrt": math.sqrt}
_BINOPS = {ast.Add: lambda a, b: a + b, ast.Sub: lambda a, b: a - b, ast.Mult: lambda a, b: a * b,
           ast.Div: lambda a, b: a / b, ast.Pow: lambda a, b: a ** b}


def _expr(s, env=None):
    """a gate parameter: numbers, pi, + - * / ^, parentheses and the OpenQASM 2.0 functions. Walks
    the syntax tree itself (Python's eval, even without builtins, would let a .qasm file reach
    object internals through attributes such as ().__class__)"""
    s = s.strip()
    try:
        tree = ast.parse(s.replace("^", "**"), mode="eval")
    except SyntaxError:
        raise QasmError("bad expression: " + s)

    def ev(n):
        if isinstance(n, ast.Expression):
            return ev(n.body)
        if isinstance(n, ast.Constant) and type(n.value) in (int, float):
            return float(n.value)
        if isinstance(n, ast.Name) and n.id == "pi":
            return math.pi
        if isinstance(n, ast.UnaryOp) and isinstance(n.op, (ast.UAdd, ast.USub)):
            v = ev(n.operand)
            return -v if isinstance(n.op, ast.USub) else v
        if isinstance(n, ast.BinOp) and type(n.op) in _BINOPS:
            return _BINOPS[type(n.op)](ev(n.left), ev(n.right))
        if (isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id in _FUNCS
                and len(n.args) == 1 and not n.keywords):
            return _FUNCS[n.func.id](ev(n.args[0]))
        raise QasmError("bad expression: " + s)
    try:
        return float(ev(tree))
    except (ArithmeticError, ValueError, OverflowError) as e:
        raise QasmError("bad expression: %s (%s)" % (s, e))


def _split_args(s):
    out, depth, cur = [], 0, ""
    for ch in s:
        if ch == "," and depth == 0:
            out.append(cur)
            cur = ""
            continue
        depth += ch == "("
        depth -= ch == ")"
        cur += ch
    if cur.strip():
        out.append(cur)
    return [x.strip() for x in out]


class Circuit:
    """instructions plus the register layout"""

    def __init__(self):
        self.qregs = {}            # name -> (offset, size)
        self.cregs = {}
        self.nq = 0
        self.nc = 0
        self.ins = []

    # -- building (also usable without QASM) --
    def g(self, uf, t, controls=(), cond=None):
        self.ins.append(M.gate(uf, t, controls, cond=cond))
        return self

    def swap(self, a, b, controls=(), cond=None):
        for (c, t) in ((a, b), (b, a), (a, b)):
            self.g(X, t, tuple(controls) + (c,), cond)
        return self

    def measure(self, q, c, cond=None):
        cc = cond or (0, 0)
        self.ins.append(M.Ins(M.OP_MEAS, q, M.IDENT, 0, 0, cc[0], cc[1], c))
        return self

    def resetq(self, q, cond=None):
        cc = cond or (0, 0)
        self.ins.append(M.Ins(M.OP_RESETQ, q, M.IDENT, 0, 0, cc[0], cc[1]))
        return self

    # -- QASM --
    def _q(self, a):
        return self._reg(a, self.qregs, "qubit")

    def _c(self, a):
        return self._reg(a, self.cregs, "bit")

    @staticmethod
    def _reg(a, regs, what):
        m = re.fullmatch(r"([A-Za-z_]\w*)\s*(\[\s*(\d+)\s*\])?", a)
        if not m or m.group(1) not in regs:
            raise QasmError("unknown %s %s" % (what, a))
        off, size = regs[m.group(1)]
        if m.group(2) is None:
            return [off + k for k in range(size)]
        k = int(m.group(3))
        if k >= size:
            raise QasmError("%s out of range" % a)
        return [off + k]

    def _stmt(self, st):
        cond = None
        m = re.match(r"if\s*\(\s*([A-Za-z_]\w*)\s*==\s*(\d+)\s*\)\s*(.*)$", st, re.S)
        if m:
            if m.group(1) not in self.cregs:
                raise QasmError("unknown creg " + m.group(1))
            off, size = self.cregs[m.group(1)]
            v = int(m.group(2))
            if v >= 1 << size:
                raise QasmError("if value too big")
            cond = (((1 << size) - 1) << off, v << off)
            st = m.group(3).strip()
        m = re.match(r"(qreg|creg)\s+([A-Za-z_]\w*)\s*\[\s*(\d+)\s*\]$", st)
        if m:
            if cond:
                raise QasmError("if on a declaration")
            n = int(m.group(3))
            if m.group(1) == "qreg":
                self.qregs[m.group(2)] = (self.nq, n)
                self.nq += n
                if self.nq > M.NQ:
                    raise QasmError("more than %d qubits" % M.NQ)
            else:
                self.cregs[m.group(2)] = (self.nc, n)
                self.nc += n
                if self.nc > 16:
                    raise QasmError("more than 16 classical bits")
            return
        m = re.match(r"measure\s+(.+?)\s*->\s*(.+)$", st)
        if m:
            qs, cs = self._q(m.group(1)), self._c(m.group(2))
            if len(qs) != len(cs):
                raise QasmError("measure: sizes differ")
            for q, c in zip(qs, cs):
                self.measure(q, c, cond)
            return
        m = re.match(r"reset\s+(.+)$", st)
        if m:
            for q in self._q(m.group(1)):
                self.resetq(q, cond)
            return
        if st.startswith("barrier"):
            return
        m = re.match(r"([A-Za-z_]\w*)\s*(\((.*)\))?\s*(.*)$", st, re.S)
        if not m:
            raise QasmError("can't read: " + st)
        name, params, args = m.group(1), m.group(3), _split_args(m.group(4))
        params = [_expr(p) for p in _split_args(params)] if params else []
        regs = [self._q(a) for a in args]
        width = max(len(r) for r in regs) if regs else 0
        for r in regs:
            if len(r) not in (1, width):
                raise QasmError("register sizes differ: " + st)
        for k in range(width):
            qs = [r[k] if len(r) > 1 else r[0] for r in regs]
            if len(set(qs)) != len(qs):
                raise QasmError("a qubit twice: " + st)
            self._gate(name, params, qs, cond)

    def _gate(self, name, params, qs, cond):
        if name in ONE_Q:
            npar, fn = ONE_Q[name]
            if len(params) != npar or len(qs) != 1:
                raise QasmError("%s: wrong arguments" % name)
            self.g(fn(*params), qs[0], (), cond)
        elif name in CTRL:
            base = CTRL[name]
            nc = NCTRL.get(name, 1)
            npar, fn = ONE_Q[base]
            if len(params) != npar or len(qs) != nc + 1:
                raise QasmError("%s: wrong arguments" % name)
            self.g(fn(*params), qs[-1], qs[:-1], cond)
        elif name in ("mcx", "mcz"):
            if params or len(qs) < 2:
                raise QasmError("%s: wrong arguments" % name)
            self.g(X if name == "mcx" else Z, qs[-1], qs[:-1], cond)
        elif name == "swap":
            if params or len(qs) != 2:
                raise QasmError("swap: wrong arguments")
            self.swap(qs[0], qs[1], (), cond)
        elif name == "cswap":
            if params or len(qs) != 3:
                raise QasmError("cswap: wrong arguments")
            self.swap(qs[1], qs[2], (qs[0],), cond)
        else:
            raise QasmError("unknown gate " + name)


def parse(text):
    c = Circuit()
    text = re.sub(r"//[^\n]*", "", text)
    for st in text.split(";"):
        st = " ".join(st.split())
        if not st or st.startswith("OPENQASM") or st.startswith("include"):
            continue
        if st.startswith("gate ") or st.startswith("opaque "):
            raise QasmError("gate definitions aren't supported")
        c._stmt(st)
    if len(c.ins) > M.PMAX:
        raise QasmError("more than %d instructions" % M.PMAX)
    return c


# ---- circuits for the demos and tests -----------------------------------------------------
def qft(n, c=None, inverse=False):
    """the quantum Fourier transform on qubits 0..n-1 (with the final reversal)"""
    c = c or Circuit()
    c.nq = max(c.nq, n)
    seq = []
    for j in reversed(range(n)):
        seq.append(("h", j, None))
        for k in reversed(range(j)):
            seq.append(("cp", j, (k, math.pi / (1 << (j - k)))))
    if inverse:
        seq = seq[::-1]
    for op, j, a in seq:
        if op == "h":
            c.g(H, j)
        else:
            k, ang = a
            c.g(p1(-ang if inverse else ang), j, (k,))
    if not inverse:
        for j in range(n // 2):
            c.swap(j, n - 1 - j)
    return c


def grover(n, marked, iters=None):
    """Grover search for one marked index among 2^n (n >= 2)"""
    c = Circuit()
    c.nq = n
    iters = iters if iters is not None else int(math.floor(math.pi / 4 * math.sqrt(1 << n)))
    rest = tuple(range(n - 1))
    flip0 = X @ Z @ X                      # diag(-1, 1): the phase flip of |0>
    for q in range(n):
        c.g(H, q)
    for _ in range(iters):
        # the oracle: -1 on |marked> (the top qubit's flip, controlled by the others at marked's bits)
        c.ins.append(M.gate(Z if (marked >> (n - 1)) & 1 else flip0, n - 1, rest,
                            [(marked >> q) & 1 for q in rest]))
        # the diffusion: H everywhere, -1 on |0...0>, H everywhere
        for q in range(n):
            c.g(H, q)
        c.ins.append(M.gate(flip0, n - 1, rest, [0] * len(rest)))
        for q in range(n):
            c.g(H, q)
    return c


def random_circuit(rng, nq, n, meas=0.0, cond=0.0, ncbits=4):
    """n random instructions: gates with up to 3 controls, measurements, resets, conditions"""
    c = Circuit()
    c.nq = nq
    names = list(ONE_Q)
    for _ in range(n):
        x = rng.random()
        cc = None
        if rng.random() < cond:
            m = int(rng.integers(1, 1 << ncbits))
            cc = (m, int(rng.integers(0, 1 << ncbits)) & m)
        t = int(rng.integers(0, nq))
        if x < meas:
            c.measure(t, int(rng.integers(0, ncbits)), cc)
        elif x < meas * 1.3:
            c.resetq(t, cc)
        else:
            name = names[int(rng.integers(0, len(names)))]
            npar, fn = ONE_Q[name]
            u = fn(*[float(rng.uniform(-math.pi, math.pi)) for _ in range(npar)])
            others = [q for q in range(nq) if q != t]
            nctl = min(len(others), int(rng.choice([0, 0, 1, 1, 2, 3])))
            ctl = tuple(int(v) for v in rng.choice(others, nctl, replace=False)) if nctl else ()
            cv = [int(rng.integers(0, 2)) for _ in ctl]
            ins = M.gate(u, t, ctl, cv, cc)
            c.ins.append(ins)
    return c
