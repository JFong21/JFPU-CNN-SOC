"""Compiler for the GPU's small shader language (.gsl) -> assembly for gp_asm.py.

    python3 gpc.py plasma.gsl [-o out]     -> out.s, out.imem.hex, out.cmem.hex, out.sym.json

The program runs once per pixel; it ends by calling pix(colour) (pixels it never writes are
black). Example:

    uniform fix speed = 0.01;              // in constant memory: the PC can change it live
    const int pal[4] = {0x00f, 0x0f0, 0xf00, 0xfff};
    fix u = fix(x) * 0.02;                 // x, y: this pixel; t: frame number
    fix v = sin(u + fix(t) * speed);       // sin/cos of turns (1.0 = a full circle)
    int i = 0;
    while (i < 8 && v > 0.1) { v = v * v; i += 1; }   // threads may loop different counts
    if (sw & 1) pix(pal[i & 3]); else pix(rgb(i * 2, 0, 15 - i));

Types: int (32-bit) and fix (signed Q16.16). Literals with a point are fix; an int literal
next to a fix becomes fix. int*int and int*fix multiply exactly; fix*fix keeps 16 fraction
bits. Otherwise mixing needs fix(i) or int(f) (floor). / and % only by a constant power of two,
and they round down (shift and mask), unlike C: -7 / 2 == -4, -7 % 2 == 1.
Comparisons and ! && || give 0 or 1. c ? a : b selects without a branch.
Statements: int/fix declarations (block scoped), = += -= *= &= |= ^= <<= >>=, if/else,
while, for, return (this thread ends), pix(c), { }.
Built-ins: x y t sw btn lane width height, sin cos abs min max clamp int fix frac
mulsh(a, b, k) (= a * b >> k, 64-bit product), rgb(r, g, b) (ints, clamped to 0..15),
rgbf(r, g, b) (fix 0..1).
Registers: 15 per thread; the compiler stops with an error when an expression needs more.
"""
import json
import math
import re
import sys

import gp_asm
import gp_isa as isa

SIN_BASE, SIN_N = 512, 512


class CompileError(Exception):
    pass


TOK = re.compile(r"\s*(?:(//[^\n]*|/\*.*?\*/)|(0x[0-9a-fA-F]+|\d+\.\d*|\.\d+|\d+)|([A-Za-z_]\w*)|"
                 r"(<<=|>>=|\+=|-=|\*=|&=|\|=|\^=|==|!=|<=|>=|<<|>>|&&|\|\||[-+*/%&|^~!<>=?:;,(){}\[\]]))",
                 re.S)


def lex(src):
    toks, pos = [], 0
    while True:
        m = TOK.match(src, pos)
        if not m or m.end() == pos:
            if src[pos:].strip() == "":
                break
            raise CompileError("line %d: unexpected character %r" % (src.count("\n", 0, pos) + 1, src[pos:].strip()[0]))
        line = src.count("\n", 0, m.start(m.lastindex)) + 1
        for k, kind in ((2, "num"), (3, "id"), (4, "op")):
            if m.group(k):
                toks.append((kind, m.group(k), line))
        pos = m.end()
    toks.append(("eof", "", src.count("\n") + 1))
    return toks


class V:
    """An expression value: a constant, or a register (temp or a variable's)."""
    def __init__(self, ty, reg=None, const=None, temp=False, lit=False, boolean=False):
        self.ty, self.reg, self.const, self.temp, self.lit, self.bool = ty, reg, const, temp, lit, boolean


BUILTIN_SPR = {"x": "x", "y": "y", "t": "t", "sw": "sw", "btn": "btn", "lane": "lane",
               "width": "width", "height": "height"}


class Compiler:
    def __init__(self, src):
        self.toks = lex(src)
        self.i = 0
        self.code = []          # [label] or (mn, [args], comment)
        self.free = list(range(15, 0, -1))
        self.scopes = [{}]
        self.cdata = {}          # cmem address -> word
        self.cnext = 0
        self.syms = {}           # uniform/const name -> info
        self.nlab = 0
        self.depth = self.maxdepth = 0
        self.uses_sin = False
        self.last_def = None     # index in code of the last instruction, if it wrote a temp

    # ---- tokens -------------------------------------------------------------------------
    def peek(self, k=0):
        return self.toks[self.i + k]

    def take(self, want=None):
        t = self.toks[self.i]
        if want is not None and t[1] != want:
            self.err("expected %r, found %r" % (want, t[1] or "end of file"))
        self.i += 1
        return t

    def accept(self, want):
        if self.toks[self.i][1] == want:
            self.i += 1
            return True
        return False

    def err(self, msg):
        raise CompileError("line %d: %s" % (self.toks[min(self.i, len(self.toks) - 1)][2], msg))

    # ---- code ---------------------------------------------------------------------------
    def emit(self, mn, *args, wrote=None):
        self.code.append((mn, [str(a) for a in args]))
        self.last_def = (len(self.code) - 1, wrote) if wrote is not None else None

    def label(self, name):
        self.code.append([name])
        self.last_def = None

    def newlab(self, kind):
        self.nlab += 1
        return "%s%d" % (kind, self.nlab)

    def alloc(self):
        if not self.free:
            self.err("out of registers (15 per thread): simplify the expression or use fewer variables")
        return self.free.pop()

    def release(self, v):
        if v is not None and v.temp and v.reg is not None:
            self.free.append(v.reg)
            v.temp = False

    def reg(self, v):
        """Value in a register (a constant gets a temp)."""
        if v.reg is not None:
            return v
        r = self.alloc()
        if v.const & isa.MASK32 == 0:
            self.emit("mv", "r%d" % r, "r0", wrote=r)
        else:
            self.emit("li", "r%d" % r, isa.sx(v.const & isa.MASK32, 32), wrote=r)
        return V(v.ty, reg=r, temp=True, boolean=v.bool)

    def rn(self, v):
        return "r0" if v.reg is None and v.const & isa.MASK32 == 0 else "r%d" % v.reg

    def dest(self, *srcs):
        """Register for a result: reuse a temp operand, else a new temp."""
        for s in srcs:
            if s is not None and s.temp:
                for o in srcs:
                    if o is not s:
                        self.release(o)
                s.temp = False
                return s.reg
        r = self.alloc()
        return r

    # ---- declarations / statements ---------------------------------------------------
    def program(self):
        while self.peek()[0] != "eof":
            if self.peek()[1] in ("const", "uniform"):
                self.global_decl()
            else:
                self.statement()
        self.emit("exit")
        if self.uses_sin:
            if self.cnext > SIN_BASE:
                self.err("constants overlap the sine table (addresses %d..1023)" % SIN_BASE)
            for k in range(SIN_N):
                self.cdata[SIN_BASE + k] = int(round(math.sin(2 * math.pi * k / SIN_N) * 65536)) & isa.MASK32
        if self.maxdepth > isa.DEPTH:
            raise CompileError("branches nested too deep: needs %d divergence stack entries, the hardware has %d"
                               % (self.maxdepth, isa.DEPTH))

    def lit_value(self, ty):
        neg = self.accept("-")
        k, s, _ = self.take()
        if k != "num":
            self.err("expected a number")
        v = float(s) if ("." in s and not s.startswith("0x")) else int(s, 0)
        if neg:
            v = -v
        if ty == "fix":
            return int(round(v * 65536)) & isa.MASK32
        if isinstance(v, float):
            self.err("int constant with a decimal point")
        return v & isa.MASK32

    def global_decl(self):
        kind = self.take()[1]
        ty = self.take()[1]
        if ty not in ("int", "fix"):
            self.err("expected int or fix")
        name = self.take()[1]
        self.check_name(name)
        if kind == "uniform":
            self.take("=")
            v = self.lit_value(ty)
            self.take(";")
            addr = self.cnext
            self.cdata[addr] = v
            self.cnext += 1
            self.syms[name] = {"kind": "uniform", "type": ty, "addr": addr}
            return
        self.take("[")
        n = None if self.peek()[1] == "]" else int(self.take()[1], 0)
        self.take("]")
        self.take("=")
        self.take("{")
        vals = []
        while not self.accept("}"):
            vals.append(self.lit_value(ty))
            if not self.accept(","):
                self.take("}")
                break
        self.take(";")
        n = len(vals) if n is None else n
        addr = self.cnext
        for k in range(n):
            self.cdata[addr + k] = vals[k] if k < len(vals) else 0
        self.cnext += n
        if self.cnext > isa.CMEM:
            self.err("constant memory full")
        self.syms[name] = {"kind": "array", "type": ty, "addr": addr, "len": n}

    def check_name(self, name):
        if not re.fullmatch(r"[A-Za-z_]\w*", name) or name in BUILTIN_SPR or name in self.syms or name in (
                "int", "fix", "if", "else", "while", "for", "return", "pix", "const", "uniform"):
            self.err("bad or reused name %r" % name)

    def lookup(self, name):
        for s in reversed(self.scopes):
            if name in s:
                return s[name]
        return None

    def block(self):
        if self.accept("{"):
            self.scopes.append({})
            while not self.accept("}"):
                if self.peek()[0] == "eof":
                    self.err("missing }")
                self.statement()
            self.end_scope()
        else:
            self.scopes.append({})
            self.statement()
            self.end_scope()

    def end_scope(self):
        for name, (r, ty) in self.scopes.pop().items():
            self.free.append(r)

    def statement(self):
        t = self.peek()[1]
        if t == "{":
            self.block()
        elif t in ("int", "fix"):
            self.decl()
            self.take(";")
        elif t == "if":
            self.if_stmt()
        elif t == "while":
            self.take("while")
            self.take("(")
            self.loop(None, lambda: self.expr(), None)
        elif t == "for":
            self.take("for")
            self.take("(")
            self.scopes.append({})
            if not self.accept(";"):
                if self.peek()[1] in ("int", "fix"):
                    self.decl()
                else:
                    self.assign()
                self.take(";")
            self.loop(True, lambda: self.expr(), True)
            self.end_scope()
        elif t == "return":
            self.take("return")
            self.take(";")
            self.emit("exit")
        elif t == "pix":
            self.take("pix")
            self.take("(")
            v = self.reg(self.expr())
            self.take(")")
            self.take(";")
            self.emit("pix", "r%d" % v.reg)
            self.release(v)
        elif t == ";":
            self.take(";")
        else:
            self.assign()
            self.take(";")

    def decl(self):
        ty = self.take()[1]
        name = self.take()[1]
        self.check_name(name)
        if name in self.scopes[-1]:
            self.err("%s declared twice" % name)
        r = self.alloc()
        if self.accept("="):
            self.store(r, ty, self.expr(), name)
        else:
            self.emit("mv", "r%d" % r, "r0")
        self.scopes[-1][name] = (r, ty)

    def assign(self):
        name = self.take()[1]
        var = self.lookup(name)
        if var is None:
            self.err("unknown variable %r" % name)
        r, ty = var
        op = self.take()[1]
        if op == "=":
            self.store(r, ty, self.expr(), name)
        elif op in ("+=", "-=", "*=", "&=", "|=", "^=", "<<=", ">>="):
            v = self.binop(op[:-1], V(ty, reg=r), self.expr())
            self.store(r, ty, v, name)
        else:
            self.err("expected an assignment")

    def store(self, r, ty, v, name):
        v = self.convert(v, ty, "assigning to " + name)
        if v.reg is None:
            self.emit("li", "r%d" % r, isa.sx(v.const & isa.MASK32, 32))
        elif v.reg == r:
            pass
        elif v.temp and self.last_def and self.last_def[1] == v.reg:
            mn, args = self.code[self.last_def[0]]
            args[0] = "r%d" % r
            self.release(v)
        else:
            self.emit("mv", "r%d" % r, "r%d" % v.reg)
            self.release(v)
        self.last_def = None

    def convert(self, v, ty, what):
        if v.ty == ty:
            return v
        if v.lit and v.ty == "int" and ty == "fix":
            return V("fix", const=(v.const << 16) & isa.MASK32, lit=True)
        self.err("type mismatch %s: %s value, %s wanted (use fix() or int())" % (what, v.ty, ty))

    def if_stmt(self):
        """if (c) A [else B]:   bz c, else, end / A / [j end / else: B] / end:"""
        self.take("if")
        self.take("(")
        c = self.reg(self.expr())
        self.take(")")
        end, els = self.newlab("endif"), self.newlab("else")
        self.release(c)
        br = len(self.code)
        self.emit("bz", "r%d" % c.reg, els, end)
        d0, m0 = self.depth, self.maxdepth
        self.depth = d0 + 2                  # with an else: join entry + the pending path
        self.maxdepth = self.depth
        self.block()
        then_max = self.maxdepth
        if self.accept("else"):
            self.emit("j", end)
            self.label(els)
            self.maxdepth = self.depth
            self.block()
            self.maxdepth = max(m0, then_max, self.maxdepth)
        else:                                # without: only the join entry
            self.code[br] = ("bz", ["r%d" % c.reg, end, end])
            self.maxdepth = max(m0, then_max - 1)
        self.depth = d0
        self.label(end)

    def loop(self, is_for, cond, step):
        top, out = self.newlab("loop"), self.newlab("done")
        step_toks = None
        self.label(top)
        c = self.reg(cond())
        self.release(c)
        if is_for:
            self.take(";")
            # the step goes after the body: remember its tokens
            start = self.i
            depth = 0
            while not (self.peek()[1] == ")" and depth == 0):
                depth += {"(": 1, ")": -1}.get(self.peek()[1], 0)
                self.i += 1
            step_toks = (start, self.i)
        self.take(")")
        self.emit("bz", "r%d" % c.reg, out, out)
        d0 = self.depth
        self.depth += 1
        self.maxdepth = max(self.maxdepth, self.depth)
        self.block()
        if step_toks and step_toks[1] > step_toks[0]:
            here = self.i
            self.i = step_toks[0]
            self.assign()
            if self.i != step_toks[1]:
                self.err("bad for-loop step")
            self.i = here
        self.depth = d0
        self.emit("j", top)
        self.label(out)

    # ---- expressions ----------------------------------------------------------------------
    LEVELS = [["||"], ["&&"], ["|"], ["^"], ["&"], ["==", "!="], ["<", "<=", ">", ">="], ["<<", ">>"],
              ["+", "-"], ["*", "/", "%"]]

    def expr(self):
        c = self.binary(0)
        if self.accept("?"):
            a = self.expr()
            self.take(":")
            b = self.expr()
            return self.select(c, a, b)
        return c

    def binary(self, lvl):
        if lvl == len(self.LEVELS):
            return self.unary()
        a = self.binary(lvl + 1)
        while self.peek()[1] in self.LEVELS[lvl]:
            op = self.take()[1]
            b = self.binary(lvl + 1)
            a = self.binop(op, a, b)
        return a

    def unary(self):
        if self.accept("-"):
            v = self.unary()
            if v.reg is None:
                return V(v.ty, const=(-v.const) & isa.MASK32, lit=v.lit)
            d = self.dest(v)
            self.emit("sub", "r%d" % d, "r0", "r%d" % v.reg, wrote=d)
            return V(v.ty, reg=d, temp=True)
        if self.accept("~"):
            v = self.unary()
            if v.reg is None:
                return V(v.ty, const=(~v.const) & isa.MASK32, lit=v.lit)
            d = self.dest(v)
            self.emit("xori", "r%d" % d, "r%d" % v.reg, -1, wrote=d)
            return V(v.ty, reg=d, temp=True)
        if self.accept("!"):
            v = self.unary()
            if v.reg is None:
                return V("int", const=int(v.const == 0), lit=True, boolean=True)
            d = self.dest(v)
            self.emit("seq", "r%d" % d, "r%d" % v.reg, "r0", wrote=d)
            return V("int", reg=d, temp=True, boolean=True)
        return self.primary()

    def primary(self):
        k, s, _ = self.take()
        if k == "num":
            if "." in s and not s.startswith("0x"):
                return V("fix", const=int(round(float(s) * 65536)) & isa.MASK32, lit=True)
            return V("int", const=int(s, 0) & isa.MASK32, lit=True)
        if s == "(":
            v = self.expr()
            self.take(")")
            return v
        if k != "id":
            self.err("unexpected %r" % s)
        if self.peek()[1] == "(":
            return self.call(s)
        if s in BUILTIN_SPR and self.lookup(s) is None:
            r = self.alloc()
            self.emit("spr", "r%d" % r, BUILTIN_SPR[s], wrote=r)
            return V("int", reg=r, temp=True)
        if s in self.syms:
            info = self.syms[s]
            if info["kind"] == "uniform":
                r = self.alloc()
                self.emit("ld", "r%d" % r, "%d(r0)" % info["addr"], wrote=r)
                return V(info["type"], reg=r, temp=True)
            self.take("[")
            idx = self.expr()
            self.take("]")
            if idx.ty != "int":
                self.err("array index must be int")
            if idx.reg is None:
                r = self.alloc()
                self.emit("ld", "r%d" % r, "%d(r0)" % ((info["addr"] + idx.const) % isa.CMEM), wrote=r)
            else:
                r = self.dest(idx)
                self.emit("ld", "r%d" % r, "%d(r%d)" % (info["addr"], idx.reg), wrote=r)
            return V(info["type"], reg=r, temp=True)
        var = self.lookup(s)
        if var is None:
            self.err("unknown name %r" % s)
        return V(var[1], reg=var[0])

    def args(self):
        out = []
        self.take("(")
        if not self.accept(")"):
            while True:
                out.append(self.expr())
                if self.accept(")"):
                    break
                self.take(",")
        return out

    def call(self, name):
        a = self.args()

        def need(n):
            if len(a) != n:
                self.err("%s takes %d argument(s)" % (name, n))
        if name in ("sin", "cos"):
            need(1)
            v = self.convert(a[0], "fix", "in " + name)
            self.uses_sin = True
            if name == "cos":
                v = self.binop("+", v, V("fix", const=16384, lit=True))
            if v.reg is None:
                k = (v.const >> 7) & (SIN_N - 1)
                return V("fix", const=int(round(math.sin(2 * math.pi * k / SIN_N) * 65536)) & isa.MASK32)
            d = self.dest(v)
            self.emit("srai", "r%d" % d, "r%d" % v.reg, 7)
            self.emit("andi", "r%d" % d, "r%d" % d, SIN_N - 1)
            self.emit("ld", "r%d" % d, "%d(r%d)" % (SIN_BASE, d), wrote=d)
            return V("fix", reg=d, temp=True)
        if name == "abs":
            need(1)
            v = a[0]
            if v.reg is None:
                return V(v.ty, const=abs(isa.sx(v.const, 32)) & isa.MASK32, lit=v.lit)
            m = self.alloc()
            self.emit("srai", "r%d" % m, "r%d" % v.reg, 31)
            d = self.dest(v)
            self.emit("xor", "r%d" % d, "r%d" % v.reg, "r%d" % m)
            self.emit("sub", "r%d" % d, "r%d" % d, "r%d" % m, wrote=d)
            self.free.append(m)
            return V(v.ty, reg=d, temp=True)
        if name in ("min", "max"):
            need(2)
            return self.binop(name, a[0], a[1])
        if name == "clamp":
            need(3)
            return self.binop("min", self.binop("max", a[0], a[1]), a[2])
        if name == "int":
            need(1)
            if a[0].ty == "int":
                return a[0]
            return self.shift(">>", a[0], 16, "int")
        if name == "fix":
            need(1)
            if a[0].ty == "fix":
                return a[0]
            return self.shift("<<", a[0], 16, "fix")
        if name == "frac":
            need(1)
            v = self.convert(a[0], "fix", "in frac")
            r = self.binop("&", V("int", reg=v.reg, const=v.const, temp=v.temp), V("int", const=0xFFFF, lit=True))
            r.ty = "fix"
            return r
        if name == "mulsh":
            need(3)
            if a[2].reg is not None or not 0 <= a[2].const < 32:
                self.err("mulsh's shift must be a constant 0..31")
            return self.mul(a[0], a[1], a[2].const, "int")
        if name in ("rgb", "rgbf"):
            need(3)
            parts = []
            for k, v in enumerate(a):
                if name == "rgbf":
                    v = self.convert(v, "fix", "in rgbf")
                    v = self.mul(v, V("int", const=15, lit=True), 16, "int")
                elif v.ty != "int":
                    self.err("rgb takes ints 0..15 (rgbf takes fix 0..1)")
                v = self.binop("min", self.binop("max", v, V("int", const=0, lit=True)), V("int", const=15, lit=True))
                if k < 2:
                    v = self.shift("<<", v, 8 - 4 * k, "int")
                parts.append(v)
            return self.binop("|", self.binop("|", parts[0], parts[1]), parts[2])
        self.err("unknown function %r" % name)

    def shift(self, op, v, n, ty):
        if v.reg is None:
            c = isa.sx(v.const, 32)
            return V(ty, const=((c << n) if op == "<<" else (c >> n)) & isa.MASK32, lit=v.lit)
        d = self.dest(v)
        self.emit("slli" if op == "<<" else "srai", "r%d" % d, "r%d" % v.reg, n, wrote=d)
        return V(ty, reg=d, temp=True)

    def mul(self, a, b, sh, ty):
        if a.reg is None and b.reg is None:
            return V(ty, const=((isa.sx(a.const, 32) * isa.sx(b.const, 32)) >> sh) & isa.MASK32)
        if sh == 0 and (a.reg is None or b.reg is None):
            k, v = (a, b) if a.reg is None else (b, a)
            c = isa.sx(k.const, 32)
            if c > 0 and c & (c - 1) == 0:
                return self.shift("<<", v, c.bit_length() - 1, ty)
        a, b = self.reg(a), self.reg(b)
        d = self.dest(a, b)
        self.emit("mul", "r%d" % d, "r%d" % a.reg, "r%d" % b.reg, sh, wrote=d)
        return V(ty, reg=d, temp=True)

    def select(self, c, a, b):
        if a.ty != b.ty:
            a, b = (self.convert(a, b.ty, "in ?:"), b) if a.lit else (a, self.convert(b, a.ty, "in ?:"))
        if c.reg is None:
            self.release(b if c.const else a)
            return a if c.const else b
        c = self.reg(c)
        if not c.bool:
            d = self.dest(c)
            self.emit("sltu", "r%d" % d, "r0", "r%d" % c.reg)
            c = V("int", reg=d, temp=True, boolean=True)
        m = self.dest(c)
        self.emit("sub", "r%d" % m, "r0", "r%d" % c.reg)            # all ones where c
        ty = a.ty
        a, b = self.reg(a), self.reg(b)
        x = self.alloc()
        self.emit("xor", "r%d" % x, "r%d" % a.reg, "r%d" % b.reg)
        self.emit("and", "r%d" % x, "r%d" % x, "r%d" % m)
        self.release(a)
        self.free.append(m)
        d = self.dest(b)
        self.emit("xor", "r%d" % d, "r%d" % b.reg, "r%d" % x, wrote=d)
        self.free.append(x)
        return V(ty, reg=d, temp=True)

    def binop(self, op, a, b):
        if op in ("<<", ">>"):
            if b.ty != "int":
                self.err("shift count must be int")
            if b.reg is None:
                return self.shift(op, a, b.const & 31, a.ty)
            a = self.reg(a)
            d = self.dest(a, b)
            self.emit("sll" if op == "<<" else "sra", "r%d" % d, "r%d" % a.reg, "r%d" % b.reg, wrote=d)
            return V(a.ty, reg=d, temp=True)
        if op == "*":
            if a.ty == "int" and b.ty == "int":
                return self.mul(a, b, 0, "int")
            if a.ty == "fix" and b.ty == "fix":
                return self.mul(a, b, 16, "fix")
            return self.mul(a, b, 0, "fix")
        if op in ("/", "%"):
            c = isa.sx(b.const, 32) if b.reg is None else 0
            if c <= 0 or c & (c - 1):
                self.err("%s only by a constant power of two" % op)
            if b.ty == "fix" and not b.lit:
                self.err("divide by an int constant")
            k = c.bit_length() - 1
            if op == "/":
                return self.shift(">>", a, k, a.ty)
            return self.binop("&", a, V(a.ty, const=c - 1, lit=True))
        if op in ("&&", "||"):
            a, b = self.boolify(a), self.boolify(b)
            if op == "&&":
                return self.boolify(self.binop("&", a, b), done=True)
            v = self.binop("|", a, b)
            v.bool = True
            return v
        # same types from here
        if a.ty != b.ty:
            if a.lit and a.ty == "int":
                a = self.convert(a, b.ty, "")
            elif b.lit and b.ty == "int":
                b = self.convert(b, a.ty, "")
            else:
                self.err("type mismatch in %s: %s and %s (use fix() or int())" % (op, a.ty, b.ty))
        ty = a.ty
        if a.reg is None and b.reg is None:
            x, y = isa.sx(a.const, 32), isa.sx(b.const, 32)
            r = {"+": x + y, "-": x - y, "&": x & y, "|": x | y, "^": x ^ y, "min": min(x, y), "max": max(x, y),
                 "==": int(x == y), "!=": int(x != y), "<": int(x < y), "<=": int(x <= y), ">": int(x > y),
                 ">=": int(x >= y)}[op]
            cmp = op in ("==", "!=", "<", "<=", ">", ">=")
            return V("int" if cmp else ty, const=r & isa.MASK32, lit=a.lit and b.lit, boolean=cmp)
        fits = lambda v: v.reg is None and -(1 << 17) <= isa.sx(v.const, 32) < (1 << 17)  # noqa: E731
        if op in ("+", "&", "|", "^", "==", "!=", "min", "max") and a.reg is None:
            a, b = b, a
        # a - b becomes addi a, -b, so for "-" it is -b that has to fit (b = -131072 doesn't)
        if op in ("+", "&", "|", "^") and fits(b) or op == "-" and fits(b) and isa.sx(b.const, 32) != -(1 << 17):
            c = isa.sx(b.const, 32)
            if op == "-":
                c = -c
            d = self.dest(a)
            mn = {"+": "addi", "-": "addi", "&": "andi", "|": "ori", "^": "xori"}[op]
            self.emit(mn, "r%d" % d, "r%d" % a.reg, c, wrote=d)
            return V(ty, reg=d, temp=True, boolean=a.bool and b.bool and op in "&|^")
        if op == "<" and fits(b):
            d = self.dest(a)
            self.emit("slti", "r%d" % d, "r%d" % a.reg, isa.sx(b.const, 32), wrote=d)
            return V("int", reg=d, temp=True, boolean=True)
        if op == ">=" and fits(b):
            d = self.dest(a)
            self.emit("slti", "r%d" % d, "r%d" % a.reg, isa.sx(b.const, 32))
            self.emit("xori", "r%d" % d, "r%d" % d, 1, wrote=d)
            return V("int", reg=d, temp=True, boolean=True)
        a = self.reg(a)
        if b.reg is None and b.const & isa.MASK32 == 0:
            rb = "r0"
            b = None
        else:
            b = self.reg(b)
            rb = "r%d" % b.reg
        ra = "r%d" % a.reg
        d = self.dest(a, b)
        rd = "r%d" % d
        if op in ("+", "-", "&", "|", "^", "min", "max"):
            self.emit({"+": "add", "-": "sub", "&": "and", "|": "or", "^": "xor", "min": "min", "max": "max"}[op],
                      rd, ra, rb, wrote=d)
            return V(ty, reg=d, temp=True, boolean=a.bool and b is not None and b.bool and op in "&|^")
        if op == "==":
            self.emit("seq", rd, ra, rb, wrote=d)
        elif op == "!=":
            self.emit("seq", rd, ra, rb)
            self.emit("xori", rd, rd, 1, wrote=d)
        elif op == "<":
            self.emit("slt", rd, ra, rb, wrote=d)
        elif op == ">":
            self.emit("slt", rd, rb, ra, wrote=d)
        elif op == "<=":
            self.emit("slt", rd, rb, ra)
            self.emit("xori", rd, rd, 1, wrote=d)
        elif op == ">=":
            self.emit("slt", rd, ra, rb)
            self.emit("xori", rd, rd, 1, wrote=d)
        else:
            self.err("unknown operator " + op)
        return V("int", reg=d, temp=True, boolean=True)

    def boolify(self, v, done=False):
        if v.bool or done and v.bool:
            return v
        if v.reg is None:
            return V("int", const=int(v.const != 0), lit=True, boolean=True)
        d = self.dest(v)
        self.emit("sltu", "r%d" % d, "r0", "r%d" % v.reg, wrote=d)
        return V("int", reg=d, temp=True, boolean=True)

    # ---- output -----------------------------------------------------------------------------
    def asm(self):
        out = []
        for c in self.code:
            if isinstance(c, list):
                out.append("%s:" % c[0])
            else:
                out.append("    %-5s %s" % (c[0], ", ".join(c[1])))
        for a in sorted(self.cdata):
            out.append(".data %d, 0x%08x" % (a, self.cdata[a]))
        return "\n".join(out) + "\n"


def compile_src(src):
    """-> (asm text, imem, cmem dict, symbols)"""
    c = Compiler(src)
    c.program()
    text = c.asm()
    imem, cmem, _ = gp_asm.assemble(text)
    return text, imem, cmem, c.syms


def main():
    src = sys.argv[1]
    out = sys.argv[sys.argv.index("-o") + 1] if "-o" in sys.argv else src.rsplit(".", 1)[0]
    try:
        text, imem, cmem, syms = compile_src(open(src).read())
    except (CompileError, gp_asm.AsmError) as e:
        sys.exit("%s: %s" % (src, e))
    open(out + ".s", "w").write(text)
    gp_asm.write_hex(out, imem, cmem)
    json.dump(syms, open(out + ".sym.json", "w"), indent=1)
    print("%s: %d instructions, %d constant words" % (src, len(imem), len(cmem)))


if __name__ == "__main__":
    main()
