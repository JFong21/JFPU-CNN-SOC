"""Random GPU programs for testing: structured control flow (nested if/else, loops whose trip
count differs per thread, early exits, shared join points) around random arithmetic, so the
warps diverge in many different ways.

    text = gen(seed, depth=3)       -> assembly text (every register written before use)
"""
import random

import gp_isa as isa

ALU_R = ["add", "sub", "and", "or", "xor", "sll", "srl", "sra", "slt", "sltu", "min", "max", "seq", "mul"]
ALU_I = ["addi", "andi", "ori", "xori", "slli", "srli", "srai", "slti"]
DATA = list(range(1, 12))          # r1..r11 data; r12..r15 loop counters (one per loop level)


class Gen:
    def __init__(self, seed, depth, exits=True, warp_spr=False, max_len=1500):
        self.r = random.Random(seed)
        self.depth = depth
        self.exits = exits
        self.warp_spr = warp_spr
        self.out = []
        self.nl = 0
        self.max_len = max_len

    def lab(self):
        self.nl += 1
        return "L%d" % self.nl

    def e(self, s):
        self.out.append("    " + s)

    def reg(self):
        return "r%d" % self.r.choice(DATA + [0])

    def dreg(self):
        return "r%d" % self.r.choice(DATA)

    def arith(self):
        r = self.r
        k = r.random()
        if k < 0.45:
            op = r.choice(ALU_R)
            if op == "mul":
                self.e("mul %s, %s, %s, %d" % (self.dreg(), self.reg(), self.reg(), r.randrange(32)))
            else:
                self.e("%s %s, %s, %s" % (op, self.dreg(), self.reg(), self.reg()))
        elif k < 0.75:
            op = r.choice(ALU_I)
            imm = r.randrange(32) if op in ("slli", "srli", "srai") else r.randrange(-(1 << 17), 1 << 17)
            self.e("%s %s, %s, %d" % (op, self.dreg(), self.reg(), imm))
        elif k < 0.82:
            self.e("lui %s, 0x%x" % (self.dreg(), r.randrange(1 << 22)))
        elif k < 0.90:
            self.e("ld %s, %d(%s)" % (self.dreg(), r.randrange(-2000, 2000), self.reg()))
        elif k < 0.96:
            names = ["x", "y", "t", "sw", "btn", "lane", "width", "height"] + (["warp"] if self.warp_spr else [])
            self.e("spr %s, %s" % (self.dreg(), r.choice(names + ["12"])))
        else:
            self.e("pix %s" % self.reg())

    def cond_reg(self):
        """a register that is zero for some threads and not for others (most of the time)."""
        r = self.r
        c = self.dreg()
        k = r.random()
        if k < 0.4:
            self.e("andi %s, %s, %d" % (c, r.choice(["r1", "r2", "r3"]), 1 << r.randrange(4)))
        elif k < 0.7:
            self.e("slti %s, %s, %d" % (c, self.reg(), r.randrange(-50, 50)))
        elif k < 0.85:
            self.e("andi %s, %s, %d" % (c, self.reg(), r.choice([1, 3, 7, 0x100])))
        else:
            pass                      # whatever the register holds
        return c

    def block(self, d, n, loop_level):
        for _ in range(n):
            if len(self.out) > self.max_len:
                return
            k = self.r.random()
            if d < self.depth and k < 0.22:
                self.if_stmt(d, loop_level)
            elif d < self.depth and k < 0.32 and loop_level < 4:
                self.loop(d, loop_level)
            elif self.exits and k < 0.34:
                self.e("exit")
            else:
                self.arith()

    def if_stmt(self, d, ll):
        r = self.r
        c = self.cond_reg()
        op = r.choice(["bz", "bnz"])
        end, els = self.lab(), self.lab()
        shape = r.random()
        if shape < 0.45:                                   # if / else
            self.e("%s %s, %s, %s" % (op, c, els, end))
            self.block(d + 1, r.randrange(0, 4), ll)
            self.e("j %s" % end)
            self.out.append("%s:" % els)
            self.block(d + 1, r.randrange(0, 4), ll)
            self.out.append("%s:" % end)
        elif shape < 0.85:                                 # if, no else (taken path goes to the join)
            self.e("%s %s, %s, %s" % (op, c, end, end))
            self.block(d + 1, r.randrange(0, 5), ll)
            self.out.append("%s:" % end)
        else:                                              # if at the very end of an outer if: shared join
            self.e("%s %s, %s, %s" % (op, c, end, end))
            self.block(d + 1, r.randrange(0, 3), ll)
            inner = self.lab()
            c2 = self.cond_reg()
            self.e("%s %s, %s, %s" % (r.choice(["bz", "bnz"]), c2, end, end))
            self.block(d + 1, r.randrange(0, 3), ll)
            self.out.append("%s:" % end)
            del inner

    def loop(self, d, ll):
        r = self.r
        cnt = "r%d" % (12 + ll)
        top, out = self.lab(), self.lab()
        # trip count 0..7 from a thread-dependent value
        self.e("andi %s, %s, %d" % (cnt, r.choice(["r1", "r2", "r3", self.dreg()]), r.choice([3, 7])))
        self.out.append("%s:" % top)
        self.e("bz %s, %s, %s" % (cnt, out, out))
        self.block(d + 1, r.randrange(1, 4), ll + 1)
        if r.random() < 0.3:                               # a data-dependent early way out
            c = self.cond_reg()
            skip = self.lab()
            self.e("bnz %s, %s, %s" % (c, skip, skip))
            self.e("mv %s, r0" % cnt)
            self.e("addi %s, %s, 1" % (cnt, cnt))
            self.out.append("%s:" % skip)
        self.e("addi %s, %s, -1" % (cnt, cnt))
        self.e("j %s" % top)
        self.out.append("%s:" % out)


def gen(seed, depth=3, exits=True, warp_spr=False, n=12):
    g = Gen(seed, depth, exits, warp_spr)
    g.e("spr r1, x")
    g.e("spr r2, y")
    g.e("spr r3, lane")
    g.e("xor r3, r3, r2")
    for k in range(4, 16):
        g.e("li r%d, %d" % (k, g.r.randrange(-(1 << 31), 1 << 31)))
    g.e("add r4, r4, r1")
    g.e("mul r5, r5, r2, 3")
    g.block(0, n, 0)
    g.e("pix r%d" % g.r.choice(DATA))
    g.e("exit")
    data = ".data 0, " + ", ".join(str(g.r.randrange(1 << 32)) for _ in range(64))
    return "\n".join(g.out + [data]) + "\n"


def deep(levels):
    """if/else nested `levels` deep; level k sends lane k down the else path, so every level
    really splits the warp: needs 2 * levels stack entries (overflow past DEPTH / 2 levels)."""
    out = ["    spr r1, lane", "    mv r4, r0"]
    for k in range(levels):
        out.append("    xori r3, r1, %d" % k)
        out.append("    bz r3, E%d, J%d" % (k, k))
        out.append("    addi r4, r4, %d" % (k + 1))
    out.append("    pix r4")
    for k in reversed(range(levels)):
        out.append("    j J%d" % k)
        out.append("E%d:" % k)
        out.append("    addi r4, r4, %d" % (100 + k))
        out.append("    pix r4")
        out.append("J%d:" % k)
    out.append("    addi r4, r4, 1000")
    out.append("    pix r4")
    out.append("    exit")
    return "\n".join(out) + "\n"
