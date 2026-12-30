"""The reference model, assembler and compiler on their own (no RTL).

    python3 -m pytest -q gpu/dv/test_model.py        (make -C gpu model)
"""
import os
import random

import numpy as np
import pytest

import gp_sim as S
import gp_asm
import gp_gen
import gp_ref
import gpc

isa, gp_model = S.isa, S.gp_model
M = isa.MASK32


def s32(v):
    v &= M
    return v - (1 << 32) if v >> 31 else v


def py_alu(op, a, b, sh=0):
    """the instruction set's arithmetic in plain Python (a third, independent version)."""
    a, b = a & M, b & M
    r = {"add": a + b, "sub": a - b, "and": a & b, "or": a | b, "xor": a ^ b, "sll": a << (b & 31),
         "srl": a >> (b & 31), "sra": s32(a) >> (b & 31), "slt": int(s32(a) < s32(b)), "sltu": int(a < b),
         "min": min(s32(a), s32(b)), "max": max(s32(a), s32(b)), "seq": int(a == b),
         "mul": (s32(a) * s32(b)) >> sh}[op]
    return r & M


def op_program(op, A, B, sh=0, imm=False):
    """thread result = op(A + lane * 977, B - lane * 31013) (or op with the immediate B);
    frame t shows bits 12t + 11 .. 12t of it (t = 0, 1, 2)."""
    L = ["    spr r1, lane", "    li r2, %d" % s32(A), "    li r3, 977", "    mul r3, r3, r1", "    add r2, r2, r3",
         "    li r4, %d" % s32(B), "    li r5, 31013", "    mul r5, r5, r1", "    sub r4, r4, r5"]
    if imm:
        L.append("    %s r6, r2, %d" % (op, B))
    elif op == "mul":
        L.append("    mul r6, r2, r4, %d" % sh)
    else:
        L.append("    %s r6, r2, r4" % op)
    L += ["    spr r7, t", "    li r8, 12", "    mul r7, r7, r8", "    srl r6, r6, r7", "    pix r6", "    exit"]
    return "\n".join(L) + "\n"


def op_expect(op, A, B, sh=0, imm=False):
    out = []
    for lane in range(16):
        a = (A + lane * 977) & M
        if imm:
            bb = B & M
            base = op[:-1] if op not in ("slti",) else "slt"
            if op == "slti":
                r = int(s32(a) < B)
            elif op in ("slli", "srli", "srai"):
                r = py_alu(op[:-1], a, B & 31)
            else:
                r = py_alu(base, a, bb)
        else:
            r = py_alu(op, a, (B - lane * 31013) & M, sh)
        out.append(r)
    return out


ALU_CASES = []
_r = random.Random(7)
for _op in ["add", "sub", "and", "or", "xor", "sll", "srl", "sra", "slt", "sltu", "min", "max", "seq"]:
    for _ in range(3):
        ALU_CASES.append((_op, _r.randrange(1 << 32), _r.randrange(1 << 32), 0, False))
    ALU_CASES.append((_op, 0x80000000, 0x7FFFFFFF, 0, False))
for _sh in (0, 1, 16, 25, 31):
    ALU_CASES.append(("mul", _r.randrange(1 << 32), _r.randrange(1 << 32), _sh, False))
ALU_CASES.append(("mul", 0x80000000, 0x80000000, 31, False))
for _op in ["addi", "andi", "ori", "xori", "slti"]:
    for _ in range(2):
        ALU_CASES.append((_op, _r.randrange(1 << 32), _r.randrange(-(1 << 17), 1 << 17), 0, True))
for _op in ["slli", "srli", "srai"]:
    ALU_CASES.append((_op, 0x87654321, _r.randrange(32), 0, True))


def alu_frames(case):
    op, A, B, sh, imm = case
    im, cm, _ = gp_asm.assemble(op_program(op, A, B, sh, imm))
    return im, cm, [(t, 0, 0) for t in range(3)]


def combine(pics):
    """three 12-bit slices (frames t = 0, 1, 2) of each lane's result -> 32-bit values (row 0)."""
    return [(int(pics[0][0, i]) | int(pics[1][0, i]) << 12 | int(pics[2][0, i]) << 24) & M for i in range(16)]


@pytest.mark.parametrize("case", ALU_CASES, ids=lambda c: "%s_%x" % (c[0], c[1] & 0xFFFF))
def test_alu_model(case):
    """Every arithmetic instruction in the model == plain Python, 16 lanes, 32 bits."""
    im, cm, fr = alu_frames(case)
    res = S.model_frames(im, cm, fr, w=16, h=1)
    assert combine([p for _, p in res]) == op_expect(*case)


def test_assembler_disassembler():
    """Every instruction form assembles to its fields; disassembly reads them back."""
    text = """
    add r1, r2, r3
    mul r4, r5, r6, 17
    addi r7, r8, -131072
    slti r9, r10, 131071
    lui r11, 0x3fffff
    ld r12, -5(r13)
    spr r14, height
    pix r15
    bnz r3, 2047, 5
    exit
    """
    im, _, _ = gp_asm.assemble(text)
    want = ["add r1, r2, r3", "mul r4, r5, r6, 17", "addi r7, r8, -131072", "slti r9, r10, 131071",
            "lui r11, 0x3fffff", "ld r12, -5(r13)", "spr r14, 8", "pix r15", "bnz r3, 2047, 5", "exit"]
    assert [isa.disasm(w) for w in im] == want
    for v in (0, 1, -1, 131071, -131072, 131072, 0x12345678, -0x12345678, 0x400, 0xFFFFFC00):
        im, _, _ = gp_asm.assemble("li r1, %d\npix r1\nexit\n" % v)
        assert len(im) == (3 if -(1 << 17) <= v < (1 << 17) else (4 if v & 1023 else 3)), v
    with pytest.raises(gp_asm.AsmError):
        gp_asm.assemble("add r1, r2, r16\n")
    with pytest.raises(gp_asm.AsmError):
        gp_asm.assemble("addi r1, r2, 200000\n")
    with pytest.raises(gp_asm.AsmError):
        gp_asm.assemble("bz r1, nowhere, 0\n")


@pytest.mark.parametrize("seed", range(150))
def test_random_programs_model_vs_ref(seed):
    """Random structured programs: the warp model (shared pc, divergence stack) gives the same
    picture as running every pixel's thread on its own."""
    text = gp_gen.gen(seed, depth=3 + seed % 3)
    im, cm, _ = gp_asm.assemble(text)
    w, h = 32, 2
    g = gp_model.Gpu(im, cm, w=w, h=h)
    pic, st = g.render(t=seed, sw=seed * 77, btn=seed & 15)
    ref = gp_ref.render(im, cm, t=seed, sw=seed * 77, btn=seed & 15, w=w, h=h)
    assert st["err"] == 0
    assert (pic == ref).all(), "%d pixels differ" % (pic != ref).sum()


def test_random_programs_diverge():
    """The random programs really exercise divergence: pops happen and many instructions run
    with only some threads active."""
    pops = part = instrs = 0
    for seed in range(40):
        g = gp_model.Gpu(*gp_asm.assemble(gp_gen.gen(seed))[:2], w=32, h=2)
        tr = []
        g.trace = tr
        _, st = g.render(t=seed)
        pops += st["pops"]
        instrs += st["instrs"]
        part += sum(1 for c in tr if c[2] == "exec" and c[4] != 0xFFFF)
    assert pops > 200 and part > instrs // 5, (pops, part, instrs)


def test_stack_depth_and_overflow():
    """Eight if/else levels that really split the warp need all 16 stack entries and work;
    nine overflow: error bit 1, the warp is killed (its pixels black)."""
    for levels in (7, 8):
        im, cm, _ = gp_asm.assemble(gp_gen.deep(levels))
        pic, st = gp_model.Gpu(im, cm, w=16, h=1).render()
        assert st["err"] == 0
        assert (pic == gp_ref.render(im, cm, w=16, h=1)).all()
    im, cm, _ = gp_asm.assemble(gp_gen.deep(9))
    pic, st = gp_model.Gpu(im, cm, w=16, h=1).render()
    assert st["err"] == 2 and (pic == 0).all()


def test_undefined_opcode():
    """An undefined opcode sets error bit 0 and does nothing else."""
    im, cm, _ = gp_asm.assemble("li r1, 0x123\nnop\nnop\npix r1\nexit\n")
    im[1] = 0x0E << 26 | 1 << 22                 # opcode 0x0e, "rd" r1
    pic, st = gp_model.Gpu(im, cm, w=16, h=1).render()
    assert st["err"] == 1 and (pic == 0x123).all()


def test_timing_rules():
    """Clock counts follow the barrel: a straight-line program of n instructions on a picture
    of b blocks takes the passes the rules say."""
    for n in (1, 5, 17):
        im, cm, _ = gp_asm.assemble("nop\n" * (n - 1) + "exit\n")
        for w, h in ((16, 1), (64, 1), (32, 4), (320, 2)):
            nb = w * h // 16
            _, st = gp_model.Gpu(im, cm, w=w, h=h).render()
            # each block: launch pass, n instruction passes, finish pass (which also launches
            # the slot's next block); slots take blocks round robin
            per = n + 1
            rounds = -(-nb // 8)
            last_slot = (nb - 1) % 8
            last_finish = 8 * (rounds * per) + last_slot
            assert st["cycles"] == last_finish + gp_model.DONE_LAT, (n, w, h, st)
            assert st["instrs"] == n * nb and st["laneops"] == 16 * n * nb and st["launches"] == nb


# ---------------- compiler ------------------------------------------------------------------
def run_gsl(src, w=32, h=2, t=3, sw=0x5a, btn=5):
    text, im, cm, syms = gpc.compile_src(src)
    pic, st = gp_model.Gpu(im, cm, w=w, h=h).render(t=t, sw=sw, btn=btn)
    ref = gp_ref.render(im, cm, t=t, sw=sw, btn=btn, w=w, h=h)
    assert (pic == ref).all()
    return pic, st


def expect(fn, w=32, h=2):
    return np.array([[fn(x, y) & 0xFFF for x in range(w)] for y in range(h)])


def test_compiler_int_expressions():
    """Integer operators, precedence, constants folded or not, compares, ! && ||, ?:."""
    src = """
    int a = x * 37 - y * 5 + 3;
    int b = (a << 2) ^ (a >> 1) | 5 & a;
    int c = (a < 40) + (a <= 40) * 2 + (a > 40) * 4 + (a >= 40) * 8 + (a == 41) * 16 + (a != 41) * 32;
    int d = !(x & 1) + (x > 3 && y < 1) * 2 + (x < 2 || y > 0) * 4 + (x ? 8 : 64);
    int e = a / 4 + a % 8 - (-a / 8);
    pix(b + c * 3 + d * 5 + e * 7 + min(a, 50) + max(a, 60) + abs(a - 400) + clamp(a, 10, 100));
    """
    pic, _ = run_gsl(src)

    def f(x, y):
        a = x * 37 - y * 5 + 3
        b = (a << 2) ^ (a >> 1) | 5 & a
        c = (a < 40) + (a <= 40) * 2 + (a > 40) * 4 + (a >= 40) * 8 + (a == 41) * 16 + (a != 41) * 32
        d = int(not (x & 1)) + (x > 3 and y < 1) * 2 + (x < 2 or y > 0) * 4 + (8 if x else 64)
        e = (a >> 2) + (a & 7) - ((-a) >> 3)
        return b + c * 3 + d * 5 + e * 7 + min(a, 50) + max(a, 60) + abs(a - 400) + min(max(a, 10), 100)
    assert (pic == expect(f)).all()


def test_compiler_fixed_point_and_builtins():
    """fix arithmetic (Q16.16), int/fix conversion, frac, mulsh, sin/cos table, rgb/rgbf, specials."""
    src = """
    fix u = fix(x) * 0.25 + 1.5;
    fix v = u * u - fix(y) * 3;
    int a = int(v) + int(frac(u) * 16.0);
    int s = int(sin(fix(x) * 0.0625) * 7.0) + int(cos(0.0) * 2.0);
    int m = mulsh(x + 1000, 70000, 10);
    pix(a + s * 16 + (m & 255) * 256 + t + sw + btn + width + height + lane);
    """
    pic, _ = run_gsl(src)
    import math

    def fx(v):
        return int(v * 65536)

    def f(x, y):
        u = (x << 16) * fx(0.25) // 65536 + fx(1.5)
        u = ((x << 16) * 16384 >> 16) + 98304
        v = ((u * u) >> 16) - (y << 16) * 3
        a = (v >> 16) + (((u & 0xFFFF) * (16 << 16)) >> 32)
        ang = (x << 16) * 4096 >> 16
        k = (ang >> 7) & 511
        sn = int(round(math.sin(2 * math.pi * k / 512) * 65536))
        s = ((sn * (7 << 16)) >> 32) + ((65536 * (2 << 16)) >> 32)
        m = ((x + 1000) * 70000) >> 10
        return a + s * 16 + (m & 255) * 256 + 3 + 0x5a + 5 + 32 + 2 + (x % 16)
    assert (pic == expect(f)).all()


def test_compiler_immediate_edges():
    """Constants at the edges of the 18-bit immediate in every operator that can use one
    (a - c is addi a, -c: c = -131072 must not become addi 131072, which doesn't fit)."""
    ks = [131071, 131072, -131072, -131073, -1, 0]
    ops = ["+", "-", "&", "|", "^", "<", ">=", "==", "!="]
    terms = ["((x * 7919 - y * 104729) %s (%d))" % (op, k) for op in ops for k in ks]
    src = "int a = 0;\n" + "".join("a = (a * 3) ^ %s;\n" % e for e in terms) + "pix(a ^ (a >> 12) ^ (a >> 24));\n"
    pic, _ = run_gsl(src)

    def f(x, y):
        a = 0
        v = s32(x * 7919 - y * 104729)
        for op in ops:
            for k in ks:
                r = {"+": v + k, "-": v - k, "&": v & k, "|": v | k, "^": v ^ k, "<": int(v < k), ">=": int(v >= k),
                     "==": int(v == k), "!=": int(v != k)}[op]
                a = s32(s32(a * 3) ^ s32(r))
        return a ^ (a >> 12) ^ (a >> 24)
    assert (pic == expect(f)).all()


def test_compiler_control_flow():
    """if/else chains, nested loops with per-thread trip counts, for, return in a branch,
    uniforms and constant arrays; the loops make warps diverge."""
    src = """
    uniform int base = 100;
    const int tab[8] = {1, 2, 4, 8, 16, 32, 64, 128};
    int acc = base;
    for (int i = 0; i < (x & 7); i += 1) {
        int j = 0;
        while (j < i) { acc += tab[j]; j += 1; }
        if (i == 3) acc ^= 1; else if (i == 5) acc -= 3; else acc += 1;
    }
    if (x == 13) { pix(0xabc); return; }
    if (y & 1) acc = acc * 2;
    pix(acc);
    """
    pic, st = run_gsl(src)

    def f(x, y):
        if x == 13:
            return 0xABC
        acc = 100
        for i in range(x & 7):
            for j in range(i):
                acc += 1 << j
            acc = acc ^ 1 if i == 3 else acc - 3 if i == 5 else acc + 1
        return acc * 2 if y & 1 else acc
    assert (pic == expect(f)).all()
    assert st["pops"] > 0


def test_compiler_errors():
    """Clear errors: type mixing, unknown names, too many registers, nesting too deep."""
    bad = {"fix a = 1.0; int b = 2; pix(a + b);": "type mismatch",
           "pix(q);": "unknown",
           "int a = x / 3; pix(a);": "power of two",
           "fix a = 2.0; pix(sin(x));": "type mismatch"}
    for src, msg in bad.items():
        with pytest.raises(gpc.CompileError, match=msg):
            gpc.compile_src(src)
    many = "".join("int v%d = x + %d;\n" % (i, i) for i in range(16)) + "pix(v0);"
    with pytest.raises(gpc.CompileError, match="registers"):
        gpc.compile_src(many)
    deep = "int a = 0;\n" + "if (x & 1) { a += 1; } else {\n" * 9 + "a = 5;" + "}\n" * 9 + "pix(a);"
    with pytest.raises(gpc.CompileError, match="nested too deep"):
        gpc.compile_src(deep)
    ok = "int a = 0;\n" + "if (x & 1) { a += 1; } else {\n" * 8 + "a = 5;" + "}\n" * 8 + "pix(a);"
    gpc.compile_src(ok)


def test_demo_model_vs_ref():
    """The board demo's effects on a window: warp model == per-thread model."""
    _, im, cm, _ = gpc.compile_src(open(os.path.join(S.ROOT, "shaders", "demo.gsl")).read())
    for sw in range(7):
        pic, st = gp_model.Gpu(im, cm, w=32, h=2).render(t=40 + sw, sw=sw)
        ref = gp_ref.render(im, cm, t=40 + sw, sw=sw, w=32, h=2)
        assert (pic == ref).all(), sw


def test_committed_demo_hex_is_current():
    """gpu/mem/demo.*.hex (the board's power-up program) == compiling shaders/demo.gsl now."""
    _, im, cm, _ = gpc.compile_src(open(os.path.join(S.ROOT, "shaders", "demo.gsl")).read())
    assert S.gp_model.load_hex(os.path.join(S.MEM, "demo.imem.hex")) == im
    c = S.gp_model.load_hex(os.path.join(S.MEM, "demo.cmem.hex"))
    assert c == [cm.get(a, 0) for a in range(isa.CMEM)]
