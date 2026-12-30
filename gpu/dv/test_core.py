"""gp_core (the shader core) in Verilator against the model: every picture pixel for pixel and
every frame's clock count, instruction count, lane-instruction count, pops and error bits.

    python3 -m pytest -q gpu/dv/test_core.py        (make -C gpu test)
"""
import os

import pytest

import gp_sim as S
import gp_asm
import gp_gen
from test_model import ALU_CASES, alu_frames, combine, op_expect

STATS = ("cycles", "instrs", "laneops", "pops", "err")


def same(rtl, mod, what=""):
    assert len(rtl) == len(mod)
    for k, ((sr, pr), (sm, pm)) in enumerate(zip(rtl, mod)):
        assert {s: sr[s] for s in STATS} == {s: sm[s] for s in STATS}, "%s frame %d" % (what, k)
        bad = (pr != pm)
        assert not bad.any(), "%s frame %d: %d pixels differ" % (what, k, bad.sum())


def multi(progs, w=64, h=8, tag="multi"):
    """Several programs in one simulation: load, frames, load the next... -> per program results."""
    lines, counts = [], []
    for im, cm, frames in progs:
        lines += S.load_lines(im, cm) + ["F %x %x %x" % f for f in frames]
        counts.append(len(frames))
    _, out = S.run(S.core_exe(w, h), lines, tag)
    res = S.parse_frames(out, w, h)
    k, per = 0, []
    for n in counts:
        per.append(res[k:k + n])
        k += n
    return per


def test_alu_rtl():
    """Every arithmetic instruction, 16 lanes, all 32 result bits: RTL == model == Python."""
    progs = [alu_frames(c) for c in ALU_CASES]
    per = multi(progs, w=16, h=1, tag="alu")
    for case, (im, cm, fr), rtl in zip(ALU_CASES, progs, per):
        same(rtl, S.model_frames(im, cm, fr, w=16, h=1), case[0])
        assert combine([p for _, p in rtl]) == op_expect(*case), case


@pytest.mark.parametrize("part", range(4))
def test_random_programs(part):
    """60 random programs (nested branches, per-thread loop counts, early exits, shared join
    points, every instruction, the warp-slot register) on 64 x 8: RTL == model, clock exact."""
    progs = []
    for seed in range(part * 15, part * 15 + 15):
        im, cm, _ = gp_asm.assemble(gp_gen.gen(1000 + seed, depth=2 + seed % 4, warp_spr=True))
        progs.append((im, cm, [(seed, seed * 1234, seed & 15), (seed + 1, 0xFFFF, 0)]))
    per = multi(progs, tag="rand%d" % part)
    for k, ((im, cm, fr), rtl) in enumerate(zip(progs, per)):
        same(rtl, S.model_frames(im, cm, fr), "program %d" % k)


def test_odd_sizes_and_reuse():
    """Pictures of 1 block, of fewer blocks than warp slots, and a tall one; programs loaded
    one after the other (registers and leftover instructions from the last one stay)."""
    for w, h in ((16, 1), (48, 1), (16, 40), (320, 2)):
        progs = []
        for seed in range(3):
            im, cm, _ = gp_asm.assemble(gp_gen.gen(77 + seed, warp_spr=True))
            progs.append((im, cm, [(seed, 0, 0)]))
        per = multi(progs, w=w, h=h, tag="size_%dx%d" % (w, h))
        for (im, cm, fr), rtl in zip(progs, per):
            same(rtl, S.model_frames(im, cm, fr, w=w, h=h), "%dx%d" % (w, h))


def test_stack_full_and_overflow():
    """16 stack entries in use (8 real if/else levels) work; 9 levels: error bit 1, warp
    killed (black), the rest of the frame as the model says."""
    progs = []
    for lv in (8, 9):
        im, cm, _ = gp_asm.assemble(gp_gen.deep(lv))
        progs.append((im, cm, [(0, 0, 0)]))
    per = multi(progs, w=32, h=2, tag="deep")
    for (im, cm, fr), rtl in zip(progs, per):
        same(rtl, S.model_frames(im, cm, fr, w=32, h=2))
    assert per[0][0][0]["err"] == 0 and per[1][0][0]["err"] == 2


def test_undefined_opcodes():
    """Opcodes 0x0e 0x0f 0x18-0x1b 0x23-0x3f: error bit 0, nothing written; the next frame
    clears the bit (a frame start clears errors)."""
    progs = []
    for op in (0x0E, 0x0F, 0x18, 0x1B, 0x23, 0x3F):
        im, cm, _ = gp_asm.assemble("li r1, 0x123\nnop\npix r1\nexit\n")
        im[1] = op << 26 | 1 << 22 | 2 << 18
        progs.append((im, cm, [(0, 0, 0)]))
    clean = gp_asm.assemble("li r1, 0x456\npix r1\nexit\n")
    progs.append((clean[0], clean[1], [(0, 0, 0)]))
    per = multi(progs, w=16, h=1, tag="illegal")
    for (im, cm, fr), rtl in zip(progs, per):
        same(rtl, S.model_frames(im, cm, fr, w=16, h=1))
    assert [p[0][0]["err"] for p in per] == [1] * 6 + [0]


def test_stop_mid_frame():
    """A frame stopped part-way (the loader's halt) leaves nothing running; the next frame
    from the start is exact (registers left by the stopped frame don't matter to it)."""
    im, cm, _ = gp_asm.assemble(gp_gen.gen(5, warp_spr=True))
    lines = S.load_lines(im, cm)
    for n in (1, 3, 7, 50, 333):
        lines += ["X 0 %x" % n, "F 1 0 0"]
    _, out = S.run(S.core_exe(64, 8), lines, "stop")
    res = S.parse_frames(out, 64, 8)
    assert out.count("X") == 5
    ref = S.model_frames(im, cm, [(1, 0, 0)])
    for r in res:
        same([r], ref)


def test_constant_writes_between_and_during():
    """Constant memory written between frames changes the next frame as in the model; a write
    during a frame to a word the program doesn't read changes nothing."""
    src = "uniform int k = 3;\nconst int tab[4] = {1, 2, 3, 4};\npix(k * 16 + tab[x & 3] + y);\n"
    _, im, cm, syms = S.gpc.compile_src(src)
    lines = S.load_lines(im, cm) + ["F 0 0 0", "C %x 9" % syms["k"]["addr"], "F 0 0 0",
                                    "L 0 0 0 100 3ff 77777", "C %x 2" % (syms["tab"]["addr"] + 1), "F 0 0 0"]
    _, out = S.run(S.core_exe(32, 2), lines, "cwrite")
    res = S.parse_frames(out, 32, 2)
    cm1 = dict(cm)
    cm1[syms["k"]["addr"]] = 9
    cm2 = dict(cm1)
    cm2[syms["tab"]["addr"] + 1] = 2
    exp = (S.model_frames(im, cm, [(0, 0, 0)], 32, 2) + S.model_frames(im, cm1, [(0, 0, 0)] * 2, 32, 2)
           + S.model_frames(im, cm2, [(0, 0, 0)], 32, 2))
    same(res, exp)


@pytest.mark.parametrize("sw", range(7))
def test_demo_effects(sw):
    """The board demo's effects on 320 x 240: RTL == model (pictures, clocks, counts)."""
    im, cm, _ = S.compile_file("demo.gsl")
    fr = [(100 + 37 * sw, sw, 0)]
    h = 240 if sw in (0, 4, 6) else 48
    _, out = S.run(S.core_exe(320, h), S.load_lines(im, cm) + ["F %x %x %x" % f for f in fr], "demo%d" % sw)
    same(S.parse_frames(out, 320, h), S.model_frames(im, cm, fr, 320, h), "effect %d" % sw)
