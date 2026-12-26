"""RTL tests for the on-device learning engine (learn/rtl/odl.sv), against learn/model/odl_ref.py.

  python3 -m pytest -q learn/dv/test_odl.py        (make -C learn test)

Simulator: Verilator (--binary --timing). dv/tb/odl_tb.sv runs a bus script written here and logs
what it read; the checks are here:
  - every register, the weight and sample RAMs (byte selects too), labels and biases read back
  - FWD with the shipped fc weights on the golden images: exactly the accelerator's scores
  - TRAIN against the reference, weights and biases compared word for word after training:
    real features with the shipped rates, then random weights, features and rates that reach
    every corner (saturating weights and biases, LRS/BLRS = 0, u past 16.0, huge learning rates),
    and a seeded sweep of 12 more random cases
  - tied top scores: PRED is the first of them, in FWD and in TRAIN's RIGHT
  - PRED, RIGHT (the last epoch's), STEPS and CYCLES (879 clocks a step, 476 a FWD)
  - writes while BUSY are dropped, CTRL is ignored, COUNT or EPOCHS = 0 finishes at once, the
    slots wrap past the last one
ODL_VCOV=1 builds with line/toggle coverage (build/cov/*.dat).
"""
import os
import random
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
BUILD = os.path.join(HERE, "build")
sys.path.insert(0, os.path.join(ROOT, "model"))
import odl_ref as R  # noqa: E402

VCOV = os.environ.get("ODL_VCOV") == "1"
COV_MAIN = os.path.join(REPO, "beamformer", "dv", "tb", "bf_cov_main.cpp")
SRCS = [os.path.join(ROOT, "rtl", "odl.sv"), os.path.join(HERE, "tb", "odl_tb.sv")]
DEPS = SRCS

CTRL, SLOT, COUNT, EPOCHS = 0x7000, 0x7004, 0x7008, 0x700C
KM, KS, LRM, LRS, BLRM, BLRS = 0x7010, 0x7014, 0x7018, 0x701C, 0x7020, 0x7024
PRED, RIGHT, STEPS, CYCLES, ID = 0x7028, 0x702C, 0x7030, 0x7034, 0x7038
SCORE, PROB, BIAS, LABEL = 0x7040, 0x7080, 0x70C0, 0x7100
XRAM = 0x8000
C_FWD, C_TRAIN = 1, 2
ST_BUSY, ST_DONE = 1, 2
STEP_CYCLES = 879          # clocks per training step (CYCLES of a TRAIN command = steps x this)
FWD_CYCLES = 476           # a FWD command: forward + softmax, no update pass
NSLOT = 64


def build(nslot=NSLOT):
    name = "odl_s%d%s" % (nslot, "_cov" if VCOV else "")
    obj = os.path.join(BUILD, "obj_" + name)
    exe = os.path.join(obj, "Vodl_tb")
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in DEPS):
        return exe
    os.makedirs(obj, exist_ok=True)
    if VCOV:
        head = ["--cc", "--exe", "--build", COV_MAIN, "-CFLAGS", "-DVTOP=Vodl_tb -DVTOP_H=Vodl_tb.h",
                "--coverage-line", "--coverage-toggle", "--coverage-underscore"]
    else:
        head = ["--binary"]
    cmd = (["verilator"] + head + ["--timing", "-j", "0", "-O3", "--assert", "-Wno-fatal", "-Wno-lint",
           "-Wno-style", "--top-module", "odl_tb", "-GNSLOT=%d" % nslot,
           "--Mdir", obj, "-o", "Vodl_tb"] + SRCS)
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return exe


class Script:
    def __init__(self):
        self.lines = []

    def w(self, a, d):
        self.lines.append("w %x %x" % (a, d & 0xFFFFFFFF))

    def s(self, a, d, sel):
        self.lines.append("s %x %x %x" % (a, d & 0xFFFFFFFF, sel))

    def r(self, a):
        self.lines.append("r %x" % a)

    def p(self, a, mask, val):
        self.lines.append("p %x %x %x" % (a, mask, val))

    def b(self):
        self.lines.append("b")

    def idle(self, n):
        self.lines.append("i %x" % n)

    def reset(self):
        self.lines.append("x")

    # ---- engine-level helpers
    def load_w(self, W):
        for k in range(R.N_OUT):
            for i in range(R.N_IN):
                self.w(k * 0x800 + i * 4, int(W[k, i]))

    def load_b(self, B):
        for k in range(R.N_OUT):
            self.w(BIAS + 4 * k, int(B[k]))

    def load_x(self, slot, x):
        b = np.asarray(x, dtype=np.int8).astype(np.uint8).tobytes() + b"\0" * 112
        for j in range(100):
            self.w(XRAM + slot * 0x200 + 4 * j, int.from_bytes(b[4 * j:4 * j + 4], "little"))

    def rates(self, h):
        for a, v in ((KM, h.KM), (KS, h.KS), (LRM, h.LRM), (LRS, h.LRS), (BLRM, h.BLRM), (BLRS, h.BLRS)):
            self.w(a, v)

    def cmd(self, c, slot, count=1, epochs=1):
        self.w(SLOT, slot)
        self.w(COUNT, count)
        self.w(EPOCHS, epochs)
        self.w(CTRL, c)
        self.p(CTRL, ST_BUSY | ST_DONE, ST_DONE)

    def read_w(self):
        for k in range(R.N_OUT):
            for i in range(R.N_IN):
                self.r(k * 0x800 + i * 4)

    def read_out(self):
        for a in [PRED, RIGHT, STEPS, CYCLES] + [SCORE + 4 * k for k in range(10)] + \
                 [PROB + 4 * k for k in range(10)] + [BIAS + 4 * k for k in range(10)]:
            self.r(a)

    def run(self, tag, nslot=NSLOT):
        exe = build(nslot)
        os.makedirs(BUILD, exist_ok=True)
        sc = os.path.join(BUILD, tag + ".script")
        lg = os.path.join(BUILD, tag + ".log")
        open(sc, "w").write("\n".join(self.lines) + "\n")
        env = dict(os.environ)
        if VCOV:
            os.makedirs(os.path.join(BUILD, "cov"), exist_ok=True)
            env["VERILATOR_COV_FILE"] = os.path.join(BUILD, "cov", tag + ".dat")
        subprocess.run([exe, "+script=" + sc, "+log=" + lg], check=True, stdout=subprocess.DEVNULL, env=env)
        out = []
        for line in open(lg):
            f = line.split()
            out.append(int(f[2], 16) if f[0] == "r" else int(f[1]))
        return out


def s32(v):
    return v - (1 << 32) if v & 0x80000000 else v


class Out:
    """Pops what read_out / read_w logged."""

    def __init__(self, vals):
        self.v = list(vals)

    def pop(self, n=1):
        r, self.v = self.v[:n], self.v[n:]
        return r if n > 1 else r[0]

    def polls(self):
        return self.pop()

    def out(self):
        o = dict(pred=self.pop(), right=self.pop(), steps=self.pop(), cycles=self.pop())
        o["score"] = [s32(v) for v in self.pop(10)]
        o["prob"] = self.pop(10)
        o["bias"] = [s32(v) for v in self.pop(10)]
        return o

    def weights(self):
        return np.array([s32(v) for v in self.pop(4000)], dtype=np.int64).reshape(10, 400)


def shipped():
    P = np.load(os.path.join(REPO, "ml", "build", "qparams.npz"))
    W, B = R.init_from_int8(P["fc_w"], P["fc_b"])
    h = R.Hyper.from_lr(0.003, float(P["fc_s_in"]), float(P["fc_s_w"]))
    return W, B, h


def golden_feats(n=10):
    g = np.load(os.path.join(REPO, "golden", "golden.npz"))
    X = np.stack([g["img%d_conv2_pool" % i].reshape(-1) for i in range(n)]).astype(np.int8)
    return X, g["labels"][:n].astype(int), g["scores"][:n]


def ref_fwd(W, B, x, h):
    acc, score = R.forward(W, B, x)
    p, _ = R.softmax_q15(acc, h)
    return int(np.argmax(acc)), [int(v) for v in score], [int(v) for v in p]


# ---------------------------------------------------------------------------------------------

def test_exp2_table():
    """The table written out in odl.sv is the reference's EXP2, entry for entry."""
    import re
    src = open(SRCS[0]).read()
    body = src[src.index("EXP2 [256] = '{"):]
    body = body[:body.index("};")]
    vals = [int(v) for v in re.findall(r"16'd(\d+)", body)]
    assert vals == R.EXP2

def test_registers():
    s = Script()
    s.r(ID)
    s.r(CTRL)
    vals = [(SLOT, 0x2A, 0x2A), (COUNT, 0xFF, 0x7F), (EPOCHS, 0x12345, 0x2345), (KM, 0xFFFFF, 0xFFFF),
            (KS, 0x3F, 0x1F), (LRM, 0x1ABCD, 0xABCD), (LRS, 0x21, 0x01), (BLRM, 0x8001, 0x8001), (BLRS, 0x10, 0x10)]
    for a, v, _ in vals:
        s.w(a, v)
    for a, _, _ in vals:
        s.r(a)
    for k in range(10):
        s.w(BIAS + 4 * k, 0x80000000 + k * 0x01010101)
    for k in range(10):
        s.r(BIAS + 4 * k)
    for sl in (0, 1, 31, 63):
        s.w(LABEL + 4 * sl, 0x10 + (sl % 10))
    for sl in (0, 1, 31, 63):
        s.r(LABEL + 4 * sl)
    s.r(0x70E8)                   # past the biases: 0
    s.r(0x7FFC)                   # unused register space: 0
    o = s.run("regs")
    assert o[0] == 0x4F444C31
    assert o[1] == 0               # idle, not done
    o = o[2:]
    assert o[:9] == [m for _, _, m in vals]
    assert o[9:19] == [(0x80000000 + k * 0x01010101) & 0xFFFFFFFF for k in range(10)]
    assert o[19:23] == [sl % 10 for sl in (0, 1, 31, 63)]
    assert o[23:] == [0, 0]


def test_rams():
    rnd = random.Random(1)
    s = Script()
    W = np.array([[rnd.randrange(-32768, 32768) for _ in range(400)] for _ in range(10)])
    s.load_w(W)
    s.read_w()
    words = {}
    for sl in (0, 5, 63):
        for j in range(128):
            v = rnd.getrandbits(32)
            words[(sl, j)] = v
            s.w(XRAM + sl * 0x200 + 4 * j, v)
    # byte and half-word writes
    s.s(XRAM + 5 * 0x200 + 8, 0xAABBCCDD, 0b0010)
    s.s(XRAM + 5 * 0x200 + 12, 0x11223344, 0b1100)
    v = words[(5, 2)]
    words[(5, 2)] = (v & ~0x0000FF00) | 0x0000CC00
    v = words[(5, 3)]
    words[(5, 3)] = (v & 0x0000FFFF) | 0x11220000
    for sl in (0, 5, 63):
        for j in range(128):
            s.r(XRAM + sl * 0x200 + 4 * j)
    o = Out(s.run("rams"))
    assert (o.weights() == W).all()
    for sl in (0, 5, 63):
        for j in range(128):
            assert o.pop() == words[(sl, j)], (sl, j)


def test_forward_matches_accelerator():
    """The starting weights give exactly the accelerator's fc scores, and the reference's p."""
    W, B, h = shipped()
    X, _, scores = golden_feats(10)
    s = Script()
    s.load_w(W)
    s.load_b(B)
    s.rates(h)
    for j, x in enumerate(X):
        s.load_x(j, x)
    for j in range(len(X)):
        s.cmd(C_FWD, j)
        s.read_out()
    o = Out(s.run("fwd"))
    for j, x in enumerate(X):
        o.polls()
        r = o.out()
        pred, score, prob = ref_fwd(W, B, x, h)
        assert r["score"] == [int(v) for v in scores[j]], j
        assert r["score"] == score and r["prob"] == prob and r["pred"] == pred, j
        assert r["steps"] == 1 and r["cycles"] == FWD_CYCLES
        assert r["bias"] == [int(v) for v in B]          # FWD doesn't touch the biases


def train_case(tag, W, B, X, Y, h, epochs, slot0=0, chunks=None, nslot=NSLOT):
    """Train in the RTL and the reference; compare everything. chunks: list of (count, epochs)
    commands over consecutive slot ranges, else one command over all of X."""
    s = Script()
    s.load_w(W)
    s.load_b(B)
    s.rates(h)
    for j, (x, y) in enumerate(zip(X, Y)):
        sl = (slot0 + j) % nslot
        s.load_x(sl, x)
        s.w(LABEL + 4 * sl, int(y))
    cmds = chunks or [(len(X), epochs)]
    off = 0
    for cnt, ep in cmds:
        s.cmd(C_TRAIN, (slot0 + off) % nslot, cnt, ep)
        s.read_out()
        off += cnt
    s.read_w()
    o = Out(s.run(tag, nslot))
    Wr, Br = W.copy(), B.copy()
    off = 0
    for cnt, ep in cmds:
        right = R.train(Wr, Br, X[off:off + cnt], Y[off:off + cnt], h, ep)
        o.polls()
        r = o.out()
        assert r["steps"] == cnt * ep, tag
        assert r["right"] == right[-1], (tag, r["right"], right)
        assert r["cycles"] == STEP_CYCLES * cnt * ep, (tag, r["cycles"])
        assert r["bias"] == [int(v) for v in Br], tag
        off += cnt
    Wh = o.weights()
    bad = np.argwhere(Wh != Wr)
    assert len(bad) == 0, (tag, len(bad), bad[:5], Wh[tuple(bad[0])], Wr[tuple(bad[0])])
    return Wr, Br


def last_step_check(tag, W, B, X, Y, h):
    """PRED, SCORE and PROB of a TRAIN command are the last sample's, before its update."""
    s = Script()
    s.load_w(W)
    s.load_b(B)
    s.rates(h)
    for j, (x, y) in enumerate(zip(X, Y)):
        s.load_x(j, x)
        s.w(LABEL + 4 * j, int(y))
    s.cmd(C_TRAIN, 0, len(X), 1)
    s.read_out()
    o = Out(s.run(tag))
    Wr, Br = W.copy(), B.copy()
    R.train(Wr, Br, X[:-1], Y[:-1], h, 1)
    pred, score, prob = ref_fwd(Wr, Br, X[-1], h)
    o.polls()
    r = o.out()
    assert (r["pred"], r["score"], r["prob"]) == (pred, score, prob)


def test_train_real():
    """The shipped layer, real features (golden images), the shipped rates, 3 epochs."""
    W, B, h = shipped()
    X, Y, _ = golden_feats(10)
    Y = Y.copy()
    Y[3] = (Y[3] + 1) % 10        # two wrong labels, so the gradients are big
    Y[7] = (Y[7] + 4) % 10
    train_case("train_real", W, B, X, Y, h, 3)
    last_step_check("last_real", W, B, X, Y, h)


def rand_case(rnd, n, wmax=32768, bmax=1 << 31, xmax=128):
    W = np.array([[rnd.randrange(-wmax, wmax) for _ in range(400)] for _ in range(10)], dtype=np.int64)
    B = np.array([rnd.randrange(-bmax, bmax) for _ in range(10)], dtype=np.int64)
    X = np.array([[rnd.randrange(-128 if rnd.random() < 0.3 else 0, xmax) for _ in range(400)]
                  for _ in range(n)], dtype=np.int64)
    Y = np.array([rnd.randrange(10) for _ in range(n)])
    return W, B, X, Y


def test_train_random_corners():
    rnd = random.Random(7)
    cases = [
        # (KM, KS, LRM, LRS, BLRM, BLRS): huge rates saturate W, B and gs
        ("sat", R.Hyper(65535, 31, 65535, 0, 65535, 0), dict()),
        # u always past 16.0 except the winner: p one-hot
        ("hot", R.Hyper(65535, 0, 3000, 12, 3000, 12), dict()),
        # every logit equal-ish: KM = 0, p = 1/10 each
        ("flat", R.Hyper(0, 0, 1855, 16, 2853, 16), dict()),
        # mid rates, small weights, d clamp to 2^24 - 1 with big biases
        ("mid", R.Hyper(52123, 26, 20000, 14, 40000, 10), dict(wmax=300)),
        ("tiny", R.Hyper(1, 31, 1, 31, 1, 31), dict(xmax=4)),
    ]
    for tag, h, kw in cases:
        W, B, X, Y = rand_case(rnd, 6, **kw)
        train_case("rand_" + tag, W, B, X, Y, h, 2)


def test_slots_wrap_and_chunks():
    """Slots 62, 63, 0, 1, 2 in one command; then two commands back to back; then NSLOT = 8."""
    rnd = random.Random(3)
    W, B, X, Y = rand_case(rnd, 5, wmax=4000, bmax=1 << 20)
    _, _, h = shipped()
    h = R.Hyper(h.KM, h.KS, 9000, 16, 9000, 16)
    train_case("wrap", W, B, X, Y, h, 2, slot0=62)
    train_case("chunks", W, B, X, Y, h, 0, chunks=[(2, 3), (3, 1)])
    train_case("nslot8", W, B, X, Y, h, 2, slot0=6, nslot=8)


def test_busy_and_empty_commands():
    W, B, h = shipped()
    X, Y, _ = golden_feats(2)
    s = Script()
    s.load_w(W)
    s.load_b(B)
    s.rates(h)
    for j in range(2):
        s.load_x(j, X[j])
        s.w(LABEL + 4 * j, int(Y[j]))
    # COUNT = 0 and EPOCHS = 0: done at once, nothing changes
    s.w(COUNT, 0)
    s.w(CTRL, C_TRAIN)
    s.p(CTRL, ST_BUSY | ST_DONE, ST_DONE)
    s.r(STEPS)
    s.w(COUNT, 2)
    s.w(EPOCHS, 0)
    s.w(CTRL, C_TRAIN)
    s.p(CTRL, ST_BUSY | ST_DONE, ST_DONE)
    s.r(STEPS)
    s.r(CYCLES)
    # a real command, and writes into everything while it runs
    s.w(SLOT, 0)
    s.w(COUNT, 2)
    s.w(EPOCHS, 1)
    s.w(CTRL, C_TRAIN)
    s.b()
    s.w(CTRL, C_FWD)                          # ignored
    s.w(SLOT, 1)
    s.w(KM, 7)
    s.w(LABEL, 9)
    s.w(BIAS, 12345)
    s.w(0x0, 0x1234)                          # W[0][0]
    s.w(XRAM, 0x7F7F7F7F)                     # slot 0's first word
    s.r(CTRL)
    s.p(CTRL, ST_BUSY | ST_DONE, ST_DONE)
    s.b()
    s.r(SLOT)
    s.r(KM)
    s.r(LABEL)
    s.r(XRAM)
    s.read_out()
    s.read_w()
    o = Out(s.run("busy"))
    o.polls()
    assert o.pop() == 0
    o.polls()
    assert o.pop() == 0
    assert o.pop() == 1                        # CYCLES: one clock to finish
    assert o.pop() == 1                        # busy right after CTRL
    assert o.pop() & ST_BUSY                   # STATUS while running
    o.polls()
    assert o.pop() == 0                        # not busy after DONE
    assert o.pop() == 0 and o.pop() == h.KM and o.pop() == Y[0]
    assert o.pop() == int.from_bytes(X[0][:4].astype(np.uint8).tobytes(), "little")
    Wr, Br = W.copy(), B.copy()
    R.train(Wr, Br, X, Y, h, 1)
    r = o.out()
    assert r["steps"] == 2 and r["bias"] == [int(v) for v in Br]
    assert (o.weights() == Wr).all()


def test_reset_mid_command():
    """A reset while BUSY leaves the engine idle and accepting commands."""
    W, B, h = shipped()
    X, Y, _ = golden_feats(1)
    s = Script()
    s.load_w(W)
    s.load_b(B)
    s.rates(h)
    s.load_x(0, X[0])
    s.w(EPOCHS, 50)
    s.w(CTRL, C_TRAIN)
    s.idle(700)
    s.reset()
    s.b()
    s.r(CTRL)
    s.rates(h)
    s.load_b(B)
    s.cmd(C_FWD, 0)
    s.r(STEPS)
    o = s.run("reset")
    assert o[0] == 0 and o[1] == 0
    assert o[3] == 1


def test_ties():
    """Equal top scores: the prediction is the first of them (odl_ref's argmax), in FWD and in
    TRAIN's RIGHT count. Random weights almost never tie, so this needs its own case."""
    _, _, h = shipped()
    W = np.zeros((10, 400), dtype=np.int64)
    X = np.zeros((3, 400), dtype=np.int64)
    X[:, :8] = 5
    s = Script()
    s.load_w(W)
    s.rates(h)
    for j in range(3):
        s.load_x(j, X[j])
    cases = [[0] * 10, [0, 0, 0, 900, 0, 0, 0, 900, 0, 0], [-5, 7, 7, 7, 7, 7, 7, 7, 7, 7]]
    for j, b in enumerate(cases):
        s.load_b(b)
        s.cmd(C_FWD, j)
        s.read_out()
    o = Out(s.run("ties"))
    for j, b in enumerate(cases):
        o.polls()
        r = o.out()
        pred, score, prob = ref_fwd(W, np.array(b, dtype=np.int64), X[j], h)
        assert r["pred"] == pred == [0, 3, 1][j], (j, r["pred"], pred)
        assert r["score"] == score and r["prob"] == prob
    # TRAIN: two samples labelled 7 on a 3/7 tie; the first is counted wrong (predicted 3)
    B = np.array(cases[1], dtype=np.int64)
    train_case("ties_train", W, B, X[:2], np.array([7, 3]), h, 1)


def test_random_sweep():
    """More random layers, features, rates, slot positions and epochs than the corner cases above,
    every weight and bias against the reference after training."""
    rnd = random.Random(2026)
    for c in range(12):
        h = R.Hyper(rnd.choice([0, 1, rnd.randrange(65536), 65535, 52123]), rnd.randrange(32),
                    rnd.choice([0, 1, rnd.randrange(65536), 65535, 1855]), rnd.randrange(32),
                    rnd.choice([0, 1, rnd.randrange(65536), 65535, 2853]), rnd.randrange(32))
        kw = rnd.choice([{}, dict(wmax=300), dict(wmax=4000, bmax=1 << 20), dict(xmax=4), dict(bmax=8)])
        W, B, X, Y = rand_case(rnd, rnd.randrange(1, 9), **kw)
        if rnd.random() < 0.2:
            X[0][:] = -128
        if rnd.random() < 0.2:
            X[-1][:] = 127
        train_case("sweep%d" % c, W, B, X, Y, h, rnd.randrange(1, 4), slot0=rnd.randrange(NSLOT))
