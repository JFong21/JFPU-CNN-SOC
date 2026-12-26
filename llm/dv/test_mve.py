"""RTL tests for the matrix-vector engine (llm/rtl/mve.sv), against the model in this file.

  python3 -m pytest -q llm/dv/test_mve.py          (make -C llm test)

Simulator: Verilator (--binary --timing). dv/tb/mve_tb.sv runs mve with the DDR2 bridge and the
MIG model from a command file written here; the checks are here: every Y word, DDR2 after STOREs,
the error flag, the counters. MVE_VCOV=1 builds with line/toggle coverage (build/cov/*.dat).
"""
import os
import random
import subprocess

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
BUILD = os.path.join(HERE, "build")
RTL = [os.path.join(ROOT, l.strip()) for l in open(os.path.join(ROOT, "rtl", "llm.f")) if l.strip()]
DDR = [os.path.join(REPO, "rtl", "ddr", f) for f in ("async_fifo.sv", "ddr_bridge.sv", "mig_ui_model.sv")]
VCOV = os.environ.get("MVE_VCOV") == "1"
COV_MAIN = os.path.join(REPO, "beamformer", "dv", "tb", "bf_cov_main.cpp")

CTRL, OP, BASE, STRIDE, ROWS, COLS, XOFF, YOFF = 0x00, 0x04, 0x08, 0x0C, 0x10, 0x14, 0x18, 0x1C
CYCLES, WAIT, TOTAL, BEATS = 0x20, 0x24, 0x28, 0x2C
AM, SCFG, MOFF, MAXABS = 0x30, 0x34, 0x38, 0x3C
XBUF, YBUF, MBUF = 0x2000, 0x4000, 0x8000
MB = 8192
ST_BUSY, ST_CALIB, ST_ERR = 1, 2, 4
XB, YN = 4096, 1024
MEM_AW = 16
DDR_BYTES = 16 << MEM_AW


def build(stall=0, maxf=48):
    name = "mve_s%d_f%d%s" % (stall, maxf, "_cov" if VCOV else "")
    obj = os.path.join(BUILD, "obj_" + name)
    exe = os.path.join(obj, "Vmve_tb")
    srcs = RTL + DDR + [os.path.join(HERE, "tb", "mve_tb.sv")]
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in srcs):
        return exe
    os.makedirs(obj, exist_ok=True)
    if VCOV:
        head = ["--cc", "--exe", "--build", COV_MAIN, "-CFLAGS", "-DVTOP=Vmve_tb -DVTOP_H=Vmve_tb.h",
                "--coverage-line", "--coverage-toggle", "--coverage-underscore"]
    else:
        head = ["--binary"]
    cmd = (["verilator"] + head + ["--timing", "-j", "0", "-O3", "--assert", "-Wno-fatal", "-Wno-lint",
           "-Wno-style", "-Wno-TIMESCALEMOD", "--top-module", "mve_tb", "--Mdir", obj, "-o", "Vmve_tb",
           "-GSTALL_PCT=%d" % stall, "-GMAXF=%d" % maxf, "-GMEM_AW=%d" % MEM_AW] + srcs)
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return exe


class Model:
    """The engine as the CPU sees it: DDR2 bytes, the X buffer, the Y buffer."""

    def __init__(self, ddr):
        self.ddr = ddr.copy()
        self.x = np.zeros(XB, np.uint8)
        self.m = np.zeros(MB, np.int64)
        self.am, self.k, self.scale, self.relu, self.moff = 0, 1, 0, 0, 0
        self.maxabs = 0
        self.y = np.zeros(YN, np.int64)
        self.expect = []            # (row, value) of every Y read, in order, as the model had it then

    @staticmethod
    def s32(v):
        v &= 0xFFFFFFFF
        return v - (1 << 32) if v >> 31 else v

    def requant(self, acc, mult):
        """fw/llm_model.h llm_requant, in 32-bit arithmetic"""
        a = self.s32(acc << 7)
        c = self.s32((self.am * mult) << 1)
        h = (a * c) >> 32
        return self.s32(h + (1 << (self.k - 1))) >> self.k

    def matvec(self, base, stride, rows, cols, xoff, yoff):
        x = self.x[xoff:xoff + cols].view(np.int8).astype(np.int64)
        self.maxabs = 0
        for r in range(rows):
            a = base + r * stride
            w = self.ddr[a:a + cols].view(np.int8).astype(np.int64)
            v = int(w @ x)
            if self.scale:
                v = self.requant(v, int(self.m[self.moff + r]))
            if self.relu and v < 0:
                v = 0
            self.y[yoff + r] = v
            self.maxabs = max(self.maxabs, abs(v))

    def store(self, base, stride, n, xoff):
        for i in range(n):
            self.ddr[base + i * stride] = self.x[xoff + i]


class Cmds:
    def __init__(self, model):
        self.lines = []
        self.m = model

    def w(self, a, d, sel=0xF):
        self.lines.append("W %x %x %x" % (a, d & 0xFFFFFFFF, sel))

    def poll(self, a, m, v):
        self.lines.append("P %x %x %x" % (a, m, v))

    def log(self, a):
        self.lines.append("L %x" % a)

    def x_bytes(self, off, data):
        """write bytes into the X buffer with word, half-word and byte stores"""
        data = np.asarray(data, np.uint8)
        self.m.x[off:off + len(data)] = data
        i = 0
        while i < len(data):
            a = off + i
            if a % 4 == 0 and len(data) - i >= 4:
                v = int(data[i]) | int(data[i + 1]) << 8 | int(data[i + 2]) << 16 | int(data[i + 3]) << 24
                self.w(XBUF + a, v)
                i += 4
            else:
                lane = a % 4
                self.w(XBUF + (a & ~3), int(data[i]) << (8 * lane), 1 << lane)
                i += 1

    def m_load(self, off, vals):
        """multipliers into the M buffer, two a word (off even)"""
        vals = [int(v) for v in vals]
        self.m.m[off:off + len(vals)] = vals
        for i in range(0, len(vals), 2):
            lo = vals[i] & 0xFFFF
            hi = (vals[i + 1] & 0xFFFF) if i + 1 < len(vals) else 0
            self.w(MBUF + 2 * (off + i), lo | hi << 16, 0xF if i + 1 < len(vals) else 0x3)

    def req(self, am, k, scale=1, relu=0, moff=0):
        self.w(AM, am)
        self.w(SCFG, k | scale << 8 | relu << 9)
        self.w(MOFF, moff)
        self.m.am, self.m.k, self.m.scale, self.m.relu, self.m.moff = am, k, scale, relu, moff

    def maxabs(self):
        self.log(MAXABS)
        self.m.expect.append(("max", self.m.maxabs))

    def op(self, op, base, stride, rows, cols=16, xoff=0, yoff=0, expect_err=False):
        for r, v in ((OP, op), (BASE, base), (STRIDE, stride), (ROWS, rows), (COLS, cols),
                     (XOFF, xoff), (YOFF, yoff)):
            self.w(r, v)
        self.w(CTRL, 1)
        self.poll(CTRL, ST_BUSY, 0)
        self.log(CTRL)
        if not expect_err:
            if op == 0:
                self.m.matvec(base, stride, rows, cols, xoff, yoff)
            else:
                self.m.store(base, stride, rows, xoff)

    def read_y(self, yoff, n):
        for r in range(yoff, yoff + n):
            self.log(YBUF + 4 * r)
            self.m.expect.append((r, int(self.m.y[r]) & 0xFFFFFFFF))


def ddr_hex(path, ddr):
    with open(path, "w") as f:
        for w in range(len(ddr) // 16):
            f.write(ddr[16 * w:16 * w + 16][::-1].tobytes().hex() + "\n")


def run(name, cmds, ddr, stall=0, maxf=48, dump=None):
    exe = build(stall, maxf)
    out = os.path.join(BUILD, name)
    os.makedirs(out, exist_ok=True)
    for f in os.listdir(out):
        os.remove(os.path.join(out, f))
    if dump:
        # BUSY drops when the last write is handed to the bridge; it reaches the MIG model a few
        # clocks later across the clock crossing (later reads of the engine come after it in order)
        cmds.lines.append("C 100")
        cmds.lines.append("D %x %d" % dump)
    cmds.lines.append("Q")
    cf = os.path.join(out, "cmd.txt")
    open(cf, "w").write("\n".join(cmds.lines) + "\n")
    img = os.path.join(out, "ddr.hex")
    ddr_hex(img, ddr)
    args = [exe, "+cmd=" + cf, "+out=" + out, "+ddr_image=" + img]
    if VCOV:
        os.makedirs(os.path.join(BUILD, "cov"), exist_ok=True)
        args.append("+cov=" + os.path.join(BUILD, "cov", name + ".dat"))
    subprocess.run(args, check=True, cwd=out, stdout=subprocess.DEVNULL)
    log = []
    for l in open(os.path.join(out, "log.txt")):
        p = l.split()
        log.append((int(p[1], 16), int(p[2], 16)))
    got_ddr = None
    if dump:
        words = [int(l, 16) for l in open(os.path.join(out, "ddr.txt")) if l.strip()]
        got_ddr = np.frombuffer(b"".join(w.to_bytes(16, "little") for w in words), np.uint8)
    return log, got_ddr


def check_log(log, model):
    """every read of a Y word equals what the model held at that point (log order = command order)"""
    got = [((a - YBUF) // 4, v) if a >= YBUF else ("max", v) for a, v in log if YBUF <= a < MBUF or a == MAXABS]
    assert len(got) == len(model.expect)
    for k, ((r, v), (re, exp)) in enumerate(zip(got, model.expect)):
        assert r == re
        assert v == exp & 0xFFFFFFFF, "read %d: Y[%s] = %08x, want %08x" % (k, r, v, exp & 0xFFFFFFFF)


def rand_ddr(seed, nbytes=DDR_BYTES):
    return np.random.default_rng(seed).integers(0, 256, nbytes, dtype=np.uint8)


# ---- tests -------------------------------------------------------------------------------------
def matvec_case(name, seed, n_ops, stall=0, maxf=48):
    rng = random.Random(seed)
    ddr = rand_ddr(seed)
    m = Model(ddr)
    c = Cmds(m)
    for k in range(n_ops):
        cols = 16 * rng.choice([1, 2, 8, 32, rng.randint(1, 40)])
        xoff = 16 * rng.randint(0, (XB - cols) // 16)
        rows = rng.choice([1, 2, 5, 65, rng.randint(1, 200)])
        yoff = rng.randint(0, YN - rows)
        stride = 16 * rng.choice([cols // 16, rng.randint(0, 64)])
        base = 16 * rng.randint(0, (DDR_BYTES - 16 - (rows - 1) * stride - cols) // 16)
        xs = np.array([rng.randrange(256) for _ in range(cols)], np.uint8)
        if rng.random() < 0.3:           # extremes: -128 x -128 sums
            xs[:] = rng.choice([0x80, 0x7F])
        c.x_bytes(xoff, xs)
        c.op(0, base, stride, rows, cols, xoff, yoff)
        c.read_y(yoff, rows)
    log, _ = run(name, c, ddr, stall, maxf)
    check_log(log, m)
    assert all(v & ST_ERR == 0 for a, v in log if a == CTRL)
    return log


def test_matvec_random():
    matvec_case("matvec_random", 1, 25)


def test_matvec_extremes():
    """all -128 weights times all -128 inputs over 4096 columns: the largest sum, 2^26"""
    ddr = np.full(DDR_BYTES, 0x80, np.uint8)
    ddr[4096:8192] = 0x7F
    m = Model(ddr)
    c = Cmds(m)
    c.x_bytes(0, np.full(XB, 0x80, np.uint8))
    c.op(0, 0, 4096, 2, 4096, 0, 1022)
    c.read_y(1022, 2)
    log, _ = run("matvec_extremes", c, ddr)
    check_log(log, m)
    assert m.y[1022] == 4096 * 128 * 128


def test_matvec_stall():
    """the MIG model refusing 30% of commands, and only 3 reads in flight"""
    matvec_case("matvec_stall", 2, 12, stall=30, maxf=3)


def test_matvec_one_in_flight():
    matvec_case("matvec_f1", 3, 6, stall=10, maxf=1)


def test_store_random():
    rng = random.Random(4)
    ddr = rand_ddr(4)
    m = Model(ddr)
    c = Cmds(m)
    for k in range(30):
        n = rng.choice([1, 15, 16, 17, 128, rng.randint(1, 300)])
        xoff = rng.randint(0, XB - n)
        stride = rng.choice([0, 1, 1, 2, 3, 16, 17, 128, rng.randint(1, 2000)])
        if stride * (n - 1) > 0x40000 - 2:
            stride = (0x40000 - 2) // (n - 1)
        base = rng.randint(0, 0x40000 - 1 - stride * (n - 1))
        c.x_bytes(xoff, [rng.randrange(256) for _ in range(n)])
        c.op(1, base, stride, n, 16, xoff)
    log, got = run("store_random", c, ddr, dump=(0, 0x40000 // 16))
    exp = m.ddr[:0x40000]
    bad = np.flatnonzero(got != exp)
    assert len(bad) == 0, "%d DDR2 bytes differ, first at %#x: %02x want %02x" % (
        len(bad), bad[0], got[bad[0]], exp[bad[0]])
    assert all(v & ST_ERR == 0 for a, v in log if a == CTRL)


def test_kv_cache_pattern():
    """what the firmware does per token: keys stored as rows, values as columns (stride CTX), then
    q.K over the positions so far and p.V^T, every read right behind the writes it depends on"""
    rng = random.Random(5)
    D, CTX, KB, VB = 128, 128, 0x10000, 0x20000
    ddr = rand_ddr(5)
    m = Model(ddr)
    c = Cmds(m)
    for t in range(20):
        k = [rng.randrange(256) for _ in range(D)]
        v = [rng.randrange(256) for _ in range(D)]
        c.x_bytes(0, k)
        c.op(1, KB + t * D, 1, D, 16, 0)
        c.x_bytes(D, v)
        c.op(1, VB + t, CTX, D, 16, D)
        c.x_bytes(512, [rng.randrange(256) for _ in range(D)])
        h = t % 4
        c.op(0, KB + 32 * h, D, t + 1, 32, 512 + 32 * h, 0)
        c.read_y(0, t + 1)
        n = 16 * ((t + 16) // 16)
        p = [rng.randrange(128) for _ in range(t + 1)] + [0] * (n - t - 1)
        c.x_bytes(1024, p)
        c.op(0, VB + 32 * h * CTX, CTX, 32, n, 1024, 100)
        c.read_y(100, 32)
    log, _ = run("kv_pattern", c, ddr, stall=5)
    check_log(log, m)


def test_bad_config():
    """each rule broken once: ERR set, nothing run, Y untouched; the next good GO clears ERR"""
    ddr = rand_ddr(6)
    m = Model(ddr)
    c = Cmds(m)
    c.x_bytes(0, list(range(64)))
    c.op(0, 0, 16, 4, 16, 0, 0)
    bad = [dict(base=8), dict(stride=24), dict(xoff=4), dict(cols=24), dict(cols=0), dict(cols=4112),
           dict(xoff=4096 - 16 + 16 - 32, cols=48), dict(rows=0), dict(rows=1025), dict(yoff=1021, rows=4)]
    for b in bad:
        a = dict(base=0x100, stride=16, rows=4, cols=16, xoff=0, yoff=0)
        a.update(b)
        c.op(0, a["base"], a["stride"], a["rows"], a["cols"], a["xoff"], a["yoff"], expect_err=True)
    c.op(1, 0x100, 1, 0, 16, 0, expect_err=True)           # STORE of no bytes
    c.op(1, 0x100, 1, 17, 16, 4080, expect_err=True)       # past the X buffer
    c.read_y(0, 4)
    c.op(0, 0x200, 16, 4, 16, 0, 0)
    c.read_y(0, 4)
    log, _ = run("bad_config", c, ddr)
    st = [v for a, v in log if a == CTRL]
    assert st[0] & ST_ERR == 0 and st[-1] & ST_ERR == 0
    assert all(v & ST_ERR for v in st[1:-1]), st
    # Y after the bad ones = the first op's result (the model ran none of them), then the last op's
    check_log(log, m)


def test_registers_and_counters():
    ddr = rand_ddr(7)
    m = Model(ddr)
    c = Cmds(m)
    c.x_bytes(0, [rng % 256 for rng in range(128)])
    c.op(0, 0x1000, 128, 512, 128, 0, 0)
    for r in (OP, BASE, STRIDE, ROWS, COLS, XOFF, YOFF, CYCLES, WAIT, TOTAL, BEATS, 0x40, XBUF, MBUF):
        c.log(r)
    c.read_y(511, 1)
    log, _ = run("counters", c, ddr)
    regs = dict(log[1:15])
    assert (regs[OP], regs[BASE], regs[STRIDE], regs[ROWS], regs[COLS], regs[XOFF], regs[YOFF]) == \
        (0, 0x1000, 128, 512, 128, 0, 0)
    beats = 512 * 8
    assert regs[BEATS] == beats
    assert regs[TOTAL] == regs[CYCLES]
    assert regs[0x40] == 0 and regs[XBUF] == 0 and regs[MBUF] == 0
    assert regs[WAIT] < regs[CYCLES]
    # DDR2 delivers at most one word per ui_clk (81.25 MHz): >= 1.23 clocks a word
    assert regs[CYCLES] >= beats * 100 / 81.25
    print("512x128 matvec: %d clocks, %.2f words/clock, waiting %d" % (
        regs[CYCLES], beats / regs[CYCLES], regs[WAIT]))
    assert beats / regs[CYCLES] > 0.6, "the stream should run near DDR2's rate"
    check_log(log, m)


def test_reset_mid_matvec():
    """the engine reset (ndmreset) with reads in flight: the next op waits for their answers to
    drain and computes the right thing"""
    ddr = rand_ddr(8)
    m = Model(ddr)
    c = Cmds(m)
    c.x_bytes(0, [(7 * i) % 256 for i in range(256)])
    for r, v in ((OP, 0), (BASE, 0), (STRIDE, 256), (ROWS, 300), (COLS, 256), (XOFF, 0), (YOFF, 0)):
        c.w(r, v)
    c.w(CTRL, 1)
    c.lines.append("C 60")
    c.lines.append("R")
    # registers and X are back to reset / kept (X is a RAM): write everything again
    c.x_bytes(0, [(7 * i) % 256 for i in range(256)])
    c.op(0, 0x4000, 256, 40, 256, 0, 0)
    c.read_y(0, 40)
    log, _ = run("reset_mid", c, ddr)
    check_log(log, m)


def test_requant_random():
    """per-row requantize with random multipliers, shifts, A (to 32768), ReLU on and off, M buffer
    offsets; MAXABS after each; then a plain op (SCALE off) still gives raw sums"""
    rng = random.Random(9)
    ddr = rand_ddr(9)
    m = Model(ddr)
    c = Cmds(m)
    mults = [rng.randint(1, 32767) for _ in range(MB)]
    mults[:4] = [32767, 1, 16384, 32767]
    c.m_load(0, mults)
    for k in range(16):
        cols = 16 * rng.choice([1, 8, 32])
        rows = rng.choice([1, 3, 64, rng.randint(1, 300)])
        moff = rng.choice([0, MB - rows, rng.randint(0, MB - rows)])
        xoff = 16 * rng.randint(0, (XB - cols) // 16)
        c.x_bytes(xoff, [rng.randrange(256) for _ in range(cols)])
        c.req(rng.choice([32768, 1, rng.randint(1, 32768)]), rng.choice([1, 31, rng.randint(1, 31)]),
              1, rng.randint(0, 1), moff)
        base = 16 * rng.randint(0, 4000)
        c.op(0, base, cols, rows, cols, xoff, 0)
        c.maxabs()
        c.read_y(0, rows)
    c.req(0, 1, 0, 0, 0)
    c.op(0, 0x100, 128, 40, 128, 0, 0)
    c.read_y(0, 40)
    log, _ = run("requant_random", c, ddr, stall=10)
    check_log(log, m)


def test_requant_back_to_back_rows():
    """16-column rows finish one a clock: the multiplier read and the requantize pipeline keep up"""
    ddr = rand_ddr(10)
    m = Model(ddr)
    c = Cmds(m)
    c.m_load(100, list(range(1000, 1000 + 600 * 7, 7)))
    c.x_bytes(0, [(37 * i) % 256 for i in range(16)])
    c.req(20000, 12, 1, 1, 100)
    c.op(0, 0x2000, 16, 600, 16, 0, 10)
    c.maxabs()
    c.read_y(10, 600)
    log, _ = run("requant_b2b", c, ddr)
    check_log(log, m)


def test_requant_bad_config():
    ddr = rand_ddr(11)
    m = Model(ddr)
    c = Cmds(m)
    for am, k, moff, rows in ((32769, 4, 0, 4), (100, 0, 0, 4), (100, 4, MB - 3, 4)):
        c.req(am, k, 1, 0, moff)
        c.op(0, 0, 16, rows, 16, 0, 0, expect_err=True)
    log, _ = run("requant_bad", c, ddr)
    assert all(v & ST_ERR for a, v in log if a == CTRL)
