"""Tests for the on-chip logic analyzer (la/, docs/learn/60-logic-analyzer.md).

  python3 -m pytest -q la/dv/test_la.py         (make -C la test)

Block level (dv/tb/la_tb.sv, Verilator): the analyzer with two unrelated clocks, driven by
la/host/la.py itself over the simulated UART (SimTransport, dv/tb/la_sock.c). Random
configurations; each dump must equal the reference model (dv/la_ref.py) run on the samples the
capture side actually saw (the bench's truth log). With SHARE=1 an echo "design" shares the UART:
its bytes must get through before and after, and the break must not reach it at all.
"""
import os
import random
import subprocess
import sys
import time

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
BUILD = os.path.join(HERE, "build")
sys.path.insert(0, os.path.join(ROOT, "host"))
sys.path.insert(0, HERE)
import la  # noqa: E402
import la_ref  # noqa: E402

RTL = [os.path.join(ROOT, "rtl", l.strip()) for l in open(os.path.join(ROOT, "rtl", "la.f")) if l.strip()]
SOCK = os.path.join(HERE, "tb", "la_sock.c")


def build(name, top, srcs, params=(), extra=()):
    obj = os.path.join(BUILD, "obj_" + name)
    exe = os.path.join(obj, "V" + top)
    deps = srcs + [SOCK, __file__]
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in deps):
        return exe
    os.makedirs(obj, exist_ok=True)
    subprocess.run(["verilator", "--binary", "-O3", "--timescale", "1ps/1ps", "-Wno-fatal", "-Wno-lint", "-Wno-style",
                    "-j", "4", "--top-module", top, "--Mdir", obj, "-o", "V" + top]
                   + [f"-G{k}={v}" for k, v in params] + list(extra) + srcs + [SOCK],
                   check=True, stdout=subprocess.DEVNULL)
    return exe


class Sim:
    """A bench process plus la.py connected to its UART."""
    def __init__(self, exe, out, args, timescale=20.0):
        os.makedirs(out, exist_ok=True)
        pf = os.path.join(out, "port.txt")
        if os.path.exists(pf):
            os.remove(pf)
        self.log = open(os.path.join(out, "sim.log"), "w")
        self.p = subprocess.Popen([exe, "+port=" + pf] + args, cwd=out, stdout=self.log,
                                  stderr=subprocess.STDOUT)
        end = time.time() + 60
        while not (os.path.exists(pf) and open(pf).read().strip()):
            assert self.p.poll() is None and time.time() < end, "bench didn't start"
            time.sleep(0.05)
        self.t = la.SimTransport("127.0.0.1", int(open(pf).read()), timescale=timescale)
        self.out = out

    def finish(self, timeout=600):
        self.t.close()
        self.p.wait(timeout)
        self.log.close()
        return open(os.path.join(self.out, "sim.log")).read()


def rand_trigger(rng, A):
    """A random trigger expression over la_tb's signals (cnt:8, slow:8, rnd:W-16)."""
    terms = []
    for _ in range(rng.randint(1, 2)):
        k = rng.random()
        if k < 0.4:
            terms.append(f"cnt=={rng.randrange(256)}")
        elif k < 0.55:
            terms.append(f"cnt==0b{''.join(rng.choice('01x') for _ in range(8))}")
        elif k < 0.7:
            terms.append(f"slow[{rng.randrange(8)}]:{rng.choice(['rise', 'fall'])}")
        elif k < 0.8:
            terms.append("slow:change")
        elif k < 0.9:
            terms.append(f"{'!' if rng.random() < 0.5 else ''}rnd[{rng.randrange(A.sig('rnd').width)}]")
        else:
            terms.append(f"cnt[{rng.randrange(8)}]:change")
    return " & ".join(terms)


def rand_cfg(rng, A):
    comb = rng.choice(["a", "a", "or", "then", "none"])
    return dict(a=rand_trigger(rng, A), b=rand_trigger(rng, A), comb=comb,
                count=rng.choice([0, 0, 0, 1, 3]), pre=rng.randrange(A.depth + 8),
                div=rng.choice([0, 0, 0, 1, 4]), rle=rng.random() < 0.5, ext=rng.random() < 0.2,
                ignore=rng.choice([(), (), ("rnd",), ("cnt",), ("cnt", "rnd"), ("cnt", "rnd")]))


def run_block(name, params, plus, n_caps, seed, share):
    P = dict(params)
    exe = build(name, "la_tb", RTL + [os.path.join(HERE, "tb", "la_tb.sv")], P.items())
    out = os.path.join(BUILD, name)
    s = Sim(exe, out, [f"+log=truth.txt", f"+seed={seed}"] + plus)
    rng = random.Random(seed)
    A = la.Analyzer(s.t, share=share, timeout=2.0)
    sent = 0
    if share:                                   # the design has the line: it echoes
        s.t.write(b"hello")
        sent += 5
        got = s.t.read(5, 2.0)
        assert got == b"hello", got
    A.connect()
    assert A.W == P["W"] and A.TSW == P["TSW"] and A.AW == P["AW"], (A.W, A.TSW, A.AW)
    assert [x.name for x in A.sigs][:3] == ["cnt", "slow", "rnd"]
    assert A.kv["clk"] == "137000000"
    # registers read back as written; a capture refuses writes; unknown commands get '?'
    A.wreg(0x50, 0x12345678)
    assert A.rreg(0x50) == 0x12345678
    A.wreg(0x01, 1 << 30)                       # PRE clamps to the ring
    assert A.rreg(0x01) == A.depth - 1
    with pytest.raises(la.LAError):
        A.wreg(0x08, 1)                         # STATUS is read only
    with pytest.raises(la.LAError):
        A.wreg(0x1F, 1)                         # no word 15
    s.t.write(b"Z")
    assert s.t.read(1, 2.0) == b"?"
    caps = []
    # a capture that can't trigger: while it runs, writes, dumps and a second arm are refused;
    # halt ends it with the last DEPTH entries and no trigger
    A.configure(comb="none", pre=5)
    A.arm()
    for f in (lambda: A.wreg(0x01, 3), A.dump, A.arm):
        with pytest.raises(la.LAError):
            f()
    assert A.status() & 1
    time.sleep(0.3)
    A.halt()
    with pytest.raises(la.LAError):
        A.halt()
    assert A.wait(timeout=1.0) is not None
    ents, trig = A.dump()
    assert trig is None and len(ents) == A.depth
    caps.append((dict(A.cfg), ents, trig, A.status()))
    n_caps += 1
    # a run-length capture of the slow group alone, forced at once and left to fill the ring: in a
    # build with a short delta its quiet stretches outlast the delta (repeat entries) however fast
    # the host is (random captures are halted after a host-timed wait, often before any repeat)
    A.configure(comb="none", pre=0, rle=True, ignore=("cnt", "rnd"))
    A.arm()
    A.force()
    st = A.wait(timeout=30.0)
    assert st is not None, "the slow-group capture never filled the ring"
    ents, trig = A.dump()
    assert trig == 0 and len(ents) == A.depth, (trig, len(ents))
    caps.append((dict(A.cfg), ents, trig, st))
    n_caps += 1
    for i in range(n_caps - 2):
        cfg = rand_cfg(rng, A)
        A.configure(**cfg)
        A.arm()
        act = rng.random()
        if act < 0.15:
            try:
                A.force()                       # refused if it has already finished
            except la.LAError:
                assert not A.status() & 1
            with pytest.raises(la.LAError):     # once per capture
                A.force()
        elif act < 0.25:
            time.sleep(rng.random() * 0.2)
            try:
                A.halt()
            except la.LAError:
                pass                            # it may have finished already
        st = A.wait(timeout=0.1)                # most trigger long before; the rest are halted
        if st is None:
            A.halt()
            st = A.wait()
        ents, trig = A.dump()
        assert len(ents) <= A.depth
        caps.append((dict(A.cfg), ents, trig, st))
    A.release()
    if share:
        s.t.write(b"world")
        sent += 5
        got = s.t.read(5, 2.0)
        assert got == b"world", got
    log = s.finish()
    if share:
        assert f"DSG_RX {sent}" in log and "DSG_BAD 0" in log, log   # the break never reached it
    kinds = {"trig": 0, "none": 0, "rle": 0, "wrap": 0, "repeat": 0}
    ncap = 0
    for i, ((cfg, ents, trig, st), recs) in enumerate(zip(caps, la_ref.split_log(
            os.path.join(out, "truth.txt"), A.W))):
        ncap += 1
        exp, etrig, done = la_ref.capture(recs, cfg, A.W, A.TSW, A.AW)
        assert done, f"capture {i}: model never finished ({cfg})"
        assert trig == etrig, f"capture {i}: trigger {trig} vs model {etrig} ({cfg})"
        assert ents == exp, f"capture {i}: entries differ ({cfg})\n{ents[:8]}\n{exp[:8]}"
        assert bool(st & 2) == (trig is not None), (i, st, trig)
        kinds["trig" if trig is not None else "none"] += 1
        kinds["rle"] += cfg["rle"]
        kinds["wrap"] += len(ents) == A.depth
        # delta overflow: an entry after 2^TSW-1 ticks with no change in the compared (CHG) bits;
        # the ignored bits may well have changed
        kinds["repeat"] += sum(1 for k in range(1, len(ents)) if cfg["rle"] and ents[k][0] ==
                               (1 << A.TSW) - 1 and (ents[k][1] ^ ents[k - 1][1]) & cfg["chg"] == 0)
    assert ncap == n_caps, (ncap, n_caps)
    os.remove(os.path.join(out, "truth.txt"))     # can be large
    return kinds, A


def test_block_share():
    """Small ring (64 entries, 6-bit delta: repeats happen), random sample enable, SHARE=1."""
    kinds, _ = run_block("blk_share", dict(W=24, TSW=6, AW=6, SHARE=1, DIV=16, CS_PS=7300,
                                           CH_PS=10000),
                         ["+en=150", "+chg=8"], n_caps=40, seed=1, share=True)
    assert kinds["trig"] >= 20 and kinds["none"] >= 1 and kinds["rle"] >= 10, kinds
    assert kinds["repeat"] >= 2, str(kinds)     # quiet stretches longer than the 6-bit delta


def test_block_fast_sample():
    """Capture clock faster than the link (3.1 ns vs 10 ns), wide probes over two words, every
    clock sampled, 256 entries, SHARE=0."""
    kinds, _ = run_block("blk_fast", dict(W=40, TSW=16, AW=8, SHARE=0, DIV=16, CS_PS=3100,
                                          CH_PS=10000),
                         ["+en=256", "+chg=40"], n_caps=25, seed=2, share=False)
    assert kinds["trig"] >= 12 and kinds["wrap"] >= 10, kinds


def test_block_slow_sample():
    """Capture clock slower than the link (37 ns vs 10 ns)."""
    kinds, _ = run_block("blk_slow", dict(W=24, TSW=8, AW=7, SHARE=1, DIV=16, CS_PS=37000,
                                          CH_PS=10000),
                         ["+en=256", "+chg=24"], n_caps=20, seed=3, share=True)
    assert kinds["trig"] >= 10, kinds


def test_share_chatter():
    """The design keeps talking ("abc" every 30 us): what the PC hears before the takeover and
    after the release is whole "abc" groups (the line is handed back between the design's
    bytes), and the analyzer session in between is clean."""
    P = dict(W=24, TSW=6, AW=6, SHARE=1, DIV=16, CS_PS=7300, CH_PS=10000)
    exe = build("blk_share", "la_tb", RTL + [os.path.join(HERE, "tb", "la_tb.sv")], P.items())
    s = Sim(exe, os.path.join(BUILD, "chatter"), ["+chatter=30"])
    before = s.t.read(30, 2.0)
    i = before.find(b"a")
    assert before[i:i + 24] == b"abc" * 8, before
    A = la.Analyzer(s.t, share=True, timeout=2.0).connect()
    for _ in range(3):
        ents, trig = A.capture(now=True, a=None, pre=10)
        assert len(ents) == A.depth and trig == 10
    A.release()
    after = s.t.read(60, 2.0)
    assert len(after) == 60
    j = after.find(b"a")
    assert j <= 2 and after[:j] in (b"", b"c", b"bc"), after     # finishing a group is fine
    k = j + (len(after) - j) // 3 * 3
    assert after[j:k] == b"abc" * ((k - j) // 3), after
    log = s.finish()
    assert "DSG_BAD 0" in log, log                               # the break never reached it


def test_share_rebreak():
    """A new session that starts while the last release still waits (the design never goes quiet
    for 11 bit times, so the release would only happen at TO, 0.2 ms here) keeps the line: the
    break drops the pending release. The session runs a capture longer than TO."""
    P = dict(W=24, TSW=6, AW=6, SHARE=1, DIV=16, CS_PS=7300, CH_PS=10000, TO=20000)
    exe = build("blk_rebreak", "la_tb", RTL + [os.path.join(HERE, "tb", "la_tb.sv")], P.items())
    s = Sim(exe, os.path.join(BUILD, "rebreak"), ["+chatter=4"])     # "abc" every 4 us: never quiet
    A = la.Analyzer(s.t, share=True, timeout=2.0).connect()
    A.release()                                 # 'K'; the line goes back only at TO
    A.connect()                                 # a new session before that
    # 64 samples, one per 601 capture clocks (7.3 ns): 0.28 ms, past the old release's TO. Every
    # status reply must come from the analyzer: once the line went back, the design's "abc"
    # would answer instead.
    A.configure(comb="none", pre=0, div=600)
    A.arm()
    A.force()
    t0 = time.time()
    while True:
        r = A.t.write(b"s") or A.t.read(2, 2.0)
        assert r[0:1] == b"S", f"lost the line after {time.time() - t0:.0f} s: {r!r}"
        if not r[1] & 1:
            break
    ents, trig = A.dump()
    assert len(ents) == A.depth and trig == 0
    assert all(e[0] == 1 for e in ents[1:])
    A.release()
    s.finish()


def test_vcd(tmp_path):
    """The VCD writer: header, ids, times from deltas, la_trigger."""
    sigs = [la.Signal("a", 0, 4), la.Signal("b", 4, 1)]
    ents = [(0, 0x1), (1, 0x1), (3, 0x12), (2, 0x02)]
    p = tmp_path / "t.vcd"
    la.write_vcd(str(p), sigs, ents, 2, 1e-8, "m", date="d")
    t = p.read_text()
    assert "$var wire 4 ! a $end" in t and "$var wire 1 \" b $end" in t
    assert "$var wire 1 # la_trigger $end" in t
    body = t.split("$enddefinitions $end\n")[1].split("\n")
    assert body[:5] == ["#0", "b1 !", "0\"", "0#", "#10000"]
    assert "#40000" in body and "b10 !" in body and "1\"" in body and "1#" in body
    assert "#60000" in body


def test_trigger_parse():
    class T:
        timescale = 1.0
    A = la.Analyzer(T())
    A.W, A.sigs = 16, la.parse_meta("sig=x:8,y:4,z:1", 16)[1]
    assert A.trigger("x==0x1x") == (0xF0, 0x10, 0)
    assert A.trigger("y[2]:rise & !z") == ((1 << 10) | (1 << 12), 1 << 10, 1 << 10)
    assert A.trigger("x:change") == (0, 0, 0xFF)
    assert A.trigger("y==0b1x1") == (0x500, 0x500, 0)
    assert A.trigger("p13") == (1 << 13, 1 << 13, 0)
    with pytest.raises(la.LAError):
        A.trigger("x==300")
    with pytest.raises(la.LAError):
        A.trigger("x:rise")


# ---------------------------------------------------------------------------------------------
# inside a board design: the handheld console (gb/board/nexys_a7_gb_top.sv, LA=1)
# ---------------------------------------------------------------------------------------------
GB = os.path.join(REPO, "gb")
GB_FIELDS = ["cpu_addr", "cpu_din", "cpu_fetch", "mce", "pix_y", "pix_x", "pix_we", "frame",
             "lcd_on", "locked", "joy", "ser_v", "rom_own", "aud"]


def gb_truth(path, A):
    """gb_la_tb's truth log -> per arm, the samples as the analyzer should see them, built from
    the console's own signals placed where the chip's META says each name sits."""
    pos = {s.name: s for s in A.sigs}
    cur = None
    for line in open(path):
        p = line.split()
        if p[0] == "A":
            if cur is not None:
                yield cur
            cur = []
        elif cur is not None:
            v = 0
            for name, h in zip(GB_FIELDS, p[1:]):
                s = pos[name]
                x = int(h, 16)
                assert x < 1 << s.width, (name, x)
                v |= x << s.lsb
            cur.append((1, 0, 0, int(p[10], 16), v))
    if cur is not None:
        yield cur


def test_gb_console():
    """The console with the analyzer on its USB-UART at 1 Mbaud and 100 MHz, as the board build
    (LA=1: 64 probes, a ring of 4096 entries). The console's loader answers before the analyzer
    takes the line and after it gives it back; two captures in between (the CPU fetching the
    VBlank interrupt vector; the picture lines around a frame start, compressed) equal the
    reference model run on the console's own signals; the VCD has the chip's signal names."""
    gl = [l.strip() for l in open(os.path.join(GB, "rtl", "gb.f")) if l.strip()]
    bl = [l.strip() for l in open(os.path.join(GB, "rtl", "gb_board.f")) if l.strip()]
    srcs = ([os.path.join(GB, "rtl", f) for f in gl]
            + [os.path.normpath(os.path.join(GB, "rtl", f)) for f in bl]
            + [os.path.join(GB, "board", "nexys_a7_gb_top.sv"), os.path.join(HERE, "tb", "gb_la_tb.sv")])
    exe = build("gb", "gb_la_tb", srcs, [],
                ["-I" + os.path.join(REPO, "synth", "rtl")])
    out = os.path.join(BUILD, "gb")
    os.makedirs(out, exist_ok=True)
    subprocess.run(["cp", os.path.join(GB, "demo", "catcher.hex"), out], check=True)
    s = Sim(exe, out, ["+log=truth.txt"], timescale=600.0)
    s.t.write(b"R")                                   # the console's loader: reset the console
    assert s.t.read(1, 1.0) == b"K"
    A = la.Analyzer(s.t, share=True, timeout=1.0).connect()
    assert A.W == 64 and A.depth == 4096 and A.kv["rate"] == "4194304"
    assert [x.name for x in A.sigs] == GB_FIELDS
    caps = []
    # 1: the CPU fetching the VBlank interrupt vector (0x0040), 1024 samples before it
    ents, trig = A.capture(a="cpu_fetch & cpu_addr==0x0040", pre=1024, timeout=2.0)
    assert trig == 1024 and len(ents) == 4096
    v = ents[trig][1]
    assert v & 0xFFFF == 0x0040 and (v >> A.sig("cpu_fetch").lsb) & 1
    caps.append((dict(A.cfg), ents, trig))
    A.write_vcd(os.path.join(out, "vblank.vcd"), ents, trig)
    # 2: frames starting, compressed: an entry only when the picture line, frame, LCD, buttons
    # or lock-up change
    busy = ["cpu_addr", "cpu_din", "cpu_fetch", "mce", "pix_x", "pix_we", "ser_v", "aud"]
    # the third frame start after the arm, so 300 entries before it are there to keep; the
    # 3796 after it span ~25 more frames (0.47 s in all)
    ents, trig = A.capture(a="frame:rise", count=2, pre=300, rle=True, ignore=busy, timeout=4.0)
    assert trig == 300 and len(ents) == 4096
    ys = [(e[1] >> A.sig("pix_y").lsb) & 0xFF for e in ents]
    # the frame pulse rises and falls on line 143, then the new frame's lines, one entry each
    assert ys[trig:trig + 42] == [143, 143] + list(range(40)), ys[trig:trig + 42]
    caps.append((dict(A.cfg), ents, trig))
    A.write_vcd(os.path.join(out, "frames.vcd"), ents, trig)
    A.release()
    s.t.write(b"R")                                   # the loader again, after the release
    assert s.t.read(1, 1.0) == b"K"
    log = s.finish(1800)
    assert "LED" in log, log
    n = 0
    for i, ((cfg, ents, trig), recs) in enumerate(zip(caps, gb_truth(os.path.join(out, "truth.txt"), A))):
        exp, etrig, done = la_ref.capture(recs, cfg, A.W, A.TSW, A.AW)
        assert done and etrig == trig, (i, etrig, trig)
        assert ents == exp, f"capture {i}: entries differ from the console's own signals"
        n += 1
    assert n == 2
    os.remove(os.path.join(out, "truth.txt"))         # ~200 MB
    vcd = open(os.path.join(out, "vblank.vcd")).read()
    for name in GB_FIELDS + ["la_trigger"]:
        assert f" {name} $end" in vcd
    assert "$timescale 1ps $end" in vcd and "#238419\n" in vcd      # 1 / 4.194304 MHz
