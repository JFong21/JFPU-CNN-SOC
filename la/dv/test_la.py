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
                ignore=rng.choice([(), (), ("rnd",), ("cnt",), ("cnt", "rnd")]))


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
    for i in range(n_caps - 1):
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
    kinds = {"trig": 0, "none": 0, "rle": 0, "wrap": 0}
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
    assert ncap == n_caps, (ncap, n_caps)
    os.remove(os.path.join(out, "truth.txt"))     # can be large
    return kinds, A


def test_block_share():
    """Small ring (64 entries, 6-bit delta: repeats happen), random sample enable, SHARE=1."""
    kinds, _ = run_block("blk_share", dict(W=24, TSW=6, AW=6, SHARE=1, DIV=16, CS_PS=7300,
                                           CH_PS=10000),
                         ["+en=150", "+chg=24"], n_caps=40, seed=1, share=True)
    assert kinds["trig"] >= 20 and kinds["none"] >= 1 and kinds["rle"] >= 10, kinds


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
