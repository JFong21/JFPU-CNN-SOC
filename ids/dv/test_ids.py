"""Block tests of the hardware network threat detector (ids/rtl/ids_engine.sv) under Verilator.

    python3 -m pytest -q ids/dv/test_ids.py          (make -C ids test)

Each test makes a list of events (sniffed frames, control datagrams), runs them through the RTL
(dv/tb/ids_tb.sv) and through the reference model (ids/model/ids_model.py), and requires the
same replies in the same order, the same alerts (every field, in the same order, whatever the
datagrams they came in) and the same counters at the end.
"""
import os
import random
import struct
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
sys.path.insert(0, os.path.join(ROOT, "model"))
sys.path.insert(0, os.path.join(ROOT, "host"))
import ids_model as M     # noqa: E402
import ids_rules as R     # noqa: E402
import ids_traffic as T   # noqa: E402

BUILD = os.path.join(HERE, "build")
RTL = [os.path.join(REPO, "netstack", "rtl", "net_pkg.sv")] + \
    [os.path.join(ROOT, "rtl", l.strip()) for l in open(os.path.join(ROOT, "rtl", "ids.f")) if l.strip()]
TB = os.path.join(HERE, "tb", "ids_tb.sv")
PC = (0xC0A80701, 40000)
MASK = {M.S_RING_DROP, M.S_DGRAMS, M.S_BAD_FCS}       # what the model can't know
VCOV = os.environ.get("IDS_VCOV")
COV_MAIN = os.path.join(REPO, "beamformer", "dv", "tb", "bf_cov_main.cpp")


def build(top, srcs, params, tag, extra=()):
    obj = os.path.join(BUILD, "obj_%s_%s%s" % (top, tag, "_cov" if VCOV else ""))
    exe = os.path.join(obj, "V" + top)
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in srcs):
        return exe
    os.makedirs(obj, exist_ok=True)
    # Verilator 5.020's --binary main never writes coverage: the beamformer's main writes +cov=<file>
    head = (["--cc", "--exe", "--build", COV_MAIN, "-CFLAGS", "-DVTOP=V%s -DVTOP_H=V%s.h" % (top, top),
             "--coverage-line", "--coverage-toggle", "--coverage-underscore"] if VCOV else ["--binary"])
    cmd = (["verilator"] + head + ["--timing", "-j", "0", "-O3", "--assert", "-Wno-fatal", "-Wno-lint",
            "-Wno-style", "-Wno-UNOPTFLAT", "-Wno-INITIALDLY", "--x-initial", "unique", "--x-assign", "unique",
            "--top-module", top, "--Mdir", obj, "-o", "V" + top]
           + list(extra) + ["-G%s=%d" % kv for kv in params.items()] + srcs)
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return exe


def hexs(b):
    return " ".join("%02x" % x for x in b)


def W(addr, data):
    return b"W" + struct.pack(">I", addr) + data


def image_events(img, gen_next, collector=None, chunk=1024):
    ev = [("C",) + PC + (W(a, d),) for a, d in img.writes(chunk)]
    c = b"C" + struct.pack(">I", gen_next)
    if collector:
        c += struct.pack(">IH", *collector)
    ev.append(("C",) + PC + (c,))
    return ev


class Run:
    def __init__(self, name, npos=1024, fb=8, rl=14, af=9):
        self.name, self.p = name, dict(NPOS=npos, FB=fb, RL=rl, AF=af)
        self.ev = []
        self.model = M.IDS(npos=npos, fb=fb)
        self.replies = []                 # the model's replies, in order

    def frame(self, f, good=True):
        self.ev.append(("F" if good else "B", f))
        if good:
            self.model.frame(f)

    def frames(self, fs):
        for f in fs:
            self.frame(f)

    def ctl(self, pl, sip=PC[0], sport=PC[1]):
        self.ev.append(("C", sip, sport, pl))
        self.replies.append(((sip, sport), self.model.control(sip, sport, pl)))

    def load(self, img, collector=None):
        for e in image_events(img, (self.model.st[M.S_GEN] + 1) & 0xFFFFFFFF, collector):
            self.ctl(e[3], e[1], e[2])

    def idle(self):
        self.ev.append(("I",))

    def run(self, stall=0, mgap=0, gap=48, check=True, lossy=False):
        tag = "_".join("%s%d" % kv for kv in sorted(self.p.items()))
        exe = build("ids_tb", RTL + [TB], self.p, tag)
        d = os.path.join(BUILD, self.name)
        os.makedirs(d, exist_ok=True)
        fin, fout = os.path.join(d, "in.txt"), os.path.join(d, "out.txt")
        self.idle()
        self.ctl(b"S")
        with open(fin, "w") as f:
            for e in self.ev:
                if e[0] in "FB":
                    f.write("%s %d %s\n" % (e[0], len(e[1]), hexs(e[1])))
                elif e[0] == "C":
                    f.write("C %08x %d %d %s\n" % (e[1], e[2], len(e[3]), hexs(e[3])))
                else:
                    f.write("I\n")
        args = [exe, "+in=" + fin, "+out=" + fout, "+stall=%d" % stall, "+mgap=%d" % mgap, "+gap=%d" % gap,
                "+verilator+rand+reset+2", "+verilator+seed+7"]
        if VCOV:
            args.append("+cov=" + os.path.join(BUILD, "cov", self.name + ".dat"))
            os.makedirs(os.path.join(BUILD, "cov"), exist_ok=True)
        r = subprocess.run(args, cwd=d, capture_output=True, text=True, timeout=3600)
        assert "DONE" in r.stdout and "RULE" not in r.stdout, r.stdout[-3000:] + r.stderr[-3000:]
        self.stats = [int(x) for x in [l for l in r.stdout.splitlines() if l.startswith("STATS")][0].split()[1:]]
        self.cycles = int([l for l in r.stdout.splitlines() if l.startswith("DONE")][0].split()[1])
        self.got_replies, self.got_alerts, self.dgrams = [], [], []
        for line in open(fout):
            f = line.split()
            dip, dport, sport = int(f[1], 16), int(f[2]), int(f[3])
            pl = bytes(int(x, 16) for x in f[5:])
            assert sport == M.PORT
            if pl[:1] == b"I":
                seq, lost, recs = M.IDS.parse_alerts(pl)
                assert seq == len(self.dgrams), (seq, len(self.dgrams))
                self.dgrams.append((lost, recs, (dip, dport)))
                self.got_alerts += recs
            else:
                self.got_replies.append(((dip, dport), pl))
        if check:
            self.check(lossy)
        return self

    def check(self, lossy=False):
        assert len(self.got_replies) == len(self.replies), (len(self.got_replies), len(self.replies))
        for (ga, gp), (wa, wp) in zip(self.got_replies, self.replies):
            assert ga == wa, (ga, wa)
            if wp[:1] == b"s":
                gs, ws = struct.unpack(">16I", gp[1:]), struct.unpack(">16I", wp[1:])
                for k in range(M.NSTAT):
                    if k not in MASK and not (lossy and k in (M.S_ALERTS, M.S_LOST)):
                        assert gs[k] == ws[k], "counter %s: rtl %d model %d" % (M.STAT_NAMES[k], gs[k], ws[k])
            else:
                assert gp == wp, (gp, wp)
        want = self.model.alerts
        if lossy:
            it = iter(want)
            assert all(a in it for a in self.got_alerts), "rtl alerts aren't a subsequence of the model's"
            assert len(self.got_alerts) + self.stats[M.S_LOST] == len(want)
        else:
            for i, (g, w) in enumerate(zip(self.got_alerts, want)):
                assert g == w, "alert %d: rtl %s model %s" % (i, g, w)
            dst = [d for _, recs, d in self.dgrams for _ in recs]
            assert dst == self.model.alert_dst[:len(dst)], "an alert went to the wrong collector"
            assert len(self.got_alerts) == len(want), (len(self.got_alerts), len(want))
        for k in range(M.NSTAT):
            if k not in MASK and not (lossy and k in (M.S_ALERTS, M.S_LOST)):
                assert self.stats[k] == self.model.st[k], "counter %s: rtl %d model %d" % (
                    M.STAT_NAMES[k], self.stats[k], self.model.st[k])


def demo_rules():
    return R.parse_rules(open(os.path.join(ROOT, "rules", "demo.rules")).read())


def test_demo_split():
    """the demo rules; a /admin probe split over 3 segments, other rules in one"""
    rules = demo_rules()
    r = Run("demo_split")
    r.load(R.Image(rules))
    g = T.Gen(rules, 1)
    r.frames(g.tcp_conn("10.0.0.1", "10.9.0.1", 40001, 80,
                        [(0, b"GET /ad"), (0, b"MIN"), (0, b"77 HTTP/1.1\r\nUser-Agent: TestScanner/1.2\r\n")]))
    r.frames(g.tcp_conn("10.0.0.2", "10.9.0.2", 40002, 21, [(0, b"user anonymous\r\n")]))
    r.frame(g.udp("10.0.0.3", "10.9.0.3", 5000, 53, b"\x12\x34\x01\x00\x00\x01\x00\x00\x00\x00\x00\x00\x07example\x04test\x00\x00\x01\x00\x01"))
    r.run()
    ids = sorted(a[2] for a in r.got_alerts)
    assert ids == [1001, 1004, 1006, 1009], ids
    print("cycles", r.cycles)


def rand_rules(rng, n, ports=(0, 80, 21, 53, 443)):
    sys.path.insert(0, os.path.join(ROOT, "model"))
    import selftest
    rules = []
    while len(rules) < n:
        rx, fl = selftest.rand_regex(rng)
        if len(rx) < 4:                   # keep the alert count sane
            continue
        try:
            rules.append(R.Rule(len(rules), 100 + len(rules), rng.choice([0, 0, 6, 17]), rng.choice(ports), rx, fl, ""))
        except R.RuleError:
            continue
    return rules


def text_rules(rng, n):
    """rules made of words from the traffic's own text, so they fire now and then"""
    words = T.TEXT.split()
    rules = []
    while len(rules) < n:
        w = rng.choice(words)
        k = rng.randrange(4)
        if k == 0:
            rx = rng.choice(words).decode() + "[ :]" + w.decode()
        elif k == 1:
            rx = w.decode() + ".{0,8}" + rng.choice(words).decode()
        elif k == 2:
            rx = "(" + w.decode() + "|" + rng.choice(words).decode() + ") [a-z]+ " + rng.choice(words).decode()
        else:
            rx = w.decode()[:3] + "\\w*" + rng.choice(words).decode()[-3:]
        rx = rx.replace("/", "\\/").replace("*/*", "\\*\\/\\*").replace(".1", "\\.1")
        try:
            rules.append(R.Rule(len(rules), 500 + len(rules), rng.choice([0, 0, 6, 17]),
                                rng.choice([0, 0, 0, 80, 53]), rx, rng.choice(["", "i"]), ""))
        except R.RuleError:
            continue
    return rules


def fits(rules, npos=1024):
    for i, r in enumerate(rules):
        r.idx = i
    while True:
        try:
            return R.Image(rules, npos)
        except R.RuleError:
            rules = rules[:-1]


@pytest.mark.parametrize("seed", [1, 2, 3])
def test_random_traffic(seed):
    """random rules (regex grammar + words of the traffic), many interleaved connections with
    retransmits, overlaps, holes and reordering, UDP, noise frames"""
    rng = random.Random(seed)
    rules = rand_rules(rng, 30) + text_rules(rng, 30)
    img = fits(rules)
    rules = img.rules
    r = Run("random_%d" % seed)
    r.load(img)
    g = T.Gen(rules, seed, vlan=0.1)
    r.frames(g.mix(n_flows=10, n_udp=15, faults=0.15, noise=0.08))
    r.run()
    kinds = {a[0] for a in r.got_alerts}
    print("seed %d: %d frames, %d alerts (%s), %d gaps, %d trimmed, %d cycles" % (
        seed, r.stats[M.S_FRAMES], len(r.got_alerts), kinds, r.stats[M.S_GAPS], r.stats[M.S_TRIMMED], r.cycles))
    assert len(r.got_alerts) > 5


def test_flow_collisions():
    """a 4-entry flow table: connections evict each other (the stream state goes with them)"""
    rng = random.Random(11)
    rules = text_rules(rng, 40)
    img = fits(rules)
    r = Run("collisions", fb=2)
    r.load(img)
    g = T.Gen(img.rules, 11)
    r.frames(g.mix(n_flows=12, n_udp=4, faults=0.05, noise=0.0))
    r.run()
    assert r.stats[M.S_EVICT] > 10, r.stats


def test_commit_midstream():
    """rules swapped while connections are open: every flow is forgotten, the new rules apply
    from the next frame, a repeated commit changes nothing, a wrong generation is refused"""
    rng = random.Random(5)
    a, b = fits(text_rules(rng, 25)), fits(text_rules(rng, 25))
    r = Run("commit_mid")
    r.load(a)
    g = T.Gen(a.rules + b.rules, 5)
    fr = g.mix(n_flows=8, n_udp=6, faults=0.1, noise=0.05)
    r.frames(fr[:len(fr) // 2])
    r.load(b, collector=(0xC0A80709, 5555))           # alerts now go elsewhere
    gen = r.model.st[M.S_GEN]
    r.ctl(b"C" + struct.pack(">I", gen))               # a repeat: just answered
    r.ctl(b"C" + struct.pack(">I", gen + 5))           # wrong: refused
    r.frames(fr[len(fr) // 2:])
    r.run()
    assert r.stats[M.S_GEN] == 2


def test_control_edges():
    """writes outside the regions and across region ends, short commands, unknown commands,
    datagrams to other ports, a commit from another address, back-to-back commands"""
    rules = demo_rules()
    img = R.Image(rules)
    r = Run("control")
    r.ctl(b"W\x00\x00")                                # too short
    r.ctl(b"C\x00")                                    # too short
    r.ctl(b"X")
    r.ctl(b"W" + struct.pack(">I", 0x00107FF0) + bytes(range(64)))    # mask region end and past it
    r.ctl(b"W" + struct.pack(">I", 0x0040_0000) + b"\x55" * 8)        # no such region
    r.ctl(b"W" + struct.pack(">I", 0x1000_0000) + b"\x55" * 8)        # top bits set
    r.ctl(b"W" + struct.pack(">I", 0x0002_03FC) + b"\x01" * 8)        # posmap end
    r.ctl(b"W" + struct.pack(">I", 0x0003_07FC) + b"\x02" * 8)        # rule table end
    for e in image_events(img, 1, chunk=1467):
        r.ctl(e[3], 0xC0A80733, 1234)                  # a different PC loads it
    r.ctl(b"S")
    g = T.Gen(rules, 3)
    r.frames(g.mix(n_flows=4, n_udp=4, faults=0.0, noise=0.2))
    r.run()
    assert r.model.collector == (0xC0A80733, 1234)


def test_backpressure():
    """the stack slow to take datagrams (s_tready low 90%), control bytes with gaps: alerts
    pile up in the FIFO and leave in fuller datagrams"""
    rng = random.Random(21)
    words = sorted({w.decode() for w in T.TEXT.split() if w.isalpha()})
    img = fits(text_rules(rng, 20) + [R.Rule(0, 800 + i, 0, 0, w, "i", "") for i, w in enumerate(words[:30])])
    r = Run("backpressure")
    r.load(img)
    g = T.Gen(img.rules, 21)
    r.frames(g.mix(n_flows=10, n_udp=20, faults=0.1, noise=0.05))
    r.run(stall=90, mgap=40)
    print("datagrams", len(r.dgrams), "alerts", len(r.got_alerts), "max per datagram",
          max(len(x[1]) for x in r.dgrams))
    assert max(len(x[1]) for x in r.dgrams) > 1


def test_alert_flood():
    """a 16-record FIFO and a stack that barely takes datagrams: alerts are lost, counted, and the
    ones that arrive are the model's, in order"""
    rng = random.Random(31)
    chars = sorted({chr(c) for c in T.TEXT if chr(c).isalnum()})
    rules = [R.Rule(i, 900 + i, 0, 0, w, "", "") for i, w in enumerate(chars)]
    img = R.Image(rules)
    r = Run("flood", af=4)
    r.load(img)
    g = T.Gen(rules, 31)
    r.frames(g.mix(n_flows=6, n_udp=20, faults=0.0, noise=0.0))
    r.run(stall=97, lossy=True)
    assert r.stats[M.S_LOST] > 0, r.stats
    assert r.dgrams[-1][0] <= r.stats[M.S_LOST]


def test_npos_256_small_ring():
    """another size: 256 positions, a 64-entry flow table, a 4 KB ring"""
    rng = random.Random(41)
    img = fits(text_rules(rng, 20), 256)
    r = Run("npos256", npos=256, fb=6, rl=12)
    r.load(img)
    g = T.Gen(img.rules, 41, vlan=0.2)
    r.frames(g.mix(n_flows=8, n_udp=8, faults=0.15, noise=0.1))
    r.run()


def test_bad_and_own_frames():
    """bad FCS frames are counted and leave no trace; frames to the board's MAC aren't sniffed"""
    rules = demo_rules()
    r = Run("bad_own")
    r.load(R.Image(rules))
    g = T.Gen(rules, 4)
    fr = g.mix(n_flows=3, n_udp=3, faults=0.0, noise=0.0)
    for i, f in enumerate(fr):
        if i % 5 == 2:
            r.frame(f[:40] + bytes(30), good=False)
        if i % 7 == 3:
            r.frame(b"\x02\x4a\x46\x50\x00\x0a" + f[6:])     # to the board: not sniffed
        r.frame(f)
    r.run()
    assert r.stats[M.S_BAD_FCS] == sum(1 for i in range(len(fr)) if i % 5 == 2)


def test_ring_overflow():
    """a 2 KB ring and packets that each stop the matcher for 300 hits (of rules whose port never
    matches: no alerts): the sniffer falls behind and drops whole frames (counted); each frame it
    did inspect gets exactly the model's alert (one rule fires on every frame)"""
    rules = [R.Rule(0, 1999, 17, 0, "z", "", "")] + \
        [R.Rule(i + 1, 2000 + i, 17, 1, "(?:z|zz|zzz)", "", "") for i in range(100)]
    img = R.Image(rules)
    r = Run("ring", rl=11)
    r.load(img)
    g = T.Gen(rules, 8)
    fr = [g.udp("10.0.0.1", "10.0.0.2", 1000 + i, 2000, b"z" * 10) for i in range(60)]
    r.frames(fr)
    r.run(gap=0, check=False)
    st = r.stats
    assert st[M.S_RING_DROP] > 0 and st[M.S_FRAMES] + st[M.S_RING_DROP] == len(fr), st
    seen = sorted({a[8] for a in r.got_alerts})
    assert len(seen) == st[M.S_FRAMES]
    m = M.IDS()
    m.load_image(img)
    for fno in seen:
        m.frame_no = fno
        m.frame(fr[fno])
    assert r.got_alerts == m.alerts
