"""The whole board in simulation (board/nexys_a7_mk_top.sv: netstack + mk_udp + mk_core) with a PC on
its RMII pins (wifi/dv/wfnet.py: Ethernet frames over a Unix socket to tb/mk_board_tb.sv). The PC
is host/mk_host.py's client, so this runs exactly what a PC runs against the real board.

    python3 -m pytest -q mlkem/dv/test_board.py          (make -C mlkem board)
"""
import os
import struct
import subprocess
import sys
import time

import numpy as np

import mkdv as V
from mkdv import BUILD, REPO, VCOV, build

sys.path.insert(0, os.path.join(REPO, "wifi", "dv"))
import wfnet           # noqa: E402
import mk_host as H    # noqa: E402
import mk_screen as SC  # noqa: E402
import mlkem_ref as R  # noqa: E402
import acvp            # noqa: E402

SPORT = 40000


class SimLink:
    """mk_host's transport over the simulated cable"""

    def __init__(self, net):
        self.net = net
        self.other = []

    def send(self, payload):
        self.net.udp(payload, H.PORT, sport=SPORT)

    def recv(self, timeout):
        d = self.net.poll(timeout)
        if d is None:
            return None
        src, dst, sport, dport, pl = d
        assert src == wfnet.BOARD_IP and dst == wfnet.PC_IP and sport == H.PORT and dport == SPORT
        return pl


class Sim:
    def __init__(self, name, sw=0x0000, args=(), sec=None):
        if sec is None:
            exe = build("mk_board_tb", V.BOARD, tag="board")
        else:
            exe = build("mk_board_tb", V.BOARD, {"SEC": sec}, tag="board_sec%d" % sec)
        d = os.path.join(BUILD, name)
        os.makedirs(d, exist_ok=True)
        self.dir = d
        cable = os.path.join(d, "cable")
        self.log = open(os.path.join(d, "sim.log"), "w")
        a = ["stdbuf", "-oL", exe, "+net=unix:" + cable, "+sw=%x" % sw, "+verilator+rand+reset+2"] + list(args)
        if VCOV:
            os.makedirs(os.path.join(BUILD, "cov"), exist_ok=True)
            a.append("+cov=" + os.path.join(BUILD, "cov", name + ".dat"))
        self.p = subprocess.Popen(a, stdout=self.log, stderr=subprocess.STDOUT, cwd=d)
        self.net = wfnet.WfNet(cable)
        self.net.arp_request()
        t = time.monotonic()
        while self.net.n_arp_reply == 0:
            assert self.net.poll(1.0) is None and time.monotonic() - t < 60, "no ARP answer"
        self.b = H.Board(SimLink(self.net), timeout=60.0, tries=1)

    def __del__(self):
        if self.p.poll() is None:
            self.p.kill()

    def finish(self):
        self.net.close()
        self.p.wait(timeout=600)
        self.log.close()
        return open(os.path.join(self.dir, "sim.log")).read()


def vals_from_stats(st, test_mode, bench=0, ip=10):
    """the screen's values (mk_screen.VALS) from a stats reply"""
    w10, w11 = st["trng"], st["key"]
    ok, fail, why = (w10 >> 31) & 1, (w10 >> 30) & 1, (w10 >> 28) & 3
    v = dict(mode=test_mode, trng=(2 if why == 1 else 3 if why == 2 else 4) if fail else ok, bench=bench,
             jobs=st["jobs"], errs=st["errs"], ekbad=st["ekbad"], dkbad=st["dkbad"],
             key=((w11 >> 16) & 3) + 1 if w11 >> 31 else 0, pass_=st["pass"], fail=st["fail"],
             bits=st["trng_bits"], ones=w10 & 0xFFF, lcyc=st["lcyc"], req=st["req"], drop=st["drop"], ip=ip)
    idle = st["jobs"] == 0 and st["pass"] == 0 and st["fail"] == 0
    v["ljob"] = 6 if idle else (w11 >> 4) & 7
    v["lset"] = 3 if idle else w11 & 3
    v["lst"] = 9 if idle else (w11 >> 8) & 15
    v["pass"] = v.pop("pass_")
    for s_ in range(3):
        for k in range(3):
            v["us_%d_%d" % (s_, k)] = st["last_%d_%d" % (s_, k)]
            v["cnt_%d_%d" % (s_, k)] = st["cnt_%d_%d" % (s_, k)]
            v["rate_%d_%d" % (s_, k)] = st["rate_%d_%d" % (s_, k)]
    return [v[n] for n in SC.VALS]


def read_frame(path):
    rows = [ln.strip() for ln in open(path) if ln.strip()]
    assert len(rows) == 480, len(rows)
    return np.array([[int(r[3 * i:3 * i + 3], 16) for i in range(640)] for r in rows])


def check_frame(path, st, test_mode, mask=("bits", "ones", "req"), **kw):
    """a VGA frame from the pins == mk_screen's picture of the stats, except the cells of fields that
    move while the frame is drawn (TRNG counters; the request counter counts the stats request)"""
    got = read_frame(path)
    want = SC.screen(vals_from_stats(st, test_mode, **kw))
    for row, col, w, kind, vi, cl, extra in SC.FIELDS:
        if SC.VALS[vi] in mask:
            got[16 * row:16 * row + 16, 8 * col:8 * col + 8 * w] = 0
            want[16 * row:16 * row + 16, 8 * col:8 * col + 8 * w] = 0
    bad = np.argwhere(got != want)
    assert len(bad) == 0, "frame differs at %d pixels, first (y, x) %s" % (len(bad), bad[:5].tolist())


def test_board_acvp_subset():
    """test mode (SW15): NIST vectors through the network - keygen and encaps with the vectors'
    seeds, load dk + decaps (a valid and a modified ciphertext), a bad ek and a bad dk rejected; the
    counters; a VGA frame from the pins == mk_screen's picture of the same counters"""
    v = acvp.load()
    s = Sim("board_acvp", sw=0x8000, args=["+frame=frame.txt"])
    b = s.b
    kg = [t for t in v["keyGen"]]
    for t in (kg[0], kg[30], kg[60]):                      # one of each set
        ek, cyc = b.keygen(t["ps"], t["d"], t["z"])
        assert ek == t["ek"], t["tc"]
    enc = [t for t in v["encapDecap"] if t["fn"] == "encapsulation"]
    for t in (enc[1], enc[26], enc[51]):
        K, c, cyc = b.encaps(t["ps"], t["ek"], t["m"])
        assert K == t["k"] and c == t["c"], t["tc"]
    dec = [t for t in v["encapDecap"] if t["fn"] == "decapsulation" and t["ps"] == 768]
    good = [t for t in dec if t["testPassed"]][0]
    bad = [t for t in dec if not t["testPassed"]][0]
    for t in (good, bad):
        b.load(768, t["dk"])
        K, _ = b.decaps(768, t["c"])
        assert K == t["k"], t["reason"]
    ekc = [t for t in v["encapDecap"] if t["fn"] == "encapsulationKeyCheck" and not t["testPassed"]][0]
    try:
        b.encaps(ekc["ps"], ekc["ek"], bytes(32))
        assert False, "bad ek taken"
    except H.BoardError as e:
        assert e.status == 1
    dkc = [t for t in v["encapDecap"] if t["fn"] == "decapsulationKeyCheck" and not t["testPassed"]][0]
    try:
        b.load(dkc["ps"], dkc["dk"])
        assert False, "bad dk taken"
    except H.BoardError as e:
        assert e.status == 2
    st = b.stats()
    log = s.finish()
    assert st["jobs"] == 3 + 3 + 4 + 2 and st["errs"] == 2 and st["ekbad"] == 1 and st["dkbad"] == 1, st
    assert st["bad"] == 0 and st["drop"] == 0, st
    assert st["cnt_0_0"] == 1 and st["cnt_1_0"] == 1 and st["cnt_2_0"] == 1 and st["cnt_1_2"] == 2, st
    check_frame(os.path.join(s.dir, "frame.txt"), st, test_mode=1)
    print(log[-600:])


def _err(fn, *a):
    try:
        fn(*a)
    except H.BoardError as e:
        return e.status
    return None


def test_board_production_openssl():
    """production mode (SW15 off): seeds from the TRNG; the board talks to OpenSSL (Python
    cryptography) both ways for 768 and 1024, and to itself for 512; test-mode seeds refused; a
    decaps before any key refused; decaps takes the same clocks for a valid and a modified
    ciphertext"""
    from cryptography.hazmat.primitives.asymmetric import mlkem
    pub = {768: mlkem.MLKEM768PublicKey, 1024: mlkem.MLKEM1024PublicKey}
    priv = {768: mlkem.MLKEM768PrivateKey, 1024: mlkem.MLKEM1024PrivateKey}
    s = Sim("board_prod", sw=0x0000, args=["+frame=frame.txt"])
    b = s.b
    assert _err(b.decaps, 768, bytes(1088)) == 5                       # no key yet
    assert _err(b.keygen, 768, bytes(32), bytes(32)) == 3               # test mode off
    assert _err(b.encaps, 768, bytes(1184), bytes(32)) == 3
    eks = set()
    for ps in (768, 1024):
        # board keygen -> OpenSSL encaps -> board decaps
        ek, _ = b.keygen(ps)
        assert ek not in eks
        eks.add(ek)
        K, c = pub[ps].from_public_bytes(ek).encapsulate()
        Kb, cyc_ok = b.decaps(ps, c)
        assert Kb == K, ps
        # a modified ciphertext: implicit rejection (a different K), the same clocks
        c2 = bytearray(c)
        c2[5] ^= 0x40
        Kr, cyc_bad = b.decaps(ps, bytes(c2))
        assert Kr != K and cyc_bad == cyc_ok, (ps, cyc_ok, cyc_bad)
        # OpenSSL keygen -> board encaps -> OpenSSL decaps
        k = priv[ps].generate()
        ekp = k.public_key().public_bytes_raw()
        Kb, cb, _ = b.encaps(ps, ekp)
        assert k.decapsulate(cb) == Kb, ps
        Kb2, cb2, _ = b.encaps(ps, ekp)
        assert cb2 != cb and Kb2 != Kb                                  # fresh m from the TRNG
    ek, _ = b.keygen(512)
    K, c, _ = b.encaps(512, ek)
    assert b.decaps(512, c)[0] == K
    assert _err(b.decaps, 768, bytes(1088)) == 5                        # the key held is 512
    assert b._ask(b"GK\x07\x00\x99\x01", lambda r: r[:3] == b"MKG")[3] == 4     # set 7: bad request
    st = b.stats()
    log = s.finish()
    assert st["jobs"] == 18 and st["errs"] == 5 and st["drop"] == 0 and st["bad"] == 0, st
    assert (st["trng"] >> 31) & 1, st
    check_frame(os.path.join(s.dir, "frame.txt"), st, test_mode=0)
    print(log[-600:])


def _poll(b, cond, what, limit=120):
    t = time.monotonic()
    while True:
        st = b.stats()
        if cond(st):
            return st
        assert time.monotonic() - t < limit, (what, st)
        time.sleep(0.2)


def test_board_bench():
    """the bench ('B' 1, sets in turn with SW13:12 = 3): keygen -> encaps -> decaps passes, jobs from
    the PC refused while it runs (memory reads still answered), 'B' 0 stops it; the rates on the
    screen (a short 'second' build, SEC_CYCLES = 2^18) are drawn"""
    s = Sim("board_bench", sw=0x3000, args=["+frame=frame.txt"], sec=1 << 18)
    b = s.b
    st = b.bench(1)
    assert (st["sw"] >> 31) & 1, st                                 # bench flag
    st = _poll(b, lambda st: st["pass"] >= 6, "bench passes")
    assert st["fail"] == 0, st
    # rates: the jobs of the last whole 'second' (2^18 clocks; a loop of one set ~40-80k clocks)
    rs = [[st["rate_%d_%d" % (a, c)] for c in range(3)] for a in range(3)]
    assert sum(map(sum, rs)) > 0 and all(1 <= sum(r) <= 3 * 8 for r in zip(*rs)), rs
    assert _err(b.keygen, 512) == 7
    b.read(16)                                                      # a memory read is answered
    b.bench(0)
    time.sleep(0.5)
    st = b.stats()
    st2 = b.stats()
    assert st["pass"] == st2["pass"] and st["fail"] == 0 and not (st["sw"] >> 31) & 1, st
    for ps in range(3):
        for k in range(3):
            assert st["cnt_%d_%d" % (ps, k)] >= 2 and st["last_%d_%d" % (ps, k)] > 0, st
    log = s.finish()
    # the frame (drawn after the PC is done, the rates may have moved on by then)
    check_frame(os.path.join(s.dir, "frame.txt"), st, test_mode=0,
                mask=("bits", "ones", "req") + tuple("rate_%d_%d" % (a, c) for a in range(3) for c in range(3)))
    print(log[-600:])


def test_board_bench_from_reset():
    """the bench on by switch from power-up (SW14, set 1024): it waits for the TRNG's start-up test
    instead of counting refusals as failures"""
    s = Sim("board_bench_rst", sw=0x4000 | (2 << 12), sec=1 << 18)
    st = _poll(s.b, lambda st: st["pass"] >= 3, "bench passes")
    assert st["fail"] == 0 and st["cnt_2_0"] >= 3 and st["cnt_0_0"] == 0, st
    s.finish()


def test_board_trng_stuck():
    """the TRNG stuck at 0 (sim +trng_stuck): the repetition test trips, keygen and encaps with
    TRNG seeds refuse (status 6), 'T' refuses, seeds from the PC (test mode) still work, and the
    screen says FAIL"""
    s = Sim("board_trng", sw=0x8000, args=["+frame=frame.txt", "+trng_stuck=3000"])
    b = s.b
    st = _poll(b, lambda st: (st["trng"] >> 30) & 1, "trng fail")
    assert not (st["trng"] >> 31) & 1 and (st["trng"] >> 28) & 3 in (1, 3), hex(st["trng"])
    assert _err(b.keygen, 768) == 6
    assert _err(b.encaps, 768, bytes(1184)) == 6
    assert _err(b.trng) == 6
    t = acvp.load()["keyGen"][31]
    assert b.keygen(t["ps"], t["d"], t["z"])[0] == t["ek"]
    # a keygen refused by the TRNG check never touched KEY: the key made above is still usable
    assert _err(b.keygen, t["ps"]) == 6
    m = bytes(range(32))
    assert b.decaps(t["ps"], R.encaps_internal(t["ps"], t["ek"], m)[1])[0] == R.encaps_internal(t["ps"], t["ek"], m)[0]
    st = b.stats()
    log = s.finish()
    check_frame(os.path.join(s.dir, "frame.txt"), st, test_mode=1)
    print(log[-600:])


def test_board_hostile():
    """what a careless or hostile PC can send: every one-byte datagram (only 'Q' and 'T' answer),
    every request cut short (no answer, counted bad), a W that runs past the input buffer (the
    bytes past 0x1000 are dropped, not written into OUT, and the reply says how many were
    written), R at odd offsets, a W and a G sent without waiting; a refused dk load leaves the key
    the board made usable (it never reached KEY); the board still works afterwards"""
    from cryptography.hazmat.primitives.asymmetric import mlkem
    s = Sim("board_hostile", sw=0x8000)
    b, net = s.b, s.net

    def ask(p, t=2.0):
        net.udp(p, H.PORT, sport=SPORT)
        r = net.poll(t)
        return None if r is None else r[4]

    for c in range(256):                                               # all at once: none answers
        if c not in b"QT":
            net.udp(bytes([c]), H.PORT, sport=SPORT)
    assert net.poll(1.0) is None
    assert ask(b"Q")[:3] == b"MKS" and ask(b"T")[:3] == b"MKT"
    short = [b"WX", b"GK", b"GK\x01", b"GK\x01\x00", b"GK\x01\x00\x00", b"R\x00", b"R\x00\x00\x00", b"B"]
    for p in short:
        assert ask(p, 0.3) is None, p
    st = b.stats()
    assert st["bad"] == 254 + len(short) and st["drop"] == 0 and st["req"] == 254 + 3 + len(short), st    # + Q, T and this Q
    # the board's own key survives a refused load, of the same set or another
    ek, _ = b.keygen(768)
    dk_bad = bytearray(R.keygen_internal(768, bytes(32), bytes(32))[1])
    dk_bad[-40] ^= 1                                                   # H(ek) no longer matches
    assert _err(b.load, 768, bytes(dk_bad)) == 2
    assert _err(b.load, 1024, bytes(3168)) == 2
    K, c = mlkem.MLKEM768PublicKey.from_public_bytes(ek).encapsulate()
    assert b.decaps(768, c)[0] == K
    # a W running past IN: only what fits is written, OUT is untouched
    K2, c2, _ = b.encaps(768, ek)
    out = b.read(len(c2) + 32)
    assert ask(b"W\x0f\xf0" + b"\xaa" * 64) == b"MKW\0\x0f\xf0\x00\x10"
    assert ask(b"W\x10\x00" + b"\x55" * 4) == b"MKW\0\x10\x00\x00\x00"
    assert ask(b"W\xff\xff" + b"\x55" * 4) == b"MKW\0\xff\xff\x00\x00"
    assert b.read(len(c2) + 32) == out
    # R at the edges of OUT
    n = len(c2) + 32
    for off, want, have in [(0xFFFF, 0xFFFF, 0), (n - 1, 5, 1), (n, 1, 0), (0, 0, 0), (0, 2000, 1024)]:
        r = ask(b"R" + struct.pack(">HH", off, want))
        assert r[:8] == b"MKR\0" + struct.pack(">HH", off, have) and len(r) == 8 + have, (off, want)
    assert r[8:] == out[:1024]
    # W and G back to back, without waiting for the first reply
    net.udp(b"W\x00\x00" + c, H.PORT, sport=SPORT)
    net.udp(b"GD\x01\x00\x12\x34", H.PORT, sport=SPORT)
    r1, r2 = net.poll(60.0), net.poll(15.0)
    st = b.stats()
    assert r1[4][:3] == b"MKW", r1
    if r2 is None:                                                     # the G came while W was served
        assert st["drop"] == 1, st
    else:                                                              # or both served, in order
        assert st["drop"] == 0 and r2[4][:4] == b"MKG\0", (r2, st)
    assert b.decaps(768, c)[0] == K
    s.finish()
