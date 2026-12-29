"""Block tests of the market data engine (mde/rtl/md_engine.sv) under Verilator.

    python3 -m pytest -q mde/dv/test_mde.py          (make -C mde test)

Every test makes a list of UDP datagrams (feed and control), runs them through the RTL
(dv/tb/md_tb.sv, which plays the netstack's side of the app port) and through the reference
model (mde/model/md_model.py), and requires the same datagrams out, byte for byte and in the
same order: top-of-book updates, re-requests and control replies. The counters ('Q' at the
end) must match too, except the latency ones, which only the hardware measures.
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
import md_model as M      # noqa: E402

BUILD = os.path.join(HERE, "build")
VCOV = os.environ.get("MDE_VCOV") == "1"
COV_MAIN = os.path.join(REPO, "beamformer", "dv", "tb", "bf_cov_main.cpp")
RTL = [os.path.join(REPO, "netstack", "rtl", "net_pkg.sv")] + \
    [os.path.join(ROOT, "rtl", l.strip()) for l in open(os.path.join(ROOT, "rtl", "mde.f")) if l.strip()]
PC_IP = 0xC0A80701                   # 192.168.7.1: the control PC
EXCH_IP = 0xC0A80702                 # 192.168.7.2: the exchange (feed source, request server)
REQ_PORT = 26500
LAT = ("lat_n", "lat_min", "lat_max", "lat_sum") + tuple("hist%d" % i for i in range(16))


def build(top, srcs, params, tag):
    name = "%s_%s%s" % (top, tag, "_cov" if VCOV else "")
    obj = os.path.join(BUILD, "obj_" + name)
    exe = os.path.join(obj, "V" + top)
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in srcs):
        return exe
    os.makedirs(obj, exist_ok=True)
    if VCOV:
        head = ["--cc", "--exe", "--build", COV_MAIN, "-CFLAGS", "-DVTOP=V%s -DVTOP_H=V%s.h" % (top, top),
                "--coverage-line", "--coverage-toggle", "--coverage-underscore"]
    else:
        head = ["--binary"]
    cmd = (["verilator"] + head + ["--timing", "-j", "0", "-O3", "--assert", "-Wno-fatal", "-Wno-lint",
           "-Wno-style", "-Wno-UNOPTFLAT", "-Wno-INITIALDLY", "--x-initial", "unique", "--x-assign", "unique",
           "--top-module", top, "--Mdir", obj, "-o", "V" + top]
           + ["-G%s=%d" % kv for kv in params.items()] + srcs)
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return exe


def tb_params(p):
    return {"NSYM": p.get("nsym", 8), "LEVELS": p.get("levels", 1024), "HB": p.get("hb", 10),
            "WAYS": p.get("ways", 4), "REQ_WAIT": 0 if p.get("every") else 0x7FFFFFFF}


def run_rtl(name, dgrams, gap=0, stall=0, seed=1, quiet=1, **p):
    """dgrams: list of (dport, sip, sport, ts, payload) -> list of (dip, dport, sport, tsreq, payload)"""
    params = tb_params(p)
    tag = "_".join("%s%d" % kv for kv in sorted(params.items()))
    exe = build("md_tb", RTL + [os.path.join(HERE, "tb", "md_tb.sv")], params, tag)
    d = os.path.join(BUILD, name)
    os.makedirs(d, exist_ok=True)
    fin, fout = os.path.join(d, "in.txt"), os.path.join(d, "out.txt")
    with open(fin, "w") as f:
        for dport, sip, sport, ts, pl in dgrams:
            f.write("%d %08x %d %d %d\n%s\n" % (dport, sip, sport, ts, len(pl), " ".join("%02x" % b for b in pl)))
    args = [exe, "+in=" + fin, "+out=" + fout, "+gap=%d" % gap, "+stall=%d" % stall, "+seed=%d" % seed, "+quiet=%d" % quiet,
            "+verilator+rand+reset+2", "+verilator+seed+%d" % (seed + 1)]     # RAMs start as noise
    if VCOV:
        os.makedirs(os.path.join(BUILD, "cov"), exist_ok=True)
        args.append("+cov=" + os.path.join(BUILD, "cov", name + ".dat"))
    r = subprocess.run(args, cwd=d, capture_output=True, text=True, timeout=1800)
    assert "DONE" in r.stdout, r.stdout[-3000:] + r.stderr[-3000:]
    out = []
    for line in open(fout):
        v = line.split()
        out.append((int(v[0], 16), int(v[1]), int(v[2]), int(v[3]), bytes(int(x, 16) for x in v[5:])))
    return out


def run_model(eng, dgrams):
    out = []
    for dport, sip, sport, ts, pl in dgrams:
        if dport == M.FEED_PORT:
            for kind, p in eng.feed(pl, ts):
                if kind == "pub":
                    out.append((eng.pub_ip, eng.pub_port, M.PUB_PORT, p))
                else:
                    out.append((eng.req_ip, eng.req_port, M.FEED_PORT, p))
        elif dport == M.CTRL_PORT:
            r = eng.control(pl)
            if r is not None:
                out.append((sip, sport, M.CTRL_PORT, r))
    return out


def compare(name, dgrams, gap=0, stall=0, seed=1, **p):
    """run both, require the same datagrams; returns (hardware outputs, model engine)"""
    eng = M.Engine(nsym=p.get("nsym", 8), levels=p.get("levels", 1024), hb=p.get("hb", 10),
                   ways=p.get("ways", 4), req_every_gap=p.get("every", False))
    dgrams = dgrams + [ctrl(b"Q")]
    want = run_model(eng, dgrams)
    got = run_rtl(name, dgrams, gap, stall, seed, **p)
    hw_stats = M.parse_stats(got[-1][4])
    sw_stats = M.parse_stats(want[-1][3])
    for k in M.STATS:
        if k not in LAT:
            assert hw_stats[k] == sw_stats[k], "counter %s: rtl %d model %d" % (k, hw_stats[k], sw_stats[k])
    assert len(got) == len(want), "rtl sent %d datagrams, model %d" % (len(got), len(want))
    for i, (g, w) in enumerate(zip(got[:-1], want[:-1])):
        assert g[:3] == w[:3], "datagram %d goes to %s, model %s" % (i, g[:3], w[:3])
        if g[4][:1] == b"q":                           # counters: not the latency ones
            gs, ws = M.parse_stats(g[4]), M.parse_stats(w[3])
            assert all(gs[k] == ws[k] for k in M.STATS if k not in LAT), (i, gs, ws)
            continue
        assert g[4] == w[3], "datagram %d differs:\n rtl   %s\n model %s" % (i, g[4].hex(), w[3].hex())
        assert g[3] == 0 or g[4][:1] == b"T"           # only updates are timed
    return got, eng, hw_stats


def tops_after(syms, msgs, nsym=8, levels=1024):
    """the model's tops after 0, 1, 2, ... applied messages: list of [top per slot]"""
    e = M.Engine(nsym=nsym, levels=levels)
    e.control(M.config([(l, b) for l, _, b in syms]))
    out = [[e.top(s) for s in range(nsym)]]
    for m in msgs:
        e.message(m)
        out.append([e.top(s) for s in range(nsym)])
    return out


def check_updates(syms, msgs, pubs, nsym=8, levels=1024):
    """updates that may fold several datagrams together: each carries the sequence number its
    snapshot reflects; the slots it lists must hold the model's tops after that many messages,
    and every slot it leaves out must be unchanged since its last update. Returns the last tops."""
    tops = tops_after(syms, msgs, nsym, levels)
    last = [(0, 0, 0, 0)] * nsym
    fseq_prev = 0
    for i, pl in enumerate(pubs):
        pseq, fseq, _, ent = M.parse_pub(pl)
        assert pseq == i, "update %d carries pub_seq %d" % (i, pseq)
        assert fseq >= fseq_prev
        fseq_prev = fseq
        want = tops[fseq - 1]
        for s in range(nsym):
            if s in ent:
                assert ent[s][0] == (syms[s][0] if s < len(syms) else 0)
                assert ent[s][1:] == want[s], "update %d slot %d: %s, model %s" % (i, s, ent[s], want[s])
                assert ent[s][1:] != last[s], "update %d lists slot %d unchanged" % (i, s)
                last[s] = ent[s][1:]
            else:
                assert want[s] == last[s], "update %d leaves out slot %d, which changed" % (i, s)
    assert last == tops[-1], "the last tops aren't the model's final ones"
    return last


def ctrl(p, ts=0):
    return (M.CTRL_PORT, PC_IP, 40000, ts, p)


def feed(p, ts=0):
    return (M.FEED_PORT, EXCH_IP, 26400, ts, p)


def symbols(n, rnd):
    return [(100 + 7 * i, b"SIM%c" % (65 + i), rnd.randrange(5, 500) * 100 * 100) for i in range(n)]


def cfg(syms, req=True, **kw):
    return ctrl(M.config([(l, b) for l, _, b in syms], req_ip=EXCH_IP if req else 0,
                         req_port=REQ_PORT if req else 0, **kw))


# ---- tests ------------------------------------------------------------------------------------------
def test_feed():
    """a long synthetic feed for 8 symbols, every packet in order: every update exact"""
    rnd = random.Random(11)
    syms = symbols(8, rnd)
    ex = M.Exchange(rnd, syms, edge=0.02, max_msgs=10)
    dg = [cfg(syms)] + [feed(ex.packet(), ts=1000 * i) for i in range(1500)]
    got, eng, st = compare("feed", dg)
    assert st["pubs"] > 800 and st["applied"] == ex.seq - 1 and st["rejected"] > 0


def test_handshakes():
    """the same with gaps inside the input datagrams and stalls on the output"""
    rnd = random.Random(12)
    syms = symbols(5, rnd)
    ex = M.Exchange(rnd, syms, edge=0.02, max_msgs=6)
    dg = [cfg(syms)] + [feed(ex.packet(), ts=77 * i) for i in range(500)]
    compare("handshakes", dg, gap=40, stall=40, seed=5)


def test_back_to_back():
    """datagrams back to back (the next starts as soon as the stack may hand it over), stalls on
    the output: updates fold datagrams together while the last one waits; each is still exact
    for the sequence number it carries"""
    rnd = random.Random(23)
    syms = symbols(6, rnd)
    ex = M.Exchange(rnd, syms, edge=0.02, max_msgs=3)
    dg = [cfg(syms)] + [feed(ex.packet(), ts=i) for i in range(800)] + [ctrl(b"Q")]
    got = run_rtl("back_to_back", dg, stall=60, quiet=0, seed=9)
    pubs = [g[4] for g in got if g[4][:1] == b"T"]
    st = M.parse_stats(got[-1][4])
    check_updates(syms, ex.msgs, pubs)
    assert st["applied"] == ex.seq - 1 and st["pubs"] == len(pubs)
    folded = sum(1 for p in pubs if M.parse_pub(p)[3])
    print("\n%d datagrams -> %d updates" % (800, folded))
    assert len(pubs) < 700                     # some were folded together


def test_sequence():
    """duplicates, overlapping re-sends (repacked), heartbeats, an end of session, another
    session's packets, packets for no configured symbol"""
    rnd = random.Random(13)
    syms = symbols(3, rnd)
    ex = M.Exchange(rnd, syms, max_msgs=6)
    other = M.Exchange(random.Random(99), syms, session=b"OTHER00001")
    dg = [cfg(syms)]
    for i in range(300):
        p = ex.packet()
        dg.append(feed(p))
        if i % 17 == 3:
            dg.append(feed(p))                                   # the same packet again
        if i % 23 == 5:                                          # an overlap: the last few again,
            s = struct.unpack(">Q", p[10:18])[0]                 # repacked across packets
            for q in ex.answer(M.mold_request(ex.session, max(1, s - 4), 9), max_msgs=3):
                dg.append(feed(q))
        if i % 29 == 7:
            dg.append(feed(M.mold(ex.session, struct.unpack(">Q", p[10:18])[0], [], 0)))   # old heartbeat
            dg.append(feed(ex.heartbeat()))                      # a current one
        if i % 31 == 9:
            dg.append(feed(other.packet()))                      # another session: dropped
    dg.append(feed(ex.end_of_session()))
    _, _, st = compare("sequence", dg)
    assert st["dup"] > 100 and st["bad_session"] > 5 and st["eos"] == 1 and st["gaps"] == 0


def test_gaps():
    """lost packets: a re-request for each gap, the answers (some lost again, some late,
    repacked) fill it, and the book comes back exact"""
    rnd = random.Random(14)
    syms = symbols(4, rnd)
    ex = M.Exchange(rnd, syms, max_msgs=8)
    eng = M.Engine(req_every_gap=True)   # only to see the requests the engine will send
    dg = [cfg(syms)]
    eng.control(dg[0][4])
    later = []

    def push(q):
        dg.append(feed(q))
        for kind, r in eng.feed(q):
            if kind == "req":
                ans = ex.answer(r, max_msgs=rnd.choice((2, 5, 20)))
                if rnd.random() < 0.2:
                    ans = ans[1:]        # an answer lost too: the next packet asks again
                later.append(ans)

    for i in range(400):
        p = ex.packet()
        if rnd.random() < 0.08:
            continue                     # lost
        if i % 50 == 49:
            push(ex.heartbeat())
        push(p)
        if later and rnd.random() < 0.6:
            for q in later.pop(0):
                push(q)
    while later:
        for q in later.pop(0):
            push(q)
    dg.append(feed(ex.heartbeat()))      # the tail: asks for anything still missing
    _, eng2, st = compare("gaps", dg, every=True)
    assert st["gaps"] > 20 and st["requests"] > 20 and st["applied"] == ex.seq - 1


def test_gap_tail():
    """only heartbeats after a lost last packet: the heartbeat's number shows the gap"""
    rnd = random.Random(15)
    syms = symbols(2, rnd)
    ex = M.Exchange(rnd, syms)
    dg = [cfg(syms)] + [feed(ex.packet()) for _ in range(20)]
    lost = ex.packet()
    dg += [feed(ex.heartbeat()), feed(ex.heartbeat())]           # one request, not two
    dg += [feed(lost), feed(ex.heartbeat())]
    _, _, st = compare("gap_tail", dg)
    assert st["requests"] == 1 and st["gaps"] == 2


def test_request_every_gap():
    """REQ_WAIT = 0: every gap packet asks again"""
    rnd = random.Random(16)
    syms = symbols(2, rnd)
    ex = M.Exchange(rnd, syms)
    dg = [cfg(syms)] + [feed(ex.packet()) for _ in range(10)]
    ex.packet()
    dg += [feed(ex.packet()) for _ in range(5)]
    _, _, st = compare("every", dg, every=True)
    assert st["requests"] == 5


def test_no_request_server():
    """no request server configured: gaps are counted, nothing is sent"""
    rnd = random.Random(17)
    syms = symbols(2, rnd)
    ex = M.Exchange(rnd, syms)
    dg = [cfg(syms, req=False)] + [feed(ex.packet()) for _ in range(5)]
    ex.packet()
    dg += [feed(ex.packet()) for _ in range(5)]
    _, _, st = compare("noreq", dg)
    assert st["requests"] == 0 and st["gaps"] == 5


def test_malformed():
    """short packets, packets that end inside a length or a message, zero-length and short
    messages, unknown types, symbols not configured, other ports, bad control datagrams"""
    rnd = random.Random(18)
    syms = symbols(2, rnd)
    loc0, _, base0 = syms[0]
    S = b"SIM0000001"
    a = M.add(loc0, 5, b"B", 100, b"SIMA", base0 + 300)
    dg = [ctrl(b"C" + bytes(10)), ctrl(b"Z"), ctrl(b"C"), cfg(syms)]
    dg += [feed(b""[:0] + b"x"), feed(S + bytes(5))]                   # 1 and 15 bytes
    dg += [feed(M.mold(S, 1, [a]))]                                     # session adopted, msg 1
    dg += [feed(M.mold(S, 2, [a[:20]]))]                                # too short for 'A'
    dg += [feed(M.mold(S, 3, [b""]))]                                   # zero length
    dg += [feed(M.mold(S, 4, [b"Z" + bytes(30), M.add(999, 6, b"S", 1, b"X", base0)]))]
    dg += [feed(M.mold(S, 6, [M.add(loc0, 7, b"S", 50, b"SIMA", base0 + 900)])[:-5])]  # cut in the message
    dg += [feed(M.mold(S, 6, [M.add(loc0, 7, b"S", 50, b"SIMA", base0 + 900), a], count=3))]  # count says 3
    dg += [feed(M.mold(S, 8, [a])[:21])]                                # cut in the length
    dg += [feed(M.mold(S, 8, [a + b"extra bytes"]) + b"trailing")]      # longer message + trailing
    dg += [(9999, PC_IP, 1, 0, b"another port")]
    dg += [feed(M.mold(S, 9, [M.add(loc0, 8, b"Q", 50, b"SIMA", base0 + 900),          # bad side
                               M.add(loc0, 9, b"B", 0, b"SIMA", base0 + 900),          # no shares
                               M.add(loc0, 10, b"B", 5, b"SIMA", base0 + 901),         # off the grid
                               M.add(loc0, 11, b"B", 5, b"SIMA", base0 - 100),         # below base
                               M.add(loc0, 12, b"B", 5, b"SIMA", base0 + 102400),      # past the top
                               M.add(loc0, 13, b"B", 5, b"SIMA", base0 + 102300),      # the top level
                               M.executed(loc0, 777, 5, 1), M.delete(loc0, 778),
                               M.replace(loc0, 779, 780, 5, base0)]))]
    _, _, st = compare("malformed", dg)
    assert st["malformed"] == 7 and st["other_type"] == 1 and st["other_symbol"] == 1
    assert st["rejected"] == 5 and st["unknown_ref"] == 3


def test_book_semantics():
    """hand-made cases: levels adding up, partial and over-size executions, the best level
    emptying (the next best found through the bitmap, across bitmap words), replace to a new
    price, a replace whose new price is out of the window, crossing books"""
    rnd = random.Random(19)
    syms = symbols(2, rnd)
    l, _, b = syms[0]
    S = b"SIM0000001"
    m = [M.add(l, 1, b"B", 100, b"A", b + 500 * 100), M.add(l, 2, b"B", 200, b"A", b + 500 * 100),
         M.add(l, 3, b"B", 300, b"A", b + 10 * 100), M.add(l, 4, b"S", 50, b"A", b + 1023 * 100),
         M.add(l, 5, b"S", 60, b"A", b + 31 * 100), M.add(l, 6, b"S", 70, b"A", b + 32 * 100)]
    seq = 1
    dg = [cfg(syms)]
    for x in m:
        dg.append(feed(M.mold(S, seq, [x])))
        seq += 1
    for x in (M.executed(l, 1, 30, 1), M.executed(l, 1, 1000, 2), M.cancel(l, 2, 150),
              M.delete(l, 2), M.delete(l, 5), M.replace(l, 6, 16, 10, b + 600 * 100),
              M.replace(l, 3, 13, 10, b + 5000 * 100), M.executed_px(l, 16, 10, 3, 1),
              M.add(l, 20, b"S", 1, b"A", b + 0), M.add(l, 21, b"B", 1, b"A", b + 1023 * 100),
              M.delete(l, 21), M.delete(l, 20), M.delete(l, 4)):
        dg.append(feed(M.mold(S, seq, [x])))
        seq += 1
    compare("book", dg)


def test_share_wrap():
    """shares at a level add up in 32 bits, as the RTL's ladder word does: two orders of 2^31
    shares at one level wrap the level to 0 shares (it stays a level until an order there
    leaves); a wrap past zero keeps the remainder. The model must agree byte for byte."""
    rnd = random.Random(25)
    syms = symbols(1, rnd)
    l, _, b = syms[0]
    S = b"SIM0000001"
    h = 0x8000_0000
    msgs = [M.add(l, 1, b"B", h, b"A", b + 100 * 100), M.add(l, 2, b"B", 5, b"A", b + 90 * 100),
            M.add(l, 3, b"B", h, b"A", b + 100 * 100),          # level 100 wraps to 0 shares
            M.executed(l, 2, 5, 1),                              # level 90 empties
            M.add(l, 4, b"B", 7, b"A", b + 100 * 100),           # 0 + 7
            M.delete(l, 1), M.delete(l, 3),                      # 7 - 2^31 - 2^31 = 7
            M.delete(l, 4),                                      # 0: now the level empties
            M.add(l, 5, b"S", 0xFFFF_FFFF, b"A", b + 200 * 100),
            M.add(l, 6, b"S", 2, b"A", b + 200 * 100),           # wraps to 1
            M.cancel(l, 5, 0xFFFF_FFFF), M.delete(l, 6)]
    dg = [cfg(syms)] + [feed(M.mold(S, i + 1, [x])) for i, x in enumerate(msgs)]
    compare("share_wrap", dg)


def test_table_full():
    """a tiny order table (16 buckets x 2 ways): full buckets drop orders, the book stays
    exactly the model's"""
    rnd = random.Random(20)
    syms = symbols(4, rnd)
    ex = M.Exchange(rnd, syms, max_msgs=8)
    dg = [cfg(syms)] + [feed(ex.packet()) for _ in range(300)]
    _, _, st = compare("full", dg, hb=4, ways=2)
    assert st["table_full"] > 50


def test_small():
    """other parameters: 2 slots, 64 levels (2 bitmap words), 1 way"""
    rnd = random.Random(21)
    syms = [(5, b"AA", 1000000), (6, b"BB", 2000000)]
    ex = M.Exchange(rnd, syms, max_msgs=8, depth=30, spread=4)
    for l, _, bb in syms:
        ex.mid[l] = bb + 32 * 100
    dg = [cfg(syms)] + [feed(ex.packet()) for _ in range(300)]
    _, _, st = compare("small", dg, nsym=2, levels=64, hb=6, ways=1)
    assert st["rejected"] > 20


def test_one_word():
    """32 levels: one bitmap word a book (the formal proof's configuration), 1 slot"""
    rnd = random.Random(24)
    syms = [(9, b"ONE", 500000)]
    ex = M.Exchange(rnd, syms, max_msgs=5, depth=12, spread=4)
    ex.mid[9] = 500000 + 16 * 100
    dg = [cfg(syms)] + [feed(ex.packet()) for _ in range(300)]
    _, _, st = compare("one_word", dg, nsym=1, levels=32, hb=3, ways=2)
    assert st["rejected"] > 10 and st["pubs"] > 20


def test_reconfigure():
    """'C' in the middle: books, counters and the session start over (a new session is taken)"""
    rnd = random.Random(22)
    syms = symbols(3, rnd)
    ex = M.Exchange(rnd, syms)
    ex2 = M.Exchange(random.Random(5), syms, session=b"SECOND0001")
    dg = [cfg(syms)] + [feed(ex.packet()) for _ in range(50)]
    dg += [ctrl(b"Q"), cfg(syms[:2], pub_ip=0xEF000099, pub_port=7777)]
    dg += [feed(ex2.packet()) for _ in range(50)]
    compare("reconfig", dg)
