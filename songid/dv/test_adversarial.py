"""Inputs chosen to stress the recognizer RTL against the bit-exact model (review of PR #119):
  * songs the other tests never use, at full scale and clipped, full-scale white noise (the most
    peaks and pairs a clip can make, so the pair ring and the matcher's hand-off stall the most),
    a clipped square wave, clip lengths around one frame (511 .. 769 samples), samples one every
    7 clocks and as fast as taken
  * a library whose entries all vote for one offset bin in five songs at once: the 8-bit counters
    saturate at 255 and the decision breaks a five-way tie by the lowest song number
    (make -C songid test runs these too)"""
import os

import numpy as np

import sidv as V

M, S = V.M, V.S
KEYS = ["match", "s1", "c1", "s2", "c2", "off", "secs", "frames", "peaks", "pairs", "hits", "votes"]


def engine_exe():
    return V.build("si_engine_tb", V.BF + V.core_srcs() + [os.path.join(V.TB, "si_engine_tb.sv")],
                   defines=["BF_NMIC_OVERRIDE=2"])


def run_engine(name, lib, clips):
    """clips: [(pace, samples)], each cut with a result; every pair and result == the model's"""
    items = [("W",) + t for t in V.lib_writes(lib)]
    e = M.Engine(lib)
    want, pairs = [], []
    for seq, (pace, c) in enumerate(clips, 1):
        items += [("A", pace, c), ("X", 1, 0, seq)]
        r = e.clip(c, report=True)
        pairs += list(zip([int(q) for q in r["keys"]], [int(q) for q in r["t1"]]))
        want.append(r)
    d = os.path.join(V.BUILD, name)
    os.makedirs(d, exist_ok=True)
    V.write_engine_stim(os.path.join(d, "stim.txt"), items)
    V.run(engine_exe(), name, ["+in=stim.txt", "+out=out.txt"])
    o = V.parse_engine(os.path.join(d, "out.txt"))
    assert o["P"] == pairs, (len(o["P"]), len(pairs))
    got = {r["seq"]: r for r in o["R"]}
    for seq, r in enumerate(want, 1):
        g = got[seq]
        assert all(g[k] == int(r[k]) for k in KEYS), (seq, {k: (g[k], int(r[k])) for k in KEYS})
    assert o["D"] == e.dcol and (o["C"] == e.ram).all()
    return want


def test_engine_stress():
    seeds = [301, 302, 303, 304]
    lib = V.make_lib(seeds, seconds=60.0)
    fs = int(M.FS)
    rng = np.random.default_rng(5)
    t = np.arange(6 * fs)
    clips = [(1, V.clip_of(V.song(302, 60.0), 30 * fs, 5 * fs, 1.0)),                      # full scale
             (1, V.clip_of(V.song(304, 60.0), 20 * fs, 5 * fs, 16.0)),                     # clipped hard
             (1, np.clip(np.round(rng.normal(0, 12000, 6 * fs)), -32768, 32767).astype(np.int64)),
             (1, np.where(np.sin(2 * np.pi * 440 * t / M.FS) > 0, 32767, -32768).astype(np.int64)),
             (7, V.clip_of(V.song(303, 60.0), 40 * fs, 4 * fs, 0.5, snr=0, seed=9))]       # slow samples
    for n in (511, 512, 513, 767, 768, 769):                                              # about one frame
        clips.append((1, V.clip_of(V.song(301, 60.0), 10 * fs, n, 0.5)))
    want = run_engine("adv_stress", lib, clips)
    assert want[0]["match"] and want[0]["s1"] == 1
    assert want[2]["pairs"] > 150 and not want[2]["match"]


def test_engine_saturate():
    """five songs with the same entries; a clip whose pairs all land in one bin: counters stop at 255"""
    fs = int(M.FS)
    x = np.clip(np.round(np.random.default_rng(11).normal(0, 12000, 12 * fs)), -32768, 32767).astype(np.int64)
    keys, t1, _, _ = M.fingerprint(x)
    assert len(keys) > 400
    lib = M.Library(dict(M.P, REP=1 << 30))
    for s in (3, 4, 5, 6, 7):
        lib.add(s, keys, t1, "SAT %d" % s)
    lib.build()
    want = run_engine("adv_saturate", lib, [(1, x), (1, x[: 3 * fs])])
    assert want[0]["c1"] == 255 and want[0]["c2"] == 255 and want[0]["s1"] == 3 and want[0]["s2"] == 4
    assert not want[0]["match"]                          # a tie is never a match (margin 4)


# ---- the whole board: random datagrams ------------------------------------------------------------------
def expect_status(pl, mic=False):
    """what si_udp answers to a datagram to its port: 0 taken, 1 bad, 2 the microphone is the source"""
    n = len(pl)
    c = pl[:1]
    if c == b"A":
        bad = n < 3 or n % 2 == 0
    elif c in (b"E", b"S", b"Q"):
        bad = n != 3
    elif c == b"W":
        bad = n < 7
        if not bad:
            r, a, nd = pl[3], int.from_bytes(pl[4:7], "big"), n - 7
            if r >> 2:
                bad = True
            elif r == 0:
                bad = nd % 3 != 0 or a + nd // 3 > 1 << M.P["HB"]
            elif r == 1:
                bad = nd % 3 != 0 or a + nd // 3 > M.P["MAXE"]
            elif r == 2:
                bad = a + nd > 512
            else:
                bad = nd % 2 != 0 or a + nd // 2 > 7
    else:
        bad = True
    if bad:
        return 1
    return 2 if mic and c in (b"A", b"E", b"S") else 0


def random_datagram(rng, seq):
    """a datagram to port 29000 that doesn't change the library (title writes are allowed)"""
    s = seq.to_bytes(2, "big")
    k = int(rng.integers(9))
    if k == 0:                                           # any bytes
        return bytes(rng.integers(0, 256, int(rng.integers(1, 40))).astype(np.uint8))
    if k == 1:                                           # a known command, a wrong length
        c = bytes([b"AESQW"[int(rng.integers(5))]])
        return c + bytes(rng.integers(0, 256, int(rng.choice([0, 1, 3, 4]))).astype(np.uint8))
    if k == 2:                                           # 'A' with half a sample
        return b"A" + s + bytes(rng.integers(0, 256, 2 * int(rng.integers(0, 20)) + 1).astype(np.uint8))
    if k in (3, 4, 5):                                   # a write: any region byte, addresses near the ends
        reg = int(rng.choice([0, 1, 2, 3, 4, 0x81, 0xFF]))
        top = {0: 1 << M.P["HB"], 1: M.P["MAXE"], 2: 512, 3: 7}.get(reg, 8)
        a = int(max(0, top - rng.integers(0, 12))) if rng.random() < 0.7 else int(rng.integers(0, 1 << 24))
        nd = int(rng.integers(0, 40))
        pl = b"W" + s + bytes([reg]) + a.to_bytes(3, "big") + bytes(rng.integers(0, 256, nd).astype(np.uint8))
        if expect_status(pl) == 0 and reg in (0, 1, 3) and nd > 0:
            pl = pl + b"\x00" if reg != 2 and (nd + 1) % (3 if reg < 2 else 2) else pl + b"\x00\x00\x00\x00"
            if expect_status(pl) == 0:
                pl = b"W" + s + bytes([reg]) + (top + 1).to_bytes(3, "big") + pl[7:]
        return pl
    if k == 6:                                           # a title write (changes only the screen)
        a = int(rng.integers(0, 512))
        nd = int(rng.integers(0, 600 - a)) if rng.random() < 0.5 else 512 - a
        return b"W" + s + b"\x02" + a.to_bytes(3, "big") + bytes(rng.integers(0, 40, nd).astype(np.uint8))
    if k == 7:                                           # a query
        return b"Q" + s
    return bytes([int(rng.integers(0, 256))]) + s        # any command byte, the right length


def test_board_fuzz():
    """300 random datagrams between the pieces of a clip and a cut without a result: each is
    answered as expect_status says, nothing in the library changes, the counters add up, and the
    clips' results are still the model's"""
    import test_board as TB
    rng = np.random.default_rng(2027)
    lib = V.make_lib([301, 302, 303], seconds=40.0)
    cfg = dict(M.CFG_DEF, nsongs=3)
    m = V.CoreModel(lib)
    m.apply(("G", cfg))
    b = TB.Board("board_fuzz")
    b.load(lib, cfg)
    fs = int(M.FS)
    x = V.clip_of(V.song(302, 40.0), 20 * fs, 4 * fs, 0.5)
    chunks = M.audio_chunks(x)
    nbad = ngood = 0
    for ci, ch in enumerate(chunks):
        for _ in range(300 // len(chunks)):
            pl = random_datagram(rng, b.next())
            if pl[:1] in (b"E", b"S") and len(pl) == 3:
                pl = b"Z" + pl[1:]                       # (cuts are tested below)
            if pl[:1] == b"A" and expect_status(pl) == 0:
                pl = pl + b"\x00"                        # (a whole sample would join the clip)
            want = expect_status(pl)
            r = b.request(pl, secs=60)
            assert r["kind"] == ("T" if want == 0 and pl[:1] == b"Q" else "K"), (pl[:12], r)
            if r["kind"] == "K":
                assert r["status"] == want, (pl[:12], r, want)
            nbad += want == 1
            ngood += want == 0
        r = b.request(M.dg_audio(b.next(), ch))
        assert r["status"] == 0
        if ci == 1:                                      # a cut without a result, then the clip again
            assert b.request(M.dg_start(b.next()))["status"] == 0
            m.apply(("A", 0, np.concatenate(chunks[:2])))
            m.apply(("X", 0, b.seq))
            for c2 in chunks[:2]:
                assert b.request(M.dg_audio(b.next(), c2))["status"] == 0
    r = b.request(M.dg_end(b.next()))
    m.apply(("A", 0, x))
    m.apply(("X", 1, b.seq))
    assert r["kind"] == "R" and all(int(r[k]) == int(m.res.get(k, 0)) for k in TB.KEYS), \
        {k: (r[k], int(m.res.get(k, 0))) for k in TB.KEYS}
    assert m.res["match"] and m.res["s1"] == 1
    st = b.request(M.dg_query(b.next()))
    assert st["bad"] == nbad and st["dropped"] == 0 and st["clips"] == 2, (st, nbad)
    # an 'E' right behind an 'E', then an 'S', sent without waiting (not what si_host.py does: it
    # sends one request at a time). The second 'E' and the 'S' each wait at their first byte in the
    # stack while the cut ahead is worked off, which holds every answer back, and an answer still
    # waiting is replaced by the next (README "Protocol"): whatever comes back must be right, and
    # what doesn't must be counted dropped
    y = V.clip_of(V.song(303, 40.0), 25 * fs, 4 * fs, 0.5)
    for c in M.audio_chunks(y):
        assert b.request(M.dg_audio(b.next(), c))["status"] == 0
    s1, s2, s3 = b.next(), b.next(), b.next()
    for pl in (M.dg_end(s1), M.dg_end(s2), M.dg_start(s3)):
        b.net.udp(pl, M.PORT, sport=TB.SPORT)
    m.apply(("A", 0, y))
    m.apply(("X", 1, s1))
    want = {s1: dict(m.res)}
    m.apply(("X", 1, s2))
    want[s2] = dict(m.res)
    assert want[s1]["match"] and want[s1]["s1"] == 2 and want[s2]["frames"] == 0
    got = {}
    import time
    t0 = time.monotonic()
    while time.monotonic() - t0 < 20:
        d = b.net.poll(1.0)
        if d:
            q = M.parse_reply(d[4])
            got[q["seq"]] = q
    for s, q in got.items():
        if s == s3:
            assert q["kind"] == "K" and q["status"] == 0, q
        else:
            e = want[s]
            assert q["kind"] == "R" and all(int(q[k]) == int(e.get(k, 0)) for k in TB.KEYS), (s, q)
    st2 = b.request(M.dg_query(b.next()))
    assert len(got) + st2["dropped"] == 3 and st2["clips"] == 5, (got.keys(), st2)
    b.finish()
