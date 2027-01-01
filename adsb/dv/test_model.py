"""The bit-exact model (adsb/model/ab_model.py) on its own: the CRC against the generator's long
division, published example messages (identity, CPR position, velocity), CPR decoding against the
float encoder everywhere on the globe, the CORDIC, the magnitude, the preamble detector and the
engine's corrections on simple cases, chunked == whole stream, the datagrams, the generated RTL
tables. (make -C adsb model)"""
import math
import os
import subprocess

import numpy as np
import pytest

import abdv as V
from abdv import M, G


def hexbits(h):
    return M.bytes_to_bits(bytes.fromhex(h), 4 * len(h))


def test_crc_vs_long_division():
    """the table-driven residual == the generator's own long division; each syndrome is the
    residual of a single flipped bit"""
    rng = np.random.default_rng(1)
    for _ in range(300):
        nb = int(rng.choice([56, 112]))
        b = [int(x) for x in rng.integers(0, 2, nb)]
        assert M.residual(b) == M.residual_slow(b) == (G.crc(b[:-24]) ^ int("".join(map(str, b[-24:])), 2))
    z = [0] * 112
    for i in range(112):
        f = list(z)
        f[i] = 1
        assert M.residual(f) == M.SYN[i]
    assert len(set(M.SYN)) == 112


def test_published_examples():
    """messages from "The 1090 MHz Riddle" (Junzi Sun): identity KLM1023, the CPR pair at
    52.2572 N 3.9194 E, 38,000 ft, a ground-speed velocity 159 kt 183 deg -832 ft/min"""
    for h in ("8D4840D6202CC371C32CE0576098", "8D40621D58C382D690C8AC2863A7", "8D40621D58C386435CC412692AD6",
              "8D485020994409940838175B284F"):
        assert M.residual(hexbits(h)) == 0
    trk = M.Tracker()
    trk.apply(dict(tick=0, bits=hexbits("8D4840D6202CC371C32CE0576098"), corrected=0, h=0))
    a = trk.ac[trk.find(0x4840D6)]
    assert M.call_str(a["call"]) == "KLM1023" and a["cat"] == (4 << 3) | 0
    t1 = 5 * (1 << M.TSH) * 10
    trk.apply(dict(tick=t1, bits=hexbits("8D40621D58C386435CC412692AD6"), corrected=0, h=0))   # odd
    trk.apply(dict(tick=t1 + 5 * (1 << M.TSH), bits=hexbits("8D40621D58C382D690C8AC2863A7"), corrected=0, h=0))
    a = trk.ac[trk.find(0x40621D)]
    assert a["has_pos"] and abs(M.ang2deg(a["lat"]) - 52.2572) < 1e-4 and abs(M.ang2deg(a["lon"]) - 3.9194) < 1e-4
    assert a["has_alt"] and 25 * a["alt"] - 1000 == 38000
    trk.apply(dict(tick=t1, bits=hexbits("8D485020994409940838175B284F"), corrected=0, h=0))
    a = trk.ac[trk.find(0x485020)]
    assert a["vflag"] == 1 and abs(a["gs"] - 159) <= 1 and abs(a["trk"] - 183) <= 1 and a["vr"] == -832


@pytest.mark.parametrize("seed", range(4))
def test_cpr_global_and_local(seed):
    """random positions (poles and zone edges included): the global pair and a local decode ==
    the float encoder's position within a CPR step (~5 m lat, ~10 m lon at the equator)"""
    rng = np.random.default_rng(seed)
    lats = list(rng.uniform(-86.9, 86.9, 400)) + [0.0, 59.9999, -59.9999, 87.0 - 1e-6, 10.47047, -10.47047]
    for lat in lats:
        lon = float(rng.uniform(-180, 180))
        e = G.cpr_encode(lat, lon, 0)
        o = G.cpr_encode(lat, lon, 1)
        for odd_last in (False, True):
            p = M.cpr_global(e, o, odd_last)
            if p is None:                 # the two frames straddle an NL boundary: rejected, not wrong
                assert M.nl(M.deg2ang(lat)) != M.nl(M.deg2ang(lat + 0.01)) or \
                    M.nl(M.deg2ang(lat)) != M.nl(M.deg2ang(lat - 0.01)), lat
                continue
            dl = M.ang2deg(p[0]) - lat
            dn = (M.ang2deg(p[1]) - lon + 180) % 360 - 180
            assert abs(dl) < 1e-4 and abs(dn) * math.cos(math.radians(lat)) < 2e-4, (lat, lon, dl, dn)
            ref = (M.deg2ang(lat + rng.uniform(-0.5, 0.5)), M.deg2ang(lon + rng.uniform(-0.5, 0.5)))
            f = 1 if odd_last else 0
            q = M.cpr_local(ref[0], ref[1], f, *(o if f else e))
            assert q is not None
            assert abs(M.ang2deg(q[0]) - lat) < 1e-4
            assert abs((M.ang2deg(q[1]) - lon + 180) % 360 - 180) * math.cos(math.radians(lat)) < 2e-4


def test_cordic():
    rng = np.random.default_rng(3)
    for _ in range(2000):
        vx, vy = (int(v) for v in rng.integers(-1200, 1200, 2))
        if vx == 0 and vy == 0:
            continue
        gs, deg = M.cordic(vx, vy)
        assert abs(gs - math.hypot(vx, vy)) <= 1
        ref = math.degrees(math.atan2(vx, vy)) % 360
        assert min(abs(deg - ref), 360 - abs(deg - ref)) <= 1, (vx, vy, deg, ref)


def test_fields():
    rng = np.random.default_rng(4)
    for ft in rng.uniform(-1000, 50000, 200):
        n = M.alt12(G.enc_alt12(ft))
        assert abs(25 * n - 1000 - ft) <= 12.5
        n = M.alt13(G.enc_alt13(ft))
        assert abs(25 * n - 1000 - ft) <= 12.5
    for sq in ("7700", "1200", "0000", "7777", "4321"):
        assert "%04o" % M.squawk(G.enc_id13(sq)) == sq


def test_magnitude():
    iq = np.arange(256 * 256, dtype=np.int64)
    b = np.empty(2 * len(iq), np.uint8)
    b[0::2] = iq >> 8
    b[1::2] = iq & 255
    m = M.magnitude(b)
    i = 2 * (iq >> 8) - 255
    q = 2 * (iq & 255) - 255
    assert np.array_equal(m, np.array([math.isqrt(int(x)) for x in i * i + q * q]))


def test_preamble_every_phase():
    """a clean message at each of the 5 tick phases of a sample: a candidate within 3 ticks of its
    preamble (partial overlaps with its pulses make a few more, which the engine tries and drops
    or skips), and the message is decoded once, at that tick"""
    for k in range(10):
        air = G.Air(0.001, seed=k, noise=0.5)
        t_us = 100.0 + k * 0.0834
        bits = G.df17(0xABCDEF, G.me_ident("TEST123"))
        air.msg(t_us, bits, 30.0)
        m = M.magnitude(air.iq())
        c = list(M.candidates(m))
        best = min(c, key=lambda x: abs(x[0] - air.truth[0]["tick"]))
        assert abs(best[0] - air.truth[0]["tick"]) <= 3, (k, c[:3], air.truth[0]["tick"])
        rx = M.Receiver()
        rx.run(m)
        assert len(rx.msgs) == 1 and rx.msgs[0]["bits"] == bits and rx.msgs[0]["tick"] == best[0]


def test_weakest_insertion():
    rng = np.random.default_rng(5)
    for _ in range(300):
        s = [int(x) for x in rng.integers(-40, 40, 112)]
        w = M.weakest(s)
        ref = sorted(range(112), key=lambda i: (abs(s[i]), i))[:M.K]
        assert [abs(s[i]) for i in w] == [abs(s[i]) for i in ref]


def _one(bits, flips, soft_weak=(), known=(), cfg=None):
    """the engine on one clean strong message with bits flipped (their soft values made weak)"""
    air = G.Air(0.002, seed=9, noise=0.3)
    air.msg(200.0, bits, 40.0)
    m = M.magnitude(air.iq())
    c, h = min(M.candidates(m), key=lambda x: abs(x[0] - air.truth[0]["tick"]))
    sm = M.Samples(m)
    trk = M.Tracker()
    for icao in known:
        trk.apply(dict(tick=c, bits=G.df11(icao), corrected=0, h=0))
    eng = M.Engine(trk, dict(M.CFG_DEF, **(cfg or {})))
    # flip the chosen bits in the soft values (as noise would), weak ones close to 0
    q0 = c
    S = sm.S.copy()
    for i in flips:
        for q in range(q0 - 2, q0 + 3):
            b = q + M.SPAN + 12 * i
            S[b] = (-3 if i in soft_weak else -200) * np.sign(S[b])
    sm.S = S
    return eng.candidate(sm, c, h)


def test_engine_corrections():
    b = G.df17(0x3C6586, G.me_ident("DLH9CK"))
    r = _one(b, [])
    assert r["corrected"] == 0 and r["bits"] == b
    r = _one(b, [40], soft_weak=[40])                          # one weak bit: fixed
    assert r["corrected"] == 1 and r["bits"] == b
    assert _one(b, [40]) is None                               # one confident wrong bit, unknown aircraft
    r = _one(b, [40], known=[0x3C6586])                        # ... known: fixed
    assert r["corrected"] == 1 and r["bits"] == b
    assert _one(b, [40], cfg=dict(fix_weak=0))["corrected"] == 1
    assert _one(b, [30, 70], soft_weak=[30, 70]) is None        # two weak bits: unknown aircraft
    r = _one(b, [30, 70], soft_weak=[30, 70], known=[0x3C6586])
    assert r["corrected"] == 2 and r["bits"] == b
    assert _one(b, [30, 70], soft_weak=[30, 70], known=[0x3C6586], cfg=dict(chase=0)) is None
    s = G.df11(0x3C6586)
    assert _one(s, [20], soft_weak=[20]) is None                # DF11: only for a known aircraft
    assert _one(s, [20], soft_weak=[20], known=[0x3C6586])["corrected"] == 1


def test_chunked_equals_whole():
    air, _ = G.airspace(0.3, n_ac=30, seed=11)
    iq = air.iq()
    whole = M.decode_stream(iq)
    parts = M.decode_stream([iq[i:i + 2 * 40000] for i in range(0, len(iq), 2 * 40000)])
    assert [(r["tick"], r["bits"]) for r in whole.msgs] == [(r["tick"], r["bits"]) for r in parts.msgs]
    assert whole.eng.n == parts.eng.n and whole.trk.n == parts.trk.n and len(whole.msgs) > 30


def test_datagrams():
    r = dict(tick=123456789, bits=G.df17(0xABCDEF, G.me_ident("ABC")), corrected=2, h=4321)
    rec = M.report_record(r)
    assert len(rec) == M.REC
    pl = b"ABR" + bytes([1, 0, 0, 0, 0]) + rec
    assert M.parse_reports(pl) == [r]
    assert len(M.cfg_bytes({})) == M.CFG_LEN
    trk = M.Tracker()
    trk.apply(dict(tick=0, bits=r["bits"], corrected=0, h=0))
    ents = M.table_dump(trk, 0, 0)
    assert len(ents) == 32 and all(len(e) == M.ENT for e in ents) and ents[0][0] == 0x80
    assert M.sample_datagram(5, bytes(1024))[:8] == b"AB\x00\x00\x00\x00\x00\x05"


def test_tables_current():
    """rtl/ab_tables.svh is what gen.py writes now"""
    r = subprocess.run(["python3", "gen.py", "--check"], cwd=os.path.join(V.ROOT, "model"))
    assert r.returncode == 0
