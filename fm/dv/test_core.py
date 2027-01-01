"""fm_core (band bytes -> audio, multiplex, RDS chips/blocks/groups, decoder, signal quality) against
fm_model.receive, sample for sample.

    python3 -m pytest -q fm/dv/test_core.py            (make -C fm test)

Scenarios: a stereo station with RDS and clock time; weak and mono with random feed gaps, 75 us and no
burst correction; forced stereo on the crowded demo band next to a strong neighbour, with multipath;
a mono station (no pilot: the stereo flag must stay off); a long clean run (PS, radiotext, CT complete).
"""
import os

import numpy as np
import pytest

import fmdv as V
from fmdv import BUILD, M, T, build

TB = os.path.join(V.TB, "fm_core_tb.sv")


def exe():
    return build("fm_core_tb", V.core_srcs() + [TB], tag="core")


def run_core(name, u, cfg, gap=0, seed=1):
    d = os.path.join(BUILD, name)
    os.makedirs(d, exist_ok=True)
    u.tofile(os.path.join(d, "band.bin"))
    V.run(exe(), name, ["+in=band.bin", "+out=out.txt", "+tune=%d" % cfg.get("tune_khz", 0),
                        "+mode=%d" % cfg.get("mode", 0), "+deemph=%d" % cfg.get("deemph", 1),
                        "+maxb=%d" % cfg.get("maxb", 2), "+gap=%d" % gap, "+seed=%d" % seed, "+mpx=1", "+chips=1"])
    out = dict(A=[], K=[], G=[], M=[], C=[])
    for l in open(os.path.join(d, "out.txt")):
        t = l.split()
        if t[0] in out:
            out[t[0]].append([int(x) for x in t[1:]])
        elif t[0] in "SD":
            out[t[0]] = [int(x) for x in t[1:]]
    return out


def check(o, u, cfg):
    x = M.receive(u, cfg)
    A = np.array(o["A"], np.int64)
    n = len(A)
    assert n > 0 and abs(n - len(x["L"])) <= 1
    assert np.array_equal(A[:, 0], x["L"][:n]) and np.array_equal(A[:, 1], x["R"][:n])
    assert np.array_equal(A[:, 2], (x["L"][:n] + x["R"][:n]) >> 1)
    mp = np.array(o["M"], np.int64).ravel()
    assert np.array_equal(mp, x["mpx"][:len(mp)]) and len(mp) >= len(x["mpx"]) - 1
    rd = x["rds"]
    ch = np.array(o["C"], np.int64).ravel()
    assert np.array_equal(ch, np.array(rd.chips[:len(ch)], np.int64)) and len(ch) >= len(rd.chips) - 1
    assert [tuple(k) for k in o["K"]] == [(t, s) for t, _, s in rd.blocks]
    g = [(a, b, c, d, (s0, s1, s2, s3), cp) for a, b, c, d, s0, s1, s2, s3, cp in o["G"]]
    assert g == rd.groups
    S = o["S"]
    p = x["pll"]
    assert S[:5] == [x["qm"][-1], x["qv"][-1], x["qp"][-1], p["li4"][-1], p["snr"][-1]]
    assert S[5:10] == [p["stereo"][-1], p["blend"][-1], rd.n_sync, rd.n_loss, rd.sync]
    dec = x["dec"]
    D = o["D"]
    ct = dec.ct or (0, 0, 0, 0)
    assert D[:10] == [int(dec.pi is not None), dec.pi or 0, dec.pty, dec.tp, dec.ta, int(dec.ct is not None),
                      ct[0], ct[1], ct[2], ct[3]]
    assert D[10:18] == list(dec.ps) and D[18:] == list(dec.rt)
    return x


def tone_station(n, off=100e3, lv=0, lonly=False, rds=None, mp=(), stereo=True):
    L = T.tone(n, 1000, 0.5)
    R = T.tone(n, 3000, 0.5) * (0 if lonly else 1)
    return T.Station(off, lv, (L, R), stereo=stereo, rds=rds, multipath=mp)


def test_core_stereo_rds():
    secs = 0.8
    n = int(secs * T.FS_MPX) + 64
    enc = T.RdsEncoder(ps="TEST FM ", rt="Hello from the FPGA radio", ct=(60676, 12, 34, 2), ct_every=8)
    _, u, _ = T.band([tone_station(n, rds=enc)], secs, cnr_db=30, seed=1)
    cfg = dict(tune_khz=100)
    x = check(run_core("core_stereo", u, cfg), u, cfg)
    assert x["rds"].groups and x["pll"]["stereo"][-1] == 1


def test_core_weak_mono_gaps():
    """15 dB: RDS blocks go bad and get corrected; forced mono, 75 us, no burst fixes; random feed gaps"""
    secs = 0.6
    n = int(secs * T.FS_MPX) + 64
    _, u, _ = T.band([tone_station(n, off=-300e3, rds=T.RdsEncoder())], secs, cnr_db=15, seed=5)
    cfg = dict(tune_khz=-300, mode=1, deemph=2, maxb=0)
    x = check(run_core("core_weak", u, cfg, gap=17, seed=3), u, cfg)
    st = [s for _, _, s in x["rds"].blocks]
    assert 2 in st


def test_core_crowded_stereo():
    """the demo band, tuned to the multipath station (+400 kHz, 20 dB below the strongest) with a neighbour
    200 kHz away; forced stereo, no de-emphasis, burst fixes up to 5 bits"""
    _, (_, u, _) = T.demo_band(0.5, seed=11)
    cfg = dict(tune_khz=400, mode=2, deemph=0, maxb=5)
    check(run_core("core_crowded", u, cfg, gap=3, seed=9), u, cfg)


def test_core_mono_station():
    """a station with no pilot: the stereo flag stays off, blend 0"""
    secs = 0.4
    n = int(secs * T.FS_MPX) + 64
    _, u, _ = T.band([tone_station(n, off=0, stereo=False)], secs, cnr_db=40, seed=2)
    x = check(run_core("core_mono", u, {}), u, {})
    assert x["pll"]["stereo"].max() == 0


@pytest.mark.skipif(os.environ.get("FM_LONG") != "1", reason="FM_LONG=1: ~1.5 min")
def test_core_long_rds():
    """clean and long: PS, radiotext and clock time complete"""
    secs = 2.5
    n = int(secs * T.FS_MPX) + 64
    enc = T.RdsEncoder(ps="FPGA FM ", rt="No CPU inside.", ct=(60676, 23, 59, -2), ct_every=6)
    _, u, _ = T.band([tone_station(n, off=-700e3, rds=enc)], secs, cnr_db=40, seed=4)
    cfg = dict(tune_khz=-700)
    x = check(run_core("core_long", u, cfg), u, cfg)
    d = x["dec"]
    assert d.ps_text() == "FPGA FM " and d.rt_text() == "No CPU inside." and d.ct == (60676, 23, 59, -2)
