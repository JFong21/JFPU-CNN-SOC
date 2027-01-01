"""The screen's blocks alone: fm_spec (FFT spectra, averaging, the seek port) and fm_text (the panel's
numbers) against fm_screen. The whole picture is checked pixel for pixel in test_board.py.

    python3 -m pytest -q fm/dv/test_screen.py
"""
import os

import numpy as np

import fmdv as V
from fmdv import BUILD, M, S, T, build


def test_spec():
    """the demo band and its multiplex, the band samples 20 and 23 clocks apart; 14 frames"""
    exe = build("fm_spec_tb", V.rtl("fm_spec.sv") + [os.path.join(V.TB, "fm_spec_tb.sv")], tag="spec")
    _, (_, u, _) = T.demo_band(0.12, seed=3)
    mpx = M.receive(u, dict(tune_khz=-200))["mpx"]
    d = os.path.join(BUILD, "spec")
    os.makedirs(d, exist_ok=True)
    u.tofile(os.path.join(d, "band.u8"))
    open(os.path.join(d, "mpx.txt"), "w").write("\n".join(str(int(v)) for v in mpx))
    for bper, mper in ((20, 160), (23, 131)):
        V.run(exe, "spec", ["+in=band.u8", "+mpx=mpx.txt", "+frames=14", "+bper=%d" % bper, "+mper=%d" % mper])
        lines = open(os.path.join(d, "sim.log")).read().splitlines()
        starts = [(int(l.split()[1]), int(l.split()[2])) for l in lines if l.startswith("F ")][:14]
        P = {int(l.split()[1]): int(l.split()[2]) for l in lines if l.startswith("P ")}
        K = {int(l.split()[1]): int(l.split()[2]) for l in lines if l.startswith("K ")}
        sp = S.spectra(u, mpx, starts)
        assert [P[k] for k in range(512)] == sp.band.tolist()
        assert [P[512 + k] for k in range(256)] == sp.mpx.tolist()
        assert len(K) == 21 and all(K[b] == sp.band[b] for b in K)


def states(rng, n):
    """random raw states, extremes included"""
    out = []
    for k in range(n):
        big = k % 3 == 0
        s = dict(centre=int(rng.integers(87500, 108001)), tune=int(rng.integers(-1000, 1001)), vol=int(rng.integers(0, 17)),
                 pi=int(rng.integers(0, 65536)), pi_v=int(rng.integers(0, 2)), pty=int(rng.integers(0, 32)),
                 tp=int(rng.integers(0, 2)), ta=int(rng.integers(0, 2)), ct_h=int(rng.integers(0, 24)),
                 ct_m=int(rng.integers(0, 60)), ct_off=int(rng.integers(-31, 32)), ct_mjd=int(rng.integers(0, 1 << 17)),
                 ct_v=int(rng.integers(0, 2)), q_pw=int(rng.integers(0, 1 << 33)), q_m1=int(rng.integers(0, 1 << 24)),
                 q_var=int(rng.integers(0, 1 << 42)) if big else int(rng.integers(0, 3)),
                 p_snr=int(rng.integers(-2048, 2048)), stereo=int(rng.integers(0, 2)), blend=int(rng.integers(0, 17)),
                 rds_q=int(rng.integers(0, 65537)), sync=int(rng.integers(0, 2)), n_sync=int(rng.integers(0, 65536)),
                 n_grp=int(rng.integers(0, 1 << 32)), n_dgram=int(rng.integers(0, 1 << 32)),
                 n_lost=int(rng.integers(0, 1 << 32)), n_resync=int(rng.integers(0, 1000)),
                 n_asent=int(rng.integers(0, 1 << 32)), n_adrop=int(rng.integers(0, 1 << 32)),
                 n_gdrop=int(rng.integers(0, 1 << 32)),
                 as_step=int(rng.integers(-(1 << 34), 1 << 34)) if big else int(rng.integers(-(1 << 24), 1 << 24)),
                 as_fill=int(rng.integers(0, 65536)), as_under=int(rng.integers(0, 65536)),
                 as_resync=int(rng.integers(0, 65536)), as_run=int(rng.integers(0, 2)), mode=int(rng.integers(0, 4)),
                 deemph=int(rng.integers(0, 4)), maxb=int(rng.integers(0, 8)))
        if k == 1:
            s.update(q_m1=0, q_var=0, q_pw=0, p_snr=0, tune=0, as_step=0)      # zeros
        if k == 2:
            s.update(tune=-1000, ct_off=-31, p_snr=-2048, as_step=-(1 << 34), n_dgram=(1 << 32) - 1)
        out.append(s)
    return out


def test_text():
    exe = build("fm_text_tb", V.rtl("fm_text.sv") + [os.path.join(V.TB, "fm_text_tb.sv")], tag="text")
    st = states(np.random.default_rng(12), 40)
    d = os.path.join(BUILD, "text")
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, "in.txt"), "w") as f:
        for s in st:
            for k, v in s.items():
                f.write("%s %d\n" % (k, v))
            f.write("end 0\n")
    V.run(exe, "text", ["+in=in.txt"])
    got = {}
    for l in open(os.path.join(d, "sim.log")):
        if l.startswith("L "):
            _, i, sl, c = l.split()
            got.setdefault(int(i), {})[int(sl)] = int(c)
    assert len(got) == len(st)
    for i, s in enumerate(st):
        want = S.slots(s)
        g = {k: v for k, v in got[i].items() if k in want}
        assert g == want, (i, [(k, chr(g[k]), chr(want[k])) for k in want if g[k] != want[k]][:6])


def test_layout():
    """the template fits, field slots don't overlap, every table name fits its field"""
    used = set()
    for f in S.FTAB:
        sl = set(range(f["slot"], f["slot"] + f["w"]))
        assert not (sl & used) and max(sl) < 256
        used |= sl
    for k, (w, names) in S.TABLES.items():
        assert all(len(n) <= w for n in names), k
    assert S.TMPL.shape == (60, 80)
    # the panel text stays clear of the plots and the big PS
    for r in list(range(3, 19)) + list(range(21, 33)):
        assert all((int(c) & 0xFF) == 0x20 for c in S.TMPL[r, 8:72]), r
