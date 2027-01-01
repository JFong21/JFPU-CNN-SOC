"""Review tests (PR #120): positions at awkward places and a map over the date line, RTL == model,
and the model's positions against the generator's truth.

    python3 -m pytest -q adsb/dv/test_edges.py
Aircraft sit near the poles, on the 180th meridian, on the equator, on NL transition latitudes
and on latitude zone edges; some jump across a date line or an NL boundary between messages (the
local decode), and some send a lone frame after a pair (global then local).
"""
import math

import numpy as np

import abdv as V
from abdv import M, G
from test_core import case, map_cfg


def edge_positions(rng):
    nlt = [M.ang2deg(t) for t in M.NL_TAB]
    out = []
    for s in (1, -1):
        out += [(s * 89.9, 10.0), (s * 87.0005, -179.999), (s * 86.9995, 179.999), (s * 88.5, 0.0005)]
    out += [(0.0002, 179.9995), (-0.0002, -179.9995), (0.0, 0.0), (47.5, 179.9999), (-33.9, -179.9999)]
    for k in rng.choice(len(nlt), 6, replace=False):
        out.append((float(rng.choice([1, -1])) * (nlt[k] + float(rng.uniform(-0.002, 0.002))), float(rng.uniform(-180, 180))))
    for z in (6.0 * 7, 360.0 / 59 * 8, -6.0 * 12):
        out.append((z + float(rng.uniform(-0.0005, 0.0005)), float(rng.uniform(-180, 180))))
    return out


def edge_air(seed=31, snr=22.0, spacing=300.0):
    rng = np.random.default_rng(seed)
    pts = edge_positions(rng)
    icaos = [G.rand_icao(rng) for _ in pts]
    secs = (len(pts) * 10 + 8) * spacing * 1e-6 + 0.002
    air = G.Air(secs, seed=seed + 7)
    t = 100.0
    truth = {}
    for ic in icaos:
        air.msg(t, G.df11(ic), 30.0, icao=ic)
        t += spacing
    # even, odd (global), then moves: a local decode each, some across the date line / an NL edge
    for step in range(8):
        for ic, (la, lo) in zip(icaos, pts):
            if step >= 2:
                d = 0.004 * (step - 1)
                la2 = max(-89.99, min(89.99, la - d if la > 0 else la + d))
                lo2 = ((lo + d * 3 + 180) % 360) - 180
            else:
                la2, lo2 = la, lo
            air.msg(t + float(rng.uniform(0, 20)), G.df17(ic, G.me_pos(la2, lo2, 35000, step & 1)), snr, icao=ic)
            truth.setdefault(ic, []).append((la2, lo2))
            t += spacing
    return air, icaos, truth


def check_truth(rx, icaos, truth):
    bad = []
    for ic in icaos:
        i = rx.trk.find(ic)
        a = rx.trk.ac[i]
        if not a["has_pos"]:
            bad.append("%06x no position" % ic)
            continue
        tla, tlo = truth[ic][-1]
        la, lo = M.ang2deg(M.s32(a["lat"])), M.ang2deg(M.s32(a["lon"]))
        dlo = (lo - tlo + 180) % 360 - 180
        d = math.hypot((la - tla) * 111120, dlo * 111120 * math.cos(math.radians(tla)))
        if d > (40 if abs(tla) < 80 else 450):
            bad.append("%06x at %.5f %.5f, truth %.5f %.5f (%.0f m)" % (ic, la, lo, tla, tlo, d))
    return bad


def test_positions_at_edges():
    air, icaos, truth = edge_air()
    out, rx = case("edges", air.iq(), map_cfg(0.0, 179.5, 100))
    bad = check_truth(rx, icaos, truth)
    assert not bad, "\n".join(bad)
    assert rx.trk.n["cprfail"] == 0


def test_map_over_date_line():
    """the map centred on the 180th meridian near a pole: screen positions wrap correctly"""
    air, icaos, truth = edge_air(seed=32)
    out, rx = case("edges_map", air.iq(), map_cfg(86.9, -179.9, 50), vga=True)
    assert any(a["onmap"] for a in rx.trk.ac if a["valid"])


def test_sample_count_wrap():
    """the 40-bit sample count wraps after 2^40 samples (5.3 days at 2.4 Msps): the core started
    2^20 samples before the wrap (N0M, a test-only parameter) decodes the same messages, with the
    same counts and message rate, as the model from 0"""
    import os
    from test_core import pad, model, SRCS
    air = G.single(20.0, n=1400, seed=41, planes=8)
    iq = pad(air.iq())
    n0m = (1 << 20) - 1
    n0 = n0m << 20
    exe = V.build("ab_core_tb", SRCS, params=dict(N0M=n0m), tag="wrap")
    d = os.path.join(V.BUILD, "wrap")
    os.makedirs(d, exist_ok=True)
    np.asarray(iq, np.uint8).tofile(os.path.join(d, "in.bin"))
    V.run(exe, "wrap", ["+in=in.bin", "+out=out.txt", "+maxclk=60000000"] + V.cfg_args({}))
    out = V.parse_core(os.path.join(d, "out.txt"))
    rx = model(iq)
    n_samples = len(iq) // 2
    assert n_samples > (1 << 20) + 100000          # well past the wrap
    wrapped = [dict(m, tick=5 * ((m["tick"] // 5 + n0) % (1 << V_NW)) + m["tick"] % 5) for m in rx.msgs]
    got = out["M"]
    assert len(got) == len(wrapped) and got == wrapped, "messages %d, model %d" % (len(got), len(wrapped))
    e, t = rx.eng.n, rx.trk.n
    assert out["S"][:11] == [e["cand"], e["skip"], e["tries"], e["acc0"], e["acc1"], e["acc2"], t["pos"],
                             t["cprfail"], t["created"], t["full"], rx.rate]
    assert out["S"][12] == (n_samples + n0) % (1 << V_NW)
    assert len(rx.msgs) >= 1400


V_NW = 40
