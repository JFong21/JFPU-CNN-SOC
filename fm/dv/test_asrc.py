"""fm_asrc against fm_model.Asrc, output for output, on write/tick schedules: ticks every 100 clocks (the
board's are 1024 apart; a tick takes ~40), writes at the stream's rate with bursts and gaps, a write
and a tick in the same clock allowed (the tick goes first).

    python3 -m pytest -q fm/dv/test_asrc.py

Cases: the stream +300 ppm fast, -700 ppm slow, 5 % fast (overruns and restarts), and a stream that
pauses long enough to run dry twice; the buffer RAM starts random (it isn't cleared at reset).
"""
import os

import numpy as np
import pytest

import fmdv as V
from fmdv import BUILD, M, build

T_TICK = 100


def schedule(ntick, ppm, seed, pauses=()):
    rng = np.random.default_rng(seed)
    per = T_TICK / 0.65536 / (1 + ppm * 1e-6)
    ev, t, k, last = [], 0.0, 0, -1
    while t < ntick * T_TICK:
        if not any(a <= t < b for a, b in pauses):
            c = max(int(t), last + 1)
            last = c
            ev.append((c, 1, int(20000 * np.sin(k * 0.19)) + int(rng.integers(-50, 50))))
            k += 1
        t += per * (rng.uniform(0.0, 2.0) if rng.random() < 0.3 else 1.0)
    ev += [(i * T_TICK, 0, 0) for i in range(ntick)]
    ev.sort()
    return ev


def run_case(name, ev):
    exe = build("fm_asrc_tb", V.rtl("fm_asrc.sv") + [os.path.join(V.TB, "fm_asrc_tb.sv")], tag="asrc")
    d = os.path.join(BUILD, name)
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, "sched.txt"), "w") as f:
        for c, kind, v in ev:
            f.write("%d w %d\n" % (c, v) if kind else "%d t\n" % c)
    V.run(exe, name, ["+in=sched.txt", "+out=out.txt"])
    got, S = [], None
    for l in open(os.path.join(d, "out.txt")):
        t = l.split()
        if t[0] == "Y":
            got.append(int(t[1]))
        else:
            S = (int(t[1]), int(t[2]))
    a = M.Asrc()
    want = []
    for _, kind, v in ev:
        if kind:
            a.write(v)
        else:
            want.append(a.tick())
    assert len(got) == len(want)
    assert got == want, next(i for i in range(len(got)) if got[i] != want[i])
    assert S == (a.n_resync, a.n_under)
    return a, np.array(got)


@pytest.mark.parametrize("ppm", [300, -700])
def test_asrc_drift(ppm):
    a, y = run_case("asrc_%d" % ppm, schedule(40000, ppm, seed=ppm & 0xFF))
    assert a.n_resync == 1 and a.n_under == 0 and np.abs(y).max() > 19000


def test_asrc_overrun():
    """5 % fast: far beyond the loop's +-1500 ppm, the buffer overfills, stops, restarts"""
    a, _ = run_case("asrc_over", schedule(60000, 50000, seed=5))
    assert a.n_under >= 1 and a.n_resync >= 2


def test_asrc_pauses():
    """the stream stops twice for longer than the buffer lasts: it runs dry, then starts again"""
    a, _ = run_case("asrc_pause", schedule(30000, 0, seed=6, pauses=((1.0e6, 1.4e6), (2.0e6, 2.5e6))))
    assert a.n_under == 2 and a.n_resync == 3
