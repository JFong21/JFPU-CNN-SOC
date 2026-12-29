"""The whole many-core chip (mc_soc: RV32IM tiles + network) running firmware, under Verilator.

    python3 -m pytest -q manycore/dv/test_demo.py         (make -C manycore demo-test)

test_nitest: fw/nitest.c checks every network-interface register and its corner cases (a
destination outside the mesh, a 65th word, empty packets, sending to itself, a 64-word round
trip with every tile, replies from all tiles at once, a receive buffer flooded past full) on
several grid shapes.
test_demo: fw/demo.c's ping map, Mandelbrot and heat runs on 1 ... all workers. Every run's
result must equal the Python model's (model/mc_model.py), picture included, and more workers
must be faster.
"""
import os
import re
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "model"))
import mc_model as M      # noqa: E402


def run(w, h, prog, plusargs="", make_args=()):
    r = subprocess.run(["make", "-s", "-C", ROOT, "W=%d" % w, "H=%d" % h, "PROG=" + prog, "run",
                        "PLUSARGS=" + plusargs] + list(make_args),
                       capture_output=True, text=True, timeout=3600)
    assert r.returncode == 0, (r.stdout + r.stderr)[-3000:]
    return r.stdout.replace("\r", "")


@pytest.mark.parametrize("w,h", [(1, 1), (2, 2), (3, 2), (4, 4)])
def test_nitest(w, h):
    out = run(w, h, "nitest")
    assert "ALL OK" in out and "FAIL" not in out, out


def table(out, title):
    """rows (workers, cycles, speedup x100, same) of the table after title; workers 0 = alone"""
    part = out.split(title, 1)[1].split("\n\n", 1)[0]
    rows = []
    for m in re.finditer(r"^\s*(\d+)( alone)?\s+(\d+)\s+(\d+)\.(\d\d)\s+(yes|NO|\(reference\))", part, re.M):
        rows.append((0 if m.group(2) else int(m.group(1)), int(m.group(3)),
                     int(m.group(4)) * 100 + int(m.group(5)), m.group(6)))
    return rows


@pytest.mark.parametrize("w,h", [(2, 2), (4, 4)])
def test_demo(w, h):
    out = run(w, h, "demo")
    nt = w * h
    img = M.mandel()
    assert "mandel sum %d heat sum %d" % (M.mandel_sum(img), M.heat()) in out
    for line in M.picture(img):
        assert line + "\n" in out
    # ping map: one round trip for every tile but the boss
    ping = out.split("boss at top left):\n", 1)[1].split("\n\n", 1)[0]
    assert len(re.findall(r"\d+", ping)) == nt - 1
    for title in ("Mandelbrot 64x32", "Heat 16x30"):
        rows = table(out, title)
        want = [0] + [n for n in (1, 2, 4, 8, 12, 15) if n <= nt - 1]
        assert [r[0] for r in rows] == want, rows
        assert all(r[3] in ("yes", "(reference)") for r in rows), rows
        cyc = [r[1] for r in rows[1:]]
        assert all(a > b for a, b in zip(cyc, cyc[1:])), "more workers must be faster: %s" % rows
    if nt == 16:
        assert table(out, "Mandelbrot 64x32")[-1][2] >= 1100      # 15 workers: at least 11x


def test_demo_gap():
    """demo built with a pause between the boss's heat hand-outs (fw/demo.c HEAT_GAP): a worker
    then gets its first halo from a neighbour before its own T_HEAT. That halo used to be dropped
    by the worker loop, and the run hung forever at 8 workers.
    Also run with every uninitialised flop and memory random (Verilator --x-initial unique): the
    tiles' registers have no reset (mc_tile RF_RESET=0), so nothing may rely on them being 0"""
    out = run(4, 4, "demo_gap", "+cycles=30000000 +verilator+rand+reset+2 +verilator+seed+5",
              ["VFLAGS=--x-initial unique", "OBJ=build/obj_4x4_demo_gap_rand"])   # ~7.2M cycles when it works
    assert "DONE" in out, out[-2000:]
    assert "heat sum %d" % M.heat() in out
    rows = table(out, "Heat 16x30")
    assert all(r[3] in ("yes", "(reference)") for r in rows), rows
