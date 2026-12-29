"""Network tests of the many-core chip (manycore/rtl/noc_*.sv) under Verilator.

    python3 -m pytest -q manycore/dv/test_noc.py          (make -C manycore test)

tb/tb_noc.sv drives a whole mesh with random packets from every node and checks every packet at
its destination: right node, whole, alone, unchanged, in order, none lost or doubled, and that
the network empties after the sources stop (no lock-up). The cases sweep mesh sizes and shapes,
buffer depths, traffic patterns (uniform, transpose, hotspot, bit complement, neighbour, all to
one node), loads up to every source sending all the time into slow sinks, and sources that
pause in the middle of a packet.
"""
import os
import subprocess

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
BUILD = os.path.join(HERE, "build")
RTL_DIR = os.environ.get("NOC_RTL", os.path.join(ROOT, "rtl"))
NOC = [os.path.join(RTL_DIR, f) for f in ("noc_pkg.sv", "noc_router.sv", "noc_mesh.sv")]
TB = os.path.join(HERE, "tb", "tb_noc.sv")


def run_tb(params, tag=None):
    tag = tag or "_".join("%s%d" % kv for kv in sorted(params.items()))
    obj = os.path.join(BUILD, os.environ.get("NOC_OBJ", "obj_noc"), tag)
    exe = os.path.join(obj, "Vtb")
    srcs = NOC + [TB]
    if not (os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in srcs)):
        os.makedirs(obj, exist_ok=True)
        subprocess.run(["verilator", "--binary", "--timing", "-j", "0", "-O3", "--assert", "-Wno-fatal",
                        "-Wno-lint", "-Wno-style", "-Wno-UNOPTFLAT", "--top-module", "tb_noc",
                        "--Mdir", obj, "-o", "Vtb"] + ["-G%s=%d" % kv for kv in params.items()] + srcs,
                       check=True, stdout=subprocess.DEVNULL)
    r = subprocess.run([exe], capture_output=True, text=True, timeout=600)
    out = r.stdout + r.stderr
    assert r.returncode == 0 and "PASS" in out, out[-3000:]
    return out


CASES = {
    # name: parameters (defaults: 4x4, DEPTH 2, uniform, 0-8 words, 30% offered, sinks 80% ready)
    "uniform_4x4":        dict(),
    "transpose":          dict(PATTERN=1),
    "hotspot":            dict(PATTERN=2),
    "bitcomplement":      dict(PATTERN=3),
    "neighbour":          dict(PATTERN=4),
    "all_to_one":         dict(PATTERN=5, INJ_PCT=60),
    "saturated":          dict(INJ_PCT=100, EJ_PCT=100, MAXLEN=16),
    "slow_sinks":         dict(INJ_PCT=100, EJ_PCT=10, CYCLES=8000, DRAIN=200000),
    "hotspot_slow_sink":  dict(PATTERN=2, INJ_PCT=100, EJ_PCT=30, CYCLES=8000, DRAIN=400000),
    "gaps":               dict(GAPS=1, INJ_PCT=60),
    "gaps_hotspot":       dict(GAPS=1, PATTERN=2, INJ_PCT=100, EJ_PCT=50, CYCLES=8000, DRAIN=200000),
    "long_packets":       dict(MAXLEN=64, INJ_PCT=50, EJ_PCT=60),
    "one_flit_packets":   dict(MAXLEN=0, INJ_PCT=100),
    "depth4":             dict(DEPTH=4, INJ_PCT=100, EJ_PCT=70),
    "depth8_gaps":        dict(DEPTH=8, GAPS=1, PATTERN=2, INJ_PCT=100),
    "mesh_1x1":           dict(W=1, H=1, INJ_PCT=100),
    "mesh_2x2":           dict(W=2, H=2, INJ_PCT=100, EJ_PCT=50),
    "mesh_3x3":           dict(W=3, H=3, PATTERN=2, INJ_PCT=100, EJ_PCT=50),
    "mesh_8x1":           dict(W=8, H=1, INJ_PCT=100, EJ_PCT=60),
    "mesh_1x8":           dict(W=1, H=8, INJ_PCT=100, EJ_PCT=60),
    "mesh_5x3":           dict(W=5, H=3, PATTERN=1, INJ_PCT=80),
    "mesh_8x8":           dict(W=8, H=8, INJ_PCT=40, CYCLES=10000),
    "mesh_8x8_hot":       dict(W=8, H=8, PATTERN=2, INJ_PCT=100, CYCLES=4000, DRAIN=400000),
}


@pytest.mark.parametrize("name", sorted(CASES))
@pytest.mark.parametrize("seed", [1, 2])
def test_mesh(name, seed):
    p = dict(CASES[name])
    p["SEED"] = seed
    run_tb(p)
