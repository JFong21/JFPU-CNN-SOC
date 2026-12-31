"""Shared pieces of the gx/ tests: Verilator builds and runs, stimulus files, the model."""
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
BUILD = os.path.join(HERE, "build")
RTL = os.path.join(ROOT, "rtl")
TB = os.path.join(HERE, "tb")
sys.path.insert(0, os.path.join(ROOT, "model"))
import gx_model as M   # noqa: E402
import gx_scene as S   # noqa: E402

VCOV = bool(os.environ.get("GX_VCOV"))
COV_MAIN = os.path.join(REPO, "beamformer", "dv", "tb", "bf_cov_main.cpp")
NET = [os.path.join(REPO, "netstack", "rtl", f + ".sv") for f in
       ("net_pkg", "rmii_rx", "rmii_tx", "net_rx", "net_engine", "net_ram", "net_stack")]
PS2 = os.path.join(REPO, "synth", "rtl", "sy_ps2.sv")
INC = [RTL]


def core_srcs():
    return [os.path.join(RTL, l.strip()) for l in open(os.path.join(RTL, "gx.f")) if l.strip()]


def build(top, srcs, params=None, defines=None, tag="", deps=()):
    """Verilator binary of top; params: {name: int}. Rebuilt when a source is newer."""
    params = params or {}
    defines = defines or {}
    name = "%s%s%s" % (top, ("_" + tag) if tag else "", "_cov" if VCOV else "")
    obj = os.path.join(BUILD, "obj_" + name)
    exe = os.path.join(obj, "V" + top)
    allsrc = list(srcs) + list(deps) + [os.path.join(RTL, "gx_tables.svh")]
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in allsrc):
        return exe
    os.makedirs(obj, exist_ok=True)
    if VCOV:
        head = ["--cc", "--exe", "--build", COV_MAIN, "-CFLAGS", "-DVTOP=V%s -DVTOP_H=V%s.h" % (top, top),
                "--coverage-line", "--coverage-toggle", "--coverage-underscore"]
    else:
        head = ["--binary"]
    gs = ["-G%s=%s" % (k, str(v)) for k, v in params.items()]
    ds = ["-D%s=%s" % (k, str(v)) for k, v in defines.items()]
    cmd = (["verilator"] + head + ["--timing", "-j", "0", "-O3", "--assert", "-Wno-fatal", "-Wno-lint",
           "-Wno-style", "-Wno-UNOPTFLAT", "-Wno-TIMESCALEMOD", "--timescale", "1ns/1ps",
           "--x-initial", "unique", "--x-assign", "unique"] + ["-I" + i for i in INC] +
           ["--top-module", top, "--Mdir", obj, "-o", "V" + top] + gs + ds + list(srcs))
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return exe


def run(exe, name, args, timeout=3600):
    d = os.path.join(BUILD, name)
    os.makedirs(d, exist_ok=True)
    extra = []
    if VCOV:
        os.makedirs(os.path.join(BUILD, "cov"), exist_ok=True)
        extra.append("+cov=" + os.path.join(BUILD, "cov", name + ".dat"))
    subprocess.run([exe] + args + extra + ["+verilator+rand+reset+2"], check=True, cwd=d, timeout=timeout,
                   stdout=open(os.path.join(d, "sim.log"), "w"), stderr=subprocess.STDOUT)
    return d


def rec_line(i, r):
    return "L %d %d %d %d %d %d %d %d %d\n" % ((i,) + tuple(r["x"]) + tuple(r["v"]) + (r["m"], r["c"]))


def parse_out(path):
    R, T, J = {}, [], []
    for l in open(path):
        t = l.split()
        if not t:
            continue
        if t[0] == "R":
            v = [int(x) for x in t[1:]]
            R[v[0]] = dict(x=tuple(v[1:4]), v=tuple(v[4:7]), m=v[7], c=v[8])
        elif t[0] == "T":
            T.append((int(t[1]), int(t[2])))
        elif t[0] == "J":
            J.append([int(x) for x in t[1:]])
    return dict(R=R, T=T, J=np.array(J, np.int64) if J else None)


def run_engine(name, items, p=8, rs=False):
    """items: ("C", cfg) ("L", i, recs) ("N", n) ("S", k) ("D", i, cnt)"""
    exe = build("gx_engine_tb", core_srcs() + [os.path.join(TB, "gx_engine_tb.sv")], defines={"P": p},
                tag="p%d" % p)
    d = os.path.join(BUILD, name)
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, "stim.txt"), "w") as f:
        for it in items:
            if it[0] == "C":
                c = dict(M.CFG_DEF, **it[1])
                f.write("C %d %d %d %d\n" % (c["eps2"], c["ks"], c["ds"], c["k"]))
            elif it[0] == "L":
                for k, r in enumerate(it[2]):
                    f.write(rec_line(it[1] + k, r))
            elif it[0] == "N":
                f.write("N %d\n" % it[1])
            elif it[0] == "S":
                f.write("S %d\n" % it[1])
            elif it[0] == "D":
                f.write("D %d %d\n" % (it[1], it[2]))
    run(exe, name, ["+in=stim.txt", "+out=out.txt"] + (["+rs"] if rs else []))
    return parse_out(os.path.join(d, "out.txt"))


def model_engine(items):
    """the model fed the same items; returns (sim, reads {i: rec}, step times)"""
    sim = M.Sim()
    reads = {}
    for it in items:
        if it[0] == "C":
            sim.cfg = dict(M.CFG_DEF, **it[1])
        elif it[0] == "L":
            sim.load(it[1], it[2])
        elif it[0] == "N":
            sim.set_n(it[1])
        elif it[0] == "S":
            sim.step(it[1])
        elif it[0] == "D":
            for k, r in enumerate(sim.recs(it[1], it[2])):
                reads[it[1] + k] = r
    return sim, reads


def random_recs(rng, n, span=60000, vmax=1 << 24, mmax=65535):
    out = []
    for _ in range(n):
        out.append(dict(x=tuple(int(v) for v in rng.integers(-span << 14, span << 14, 3)),
                        v=tuple(int(v) for v in rng.integers(-vmax, vmax, 3)),
                        m=int(rng.integers(0, mmax + 1)), c=int(rng.integers(0, 4))))
    return out
