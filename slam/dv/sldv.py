"""Shared pieces of the slam/ tests: Verilator builds and runs, stimulus files, the model."""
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
import sl_model as M   # noqa: E402,F401
import sl_world as Wd  # noqa: E402,F401
import sl_warehouse as WH  # noqa: E402,F401

VCOV = bool(os.environ.get("SL_VCOV"))
COV_MAIN = os.path.join(REPO, "beamformer", "dv", "tb", "bf_cov_main.cpp")
NET = [os.path.join(REPO, "netstack", "rtl", f + ".sv") for f in
       ("net_pkg", "rmii_rx", "rmii_tx", "net_rx", "net_engine", "net_ram", "net_stack")]
INC = [RTL, os.path.join(REPO, "chesshw", "rtl")]


def core_srcs():
    return [os.path.join(RTL, l.strip()) for l in open(os.path.join(RTL, "slam.f")) if l.strip()]


def build(top, srcs, params=None, tag=""):
    """Verilator binary of top. Rebuilt when a source is newer."""
    params = params or {}
    name = "%s%s%s" % (top, ("_" + tag) if tag else "", "_cov" if VCOV else "")
    obj = os.path.join(BUILD, "obj_" + name)
    exe = os.path.join(obj, "V" + top)
    allsrc = list(srcs) + [os.path.join(RTL, "sl_tables.svh")]
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in allsrc):
        return exe
    os.makedirs(obj, exist_ok=True)
    if VCOV:
        head = ["--cc", "--exe", "--build", COV_MAIN, "-CFLAGS", "-DVTOP=V%s -DVTOP_H=V%s.h" % (top, top),
                "--coverage-line", "--coverage-toggle", "--coverage-underscore"]
    else:
        head = ["--binary"]
    gs = ["-G%s=%s" % (k, str(v)) for k, v in params.items()]
    cmd = (["verilator"] + head + ["--timing", "-j", "0", "-O3", "--assert", "-Wno-fatal", "-Wno-lint",
           "-Wno-style", "-Wno-UNOPTFLAT", "-Wno-TIMESCALEMOD", "--timescale", "1ns/1ps",
           "--x-initial", "unique", "--x-assign", "unique"] + ["-I" + i for i in INC] +
           ["--top-module", top, "--Mdir", obj, "-o", "V" + top] + gs + list(srcs))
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


# ---- core stimulus: items are ("C", cfg dict) ("R",) ("S", record) ("W",) ("M",) ("O",) ("V",) ----

CFG_KEYS = ["k", "step", "lxy", "lth", "locc", "lfree", "lmax", "rmin", "rmax", "match", "map", "sx", "sy", "sth", "gap", "ldyn"]


def write_core_stim(path, items):
    with open(path, "w") as f:
        for it in items:
            if it[0] == "C":
                f.write("C " + " ".join(str(it[1][k]) for k in CFG_KEYS) + "\n")
            elif it[0] == "S":
                r = it[1]
                f.write("S %d %d %d %d %d %d %d %s\n" % (r["seq"], r["ox"], r["oy"], r["oth"], len(r["ranges"]),
                                                       r["a0"], r["da"], " ".join(str(v) for v in r["ranges"])))
            else:
                f.write(it[0] + "\n")


def parse_core(path):
    out = dict(P=[], M=None, O=[], V=[], Q=None)
    for line in open(path):
        t = line.split()
        if not t:
            continue
        if t[0] == "P":
            v = [int(x) for x in t[1:]]
            out["P"].append(dict(seq=v[0], pose=tuple(v[1:4]), dr=tuple(v[4:7]), score=v[7], dx=v[8], dy=v[9],
                                 k=v[10], used=v[11], clocks=v[12]))
        elif t[0] == "M":
            if out["M"] is None:
                out["M"] = np.zeros((M.MAP, M.MAP), dtype=np.int64)
            b = bytes.fromhex(t[2])
            out["M"][int(t[1])] = np.frombuffer(b, dtype=np.int8)
        elif t[0] == "O":
            out["O"].append([int(x) for x in t[3:]])
        elif t[0] == "V":
            s = t[1]
            out["V"].append([int(s[3 * i:3 * i + 3], 16) for i in range(640)])
        elif t[0] == "Q":
            out["Q"] = [int(x) for x in t[1:]]
    if out["V"]:
        out["V"] = np.array(out["V"], dtype=np.int64)
    return out


class CoreModel:
    """the model, driven by the same items as the core testbench"""

    def __init__(self):
        self.cfg = dict(M.CFG_DEF)
        self.s = M.Slam(**self.cfg)
        self.replies = []
        self.snap = {}

    def apply(self, it):
        if it[0] == "C":
            self.cfg = dict(it[1])
        elif it[0] == "R":
            self.s.cfg = dict(self.cfg)
            self.s.reset()
        elif it[0] == "S":
            self.s.cfg = dict(self.cfg)
            self.replies.append(dict(self.s.scan(it[1])))


def world_items(n, seed=1, start=0, **kw):
    run = Wd.Run(seed=seed, max_scans=start + n, **kw)
    return [("S", run.scan_record(i)) for i in range(start, min(start + n, len(run)))], run


def warehouse_items(n, seed=1, start=0, people=0):
    run = WH.Run(seed=seed, people=people, max_scans=start + n)
    return [("S", run.scan_record(i)) for i in range(start, min(start + n, len(run)))], run
