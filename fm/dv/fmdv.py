"""Shared pieces of the fm/ tests: Verilator builds and runs, the testbench outputs."""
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
import fm_model as M      # noqa: E402
import fm_tx as T         # noqa: E402
import fm_screen as S     # noqa: E402
import fm_proto as P      # noqa: E402

NET = [os.path.join(REPO, "netstack", "rtl", f + ".sv") for f in
       ("net_pkg", "rmii_rx", "rmii_tx", "net_rx", "net_engine", "net_ram", "net_stack")]
SY = os.path.join(REPO, "synth", "rtl")
INC = [RTL, SY]


def rtl(*names):
    return [os.path.join(RTL, n) for n in names]


def core_srcs():
    return [os.path.join(RTL, l.strip()) for l in open(os.path.join(RTL, "fm.f"))
            if l.strip() and l.strip() in ("fm_mix.sv", "fm_fir.sv", "fm_demod.sv", "fm_pll.sv", "fm_aud.sv",
                                           "fm_rds.sv", "fm_rdsblk.sv", "fm_rdsdec.sv", "fm_core.sv")]


def all_srcs():
    return [os.path.join(RTL, l.strip()) for l in open(os.path.join(RTL, "fm.f")) if l.strip()]


def board_srcs():
    return (NET + [os.path.join(SY, "sy_pkg.sv")] + all_srcs() +
            [os.path.join(SY, "sy_ps2.sv"), os.path.join(SY, "sy_out.sv"),
             os.path.join(ROOT, "board", "nexys_a7_fm_top.sv"),
             os.path.join(REPO, "netstack", "dv", "xilinx_stubs.sv")])


def build(top, srcs, params=None, tag="", deps=(), jobs="4"):
    """Verilator binary of top; rebuilt when a source is newer"""
    params = params or {}
    name = "%s%s" % (top, ("_" + tag) if tag else "")
    obj = os.path.join(BUILD, "obj_" + name)
    exe = os.path.join(obj, "V" + top)
    allsrc = list(srcs) + list(deps) + [os.path.join(RTL, "fm_tables.svh")]
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in allsrc):
        return exe
    os.makedirs(obj, exist_ok=True)
    gs = ["-G%s=%s" % (k, ('"%s"' % v) if isinstance(v, str) else str(v)) for k, v in params.items()]
    cmd = (["verilator", "--binary", "--timing", "-j", jobs, "-O3", "--assert", "-Wno-fatal", "-Wno-lint",
            "-Wno-style", "-Wno-UNOPTFLAT", "-Wno-TIMESCALEMOD", "--timescale", "1ns/1ps",
            "--x-initial", "unique", "--x-assign", "unique"] + ["-I" + i for i in INC] +
           ["--top-module", top, "--Mdir", obj, "-o", "V" + top] + gs + list(srcs))
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return exe


def run(exe, name, args, timeout=3600):
    d = os.path.join(BUILD, name)
    os.makedirs(d, exist_ok=True)
    subprocess.run([exe] + args + ["+verilator+rand+reset+2"], check=True, cwd=d, timeout=timeout,
                   stdout=open(os.path.join(d, "sim.log"), "w"), stderr=subprocess.STDOUT)
    return d


def read_state(path):
    """<prefix>.state -> (state dict for fm_screen, ps, rt, level RAM)"""
    kv = {}
    for l in open(path):
        k, v = l.split()
        kv[k] = int(v)
    ps = [kv.pop("ps%d" % k) for k in range(8)]
    rt = [kv.pop("rt%d" % k) for k in range(64)]
    lv = np.array([kv.pop("lv%d" % k) for k in range(768)], np.int64)
    return kv, ps, rt, lv


def read_frame(path):
    rows = [l.split()[1] for l in open(path) if l.startswith("V ")]
    return np.array([[int(r[3 * x:3 * x + 3], 16) for x in range(640)] for r in rows], np.int64)


def read_spec(path):
    return [(int(l.split()[1]), int(l.split()[2])) for l in open(path) if l.startswith("F ")]


def asrc_replay(path):
    """<prefix>.asrc (writes, ticks, outputs in clock order) -> (model outputs, RTL outputs); a tick goes
    before a write in the same clock (fm_model.Asrc)"""
    ev, ys = [], []
    for l in open(path):
        t = l.split()
        if t[0] == "W":
            ev.append((int(t[1]), 1, int(t[2])))
        elif t[0] == "T":
            ev.append((int(t[1]), 0, 0))
        else:
            ys.append(int(t[1]))
    ev.sort()
    a = M.Asrc()
    out = []
    for _, kind, v in ev:
        if kind == 0:
            out.append(a.tick())             # every tick answers (0 while not running)
        else:
            a.write(v)
    return out, ys, a
