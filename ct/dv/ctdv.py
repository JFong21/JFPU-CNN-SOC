"""Shared pieces of the ct/ tests: Verilator builds and runs, stimulus files, the model."""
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
import ct_model as M   # noqa: E402
import ct_scene as S   # noqa: E402

VCOV = bool(os.environ.get("CT_VCOV"))
COV_MAIN = os.path.join(REPO, "beamformer", "dv", "tb", "bf_cov_main.cpp")
NET = [os.path.join(REPO, "netstack", "rtl", f + ".sv") for f in
       ("net_pkg", "rmii_rx", "rmii_tx", "net_rx", "net_engine", "net_ram", "net_stack")]
INC = [RTL, os.path.join(REPO, "radar", "rtl"), os.path.join(REPO, "chesshw", "rtl")]
FFT = os.path.join(REPO, "radar", "rtl", "rd_fft.sv")


def core_srcs():
    return [os.path.join(RTL, l.strip()) for l in open(os.path.join(RTL, "ct.f")) if l.strip()] + [FFT]


def build(top, srcs, params=None, tag="", deps=()):
    """Verilator binary of top; params: {name: int or str}. Rebuilt when a source is newer."""
    params = params or {}
    name = "%s%s%s" % (top, ("_" + tag) if tag else "", "_cov" if VCOV else "")
    obj = os.path.join(BUILD, "obj_" + name)
    exe = os.path.join(obj, "V" + top)
    allsrc = list(srcs) + list(deps) + [os.path.join(RTL, "ct_tables.svh")]
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in allsrc):
        return exe
    os.makedirs(obj, exist_ok=True)
    if VCOV:
        head = ["--cc", "--exe", "--build", COV_MAIN, "-CFLAGS", "-DVTOP=V%s -DVTOP_H=V%s.h" % (top, top),
                "--coverage-line", "--coverage-toggle", "--coverage-underscore"]
    else:
        head = ["--binary"]
    gs = ["-G%s=%s" % (k, ('"%s"' % v) if isinstance(v, str) else str(v)) for k, v in params.items()]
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


PACE = {"fast": 1, "mid": 2, "slow": 4}


def scan_items(dgrams, pace="fast", gap=0):
    """view datagrams (ct_model.view_dgram) -> stimulus items"""
    out = []
    for dg in dgrams:
        v = M.parse_view(dg)
        out.append(dict(kind="V", gap=gap, pace=pace, dg=dg, v=v))
    return out


def write_stim(path, items):
    with open(path, "w") as f:
        for it in items:
            if it["kind"] in ("G", "C"):
                c = dict(M.CFG_DEF, **it["cfg"])
                f.write(it["kind"] + " %d %d %d %d %d %d %d\n" % (c["filt"], c["g"], c["o"], c["ssh"], c["vsh"], c["w"], c["l"]))
            elif it["kind"] == "P":
                f.write("P %d\n" % it["preset"])
            elif it["kind"] == "W":
                f.write("W\n")
            else:
                v = it["v"]
                f.write("V %d %d %d %d %d %d %d\n" % (it["gap"], PACE[it["pace"]], v["flags"], v["view"], v["scan"],
                                                       v["cs"], v["sn"]))
                f.write(it["dg"][M.HDR:].hex() + "\n")


def s27(v):
    v = np.asarray(v, np.int64)
    return np.where(v >= 1 << 26, v - (1 << 27), v)


def parse_core(path):
    D, A, P, N, V, S_ = [], [], [], [], [], None
    for l in open(path):
        t = l.split()
        if not t:
            continue
        if t[0] == "D":
            D.append(tuple(int(v) for v in t[1:]))
        elif t[0] == "S":
            S_ = [int(v) for v in t[1:]]
        elif t[0] == "A":
            A.append([int(t[1][7 * x:7 * x + 7], 16) for x in range(256)])
        elif t[0] == "P":
            P.append([int(c, 16) for c in t[1]])
        elif t[0] == "N":
            N.append([int(c, 16) for c in t[1]])
        elif t[0] == "V":
            V.append([int(t[1][3 * x:3 * x + 3], 16) for x in range(640)])
    return dict(D=D, S=S_, A=s27(np.array(A, np.int64)) if A else None, P=np.array(P, np.int64) if P else None,
                N=np.array(N, np.int64) if N else None, V=np.array(V, np.int64) if len(V) == 480 else None)


class CoreModel(M.Board):
    """ct_model.Board fed the stimulus items (configurations and presets as the core takes them)"""

    def apply(self, it):
        if it["kind"] in ("G", "C"):
            self.set_cfg(it["cfg"])
        elif it["kind"] == "P":
            self.sw = (self.sw & ~0x300) | (it["preset"] << 8)
            self.redisplay()
        elif it["kind"] == "V":
            self.feed(it["dg"])

    def text_state(self):
        return dict(scan=self.cur_scan, views=self.k, scans=self.scans, sps=0, lost=self.lost, air=self.air)

    def feed(self, dg):
        v = M.parse_view(dg)
        if v is not None and not v["flags"] & M.F_AIR:
            self.cur_scan = v["scan"]
        super().feed(dg)

    cur_scan = 0


def run_core(name, items, vga=False):
    exe = build("ct_core_tb", core_srcs() + [os.path.join(TB, "ct_core_tb.sv")], tag="core")
    d = os.path.join(BUILD, name)
    os.makedirs(d, exist_ok=True)
    write_stim(os.path.join(d, "stim.txt"), items)
    run(exe, name, ["+in=stim.txt", "+out=out.txt"] + (["+vga"] if vga else []))
    return parse_core(os.path.join(d, "out.txt"))


def model_of(items, sw=0):
    m = CoreModel(sw)
    for it in items:
        m.apply(it)
    return m
