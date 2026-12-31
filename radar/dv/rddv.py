"""Shared pieces of the radar/ tests: Verilator builds and runs, the model."""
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
import rd_model as M   # noqa: E402
import rd_scene as S   # noqa: E402

VCOV = bool(os.environ.get("RD_VCOV"))
COV_MAIN = os.path.join(REPO, "beamformer", "dv", "tb", "bf_cov_main.cpp")
NET = [os.path.join(REPO, "netstack", "rtl", f + ".sv") for f in
       ("net_pkg", "rmii_rx", "rmii_tx", "net_rx", "net_engine", "net_ram", "net_stack")]
INC = [RTL, os.path.join(REPO, "chesshw", "rtl")]


def core_srcs():
    return [os.path.join(RTL, l.strip()) for l in open(os.path.join(RTL, "radar.f")) if l.strip()]


def build(top, srcs, params=None, tag="", deps=()):
    """Verilator binary of top; params: {name: int or str}. Rebuilt when a source is newer."""
    params = params or {}
    name = "%s%s%s" % (top, ("_" + tag) if tag else "", "_cov" if VCOV else "")
    obj = os.path.join(BUILD, "obj_" + name)
    exe = os.path.join(obj, "V" + top)
    allsrc = list(srcs) + list(deps) + [os.path.join(RTL, "rd_tables.svh")]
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


def frame_items(x, frame_no, pace="fast", gap=0, chirps=None):
    """one frame of samples (128, 512) -> stimulus items for its chirps (chirps: which to send)"""
    out = []
    for c in (range(M.NC) if chirps is None else chirps):
        out.append(dict(kind="C", gap=gap, pace=pace, chirp=c, frame=frame_no,
                        data=np.asarray(x[c], np.int64).astype(">i2").tobytes()))
    return out


def write_core_stim(path, items):
    with open(path, "w") as f:
        for it in items:
            if it["kind"] == "G":
                c = dict(M.CFG_DEF, **it["cfg"])
                f.write("G %d %d %d %d %d %d %d\n" % (c["thr_d"], c["thr_r"], c["rmin"], c["notch"], c["go"],
                                                       c["dfloor"], c["dshift"]))
            else:
                f.write("C %d %d %d %d\n" % (it["gap"], PACE[it["pace"]], it["chirp"], it["frame"]))
                f.write(it["data"].hex() + "\n")


def parse_core(path):
    """-> dict(T=[dict(frame, n, total, cycles, dets)], S=[...], L=(128, 256) or None, V=(480, 640) or None)"""
    T, L, V, S = [], [], [], None
    for l in open(path):
        t = l.split()
        if not t:
            continue
        if t[0] == "T":
            T.append(dict(frame=int(t[1]), n=int(t[2]), total=int(t[3]), cycles=int(t[4]), dets=[]))
        elif t[0] == "E":
            T[-1]["dets"].append(tuple(int(v) for v in t[1:]))
        elif t[0] == "S":
            S = [int(v) for v in t[1:]]
        elif t[0] == "L":
            L.append([int(t[1][4 * r:4 * r + 4], 16) for r in range(256)])
        elif t[0] == "V":
            V.append([int(t[1][3 * x:3 * x + 3], 16) for x in range(640)])
    return dict(T=T, S=S, L=np.array(L, np.int64) if len(L) == 128 else None,
                V=np.array(V, np.int64) if len(V) == 480 else None)


class CoreModel:
    """what rd_core does with a sequence of stimulus items (chirps in order, configurations)"""

    def __init__(self):
        self.cfg = dict(M.CFG_DEF)
        self.ct = np.zeros((M.NC, M.NS), np.int64)    # the last samples of each chirp row
        self.exp = 0
        self.lost = 0
        self.frames = 0
        self.targets = 0
        self.cut = 0
        self.replies = []
        self.words = np.zeros((M.ND, M.NR), np.int64)
        self.last = None
        self.fcfg = dict(M.CFG_DEF)

    def apply(self, it):
        if it["kind"] == "G":
            self.cfg = dict(M.CFG_DEF, **it["cfg"])
            return
        c = it["chirp"]
        self.ct[c] = np.frombuffer(it["data"], ">i2").astype(np.int64)
        if c != self.exp:
            self.lost += (c - self.exp) % 128
        self.exp = (c + 1) % 128
        if c == 127:
            self.fcfg = dict(self.cfg)
            f = M.frame(self.ct, self.fcfg)
            self.frames += 1
            self.targets += len(f["dets"])
            self.cut += max(0, len(f["dets"]) - M.MAXDET)
            self.replies.append(dict(frame=it["frame"], total=len(f["dets"]), dets=f["dets"][:M.MAXDET]))
            self.words = f["words"]
            self.last = f

    def screen_state(self):
        if self.last is None:
            return None
        return dict(frames=self.frames, fps=0, targets=len(self.last["dets"]), lost=self.lost, top=self.last["top"])

    def screen(self):
        return M.screen(self.words, self.cfg, self.screen_state(), self.fcfg)
