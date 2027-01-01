"""Shared pieces of the adsb/ tests: Verilator builds and runs, reading the testbench output."""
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
import ab_model as M      # noqa: E402
import ab_traffic as G    # noqa: E402

NET = [os.path.join(REPO, "netstack", "rtl", f + ".sv") for f in
       ("net_pkg", "rmii_rx", "rmii_tx", "net_rx", "net_engine", "net_ram", "net_stack")]
INC = [RTL, os.path.join(REPO, "chesshw", "rtl")]


def core_srcs():
    return [os.path.join(RTL, l.strip()) for l in open(os.path.join(RTL, "adsb.f")) if l.strip()]


def build(top, srcs, params=None, tag="", deps=()):
    """Verilator binary of top; rebuilt when a source is newer"""
    params = params or {}
    name = "%s%s" % (top, ("_" + tag) if tag else "")
    obj = os.path.join(BUILD, "obj_" + name)
    exe = os.path.join(obj, "V" + top)
    allsrc = list(srcs) + list(deps) + [os.path.join(RTL, "ab_tables.svh")]
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in allsrc):
        return exe
    os.makedirs(obj, exist_ok=True)
    gs = ["-G%s=%s" % (k, ('"%s"' % v) if isinstance(v, str) else str(v)) for k, v in params.items()]
    cmd = (["verilator", "--binary", "--timing", "-j", "0", "-O3", "--assert", "-Wno-fatal", "-Wno-lint",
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


# rec_t, most significant field first (ab_pkg.sv)
REC_FIELDS = (("icao", 24), ("last", 24), ("msgs", 16), ("call", 48), ("has_call", 1), ("cat", 8), ("alt", 11),
              ("has_alt", 1), ("gs", 13), ("trk", 9), ("vflag", 2), ("vr", 16), ("has_vr", 1), ("sq", 12),
              ("has_sq", 1), ("elat", 17), ("elon", 17), ("et", 24), ("ev", 1), ("olat", 17), ("olon", 17),
              ("ot", 24), ("ov", 1), ("lat", 32), ("lon", 32), ("pt", 24), ("has_pos", 1), ("sx", 10), ("sy", 10),
              ("onmap", 1))
REC_BITS = sum(w for _, w in REC_FIELDS)


def parse_rec(h):
    v = int(h, 16)
    out = {}
    sh = REC_BITS
    for k, w in REC_FIELDS:
        sh -= w
        out[k] = (v >> sh) & ((1 << w) - 1)
    return out


def model_rec(a):
    """a model aircraft in rec_t's terms"""
    r = dict(a)
    r["elat"], r["elon"] = a["ecpr"]
    r["olat"], r["olon"] = a["ocpr"]
    r["vr"] = a["vr"] & 0xFFFF
    r["lat"] = a["lat"] & 0xFFFFFFFF
    r["lon"] = a["lon"] & 0xFFFFFFFF
    return {k: r[k] for k, _ in REC_FIELDS}


def parse_core(path):
    """-> dict(M=[msg dicts], S=[counters], R=[(live, rec)], C=(60, 80) cells, T=(480, 448), V=(480, 640) or None)"""
    Ms, R, C, T, V, S, K = [], [], [], [], [], None, None
    for l in open(path):
        t = l.split()
        if not t:
            continue
        if t[0] == "M":
            n, ph, corr, h, lng = (int(x) for x in t[1:6])
            v = int(t[6], 16)
            nb = 112 if lng else 56
            bits = [(v >> (111 - k)) & 1 for k in range(nb)]
            Ms.append(dict(tick=5 * n + ph, bits=bits, corrected=corr, h=h))
        elif t[0] == "S":
            S = [int(x) for x in t[1:]]
        elif t[0] == "K":
            K = (int(t[1]), int(t[2]))
        elif t[0] == "R":
            R.append((int(t[2]), parse_rec(t[3])))
        elif t[0] == "C":
            C.append([int(t[2][2 * c:2 * c + 2], 16) for c in range(80)])
        elif t[0] == "T":
            row = []
            for ch in t[2]:
                d = int(ch, 16)
                row += [(d >> 3) & 1, (d >> 2) & 1, (d >> 1) & 1, d & 1]
            T.append(row)
        elif t[0] == "V":
            V.append([int(t[1][3 * x:3 * x + 3], 16) for x in range(640)])
    return dict(K=K, M=Ms, S=S, R=R, C=np.array(C, np.int64), T=np.array(T, np.int64),
                V=np.array(V, np.int64) if len(V) == 480 else None)


def cfg_args(cfg):
    c = dict(M.CFG_DEF, **cfg)
    return ["+ratio=%d" % c["ratio"], "+hmin=%d" % c["hmin"], "+skip=%d" % c["skip_sh"], "+chase=%d" % c["chase"],
            "+chk=%d" % c["chase_known"], "+weak=%d" % c["fix_weak"], "+lat0=%d" % M.s32(c["lat0"]),
            "+lon0=%d" % M.s32(c["lon0"]), "+kx=%d" % c["kx"], "+ky=%d" % c["ky"], "+range=%d" % c["range_nm"]]


def cells_array(g):
    return np.array([[(a << 6) | cd for a, cd in row] for row in g], np.int64)


def static_array():
    """the panel's fixed text (ab_static in the RTL, shown where the character map is empty)"""
    g = np.zeros((M.NROW, M.NCOL), np.int64)
    for r, c, s, at in M.STATIC:
        for k, ch in enumerate(s):
            cd = M.code(ch)
            if cd:
                g[r, c + k] = (at << 6) | cd
    return g
