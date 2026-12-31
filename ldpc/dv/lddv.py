"""Shared pieces of the ldpc/ tests: Verilator builds and runs, stimulus, the model."""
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
import ld_codes as C   # noqa: E402
import ld_model as M   # noqa: E402

VCOV = bool(os.environ.get("LD_VCOV"))
COV_MAIN = os.path.join(REPO, "beamformer", "dv", "tb", "bf_cov_main.cpp")
NET = [os.path.join(REPO, "netstack", "rtl", f + ".sv") for f in
       ("net_pkg", "rmii_rx", "rmii_tx", "net_rx", "net_engine", "net_ram", "net_stack")]
INC = [RTL, os.path.join(REPO, "chesshw", "rtl")]


def core_srcs():
    return [os.path.join(RTL, l.strip()) for l in open(os.path.join(RTL, "ldpc.f")) if l.strip()]


def build(top, srcs, params=None, tag="", deps=()):
    """Verilator binary of top; params: {name: int or str}. Rebuilt when a source is newer."""
    params = params or {}
    name = "%s%s%s" % (top, ("_" + tag) if tag else "", "_cov" if VCOV else "")
    obj = os.path.join(BUILD, "obj_" + name)
    exe = os.path.join(obj, "V" + top)
    allsrc = list(srcs) + list(deps) + [os.path.join(RTL, "ld_tables.svh")]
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


def hexcols(q):
    """1944 channel values -> 24 lines: block column c as one hex number, lane z in nibble z"""
    out = []
    for c in range(C.NB):
        v = 0
        for z in range(C.Z):
            v |= (int(q[c * C.Z + z]) & 15) << (4 * z)
        out.append("%081x" % v)
    return "\n".join(out)


def noisy_codewords(rng, rate, n, ebn0):
    """n random codewords through BPSK + AWGN at ebn0 -> (info, cw, q)"""
    info = rng.integers(0, 2, (n, C.k(rate))).astype(np.uint8)
    cw = C.encode(info, rate)
    _, llr = M.channel_llr(rng, cw, ebn0, rate)
    return info, cw, M.quantize(llr)


def bits_of_hex(h, n):
    """hex of an n-bit vector (lane 0 in the lowest bit) -> (n,) bits, lane order"""
    v = int(h, 16)
    return np.array([(v >> z) & 1 for z in range(n)], np.uint8)


PACE = {"fast": 1, "mid": 2, "slow": 4}


def write_core_stim(path, items):
    """items: [dict(q, rate, maxit, test, cw, seq, gap, pace)] -> the ld_core_tb stimulus file"""
    with open(path, "w") as f:
        for it in items:
            dg = M.datagram(it["q"], it["rate"], it["cw"], it.get("seq", 0), it.get("maxit", M.MAXIT_DEF),
                            it.get("test", False))
            mb = dg[3]
            f.write("C %d %d %d %d %d %d %d\n" % (it.get("gap", 0), PACE[it.get("pace", "fast")], mb & 3,
                                                 M.maxit_of(mb), int(it.get("test", False)), it["cw"],
                                                 it.get("seq", 0)))
            f.write(dg[M.HDR:].hex() + "\n")


def parse_core(path):
    """-> dict(D=[(iters, conv, cycles)], S=[...] or None, A=[(c0, i0, cws, avg)], P=(raw, dec) or None,
    V=(480, 640) or None)"""
    D, A, P, V, S = [], [], [], [], None
    for l in open(path):
        t = l.split()
        if not t:
            continue
        if t[0] == "D":
            D.append(tuple(int(v) for v in t[1:]))
        elif t[0] == "A":
            A.append(tuple(int(v) for v in t[1:]))
        elif t[0] == "S":
            S = [int(v) for v in t[1:]]
        elif t[0] == "P":
            P.append((int(t[1], 16), int(t[2], 16)))
        elif t[0] == "V":
            V.append([int(t[1][3 * x:3 * x + 3], 16) for x in range(640)])
    pics = None
    if P:
        a = np.array(P, np.int64)
        pics = (a[:, 0].reshape(M.PH, M.PW), a[:, 1].reshape(M.PH, M.PW))
    return dict(D=D, S=S, A=A, P=pics, V=np.array(V, np.int64) if len(V) == 480 else None)


def test_picture(seed=1):
    """a 320 x 240 test picture (12-bit pixels): colour bars, a gradient, a disc and some text-like
    blocks, so damage shows"""
    rng = np.random.default_rng(seed)
    yy, xx = np.mgrid[0:M.PH, 0:M.PW]
    r = (xx * 15 // (M.PW - 1))
    g = (yy * 15 // (M.PH - 1))
    b = ((xx // 40) % 2) * 12 + 3
    disc = (xx - 200) ** 2 + (yy - 120) ** 2 < 60 ** 2
    r = np.where(disc, 15, r)
    g = np.where(disc, 13, g)
    b = np.where(disc, 2, b)
    for _ in range(12):
        x0, y0 = rng.integers(0, M.PW - 30), rng.integers(0, M.PH - 12)
        c = rng.integers(0, 16, 3)
        r[y0:y0 + 10, x0:x0 + 28], g[y0:y0 + 10, x0:x0 + 28], b[y0:y0 + 10, x0:x0 + 28] = c
    return (r << 8) | (g << 4) | b
