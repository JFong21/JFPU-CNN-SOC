"""Shared pieces of the dna/ tests: Verilator builds and runs, stimulus, the model."""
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
import dn_model as M   # noqa: E402

VCOV = bool(os.environ.get("DN_VCOV"))
COV_MAIN = os.path.join(REPO, "beamformer", "dv", "tb", "bf_cov_main.cpp")
NET = [os.path.join(REPO, "netstack", "rtl", f + ".sv") for f in
       ("net_pkg", "rmii_rx", "rmii_tx", "net_rx", "net_engine", "net_ram", "net_stack")]
INC = [RTL]
PC_IP = bytes([192, 168, 7, 1])


def core_srcs():
    return [os.path.join(RTL, l.strip()) for l in open(os.path.join(RTL, "dna.f")) if l.strip()]


def build(top, srcs, params=None, tag="", deps=()):
    """Verilator binary of top; params: {name: int or str}. Rebuilt when a source is newer."""
    params = params or {}
    name = "%s%s%s" % (top, ("_" + tag) if tag else "", "_cov" if VCOV else "")
    obj = os.path.join(BUILD, "obj_" + name)
    exe = os.path.join(obj, "V" + top)
    allsrc = list(srcs) + list(deps) + [os.path.join(RTL, "dn_font.svh"), os.path.join(RTL, "dn_screen.svh")]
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


def ref_datagrams(codes, chunk=1400, start=0):
    """the 'W' datagrams that load a reference (codes) from base start, then 'L'"""
    b = M.pack(codes)
    out = [M.dg_write(start + 4 * k, b[k:k + chunk]) for k in range(0, len(b), chunk)]
    return out


def write_core_stim(path, items, port=40000):
    """items: payload bytes, ("pace", n, payload), or "Q" (wait until quiet)"""
    with open(path, "w") as f:
        for it in items:
            if isinstance(it, str):
                f.write("Q\n")
                continue
            pace, pl = (it[1], it[2]) if isinstance(it, tuple) else (1, it)
            f.write("D %d %s\n" % (pace, (PC_IP + port.to_bytes(2, "big") + bytes(pl)).hex()))


def parse_core(path):
    """-> dict(R=[payload bytes of each answer (destination stripped, checked)], V=picture or None, K=cps,
    N=(answers, toggles, sync errors))"""
    R, V, K, N = [], [], 0, None
    for l in open(path):
        t = l.split()
        if not t:
            continue
        if t[0] == "R":
            b = bytes.fromhex(t[1])
            assert b[:4] == PC_IP, b[:6].hex()
            R.append((int.from_bytes(b[4:6], "big"), b[6:]))
        elif t[0] == "V":
            V.append([int(t[1][3 * x:3 * x + 3], 16) for x in range(640)])
        elif t[0] == "K":
            K = int(t[1])
        elif t[0] == "N":
            N = tuple(int(v) for v in t[1:])
    return dict(R=R, V=np.array(V, np.int64) if len(V) == 480 else None, K=K, N=N)


def random_ref(rng, n):
    return rng.integers(0, 4, n).astype(np.uint8)


def read_from(rng, ref, m, sub=0.03, indel=0.01, rev=False, n_rate=0.0):
    """a simulated short read of length about m from ref: substitutions, short indels, N, maybe the
    reverse strand -> (letters, start)"""
    L = len(ref)
    s = int(rng.integers(0, L - m - 10))
    out = []
    j = s
    while len(out) < m:
        u = rng.random()
        if u < indel / 2:
            j += int(rng.integers(1, 4))            # deletion from the read
            continue
        if u < indel:
            out.append(int(rng.integers(0, 4)))      # insertion
            continue
        b = int(ref[j])
        if rng.random() < sub:
            b = (b + int(rng.integers(1, 4))) % 4
        if rng.random() < n_rate:
            b = 4
        out.append(b)
        j += 1
    q = np.array(out, np.uint8)
    if rev:
        q = M.revcomp(q)
    return "".join(M.LET[c] for c in q), s
