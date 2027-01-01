"""Shared pieces of the rl/ tests: Verilator builds and runs, log parsing, the model."""
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
BUILD = os.path.join(HERE, "build")
RTL = os.path.join(ROOT, "rtl")
TB = os.path.join(HERE, "tb")
sys.path.insert(0, os.path.join(ROOT, "model"))
import rl_game as G   # noqa: E402,F401
import rl_model as M  # noqa: E402,F401

VCOV = bool(os.environ.get("RL_VCOV"))
COV_MAIN = os.path.join(REPO, "beamformer", "dv", "tb", "bf_cov_main.cpp")
INC = [RTL, TB, os.path.join(REPO, "chesshw", "rtl")]


def core_srcs():
    return [os.path.join(RTL, l.strip()) for l in open(os.path.join(RTL, "rl.f")) if l.strip()]


def build(top, srcs, params=None, tag=""):
    """Verilator binary of top. Rebuilt when a source is newer."""
    params = params or {}
    name = "%s%s%s" % (top, ("_" + tag) if tag else "", "_cov" if VCOV else "")
    obj = os.path.join(BUILD, "obj_" + name)
    exe = os.path.join(obj, "V" + top)
    deps = list(srcs) + [os.path.join(RTL, f) for f in os.listdir(RTL) if f.endswith(".svh")]
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in deps):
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


def core_log(path):
    """core.log -> dict(D=[(t, a, r, d)], P=[(exam, train)], Q=[(st, a, q0, q1, q2)], B={a: b2},
    W={(j, i): w}, C=(cycles, decisions), R=[seed], SEG=[the D lines after each R])."""
    out = dict(D=[], P=[], Q=[], B={}, W={}, C=None, R=[], SEG=[])
    for line in open(path):
        f = line.split()
        if not f or f[0] == "T":
            continue
        v = [int(x) for x in f[1:]]
        if f[0] == "D":
            out["D"].append(tuple(v))
            out["SEG"][-1].append(tuple(v))
        elif f[0] == "P":
            out["P"].append(tuple(v))
        elif f[0] == "Q":
            out["Q"].append(tuple(v))
        elif f[0] == "B":
            out["B"][v[0]] = v[1]
        elif f[0] == "W":
            out["W"][(v[0], v[1])] = v[2]
        elif f[0] == "C":
            out["C"] = tuple(v)
        elif f[0] == "R":
            out["R"].append(v[0])
            out["SEG"].append([])
    return out


def model_params(ag):
    """The model's parameters in the lanes' order: {(j, i): w} and {a: b2}."""
    W = {}
    for j in range(ag.c.H):
        for i in range(6):
            W[(j, i)] = int(ag.W1[j, i])
        W[(j, 6)] = int(ag.b1[j])
        for a in range(3):
            W[(j, 7 + a)] = int(ag.W2[a, j])
    return W, {a: int(ag.b2[a]) for a in range(3)}
