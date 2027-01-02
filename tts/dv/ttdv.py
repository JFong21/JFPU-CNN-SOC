"""Shared pieces of the tts/ tests: Verilator builds and runs."""
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
BUILD = os.path.join(HERE, "build")
RTL = os.path.join(ROOT, "rtl")
TB = os.path.join(HERE, "tb")
MEM = os.path.join(ROOT, "mem")
SY = os.path.join(REPO, "synth", "rtl")
sys.path.insert(0, os.path.join(ROOT, "model"))
import tts_model as M     # noqa: E402,F401
import gen as G           # noqa: E402,F401
import tables as T        # noqa: E402,F401


def symodel():
    """synth/model/symodel.py (the audio out's interpolator and delta-sigma), loaded by path: both
    model folders have a gen.py"""
    import importlib.util
    spec = importlib.util.spec_from_file_location("symodel", os.path.join(REPO, "synth", "model", "symodel.py"))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def rtl(*names):
    return [os.path.join(RTL, n) for n in names]


def all_srcs():
    return [os.path.join(RTL, l.strip()) for l in open(os.path.join(RTL, "tt.f")) if l.strip()]


def build(top, srcs, params=None, tag="", jobs="4"):
    """Verilator binary of top; rebuilt when a source (or a ROM image) is newer"""
    params = params or {}
    name = "%s%s" % (top, ("_" + tag) if tag else "")
    obj = os.path.join(BUILD, "obj_" + name)
    exe = os.path.join(obj, "V" + top)
    deps = list(srcs) + [os.path.join(RTL, "tt_cfg.svh")] + \
        [os.path.join(MEM, f) for f in os.listdir(MEM)]
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in deps):
        return exe
    os.makedirs(obj, exist_ok=True)
    gs = ["-G%s=%s" % (k, ('"%s"' % v) if isinstance(v, str) else str(v)) for k, v in params.items()]
    cmd = (["verilator", "--binary", "--timing", "-j", jobs, "-O3", "--assert", "-Wno-fatal", "-Wno-lint",
            "-Wno-style", "-Wno-UNOPTFLAT", "-Wno-TIMESCALEMOD", "--timescale", "1ns/1ps",
            "--x-initial", "unique", "--x-assign", "unique", "-I" + RTL, "-I" + SY,
            "--top-module", top, "--Mdir", obj, "-o", "V" + top] + gs + list(srcs))
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return exe


def run(exe, name, args, timeout=7200, seed=None):
    """registers without a reset start random (--x-initial unique); the seed comes from the run's name
    (or TT_SEED) so a failure can be repeated"""
    import zlib
    seed = seed or int(os.environ.get("TT_SEED", 0)) or (zlib.crc32(name.encode()) & 0x7FFFFFFF) | 1
    d = os.path.join(BUILD, name)
    os.makedirs(d, exist_ok=True)
    for f in os.listdir(MEM):                  # $readmemh finds the images in the run directory
        dst = os.path.join(d, f)
        if not os.path.exists(dst):
            os.symlink(os.path.join(MEM, f), dst)
    subprocess.run([exe] + args + ["+verilator+rand+reset+2", "+verilator+seed+%d" % seed], check=True, cwd=d,
                   timeout=timeout,
                   stdout=open(os.path.join(d, "sim.log"), "w"), stderr=subprocess.STDOUT)
    return d


def log_lines(d, tag):
    return [l.split()[1:] for l in open(os.path.join(d, "sim.log")) if l.startswith(tag + " ")]


def frame_line(fr):
    return " ".join(str(fr[k]) for k in M.TRK)
