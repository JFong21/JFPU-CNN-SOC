"""Shared pieces of the mlkem/ tests: Verilator builds (rebuilt when a source is newer) and runs."""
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
sys.path.insert(0, os.path.join(ROOT, "host"))

VCOV = bool(os.environ.get("MK_VCOV"))
COV_MAIN = os.path.join(REPO, "beamformer", "dv", "tb", "bf_cov_main.cpp")
NET = [os.path.join(REPO, "netstack", "rtl", f + ".sv") for f in
       ("net_pkg", "rmii_rx", "rmii_tx", "net_rx", "net_engine", "net_ram", "net_stack")]
INC = [RTL, os.path.join(REPO, "chesshw", "rtl")]


def rtl(*names):
    return [os.path.join(RTL, n) for n in names]


def core_srcs():
    return [os.path.join(RTL, l.strip()) for l in open(os.path.join(RTL, "mk.f")) if l.strip()]


ENGINE = rtl("mk_pkg.sv", "mk_red.sv", "mk_sram.sv", "mk_hash.sv", "mk_poly.sv", "mk_engine.sv")
BOARD = (NET + core_srcs() + [os.path.join(ROOT, "board", "nexys_a7_mk_top.sv"),
                              os.path.join(REPO, "netstack", "dv", "xilinx_stubs.sv"),
                              os.path.join(TB, "mk_board_tb.sv"),
                              os.path.join(REPO, "mde", "dv", "tb", "net_dpi.c")])


def build(top, srcs, params=None, tag=""):
    """Verilator binary of top; params: {name: int}"""
    params = params or {}
    name = "%s%s%s" % (top, ("_" + tag) if tag else "", "_cov" if VCOV else "")
    obj = os.path.join(BUILD, "obj_" + name)
    exe = os.path.join(obj, "V" + top)
    deps = list(srcs) + rtl("mk_prog.svh", "mk_tables.svh")
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in deps):
        return exe
    os.makedirs(obj, exist_ok=True)
    if VCOV:
        head = ["--cc", "--exe", "--build", COV_MAIN, "-CFLAGS", "-DVTOP=V%s -DVTOP_H=V%s.h" % (top, top),
                "--coverage-line", "--coverage-toggle", "--coverage-underscore"]
    else:
        head = ["--binary"]
    gs = ["-G%s=%s" % (k, v) for k, v in params.items()]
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
