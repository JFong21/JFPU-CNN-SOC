"""Builds and runs the wind tunnel testbenches in Verilator; shared by the tests."""
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
BUILD = os.path.join(ROOT, "build")
RTL = os.path.join(ROOT, "rtl")
sys.path.insert(0, os.path.join(ROOT, "model"))
import wt_model as m      # noqa: E402
import wt_tables as tb    # noqa: E402


def flist(name):
    return [os.path.normpath(os.path.join(RTL, line.strip())) for line in open(os.path.join(RTL, name)) if line.strip()]


def build(top, srcs, defines, tag):
    """Verilator --binary of top; rebuilt when a source is newer than the executable."""
    if os.environ.get("WT_VCOV"):
        tag += "_cov"
    obj = os.path.join(BUILD, "obj_" + tag)
    exe = os.path.join(obj, "V" + top)
    deps = srcs + [os.path.join(RTL, "wt_tables.svh")]
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in deps):
        return exe
    os.makedirs(obj, exist_ok=True)
    cmd = ["verilator", "--binary", "--timing", "-j", "2", "-O3", "--assert", "-Wno-fatal", "-Wno-lint",
           "-Wno-style", "-Wno-UNOPTFLAT", "-Wno-INITIALDLY", "-I" + RTL, "--top-module", top, "--Mdir", obj,
           "-o", "V" + top]
    if os.environ.get("WT_VCOV"):
        cmd += ["--coverage-line", "--coverage-toggle"]
    cmd += ["-D%s=%s" % kv for kv in defines.items()] + srcs
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return exe


def core_exe(w, h):
    srcs = flist("core.f") + [os.path.join(HERE, "tb", "wt_tb.sv")]
    return build("wt_tb", srcs, {"W": w, "H": h}, "wt_tb_%dx%d" % (w, h))


def run(exe, lines, tag, timeout=3600):
    d = os.path.join(BUILD, "run_" + tag)
    os.makedirs(d, exist_ok=True)
    fin, fout = os.path.join(d, "in.txt"), os.path.join(d, "out.txt")
    open(fin, "w").write("\n".join(lines) + "\n")
    args = [exe, "+in=" + fin, "+out=" + fout]
    if os.environ.get("WT_VCOV"):
        os.makedirs(os.path.join(BUILD, "cov"), exist_ok=True)
        args.append("+verilator+coverage+file+" + os.path.join(BUILD, "cov", tag + ".dat"))
    subprocess.run(args, check=True, stdout=subprocess.DEVNULL, cwd=d, timeout=timeout)
    return d, [l.split() for l in open(fout)]


def lattice_hex(D):
    """(9, H, W) state -> lines of 144-bit words, D0 in the low bits, address y * W + x"""
    _, h, w = D.shape
    u = (D & 0xFFFF).astype(object)
    out = []
    for y in range(h):
        for x in range(w):
            v = 0
            for i in range(9):
                v |= int(u[i, y, x]) << (16 * i)
            out.append("%036x" % v)
    return out


def read_lattice(path, w, h):
    vals = [int(l, 16) for l in open(path)]
    D = np.zeros((9, h, w), dtype=np.int64)
    for a, v in enumerate(vals):
        y, x = divmod(a, w)
        for i in range(9):
            s = (v >> (16 * i)) & 0xFFFF
            D[i, y, x] = s - 65536 if s >= 32768 else s
    return D


def read_display(path, w, h):
    return np.array([int(l, 16) for l in open(path)], dtype=np.int64).reshape(h, w)


def board_exe(clk_hz=100_000_000):
    srcs = flist("board.f") + [os.path.join(ROOT, "board", "nexys_a7_wt_top.sv"), os.path.join(HERE, "tb", "wt_board_tb.sv")]
    return build("wt_board_tb", srcs, {"CLK_HZ": clk_hz, "CE": clk_hz // 25_000_000}, "wt_board_%d" % (clk_hz // 1_000_000))


def read_ppm(path):
    data = open(path, "rb").read()
    hdr = data.split(b"\n", 3)
    w, h = map(int, hdr[1].split())
    return np.frombuffer(hdr[3], dtype=np.uint8).reshape(h, w, 3)
