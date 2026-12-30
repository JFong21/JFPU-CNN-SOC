"""Builds and runs the GPU testbenches in Verilator; shared by the tests."""
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
BUILD = os.path.join(ROOT, "build")
# Verilator 5.020's --binary main never writes coverage: the coverage build uses this main,
# which writes it to +cov=<file> at the end
COV_MAIN = os.path.join(REPO, "beamformer", "dv", "tb", "bf_cov_main.cpp")
RTL = os.path.join(ROOT, "rtl")
sys.path.insert(0, os.path.join(ROOT, "model"))
import gp_isa as isa      # noqa: E402
import gp_model           # noqa: E402
import gpc                # noqa: E402
import gp_asm             # noqa: E402


def flist(name):
    return [os.path.normpath(os.path.join(RTL, line.strip())) for line in open(os.path.join(RTL, name)) if line.strip()]


def build(top, srcs, defines, tag, extra=()):
    """Verilator --binary of top; rebuilt when a source is newer than the executable."""
    if os.environ.get("GP_VCOV"):
        tag += "_cov"
    obj = os.path.join(BUILD, "obj_" + tag)
    exe = os.path.join(obj, "V" + top)
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in srcs):
        return exe
    os.makedirs(obj, exist_ok=True)
    head = ["--binary"]
    if os.environ.get("GP_VCOV"):
        head = ["--cc", "--exe", "--build", COV_MAIN, "-CFLAGS", "-DVTOP=V%s -DVTOP_H=V%s.h" % (top, top),
                "--coverage-line", "--coverage-toggle"]
    cmd = ["verilator"] + head + ["--timing", "-j", "0", "-O3", "--assert", "-Wno-fatal", "-Wno-lint",
           "-Wno-style", "-Wno-UNOPTFLAT", "-Wno-INITIALDLY", "-I" + RTL, "--top-module", top, "--Mdir", obj,
           "-o", "V" + top] + list(extra)
    cmd += ["-D%s=%s" % kv for kv in defines.items()] + srcs
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return exe


def core_exe(w, h):
    srcs = flist("core.f") + [os.path.join(HERE, "tb", "gp_tb.sv")]
    return build("gp_tb", srcs, {"W": w, "H": h}, "gp_tb_%dx%d" % (w, h))


def run(exe, lines, tag, args=()):
    d = os.path.join(BUILD, "run_" + tag)
    os.makedirs(d, exist_ok=True)
    fin, fout = os.path.join(d, "in.txt"), os.path.join(d, "out.txt")
    open(fin, "w").write("\n".join(lines) + "\n")
    cmd = [exe, "+in=" + fin, "+out=" + fout] + list(args)
    if os.environ.get("GP_VCOV"):
        os.makedirs(os.path.join(BUILD, "cov"), exist_ok=True)
        cmd.append("+cov=" + os.path.join(BUILD, "cov", tag + ".dat"))
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL, cwd=d)
    return d, open(fout).read().split("\n")


def load_lines(imem, cmem):
    L = ["I %x %x" % (a, w) for a, w in enumerate(imem)]
    L += ["C %x %x" % (a, v & isa.MASK32) for a, v in (cmem.items() if isinstance(cmem, dict) else enumerate(cmem))]
    return L


def parse_frames(out, w, h):
    """-> list of (stats dict, picture) from the testbench output."""
    res, i = [], 0
    while i < len(out):
        p = out[i].split()
        if p and p[0] == "S":
            st = dict(zip(["cycles", "instrs", "laneops", "pops", "err"], map(int, p[1:6])))
            rows = [[int(out[i + 1 + y][3 * x:3 * x + 3], 16) for x in range(w)] for y in range(h)]
            res.append((st, np.array(rows, dtype=np.int64)))
            i += 1 + h
        else:
            i += 1
    return res


def core_frames(imem, cmem, frames, w=64, h=8, tag="core", pre=()):
    """Run gp_core on frames [(t, sw, btn), ...] -> [(stats, picture)]."""
    exe = core_exe(w, h)
    lines = load_lines(imem, cmem) + list(pre) + ["F %x %x %x" % f for f in frames]
    _, out = run(exe, lines, tag)
    return parse_frames(out, w, h)


def model_frames(imem, cmem, frames, w=64, h=8):
    g = gp_model.Gpu(imem, cmem, w=w, h=h)
    out = []
    for t, sw, btn in frames:
        pic, st = g.render(t=t, sw=sw, btn=btn)
        out.append((st, pic))
    return out


def compile_file(name):
    _, imem, cmem, syms = gpc.compile_src(open(os.path.join(ROOT, "shaders", name)).read())
    return imem, cmem, syms


MEM = os.path.join(ROOT, "mem")


def board_exe(clk_hz=100_000_000, prog="demo"):
    srcs = flist("board.f") + [os.path.join(ROOT, "board", "nexys_a7_gp_top.sv"), os.path.join(HERE, "tb", "gp_board_tb.sv")]
    im, cm = os.path.join(MEM, prog + ".imem.hex"), os.path.join(MEM, prog + ".cmem.hex")
    return build("gp_board_tb", srcs,
                 {"CLK_HZ": clk_hz, "CE": clk_hz // 25_000_000, "BAUD": clk_hz // 1_000_000,
                  "IMEM_INIT": '"%s"' % im, "CMEM_INIT": '"%s"' % cm},
                 "gp_board_%d_%s" % (clk_hz // 1_000_000, prog))


def read_ppm(path):
    data = open(path, "rb").read()
    hdr = data.split(b"\n", 3)
    w, h = map(int, hdr[1].split())
    return np.frombuffer(hdr[3], dtype=np.uint8).reshape(h, w, 3)


def vga_to_frame(ppm):
    """640x480 capture -> 320x240 RGB444 words; None unless every 2x2 block is one colour."""
    q = (ppm >> 4).astype(np.int64)
    blocks = [q[dy::2, dx::2] for dy in (0, 1) for dx in (0, 1)]
    if any((b != blocks[0]).any() for b in blocks[1:]):
        return None
    b = blocks[0]
    return (b[..., 0] << 8) | (b[..., 1] << 4) | b[..., 2]
