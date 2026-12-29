"""Builds and runs the ray tracer testbenches in Verilator; shared by the tests."""
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
BUILD = os.path.join(ROOT, "build")
sys.path.insert(0, os.path.join(ROOT, "model"))
import rt_model as m      # noqa: E402

RTL = os.path.join(ROOT, "rtl")


def flist(name):
    return [os.path.normpath(os.path.join(RTL, line.strip())) for line in open(os.path.join(RTL, name)) if line.strip()]


def build(top, srcs, defines, tag):
    """Verilator --binary of top; rebuilt when a source is newer than the executable."""
    if os.environ.get("RT_VCOV"):
        tag += "_cov"
    obj = os.path.join(BUILD, "obj_" + tag)
    exe = os.path.join(obj, "V" + top)
    deps = srcs + [os.path.join(RTL, "rt_tables.svh")]
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in deps):
        return exe
    os.makedirs(obj, exist_ok=True)
    cmd = ["verilator", "--binary", "--timing", "-j", "0", "-O3", "--assert", "-Wno-fatal", "-Wno-lint",
           "-Wno-style", "-Wno-UNOPTFLAT", "-Wno-INITIALDLY", "-I" + RTL, "--top-module", top, "--Mdir", obj,
           "-o", "V" + top]
    if os.environ.get("RT_VCOV"):
        cmd += ["--coverage-line", "--coverage-toggle"]
    cmd += ["-D%s=%s" % kv for kv in defines.items()] + srcs
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return exe


def core_exe(w, h, spp=2):
    srcs = flist("core.f") + [os.path.join(HERE, "tb", "rt_tb.sv")]
    return build("rt_tb", srcs, {"W": w, "H": h, "PIXH": m.pixh(w), "SPP": spp}, "rt_tb_%dx%d_s%d" % (w, h, spp))


def run(exe, lines, tag):
    d = os.path.join(BUILD, "run_" + tag)
    os.makedirs(d, exist_ok=True)
    fin, fout = os.path.join(d, "in.txt"), os.path.join(d, "out.txt")
    open(fin, "w").write("\n".join(lines) + "\n")
    args = [exe, "+in=" + fin, "+out=" + fout]
    if os.environ.get("RT_VCOV"):
        os.makedirs(os.path.join(BUILD, "cov"), exist_ok=True)
        args.append("+verilator+coverage+file+" + os.path.join(BUILD, "cov", tag + ".dat"))
    subprocess.run(args, check=True, stdout=subprocess.DEVNULL, cwd=d)
    return d, [l.split() for l in open(fout)]


def read_frame(path, w, h):
    v = np.array([int(l, 16) for l in open(path)], dtype=np.int64).reshape(h, w)
    return np.stack([(v >> 8) & 15, (v >> 4) & 15, v & 15], axis=-1).astype(np.uint8)


def h32(v):
    return "%x" % (v & 0xFFFFFFFF)


def scene_lines(sc, cam):
    """cfg writes that load a whole model Scene + Camera into rt_scene."""
    L = []
    for k in range(m.N_SPH):
        f = [sc.c[k][0], sc.c[k][1], sc.c[k][2], sc.r2[k], sc.inv_r[k],
             (sc.col[k][0] << 16) | (sc.col[k][1] << 8) | sc.col[k][2], sc.refl[k], sc.spec[k]]
        L += ["C %x %s" % (8 * k + i, h32(v)) for i, v in enumerate(f)]
    pc = lambda c: (c[0] << 16) | (c[1] << 8) | c[2]     # noqa: E731
    L += ["C 40 %x" % sc.n, "C 41 %s" % h32(sc.light[0]), "C 42 %s" % h32(sc.light[1]), "C 43 %s" % h32(sc.light[2]),
          "C 44 %x" % pc(sc.plane[0]), "C 45 %x" % pc(sc.plane[1]), "C 46 %x" % sc.plane[2],
          "C 48 %s" % h32(cam.pos[0]), "C 49 %s" % h32(cam.pos[1]), "C 4a %s" % h32(cam.pos[2]),
          "C 4b %x" % (cam.yaw & 1023), "C 4c %x" % (cam.pitch & 1023)]
    return L


KEYS = ["fwd", "back", "left", "right", "yl", "yr", "pu", "pd", "up", "down", "home"]


def keymask(keys):
    return sum(1 << i for i, k in enumerate(KEYS) if keys.get(k))


def board_exe(clk_hz=100_000_000):
    srcs = flist("board.f") + [os.path.join(ROOT, "board", "nexys_a7_rt_top.sv"), os.path.join(HERE, "tb", "rt_board_tb.sv")]
    return build("rt_board_tb", srcs, {"CLK_HZ": clk_hz, "CE": clk_hz // 25_000_000}, "rt_board_%d" % (clk_hz // 1_000_000))


def read_ppm(path):
    data = open(path, "rb").read()
    hdr = data.split(b"\n", 3)
    w, h = map(int, hdr[1].split())
    return np.frombuffer(hdr[3], dtype=np.uint8).reshape(h, w, 3)


def vga_to_frame(ppm):
    """640x480 capture -> 320x240 4-bit picture; None unless every 2x2 block is one colour."""
    q = ppm >> 4
    blocks = [q[dy::2, dx::2] for dy in (0, 1) for dx in (0, 1)]
    if any((b != blocks[0]).any() for b in blocks[1:]):
        return None
    return blocks[0]
