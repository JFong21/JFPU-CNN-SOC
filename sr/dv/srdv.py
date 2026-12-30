"""Shared pieces of the sr/ tests: Verilator builds, stimulus files, the testbenches' outputs, and
the bit-exact model over the same frames."""
import os
import struct
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
BUILD = os.path.join(HERE, "build")
RTL = os.path.join(ROOT, "rtl")
MEM = os.path.join(ROOT, "mem")
TB = os.path.join(HERE, "tb")
sys.path.insert(0, os.path.join(ROOT, "model"))
import sr_model as M   # noqa: E402

VCOV = bool(os.environ.get("SR_VCOV"))
COV_MAIN = os.path.join(REPO, "beamformer", "dv", "tb", "bf_cov_main.cpp")
NET = [os.path.join(REPO, "netstack", "rtl", f + ".sv") for f in
       ("net_pkg", "rmii_rx", "rmii_tx", "net_rx", "net_engine", "net_ram", "net_stack")]


def core_srcs():
    return [os.path.normpath(os.path.join(RTL, l.strip())) for l in open(os.path.join(RTL, "sr.f")) if l.strip()]


def build(top, srcs, params=None, tag="", deps=()):
    """Verilator binary of top; params: {name: int or str}. Rebuilt when a source is newer."""
    params = params or {}
    name = "%s%s%s" % (top, ("_" + tag) if tag else "", "_cov" if VCOV else "")
    obj = os.path.join(BUILD, "obj_" + name)
    exe = os.path.join(obj, "V" + top)
    allsrc = list(srcs) + list(deps)
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in allsrc):
        return exe
    os.makedirs(obj, exist_ok=True)
    if VCOV:
        head = ["--cc", "--exe", "--build", COV_MAIN, "-CFLAGS", "-DVTOP=V%s -DVTOP_H=V%s.h" % (top, top),
                "--coverage-line", "--coverage-toggle", "--coverage-underscore"]
    else:
        head = ["--binary"]
    gs = []
    for k, v in params.items():
        gs.append("-G%s=%s" % (k, ('"%s"' % v) if isinstance(v, str) else str(v)))
    cmd = (["verilator"] + head + ["--timing", "-j", "0", "-O3", "--assert", "-Wno-fatal", "-Wno-lint",
           "-Wno-style", "-Wno-UNOPTFLAT", "-Wno-TIMESCALEMOD", "--timescale", "1ns/1ps",
           "--x-initial", "unique", "--x-assign", "unique",
           "-I" + RTL, "-I" + MEM, "--top-module", top, "--Mdir", obj, "-o", "V" + top] + gs + list(srcs))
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


def mem_deps():
    return [os.path.join(MEM, f) for f in sorted(os.listdir(MEM))]


def core_exe():
    return build("sr_core_tb", core_srcs() + [os.path.join(TB, "sr_core_tb.sv")],
                 params={"MEM": MEM + "/"}, deps=mem_deps())


# ---- frames ----------------------------------------------------------------------------------
def pair_bytes(Y, C, p):
    """the 480 bytes of line pair p: luma rows 2p, 2p+1, then chroma row p as (Cb, Cr)"""
    return Y[2 * p].tobytes() + Y[2 * p + 1].tobytes() + C[p].reshape(-1).tobytes()


def write_stim(path, frames, gap=50_000, pair_gap=0, order=None, drop=(), gaps=False, first_wait=0,
               news_at=(0,), slow=False):
    """frames: [(Y, C)]. Each frame's pairs in order (or order(k) -> list of pairs), the first with
    'new frame'. gap: clocks before each frame; pair_gap: clocks before each other pair.
    drop: (frame, pair) to leave out. gaps: an idle clock every few bytes; slow: a byte every 4
    clocks (the Ethernet's pace)."""
    with open(path, "wb") as f:
        for k, (Y, C) in enumerate(frames):
            pairs = order(k) if order else range(M.NPAIR)
            first = True
            for p in pairs:
                if (k, p) in drop:
                    continue
                g = gap(k) if callable(gap) else gap
                w = (g if k else first_wait) if first else pair_gap
                flags = (1 if first else 0) | (2 if (first and k in news_at) else 0) | (4 if gaps else 0) | \
                        (8 if slow else 0)
                f.write(struct.pack("<IBB", w, p, flags) + pair_bytes(Y, C, p))
                first = False


def picture(seed, kind="photo"):
    """a 160 x 120 test frame (Y, C): a test-set photo's centre (or a hard synthetic picture)"""
    rng = np.random.default_rng(seed)
    if kind == "photo":
        from PIL import Image
        import glob
        fs = sorted(glob.glob(os.path.join(ROOT, "ml", "data", "test", "*", "*_HR.png")))
        if fs:
            im = Image.open(fs[seed % len(fs)]).convert("RGB")
            w, h = im.size
            s = max(160 / w, 120 / h) * 1.5
            im = im.resize((max(160, int(w * s)), max(120, int(h * s))), Image.BICUBIC)
            x0 = (im.size[0] - 160) // 2
            y0 = (im.size[1] - 120) // 2
            im = im.crop((x0, y0, x0 + 160, y0 + 120))
            ycc = np.asarray(im.convert("YCbCr")).astype(np.int64)
            Y = ycc[..., 0].astype(np.uint8)
            C = ((ycc[0::2, 0::2, 1:] + ycc[1::2, 0::2, 1:] + ycc[0::2, 1::2, 1:] + ycc[1::2, 1::2, 1:] + 2) // 4)
            return Y, C.astype(np.uint8)
        kind = "smooth"
    if kind == "smooth":
        yy, xx = np.mgrid[0:120, 0:160]
        Y = (128 + 60 * np.sin(xx / 7.0 + seed) * np.cos(yy / 5.0) + rng.normal(0, 6, (120, 160)))
    elif kind == "noise":
        Y = rng.integers(0, 256, (120, 160))
    elif kind == "black":
        Y = np.zeros((120, 160))
    elif kind == "white":
        Y = np.full((120, 160), 255)
    elif kind == "checker":
        yy, xx = np.mgrid[0:120, 0:160]
        Y = np.where(((xx + yy) & 1) == 1, 255, 0)
    elif kind == "edges":
        yy, xx = np.mgrid[0:120, 0:160]
        Y = np.where(((xx // 9) + (yy // 7)) % 2 == 1, 250, 5) + rng.integers(-5, 6, (120, 160))
    Y = np.clip(Y, 0, 255).astype(np.uint8)
    C = rng.integers(0, 256, (60, 80, 2)).astype(np.uint8)
    return Y, C


# ---- testbench outputs ---------------------------------------------------------------------------
def parse_res(path):
    """[(frame number in, buffer, cycles, 240 x 320 residual)] for every frame the engine finished"""
    out = []
    lines = open(path).read().split("\n")
    i = 0
    while i < len(lines):
        t = lines[i].split()
        if t and t[0] == "F":
            fr, b, cyc = int(t[1]), int(t[2]), int(t[3])
            words = [int(v, 16) for v in lines[i + 1].split()]
            assert len(words) == M.HW * M.HH // 2, "residual dump short"
            w = np.array(words, np.int64)
            lo, hi = w & 511, (w >> 9) & 511
            lo = np.where(lo >= 256, lo - 512, lo)
            hi = np.where(hi >= 256, hi - 512, hi)
            r = np.zeros((M.HH, M.HW), np.int64)
            r[:, 0::2] = lo.reshape(M.HH, M.W)
            r[:, 1::2] = hi.reshape(M.HH, M.W)
            out.append((fr, b, cyc, r, (w >> 18).any()))
            i += 2
        else:
            i += 1
    return out


def parse_vga(path):
    """[(header dict, 480 x 640 x 3)] for every whole VGA frame captured"""
    out = []
    lines = open(path).read().split("\n")
    i = 0
    while i + 480 < len(lines):
        t = lines[i].split()
        assert t[0] == "V", t
        hd = dict(frame=int(t[1]), layout=int(t[2]), nearest=int(t[3]), resview=int(t[4]), div=int(t[5]),
                  cyc=int(t[6]))
        rows = []
        for r in range(480):
            s = lines[i + 1 + r]
            if len(s) != 640 * 3:
                return out
            a = np.frombuffer(s.encode(), np.uint8).astype(np.int64)
            a = np.where(a >= 97, a - 87, a - 48)          # one hex digit a colour
            rows.append(a.reshape(640, 3))
        out.append((hd, np.stack(rows)))
        i += 481
    return out


def buffer_frames(frames, writes, pairs_of):
    """what each written frame's buffer held once written: the buffer's earlier contents with the
    pairs that arrived written over. writes: [(frame, buffer)]; {frame: (Y, C)}"""
    bufs = [None] * 3
    snap = {}
    for f, b in writes:
        Y, C = frames[f]
        got = pairs_of(f)
        if bufs[b] is None:
            assert len(got) == M.NPAIR, "frame %d: the first frame in buffer %d must be whole" % (f, b)
            bufs[b] = (Y.copy(), C.copy())
        else:
            by, bc = bufs[b][0].copy(), bufs[b][1].copy()
            for p in got:
                by[2 * p:2 * p + 2] = Y[2 * p:2 * p + 2]
                bc[p] = C[p]
            bufs[b] = (by, bc)
        snap[f] = bufs[b]
    return snap


def parse_writes(path):
    return [(int(l.split()[1]), int(l.split()[2])) for l in open(path) if l.startswith("W ")]


def check_res(res, snap, params):
    bad = []
    for fr, b, cyc, r, junk in res:
        Y, C = snap[fr]
        exp = M.residual(Y, params)
        if junk:
            bad.append("frame %d: residual words with bits above 18 (unwritten?)" % fr)
        d = np.argwhere(r != exp)
        if len(d):
            y, x = d[0]
            bad.append("frame %d: %d residuals differ, first (%d, %d) hw %d model %d" % (fr, len(d), y, x, r[y, x],
                                                                                         exp[y, x]))
    return bad


def check_vga(vga, snap, res_of):
    bad = []
    for hd, scr in vga:
        Y, C = snap[hd["frame"]]
        exp = M.screen(Y, C, res_of[hd["frame"]], hd["layout"], bool(hd["nearest"]), bool(hd["resview"]), hd["div"])
        d = np.argwhere((scr != exp).any(-1))
        if len(d):
            y, x = d[0]
            bad.append("frame %d layout %d: %d pixels differ, first (%d, %d) hw %s model %s" %
                       (hd["frame"], hd["layout"], len(d), y, x, scr[y, x], exp[y, x]))
    return bad
