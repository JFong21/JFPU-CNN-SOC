"""Shared pieces of the stereo/ tests: Verilator builds, stimulus files, synthetic stereo scenes
with known disparities, the testbenches' outputs, and the bit-exact model over the same frames."""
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
TB = os.path.join(HERE, "tb")
sys.path.insert(0, os.path.join(ROOT, "model"))
import sd_model as M   # noqa: E402

VCOV = bool(os.environ.get("SD_VCOV"))
COV_MAIN = os.path.join(REPO, "beamformer", "dv", "tb", "bf_cov_main.cpp")
NET = [os.path.join(REPO, "netstack", "rtl", f + ".sv") for f in
       ("net_pkg", "rmii_rx", "rmii_tx", "net_rx", "net_engine", "net_ram", "net_stack")]
W, H = M.W, M.H


def core_srcs():
    return [os.path.join(RTL, l.strip()) for l in open(os.path.join(RTL, "stereo.f")) if l.strip()]


def build(top, srcs, params=None, tag="", deps=()):
    """Verilator binary of top; params: {name: int or str}. Rebuilt when a source is newer."""
    params = params or {}
    name = "%s%s%s" % (top, ("_" + tag) if tag else "", "_cov" if VCOV else "")
    obj = os.path.join(BUILD, "obj_" + name)
    exe = os.path.join(obj, "V" + top)
    allsrc = list(srcs) + list(deps) + [os.path.join(RTL, "sd_turbo.svh")]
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
           "--x-initial", "unique", "--x-assign", "unique",
           "-I" + RTL, "--top-module", top, "--Mdir", obj, "-o", "V" + top] + gs + list(srcs))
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


def core_exe():
    return build("sd_core_tb", core_srcs() + [os.path.join(TB, "sd_core_tb.sv")])


# ---- scenes ----------------------------------------------------------------------------------------
def texture(rng, h, w, kind="noise"):
    """a texture to paint a surface with (float 0..255)"""
    if kind == "noise":
        t = rng.normal(0, 1, (h, w))
        k = np.ones(3) / 3
        t = np.apply_along_axis(lambda r: np.convolve(r, k, "same"), 1, t)
        t = np.apply_along_axis(lambda r: np.convolve(r, k, "same"), 0, t)
        return np.clip(128 + 70 * t / t.std(), 0, 255)
    if kind == "stripes":
        yy, xx = np.mgrid[0:h, 0:w]
        return 128 + 100 * np.sin(xx / 3.0 + yy / 11.0) + rng.normal(0, 4, (h, w))
    if kind == "flat":
        return np.full((h, w), float(rng.integers(40, 220)))
    raise ValueError(kind)


def scene(seed, kind="layers"):
    """a synthetic rectified pair (left, right) uint8 and its true left disparity (float):
       layers   a ground plane (disparity growing down the picture) and textured boxes in front
       flat     one fronto-parallel textured wall at a random disparity
       hard     boxes painted with stripes and flat colour (repeats, no texture), noise
       far      disparities near the top of the range (50..63) and at 0"""
    rng = np.random.default_rng(seed)
    pad = 2 * M.D
    tw = W + pad
    yy = np.arange(H)[:, None]
    if kind == "flat":
        d0 = int(rng.integers(0, M.D))
        layers = [(np.full((H, 1), float(d0)), texture(rng, H, tw), np.ones((H, tw), bool))]
    else:
        lo, hi = (2, 30) if kind != "far" else (0, 2)
        ground = lo + (hi - lo) * yy / (H - 1)
        layers = [(ground.astype(float), texture(rng, H, tw, "noise"), np.ones((H, tw), bool))]
        for b in range(4 if kind != "far" else 3):
            d = float(rng.integers(20, 60) if kind != "far" else rng.integers(50, 64))
            bw, bh = int(rng.integers(30, 110)), int(rng.integers(30, 110))
            x0, y0 = int(rng.integers(0, W - bw)), int(rng.integers(0, H - bh))
            m = np.zeros((H, tw), bool)
            m[y0:y0 + bh, x0 + pad // 2:x0 + pad // 2 + bw] = True
            tk = "noise" if kind != "hard" else ("stripes", "flat")[b % 2]
            layers.append((np.full((H, 1), d), texture(rng, H, tw, tk), m))
    # left view: x -> world u = x + pad/2; right view: xr shows the nearest surface whose u - d = xr
    left = np.zeros((H, W))
    right = np.zeros((H, W))
    disp = np.zeros((H, W))
    zl = np.full((H, W), -1.0)
    zr = np.full((H, W), -1.0)
    xs = np.arange(W)
    for d, tex, m in layers:
        dd = np.broadcast_to(d, (H, W)) if d.shape[1] == 1 else d[:, :W]
        u = xs[None, :] + pad // 2
        mm = m[np.arange(H)[:, None], u]
        upd = mm & (dd > zl)
        left = np.where(upd, tex[np.arange(H)[:, None], u], left)
        disp = np.where(upd, dd, disp)
        zl = np.where(upd, dd, zl)
        ur = np.clip(np.round(xs[None, :] + dd + pad // 2).astype(int), 0, tw - 1)
        mr = m[np.arange(H)[:, None], ur]
        updr = mr & (dd > zr)
        right = np.where(updr, tex[np.arange(H)[:, None], ur], right)
        zr = np.where(updr, dd, zr)
    noise = rng.normal(0, 2 if kind != "hard" else 6, (2, H, W))
    L = np.clip(left + noise[0], 0, 255).astype(np.uint8)
    R = np.clip(right + noise[1], 0, 255).astype(np.uint8)
    return L, R, disp


# ---- stimulus --------------------------------------------------------------------------------------------
FLAG_NEWF, FLAG_FAST, FLAG_SLOW = 1, 2, 4


def write_stim(path, frames, gap=20_000, row_gap=0, order=None, drop=(), pace="mid", first_wait=0,
               newf_rows=None):
    """frames: [(L, R)]. Each frame's rows in order (or order(k) -> list of rows), the first with
    'new frame' (or the rows in newf_rows(k)). gap: clocks before each frame; row_gap: before each
    other row. drop: (frame, row) left out. pace: 'fast' a byte a clock, 'mid' every 2, 'slow'
    every 4 (the Ethernet)."""
    pf = {"fast": FLAG_FAST, "mid": 0, "slow": FLAG_SLOW}[pace]
    with open(path, "wb") as f:
        for k, (L, R) in enumerate(frames):
            rows = order(k) if order else range(H)
            first = True
            for r in rows:
                if (k, r) in drop:
                    continue
                g = gap(k) if callable(gap) else gap
                w = (g if k else first_wait) if first else (row_gap(k, r) if callable(row_gap) else row_gap)
                nf = first if newf_rows is None else r in newf_rows(k)
                f.write(struct.pack("<IBB", w, r, (FLAG_NEWF if nf else 0) | pf) +
                        L[r].tobytes() + R[r].tobytes())
                first = False


# ---- outputs ------------------------------------------------------------------------------------------------
def parse_dsp(path):
    """[(header dict, disp4 (H, W), valid (H, W), unwritten (H, W))] for every finished frame"""
    out = []
    lines = open(path).read().split("\n")
    i = 0
    while i < len(lines):
        t = lines[i].split()
        if t and t[0] == "F":
            hd = dict(frame=int(t[1]), buf=int(t[2]), cyc=int(t[3]), preset=int(t[4]), lr=int(t[5]), med=int(t[6]))
            rows = []
            for r in range(H):
                s = lines[i + 1 + r]
                assert len(s) == 3 * W, "disparity dump short"
                rows.append([int(s[3 * j:3 * j + 3], 16) for j in range(W)])
            a = np.array(rows, np.int64)
            out.append((hd, a & 255, (a >> 8) & 1 == 1, (a >> 9) & 1 == 1))
            i += 1 + H
        else:
            i += 1
    return out


def parse_ev(path):
    return [(l.split()[0], [int(v) for v in l.split()[1:]]) for l in open(path) if l.strip()]


def parse_vga(path):
    """[(header dict, 480 x 640 x 3)] for every whole VGA frame captured"""
    out = []
    lines = open(path).read().split("\n")
    i = 0
    while i + 480 < len(lines):
        t = lines[i].split()
        assert t[0] == "V", t
        hd = dict(frame=int(t[1]), view=int(t[2]), scale=int(t[3]), on=int(t[4]), grey=int(t[5]), cyc=int(t[6]))
        rows = []
        for r in range(480):
            s = lines[i + 1 + r]
            if len(s) != 640 * 3:
                return out
            a = np.frombuffer(s.encode(), np.uint8).astype(np.int64)
            a = np.where(a >= 97, a - 87, a - 48)
            rows.append(a.reshape(640, 3))
        out.append((hd, np.stack(rows)))
        i += 481
    return out


_model_cache = {}


def model_frame(frames, f, preset=0, lr=1, med=1):
    key = (id(frames[f][0]), f, preset, lr, med)
    if key not in _model_cache:
        L, R = frames[f]
        _model_cache[key] = M.frame(L, R, preset, bool(med), bool(lr))
    return _model_cache[key]


def check_dsp(dsp, frames):
    """every finished frame == the model of its input frame with its settings; -> list of problems"""
    bad = []
    for hd, d4, v, un in dsp:
        if un.any():
            bad.append("frame %d: %d pixels never written" % (hd["frame"], un.sum()))
            continue
        ed, ev = model_frame(frames, hd["frame"], hd["preset"], hd["lr"], hd["med"])
        dv = np.argwhere(v != ev)
        dd = np.argwhere(d4 != ed)
        if len(dv) or len(dd):
            y, x = (dv if len(dv) else dd)[0]
            bad.append("frame %d: %d validity and %d disparity differences, first (%d, %d) hw %d/%d model %d/%d"
                       % (hd["frame"], len(dv), len(dd), y, x, d4[y, x], v[y, x], ed[y, x], ev[y, x]))
    return bad


def effective_frames(frames, sent):
    """what the engine reads for each frame: the ring (16 rows, slot = row mod 16) after the
    datagrams up to that row were written, with sd_in's rule (a frame's rows only move forward;
    the others are dropped). sent: [(frame, row)] in the order sent, the first of each frame being
    its 'new frame'. -> {frame: (L, R)}"""
    ring = [None] * M_RING
    out = {}
    last = {}
    accepted = []
    for f, r in sent:
        if f not in last or r > last[f]:
            last[f] = r
            accepted.append((f, r))
    by_frame = {}
    for f, r in accepted:
        by_frame.setdefault(f, []).append(r)
    pos = 0
    for f in sorted(by_frame):
        L = np.zeros((H, W), np.uint8)
        R = np.zeros((H, W), np.uint8)
        rows = by_frame[f]
        # rows of this frame are written in order; row y reads the ring after rows <= y are in
        hold = {}
        idx = 0
        for y in range(H):
            while idx < len(rows) and rows[idx] <= y:
                ring[rows[idx] % M_RING] = (frames[f][0][rows[idx]], frames[f][1][rows[idx]])
                idx += 1
            # (the engine reads row y while working rows y - 3 .. y + 3; rows y + 1 .. y + 12 may be
            # in by then, but they use other slots)
            s = ring[y % M_RING]
            hold[y] = s
        for y in range(H):
            if hold[y] is not None:
                L[y], R[y] = hold[y]
        while idx < len(rows):
            ring[rows[idx] % M_RING] = (frames[f][0][rows[idx]], frames[f][1][rows[idx]])
            idx += 1
        out[f] = (L, R)
        pos += 1
    return out


M_RING = 16
