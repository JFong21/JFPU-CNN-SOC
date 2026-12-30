"""Shared pieces of the stab/ tests: Verilator builds, stimulus files, reading the testbench's
outputs, and running the bit-exact model over the same frames."""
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
import vs_model as M   # noqa: E402
import clips           # noqa: E402

VCOV = bool(os.environ.get("VS_VCOV"))
COV_MAIN = os.path.join(REPO, "beamformer", "dv", "tb", "bf_cov_main.cpp")
NET = [os.path.join(REPO, "netstack", "rtl", f + ".sv") for f in
       ("net_pkg", "rmii_rx", "rmii_tx", "net_rx", "net_engine", "net_ram", "net_stack")]


def core_srcs():
    return [os.path.join(RTL, l.strip()) for l in open(os.path.join(RTL, "stab.f")) if l.strip()]


def build(top, srcs, params=None, tag=""):
    params = params or {}
    name = "%s%s%s" % (top, ("_" + tag) if tag else "", "_cov" if VCOV else "")
    obj = os.path.join(BUILD, "obj_" + name)
    exe = os.path.join(obj, "V" + top)
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in srcs):
        return exe
    os.makedirs(obj, exist_ok=True)
    if VCOV:
        head = ["--cc", "--exe", "--build", COV_MAIN, "-CFLAGS", "-DVTOP=V%s -DVTOP_H=V%s.h" % (top, top),
                "--coverage-line", "--coverage-toggle", "--coverage-underscore"]
    else:
        head = ["--binary"]
    cmd = (["verilator"] + head + ["--timing", "-j", "0", "-O3", "--assert", "-Wno-fatal", "-Wno-lint",
           "-Wno-style", "-Wno-UNOPTFLAT", "-Wno-TIMESCALEMOD", "--timescale", "1ns/1ps",
           "--x-initial", "unique", "--x-assign", "unique",
           "-I" + RTL, "--top-module", top, "--Mdir", obj, "-o", "V" + top]
           + ["-G%s=%d" % kv for kv in params.items()] + srcs)
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return exe


def core_exe():
    return build("vs_core_tb", core_srcs() + [os.path.join(TB, "vs_core_tb.sv")])


def cam_exe():
    return build("vs_cam_tb", [os.path.join(REPO, "jpeg", "rtl", "jpeg_cam.sv"), os.path.join(RTL, "vs_cam.sv"),
                               os.path.join(TB, "vs_cam_tb.sv")])


def parse_cam(path):
    """[(pair, newf, news, 960 bytes)] from vs_cam_tb's output"""
    lines = open(path).read().split("\n")
    out = []
    for i, l in enumerate(lines):
        if l.startswith("P "):
            _, p, nf, ns = l.split()
            out.append((int(p), int(nf), int(ns), bytes.fromhex(lines[i + 1])))
    return out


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


# ---- frames and stimulus -----------------------------------------------------------------------
def pair_bytes(Y, C, p):
    """the 960 bytes of line pair p: luma rows 2p, 2p+1, then chroma row p as (Cb, Cr)"""
    return Y[2 * p].tobytes() + Y[2 * p + 1].tobytes() + C[p].reshape(-1).tobytes()


def write_stim(path, frames, gap=320_000, pair_gap=0, news_at=(0,), order=None, drop=(), gaps=False,
               first_wait=0):
    """frames: [(Y, C)]. Each frame's pairs in order (or order(k) -> list of pairs), the first
    with 'new frame' (and 'new stream' for frames in news_at). gap: clocks before each frame;
    pair_gap: clocks before each other pair. drop: (frame, pair) to leave out."""
    with open(path, "wb") as f:
        for k, (Y, C) in enumerate(frames):
            pairs = order(k) if order else range(120)
            first = True
            for p in pairs:
                if (k, p) in drop:
                    continue
                w = (gap if k else first_wait) if first else pair_gap
                flags = (1 if first else 0) | (2 if (first and k in news_at) else 0) | (4 if gaps else 0)
                f.write(struct.pack("<IBB", w, p, flags) + pair_bytes(Y, C, p))
                first = False


# ---- testbench outputs --------------------------------------------------------------------------
def parse_me(path):
    """[{n, frame, ok, match, inl, feat, cycles, news, motion, corr, feats {k: (x, y)}, matches}]"""
    out, cur = [], None
    for line in open(path):
        t = line.split()
        if not t:
            continue
        if t[0] == "F":
            cur = dict(n=int(t[1]), frame=int(t[2]), ok=int(t[4]), match=int(t[6]), inl=int(t[8]),
                       feat=int(t[10]), cycles=int(t[12]), news=int(t[14]), buf=int(t[16]), feats={}, matches=[])
        elif t[0] == "M":
            cur["motion"] = [int(v) for v in t[1:5]]
        elif t[0] == "C":
            cur["corr"] = [int(v) for v in t[1:5]]
        elif t[0] == "P":
            cur["feats"][int(t[1])] = (int(t[2]), int(t[3]))
        elif t[0] == "Q":
            cur["matches"].append(tuple(int(v) for v in t[1:5]))
        elif t[0] == "E":
            out.append(cur)
    return out


def parse_vga(path):
    """[(header dict, 480x640x3 int array)] for every whole frame captured"""
    data = open(path, "rb").read()
    out = []
    i = 0
    n = 480 * 640 * 2
    while i < len(data):
        j = data.index(b"\n", i)
        h = data[i:j].split()
        assert h[0] == b"V"
        hd = dict(shown=int(h[1]), layout=int(h[2]), zoom=int(h[3]), bypass=int(h[4]),
                  coeffs=tuple(int(v) for v in h[5:9]), cyc=int(h[9]))
        px = data[j + 1:j + 1 + n]
        if len(px) < n:
            break
        a = np.frombuffer(px, np.uint8).reshape(480, 640, 2).astype(np.int64)
        scr = np.stack([a[..., 0] & 15, a[..., 0] >> 4, a[..., 1] & 15], -1)
        out.append((hd, scr))
        i = j + 1 + n
    return out


# ---- the model over what the hardware processed -----------------------------------------------------
def parse_writes(path):
    """[(input frame, buffer)] for every frame the writer started, in order"""
    return [(int(l.split()[1]), int(l.split()[2])) for l in open(path) if l.startswith("W ")]


def buffer_frames(frames, writes, pairs_of):
    """what each written frame's buffer held once written: the buffer's earlier contents with the
    pairs that arrived (pairs_of(frame) -> set) written over. {frame: (Y, C)}"""
    bufs = [None] * 3
    snap = {}
    for f, b in writes:
        Y, C = frames[f]
        got = pairs_of(f)
        if bufs[b] is None:
            assert len(got) == 120, "frame %d: first frame in buffer %d must be whole" % (f, b)
            bufs[b] = (Y.copy(), C.copy())
        else:
            by, bc = bufs[b][0].copy(), bufs[b][1].copy()
            for p in got:
                by[2 * p:2 * p + 2] = Y[2 * p:2 * p + 2]
                bc[p] = C[p]
            bufs[b] = (by, bc)
        snap[f] = bufs[b]
    return snap


def model_run(frames, me, ash=4):
    """run the model over the input frames the hardware processed (me: parse_me's list, in
    order), with a new stream where the hardware had one. Returns the model's results, one per
    processed frame."""
    st = M.Stabilizer()
    res = []
    for r in me:
        Y, C = frames[r["frame"]]
        if r["news"]:
            st.reset()
        res.append(st.process(Y, C, ash=ash))
    return res


def compare_me(hw, mo):
    """differences between one processed frame's hardware results and the model's (strings)"""
    bad = []
    feats = {k: f for k, f in enumerate(mo["feats"]) if f is not None}
    if hw["feats"] != feats:
        bad.append("features: hw %d model %d, first diff %s" % (len(hw["feats"]), len(feats),
                   next(((k, hw["feats"].get(k), feats.get(k)) for k in sorted(set(hw["feats"]) | set(feats))
                         if hw["feats"].get(k) != feats.get(k)), None)))
    mm = [tuple(m[:4]) for m in mo["matches"]]
    if hw["matches"] != mm:
        bad.append("matches: hw %d model %d, first diff %s" % (len(hw["matches"]), len(mm),
                   next(((i, a, b) for i, (a, b) in enumerate(zip(hw["matches"], mm)) if a != b), None)))
    if hw["ok"] != int(mo["ok"]) or hw["inl"] != mo["ninl"]:
        bad.append("fit: hw ok %d inl %d, model ok %d inl %d" % (hw["ok"], hw["inl"], mo["ok"], mo["ninl"]))
    if hw["motion"] != list(mo["motion"]):
        bad.append("motion: hw %s model %s" % (hw["motion"], mo["motion"]))
    if hw["corr"] != list(mo["corr"]):
        bad.append("corr: hw %s model %s" % (hw["corr"], mo["corr"]))
    return bad


def expected_screen(frames, me, mo, hd):
    """the model's VGA picture for a captured frame's header (shown frame, settings)"""
    k = hd["shown"] - 1
    Y, C = frames[me[k]["frame"]]
    corr = [0, 0, 0, 0] if hd["bypass"] else mo[k]["corr"]
    co = M.warp_coeffs(corr, hd["zoom"])
    stab = M.warp(Y, C, co)
    orig = M.warp(Y, C, M.IDENT) if hd["layout"] != 0 else None
    return co, M.screen(stab, orig if orig is not None else stab, hd["layout"])


def compare_vga(frames, me, mo, vga):
    bad = []
    for hd, scr in vga:
        co, exp = expected_screen(frames, me, mo, hd)
        if tuple(co) != hd["coeffs"]:
            bad.append("frame %d: coeffs hw %s model %s" % (hd["shown"], hd["coeffs"], co))
        diff = np.argwhere((scr != exp).any(-1))
        if len(diff):
            y, x = diff[0]
            bad.append("frame %d layout %d: %d pixels differ, first (%d, %d) hw %s model %s" %
                       (hd["shown"], hd["layout"], len(diff), y, x, scr[y, x], exp[y, x]))
    return bad
