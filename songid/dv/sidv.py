"""Shared pieces of the songid/ tests: Verilator builds and runs, stimulus files, the model."""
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
import si_model as M   # noqa: E402
import si_music as S   # noqa: E402

VCOV = bool(os.environ.get("SI_VCOV"))
COV_MAIN = os.path.join(REPO, "beamformer", "dv", "tb", "bf_cov_main.cpp")
SPEC = [os.path.join(REPO, "spectro", "rtl", f) for f in ("sp_pkg.sv", "sp_fft.sv")]
NET = [os.path.join(REPO, "netstack", "rtl", f + ".sv") for f in
       ("net_pkg", "rmii_rx", "rmii_tx", "net_rx", "net_engine", "net_ram", "net_stack")]
BF = [os.path.join(REPO, "beamformer", "rtl", f + ".sv") for f in ("bf_pkg", "pdm_rx", "cic_decim", "fir_dc")]
INC = [RTL, os.path.join(REPO, "spectro", "rtl"), os.path.join(REPO, "chesshw", "rtl"),
       os.path.join(REPO, "beamformer", "rtl")]
MEMS = [os.path.join(REPO, "spectro", "mem", "sp_twiddle.hex"), os.path.join(REPO, "beamformer", "mem", "fir_coef.hex")]


def core_srcs():
    return SPEC + [os.path.join(RTL, l.strip()) for l in open(os.path.join(RTL, "songid.f")) if l.strip()]


def build(top, srcs, params=None, tag="", defines=()):
    """Verilator binary of top; rebuilt when a source is newer."""
    params = params or {}
    name = "%s%s%s" % (top, ("_" + tag) if tag else "", "_cov" if VCOV else "")
    obj = os.path.join(BUILD, "obj_" + name)
    exe = os.path.join(obj, "V" + top)
    allsrc = list(srcs) + [os.path.join(RTL, "si_cfg.svh"), os.path.join(RTL, "si_tables.svh")]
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
           ["+define+" + d for d in defines] +
           ["--top-module", top, "--Mdir", obj, "-o", "V" + top] + gs + list(srcs))
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return exe


def run(exe, name, args, timeout=3600):
    d = os.path.join(BUILD, name)
    os.makedirs(d, exist_ok=True)
    for m in MEMS:
        dst = os.path.join(d, os.path.basename(m))
        if not os.path.exists(dst):
            os.symlink(m, dst)
    extra = []
    if VCOV:
        os.makedirs(os.path.join(BUILD, "cov"), exist_ok=True)
        extra.append("+cov=" + os.path.join(BUILD, "cov", name + ".dat"))
    subprocess.run([exe] + args + extra + ["+verilator+rand+reset+2"], check=True, cwd=d, timeout=timeout,
                   stdout=open(os.path.join(d, "sim.log"), "w"), stderr=subprocess.STDOUT)
    return d


# ---- library ----------------------------------------------------------------------------------------
_SONGS = {}


def song(seed, seconds=120.0):
    k = (seed, seconds)
    if k not in _SONGS:
        _SONGS[k] = S.to_int16(S.song(seed, seconds))
    return _SONGS[k]


def make_lib(seeds, seconds=120.0, p=M.P):
    lib = M.Library(p)
    for i, s in enumerate(seeds):
        lib.add_song(i, song(s, seconds), S.title(s))
    return lib.build()


def lib_writes(lib, full_index=True):
    """[(region, addr, data)]: the index (every bucket), the entries, the titles"""
    w = []
    nb = 1 << lib.p["HB"]
    for b in range(nb):
        if full_index or (b == 0 or lib.end[b] != lib.end[b - 1]):
            w.append((0, b, int(lib.end[b])))
    for i, v in enumerate(lib.words):
        w.append((1, i, int(v)))
    for s in sorted(lib.titles):
        for i, c in enumerate(lib.title_codes(s)):
            w.append((2, 16 * s + i, c))
    return w


def clip_of(x, start, n, gain=1.0, snr=None, seed=0):
    c = np.asarray(x[start:start + n], np.float64) * gain
    if snr is not None:
        pw = np.mean(c ** 2)
        c = c + np.random.default_rng(seed).normal(0, np.sqrt(pw / 10 ** (snr / 10)), len(c))
    return np.clip(np.round(c), -32768, 32767).astype(np.int64)


# ---- engine stimulus ----------------------------------------------------------------------------------
def write_engine_stim(path, items):
    """items: ("W", region, addr, data) | ("G", cfg dict) | ("A", pace, samples) | ("X", rep, mic, seq)"""
    with open(path, "w") as f:
        for it in items:
            if it[0] == "W":
                f.write("W %x %x %x\n" % it[1:])
            elif it[0] == "G":
                c = dict(M.CFG_DEF, **it[1])
                f.write("G %d %d %d %d %d %d %d\n" % tuple(c[k] for k in M.CFG_REGS))
            elif it[0] == "A":
                f.write("A %d %d\n" % (it[1], len(it[2])))
                f.write(" ".join("%x" % (int(v) & 0xFFFF) for v in it[2]) + "\n")
            else:
                f.write("X %d %d %d\n" % it[1:])


RES_KEYS = ["match", "mic", "s1", "c1", "s2", "c2", "off", "secs", "frames", "peaks", "pairs", "hits", "votes",
            "cycles", "rep", "seq"]


def parse_engine(path):
    out = dict(P=[], F=[], R=[], C=[], D=None, B=None, S=None)
    for l in open(path):
        t = l.split()
        if not t:
            continue
        if t[0] == "P":
            out["P"].append((int(t[1]), int(t[2])))
        elif t[0] == "F":
            out["F"].append(tuple(int(v) for v in t[1:]))
        elif t[0] == "R":
            out["R"].append(dict(zip(RES_KEYS, (int(v) for v in t[1:]))))
        elif t[0] == "C":
            out["C"].append([int(ch, 16) for ch in t[1]])
        elif t[0] == "D":
            out["D"] = int(t[1])
        elif t[0] == "B":
            out["B"] = [int(v) for v in t[1:]]
        elif t[0] == "S":
            out["S"] = [int(v) for v in t[1:]]
    out["C"] = np.array(out["C"], np.int64) if out["C"] else None
    return out


# ---- core stimulus --------------------------------------------------------------------------------------
def write_core_stim(path, items):
    """items: ("W", region, addr, data) | ("G", cfg) | ("A", pace, samples) | ("X", rep, seq) |
    ("M", sel, ch) | ("B", bits (n, 2)) | ("T", clocks)"""
    with open(path, "w") as f:
        for it in items:
            k = it[0]
            if k == "W":
                f.write("W %x %x %x\n" % it[1:])
            elif k == "G":
                c = dict(M.CFG_DEF, **it[1])
                f.write("G %d %d %d %d %d %d %d\n" % tuple(c[q] for q in M.CFG_REGS))
            elif k == "A":
                f.write("A %d %d\n" % (it[1], len(it[2])))
                f.write(" ".join("%x" % (int(v) & 0xFFFF) for v in it[2]) + "\n")
            elif k == "X":
                f.write("X %d %d\n" % it[1:])
            elif k == "M":
                f.write("M %d %d\n" % it[1:])
            elif k == "B":
                b = np.asarray(it[1], np.int64)
                f.write("B %d\n" % len(b))
                f.write("".join("%x" % v for v in (b[:, 0] | (b[:, 1] << 1))) + "\n")
            elif k == "T":
                f.write("T %d\n" % it[1])


def parse_core(path):
    out = parse_engine(path)
    out["V"], out["m"], out["Q"] = [], [], None
    for l in open(path):
        t = l.split()
        if t and t[0] == "V":
            out["V"].append([int(t[1][3 * x:3 * x + 3], 16) for x in range(640)])
        elif t and t[0] == "m":
            out["m"].append(int(t[1]))
        elif t and t[0] == "b":
            out.setdefault("b", []).append(int(t[1]))
        elif t and t[0] == "Q":
            out["Q"] = [int(v) for v in t[1:]]
    out["V"] = np.array(out["V"], np.int64) if len(out["V"]) == 480 else None
    return out


class CoreModel:
    """the model of si_core for a sequence of stimulus items on the network side (the microphone
    path goes through M.mic_chain in the tests): engine + the screen's live values"""

    def __init__(self, lib, p=M.P):
        self.e = M.Engine(lib, p)
        self.lib = lib
        self.buf = []
        self.mic = False
        self.res = None
        self.cfg = dict(M.CFG_DEF)

    def apply(self, it):
        if it[0] == "G":
            self.e.set_cfg(**dict(M.CFG_DEF, **it[1]))
        elif it[0] == "A":
            self.buf += list(it[2])
        elif it[0] == "X":
            r = self.e.clip(np.array(self.buf, np.int64), report=bool(it[1]))
            r["seq"] = it[2]
            self.res = r
            self.buf = []

    def screen(self):
        live = dict(mic=self.mic, frame=0, nsongs=self.e.clip_cfg["nsongs"])
        bars = self.res["best"] if self.res is not None else np.zeros(32, np.int64)
        return M.screen(self.e.ram, self.e.dcol, bars, self.res, live, self.lib.title_codes)


# ---- microphone stimulus ----------------------------------------------------------------------------------
F_PDM = 50e6 / 32


def pdm1(x, scale=0.5):
    """2nd-order delta-sigma modulator on one channel (as beamformer/model/acoustics.pdm), x ~[-1, 1]
    at F_PDM -> bits (uint8)"""
    x = np.clip(np.asarray(x, np.float64) * scale, -0.7, 0.7).tolist()
    out = bytearray(len(x))
    i1 = i2 = 0.0
    y = 1.0
    for k, v in enumerate(x):
        i1 += v - y
        i2 += i1 - y
        y = 1.0 if i2 >= 0 else -1.0
        out[k] = y > 0
    return np.frombuffer(bytes(out), np.uint8).astype(np.int64)


def mic_bits(sig, fs, ch=1, scale=0.5, noise=0.0, seed=1):
    """a float signal at fs -> PDM bits (n, 2) with the signal on channel ch (the other silent)"""
    n = int(len(sig) / fs * F_PDM)
    t = np.arange(n) * (fs / F_PDM)
    up = np.interp(t, np.arange(len(sig)), sig)
    if noise:
        up = up + np.random.default_rng(seed).normal(0, noise, n)
    b = pdm1(up, scale)
    quiet = np.tile([1, 0], n // 2 + 1)[:n]
    return np.stack([b, quiet] if ch == 0 else [quiet, b], axis=1)
