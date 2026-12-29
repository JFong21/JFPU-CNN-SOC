"""Shared pieces of the wifi/ tests: Verilator builds, test streams."""
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
BUILD = os.path.join(HERE, "build")
sys.path.insert(0, os.path.join(ROOT, "model"))
import wf_model as M      # noqa: E402
import wf_tx as T         # noqa: E402

RTL = os.path.join(ROOT, "rtl")
VCOV = bool(os.environ.get("WF_VCOV"))
COV_MAIN = os.path.join(REPO, "dv", "scripts", "vcov_main.cpp")


def rtl(*names):
    return [os.path.join(RTL, n) for n in names]


def build(top, srcs, params=None, tag=""):
    params = params or {}
    name = "%s%s%s" % (top, ("_" + tag) if tag else "", "_cov" if VCOV else "")
    obj = os.path.join(BUILD, "obj_" + name)
    exe = os.path.join(obj, "V" + top)
    deps = srcs + [os.path.join(RTL, "wf_tables.svh")]
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in deps):
        return exe
    os.makedirs(obj, exist_ok=True)
    if VCOV:
        head = ["--cc", "--exe", "--build", COV_MAIN, "-CFLAGS", "-DVTOP=V%s -DVTOP_H=V%s.h" % (top, top),
                "--coverage-line", "--coverage-toggle", "--coverage-underscore"]
    else:
        head = ["--binary"]
    cmd = (["verilator"] + head + ["--timing", "-j", "0", "-O3", "--assert", "-Wno-fatal", "-Wno-lint",
           "-Wno-style", "-Wno-UNOPTFLAT", "-Wno-INITIALDLY", "--x-initial", "unique", "--x-assign", "unique",
           "-I" + RTL, "--top-module", top, "--Mdir", obj, "-o", "V" + top]
           + ["-G%s=%d" % kv for kv in params.items()] + srcs)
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


def write_samples(path, iq):
    np.savetxt(path, np.asarray(iq, dtype=np.int64), fmt="%d")


def stream(rng, specs, gap=(300, 900), rms=24.0, tail=1500):
    """packets one after another with noise between them. specs: list of dicts with rate,
    length (PSDU octets incl. FCS), snr, cfo, delay (rms delay spread s), sco (ppm).
    The whole stream goes through one converter gain (as a radio with a fixed gain would).
    Returns (int8 iq, list of psdus)."""
    parts, psdus = [], []
    for sp in specs:
        n = sp.get("length", 100)
        if n >= 4:
            psdu = T.make_psdu(bytes(rng.integers(0, 256, n - 4, dtype=np.uint8)))
        else:                                # too short for an FCS: just bytes
            psdu = bytes(rng.integers(0, 256, n, dtype=np.uint8))
        x = T.transmit(psdu, sp.get("rate", 6))
        ch = T.Channel(snr_db=sp.get("snr", 30), cfo_hz=sp.get("cfo", 0.0),
                       taps=T.exp_taps(sp.get("delay", 0.0), rng), sco_ppm=sp.get("sco", 0.0), rng=rng)
        # (a sample clock offset resamples with a 33-tap sinc, which eats the last 8 samples:
        # give it a few zeros so the packet's last symbol survives)
        parts.append(ch.apply(x, lead=int(rng.integers(*gap)), trail=16 if sp.get("sco") else 0))
        psdus.append(psdu)
    noise_p = np.mean([np.mean(np.abs(p) ** 2) for p in parts]) / 10 ** (min(sp.get("snr", 30) for sp in specs) / 10)
    parts.append(np.sqrt(noise_p / 2) * (rng.standard_normal(tail) + 1j * rng.standard_normal(tail)))
    y = np.concatenate(parts)
    # leading gaps of the channel model are noiseless zeros + noise at that packet's SNR: fine
    return T.to_int8(y, rms=rms), psdus
