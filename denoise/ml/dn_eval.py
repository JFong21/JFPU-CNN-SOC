#!/usr/bin/env python3
"""Score the denoiser against the unprocessed input and the classical Wiener filter on speakers
and noises that training never saw.

Test set: TEST_N sentences of Speech Commands test-split speakers, each mixed with an ESC-50
fold-5 clip or the held-out running-tap recording, at SNR 0, 5, 10 and 15 dB in turn, speech at
-35..-20 dBFS, plus -70 dBFS mic hiss. Everything runs at FS = 48828.125 Hz; scores are taken at
16 kHz (the speech's own band; every method's output is band limited to 8 kHz).
  PESQ (ITU-T P.862.2 wideband, 1..4.6), STOI (0..1), SI-SDR (dB).
All outputs are time aligned to the input (the delay is reported from the RTL, not here).

  python3 dn_eval.py --data /path/work --ckpt dn.pt [--int] [--wav-dir dir] [--json out.json]
"""
import argparse
import json
import math
import os
import sys

import numpy as np
import torch
from scipy.signal import resample_poly

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import dn_net as D             # noqa: E402
import dn_classic as C         # noqa: E402
sys.path.insert(0, os.path.join(HERE, "..", "model"))
import dnmodel as M            # noqa: E402

TEST_N = 240
SNRS = [0, 5, 10, 15]
N_CLEAN = 40                   # plus this many with no added noise (only the hiss): does a method
                               # hurt speech that needs no help?


def make_set(data, split, n, seed=7):
    sp = np.load(os.path.join(data, f"{split}_speech.npy"), allow_pickle=True)
    nz = np.load(os.path.join(data, f"{split}_noise.npy"), allow_pickle=True)
    rng = np.random.default_rng(seed)
    total = n + N_CLEAN
    idx = rng.permutation(len(sp))[:total]
    nidx = rng.permutation(len(nz))
    out = []
    for i, k in enumerate(idx):
        s = resample_poly(sp[k].astype(np.float64), 3125, 1024)
        L = len(s) // D.HOP * D.HOP
        s = s[:L]
        lvl = 32768 * 10 ** (rng.uniform(-35, -20) / 20)
        s = s / math.sqrt((s ** 2).mean()) * lvl
        c = nz[nidx[i % len(nz)]].astype(np.float64)
        if not np.any(c[:L]):                  # a clip silent for longer than the sentence (a few
            c = c[np.argmax(c != 0):]          # ESC-50 clips start with seconds of zeros): start at
        c = np.tile(c, L // len(c) + 1)[:L]    # its sound, else the mix is NaN and drops out of the means
        snr = SNRS[i % len(SNRS)] if i < n else None
        w = c / math.sqrt((c ** 2).mean()) * lvl * 10 ** (-snr / 20) if snr is not None else 0 * c
        w = w + rng.standard_normal(L) * 32768 * 10 ** (-70 / 20)
        x = np.clip(np.round(s + w), -32768, 32767)
        out.append(dict(x=x, s=s, snr=snr if snr is not None else "clean", noise=int(nidx[i % len(nz)])))
    return out


def stft(x):
    st = D.Stft()
    xp = np.concatenate([np.zeros(D.N - D.HOP), x, np.zeros(D.N)])   # first frame ends at sample HOP
    return st(torch.tensor(xp, dtype=torch.float32)[None])[0].numpy(), len(x)


def istft(X, length):
    st = D.Stft()
    y = st.istft(torch.tensor(X)[None], (X.shape[0] - 1) * D.HOP + D.N)[0].numpy()
    return y[D.N - D.HOP:D.N - D.HOP + length]


def apply(X, g):
    G = np.zeros(X.shape)
    G[:, :D.NB] = g
    return X * G


def nn_gains(net, X):
    with torch.no_grad():
        f = D.features(torch.tensor(X)[None])
        return net(f)[0][0].numpy()


def si_sdr(ref, est):
    ref = ref - ref.mean()
    est = est - est.mean()
    a = (est @ ref) / (ref @ ref + 1e-12)
    t = a * ref
    return 10 * math.log10((t @ t) / ((est - t) @ (est - t) + 1e-12) + 1e-12)


def scores(ref, est):
    from pesq import pesq
    from pystoi import stoi
    r = resample_poly(ref, 1024, 3125) / 32768
    e = resample_poly(est, 1024, 3125) / 32768
    try:
        p = pesq(16000, r, e, "wb")
    except Exception:
        p = float("nan")
    return dict(pesq=p, stoi=stoi(r, e, 16000), sisdr=si_sdr(r, e))


def run_methods(items, methods):
    res = {m: [] for m in methods}
    outs = []
    for it in items:
        X, L = stft(it["x"])
        o = {}
        for m, fn in methods.items():
            y = it["x"] if fn is None else fn(X, it["x"], L)
            o[m] = y
            sc = scores(it["s"], y)
            sc["snr"] = it["snr"]
            res[m].append(sc)
        outs.append(o)
    return res, outs


def summary(res):
    out = {}
    for m, rows in res.items():
        d = {}
        for key in ("pesq", "stoi", "sisdr"):
            d[key] = {"all": float(np.nanmean([r[key] for r in rows if r["snr"] != "clean"]))}
            for snr in SNRS + ["clean"]:
                d[key][str(snr)] = float(np.nanmean([r[key] for r in rows if r["snr"] == snr]))
        out[m] = d
    return out


def load_net(path):
    ck = torch.load(path, weights_only=False)
    net = D.Denoiser(ck["d"], ck["h"])
    net.load_state_dict(ck["state"])
    net.eval()
    return net


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True)
    ap.add_argument("--ckpt")
    ap.add_argument("--n", type=int, default=TEST_N)
    ap.add_argument("--params", help="integer network (.npz): adds the bit-exact chain nn_int")
    ap.add_argument("--split", help="default: val with --tune-classic (never tune on test), else test")
    ap.add_argument("--tune-classic", action="store_true")
    ap.add_argument("--json")
    ap.add_argument("--md")
    a = ap.parse_args()
    items = make_set(a.data, a.split or ("val" if a.tune_classic else "test"), a.n)
    if a.tune_classic:
        for b in (1.5, 2.0, 3.0, 4.0, 6.0):
            for gm in (-10, -15, -20, -25):
                fn = lambda X, x, L, b=b, gm=gm: istft(apply(X, C.wiener_gains(X, b, gm)), L)
                r, _ = run_methods(items, {"w": fn})
                s = summary(r)["w"]
                print(f"B {b} Gmin {gm}: pesq {s['pesq']['all']:.3f} stoi {s['stoi']['all']:.3f} sisdr {s['sisdr']['all']:.2f}", flush=True)
        return
    methods = {"noisy": None,
               "wiener": lambda X, x, L: istft(apply(X, C.wiener_gains(X)), L)}
    if a.ckpt:
        net = load_net(a.ckpt)
        methods["nn_float"] = lambda X, x, L: istft(apply(X, nn_gains(net, X)), L)
    if a.params:
        P = M.load_params(a.params)
        methods["nn_int"] = lambda X, x, L: M.run(x.astype(np.int64), 0, P)["y"].astype(np.float64)
    res, _ = run_methods(items, methods)
    s = summary(res)
    for m, d in s.items():
        print(f"{m:10s} " + "  ".join(f"{k} {d[k]['all']:.3f} (" + " ".join(f"{d[k][str(q)]:.2f}" for q in SNRS) + ")" for k in d))
    if a.json:
        with open(a.json, "w") as fh:
            json.dump(s, fh, indent=1)
    if a.md:
        write_md(a.md, s, len(items))


NAMES = {"noisy": "unprocessed input", "wiener": "classical (Wiener, min. statistics)",
         "nn_float": "network, float", "nn_int": "network, int8 (bit exact with the RTL)"}


def write_md(path, s, n):
    cols = [str(q) for q in SNRS] + ["clean"]
    lines = [f"Generated by `make eval` (ml/dn_eval.py): {n - N_CLEAN} noisy + {N_CLEAN} clean sentences from "
             "Speech Commands **test** speakers, mixed with ESC-50 fold-5 clips and the held-out "
             "running-tap recording (none heard in training). Scores at 16 kHz on 0-8 kHz.", ""]
    for key, label in (("pesq", "PESQ wideband (1 .. 4.64, higher is better)"),
                       ("stoi", "STOI (0 .. 1, higher is better)"),
                       ("sisdr", "SI-SDR in dB (higher is better)")):
        lines += [f"**{label}**", "", "| method | all noisy | " + " | ".join(
            (c + " dB SNR") if c != "clean" else "no noise" for c in cols) + " |",
            "|---|---|" + "---|" * len(cols)]
        for m, d in s.items():
            lines.append(f"| {NAMES.get(m, m)} | {d[key]['all']:.2f} | " + " | ".join(
                f"{d[key][c]:.2f}" for c in cols) + " |")
        lines.append("")
    with open(path, "w") as fh:
        fh.write("\n".join(lines))


if __name__ == "__main__":
    main()
