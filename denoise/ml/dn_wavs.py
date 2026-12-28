#!/usr/bin/env python3
"""Before/after listening samples from the test set (held-out speakers and noises).

For each chosen sentence: <name>_noisy.wav, <name>_wiener.wav, <name>_network.wav (the int8
network through the bit-exact chain, i.e. what the RTL computes) and <name>_clean.wav, plus
<name>_ab.wav: noisy, a beep, the same through the network. All at 48 kHz (resampled from the
mic's 48828.125 Hz), mono, 16-bit. Outputs are time aligned (the board plays them 12 ms late).

  python3 dn_wavs.py --data /path/work --out dir [--params ../mem/dn_params.npz]
"""
import argparse
import os
import sys

import numpy as np
import soundfile as sf
from scipy import signal
from scipy.signal import resample_poly

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import dn_eval as E            # noqa: E402
import dn_classic as C         # noqa: E402
sys.path.insert(0, os.path.join(HERE, "..", "model"))
import dnmodel as M            # noqa: E402

PICK = [(0, "snr0"), (1, "snr5"), (2, "snr10"), (4, "snr0b"), (5, "snr5b"), (7, "snr15")]


def to48(x):
    return np.clip(resample_poly(np.asarray(x, float), 3072, 3125) / 32768, -1, 1)


def spectrograms(path, sigs):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(len(sigs), 1, figsize=(8, 2.0 * len(sigs)), sharex=True)
    for ax, (title, x) in zip(axs, sigs):
        f, t, Z = signal.stft(np.asarray(x, float), fs=M.FS, nperseg=512, noverlap=384)
        db = 20 * np.log10(np.abs(Z[f <= 8000]) + 1e-3)
        ax.pcolormesh(t, f[f <= 8000] / 1000, db, vmin=db.max() - 70, vmax=db.max(), shading="auto",
                      cmap="magma")
        ax.set_ylabel("kHz")
        ax.set_title(title, fontsize=9, loc="left")
    axs[-1].set_xlabel("seconds")
    fig.tight_layout()
    fig.savefig(path, dpi=110)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--params", default=M.PARAMS)
    ap.add_argument("--gain", type=float, default=4.0, help="playback gain (the test speech is quiet)")
    ap.add_argument("--png", help="also draw clean / noisy / Wiener / network spectrograms of the first pick")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    items = E.make_set(a.data, "test", E.TEST_N)
    P = M.load_params(a.params)
    rows = []
    for i, tag in PICK:
        it = items[i]
        X, L = E.stft(it["x"])
        w = E.istft(E.apply(X, C.wiener_gains(X)), L)
        y = M.run(it["x"].astype(np.int64), 0, P)["y"]
        name = f"{i:03d}_{tag}"
        g = a.gain
        for suf, sig in (("noisy", it["x"]), ("wiener", w), ("network", y), ("clean", it["s"])):
            sf.write(os.path.join(a.out, f"{name}_{suf}.wav"), to48(np.asarray(sig) * g), 48000, subtype="PCM_16")
        beep = 0.1 * np.sin(2 * np.pi * 1000 * np.arange(int(0.15 * 48000)) / 48000)
        gap = np.zeros(int(0.35 * 48000))
        ab = np.concatenate([to48(it["x"] * g), gap, beep, gap, to48(y * g)])
        sf.write(os.path.join(a.out, f"{name}_ab.wav"), ab, 48000, subtype="PCM_16")
        sc = {m: E.scores(it["s"], v) for m, v in (("noisy", it["x"]), ("wiener", w), ("network", y))}
        rows.append((name, it["snr"], sc))
        if a.png and len(rows) == 1:
            spectrograms(a.png, [("clean speech", it["s"]), (f"noisy input ({it['snr']} dB SNR)", it["x"]),
                                 ("classical Wiener filter", w), ("network (int8, as the RTL)", y)])
    with open(os.path.join(a.out, "README.txt"), "w") as fh:
        fh.write("Before/after samples (ml/dn_wavs.py). Speech: Google Speech Commands v0.02 test\n"
                 "speakers (CC BY 4.0). Noise: ESC-50 fold 5 (CC BY-NC 3.0, K. Piczak) or the Speech\n"
                 "Commands running_tap recording. *_ab.wav = noisy, beep, the network's output.\n\n")
        for name, snr, sc in rows:
            fh.write(f"{name}: SNR {snr} dB   " + "   ".join(
                f"{m} PESQ {v['pesq']:.2f} STOI {v['stoi']:.2f}" for m, v in sc.items()) + "\n")
    print(open(os.path.join(a.out, "README.txt")).read())


if __name__ == "__main__":
    main()
