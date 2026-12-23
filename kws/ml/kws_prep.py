#!/usr/bin/env python3
"""Google Speech Commands v0.02 -> the feature bytes the board computes, as .npz.

  python3 kws_prep.py --data DIR --test DIR [--passes 3] [--jobs 4]

DIR is the extracted speech_commands_v0.02.tar.gz, --test the extracted
speech_commands_test_set_v0.02.tar.gz (both from storage.googleapis.com/download.tensorflow.org/data/).

Every clip (16 kHz) is placed on a 1.06 s canvas, resampled to the board's 48.828 kHz (x 3125/1024,
exact), high-passed like the board's DC blocker (pole 1 - 2^-4, ~490 Hz), scaled to 16 bits and run
through kws/model/kwsmodel.features(): the bit-exact model of the RTL. The first 48 feature frames
(1.007 s) are one example.

Training examples are augmented (time shift +-100 ms, background noise from the dataset's own
_background_noise_ recordings, a gain of -20..+6 dB, a white noise floor like a mic's); every
training clip is used --passes times with fresh augmentation. Validation and test are clean (the
clip centred, a white noise floor at -70 dBFS so zero padding never reads as digital silence).

Classes (the usual 12): _silence_, _unknown_ and the ten keywords. _unknown_ is every other word,
subsampled to --unknown (30%) of the training set; _silence_ is background noise alone, 10%. The
usual 10% unknown gives ~2 points more on the clip test set (whose unknown share is ~8%) but about
twice the false alarms in a stream, where most false alarms are other words (EVAL.md).
"""
import argparse
import os
import sys
from multiprocessing import Pool

import numpy as np
from scipy.io import wavfile
from scipy.signal import resample_poly, lfilter

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "model"))
import kwsmodel as K          # noqa: E402

WORDS = ["yes", "no", "up", "down", "left", "right", "on", "off", "stop", "go"]
CLASSES = ["_silence_", "_unknown_"] + WORDS
SR = 16000
CANVAS = 17000                      # 1.0625 s at 16 kHz -> 51,880 samples at 48.8 kHz: 48 frames
NEED = (K.T * K.FPF - 1) * K.HOP + K.N  # 49,408 board samples for 48 feature frames
DC_A = 1.0 - 2.0 ** -4

_noise = None


def load(path):
    sr, x = wavfile.read(path)
    assert sr == SR and x.dtype == np.int16, path
    return x.astype(np.float64) / 32768.0


def noises(root):
    d = os.path.join(root, "_background_noise_")
    return [load(os.path.join(d, f)) for f in sorted(os.listdir(d)) if f.endswith(".wav")]


def to_board(x16k, gain_db, floor_db, rng):
    """16 kHz float canvas -> 16-bit samples at the board's rate, through the DC blocker."""
    y = resample_poly(x16k, 3125, 1024)
    y = lfilter([1.0, -1.0], [1.0, -DC_A], y)
    y = y * 10 ** (gain_db / 20)
    y = y + rng.normal(0, 10 ** (floor_db / 20), len(y))
    return np.clip(np.round(y * 32768), -32768, 32767).astype(np.int64)


def example(job):
    """job = (path or None, label, seed, augment). Returns (48, 24) uint8."""
    path, label, seed, aug = job
    rng = np.random.default_rng(seed)
    canvas = np.zeros(CANVAS)
    if path is not None:
        x = load(path)[:SR]
        off = (CANVAS - SR) // 2 + (int(rng.integers(-1600, 1601)) if aug else 0)
        lo, hi = max(off, 0), min(off + len(x), CANVAS)
        canvas[lo:hi] = x[lo - off:hi - off]
    if path is None or (aug and rng.random() < 0.8):
        n = _noise[int(rng.integers(len(_noise)))]
        s = int(rng.integers(0, len(n) - CANVAS))
        vol = rng.uniform(0, 1.0) if path is None else rng.uniform(0, 0.1)
        canvas += vol * n[s:s + CANVAS]
    gain = rng.uniform(-20, 6) if aug else 0.0
    floor = rng.uniform(-80, -60) if aug else -70.0
    s16 = to_board(canvas, gain, floor, rng)
    assert len(s16) >= NEED
    f = K.features(s16[:NEED])
    assert f.shape == (K.T, K.NMEL)
    return f


def init(root):
    global _noise
    _noise = noises(root)


def split_lists(root):
    val = set(open(os.path.join(root, "validation_list.txt")).read().split())
    test = set(open(os.path.join(root, "testing_list.txt")).read().split())
    tr, va = [], []
    for w in sorted(os.listdir(root)):
        d = os.path.join(root, w)
        if not os.path.isdir(d) or w.startswith("_"):
            continue
        lab = CLASSES.index(w) if w in WORDS else 1
        for f in sorted(os.listdir(d)):
            rel = w + "/" + f
            if rel in test:
                continue
            (va if rel in val else tr).append((os.path.join(d, f), lab))
    return tr, va


SIL_FRAC = 0.1


def balance(items, rng, unk_frac):
    """Keep every keyword clip; unknown words unk_frac and silence SIL_FRAC of the result."""
    kw = [it for it in items if it[1] >= 2]
    unk = [it for it in items if it[1] == 1]
    kw_frac = 1.0 - unk_frac - SIL_FRAC
    n_unk = int(round(len(kw) * unk_frac / kw_frac))
    n_sil = int(round(len(kw) * SIL_FRAC / kw_frac))
    unk = [unk[i] for i in rng.choice(len(unk), n_unk, replace=False)]
    sil = [(None, 0)] * n_sil
    return kw + unk + sil


def run(jobs, n_jobs, root):
    with Pool(n_jobs, initializer=init, initargs=(root,)) as p:
        return np.stack(p.map(example, jobs, chunksize=64))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True)
    ap.add_argument("--test", required=True)
    ap.add_argument("--out", default=os.path.join(HERE, "build", "kws_data.npz"))
    ap.add_argument("--passes", type=int, default=3)
    ap.add_argument("--unknown", type=float, default=0.3, help="share of other words")
    ap.add_argument("--jobs", type=int, default=os.cpu_count())
    a = ap.parse_args()
    rng = np.random.default_rng(0)
    tr, va = split_lists(a.data)
    out = {}
    seed = 1
    # training passes, each with its own unknown subsample and augmentation
    xs, ys = [], []
    for p in range(a.passes):
        items = balance(tr, rng, a.unknown)
        jobs = [(path, lab, seed + i, True) for i, (path, lab) in enumerate(items)]
        seed += len(jobs)
        xs.append(run(jobs, a.jobs, a.data))
        ys.append(np.array([lab for _, lab in items]))
        print(f"train pass {p}: {len(jobs)} examples", flush=True)
    out["x_train"], out["y_train"] = np.concatenate(xs), np.concatenate(ys)
    items = balance(va, rng, a.unknown)
    jobs = [(path, lab, seed + i, False) for i, (path, lab) in enumerate(items)]
    seed += len(jobs)
    out["x_val"], out["y_val"] = run(jobs, a.jobs, a.data), np.array([lab for _, lab in items])
    print(f"val: {len(jobs)}", flush=True)
    # the official 12-class test set: silence clips are already noise, unknown already chosen
    items = []
    for c, name in enumerate(CLASSES):
        d = os.path.join(a.test, name)
        items += [(os.path.join(d, f), c) for f in sorted(os.listdir(d)) if f.endswith(".wav")]
    jobs = [(path, lab, seed + i, False) for i, (path, lab) in enumerate(items)]
    out["x_test"], out["y_test"] = run(jobs, a.jobs, a.data), np.array([lab for _, lab in items])
    out["test_files"] = np.array([os.path.relpath(p, a.test) for p, _ in items])
    print(f"test: {len(jobs)}", flush=True)
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    np.savez_compressed(a.out, **out)
    print("saved", a.out)


if __name__ == "__main__":
    main()
