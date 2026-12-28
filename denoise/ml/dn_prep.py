#!/usr/bin/env python3
"""Build the speech and noise sets the denoiser trains and is tested on, at the mic's rate.

Speech: Google Speech Commands v0.02 (CC BY 4.0, ~2600 speakers, 1 s words at 16 kHz).
  The official validation_list / testing_list split by speaker (a hash of the speaker id), so
  test speakers are never heard in training. Clips are kept only if they look clean: the loud
  part at least MIN_SNR_DB above the quiet part, and not clipped. Words from one speaker are
  strung together with random pauses into ~4 s "sentences".
Noise: ESC-50 (CC BY-NC 3.0, 5 s clips at 44.1 kHz, 50 classes; the human vocal classes are left
  out: a denoiser must keep a voice), folds 1-3 train, 4 validation, 5 test. Plus Speech Commands'
  _background_noise_ recordings (CC BY 4.0): running_tap is test only, the others train.
Everything is resampled to FS = 100 MHz / 2048 = 48828.125 Hz (16 kHz * 3125/1024).

Writes <out>/{train,val,test}_speech.npy (int16 sentences kept at 16 kHz to save memory;
dn_train.py resamples each piece it uses), <out>/{train,val,test}_noise.npy (int16 at FS), and
meta.json with counts and sources. At most MAX_SENT sentences per speaker, so the talkative
speakers don't dominate.

  python3 dn_prep.py --sc /path/speech_commands --esc /path/ESC-50-master --out /path/work
"""
import argparse
import json
import os
import random

import numpy as np
import soundfile as sf
from scipy.signal import resample_poly

UP, DOWN = 3125, 1024                       # 16 kHz -> 48828.125 Hz
MIN_SNR_DB = 30.0
VOCAL = {"crying_baby", "sneezing", "breathing", "coughing", "laughing", "snoring"}
SENT_S = 4.0
MAX_SENT = 8


def clip_quality(x):
    """(estimated SNR dB, active start, active end) of a 16 kHz clip, from 20 ms frame energies."""
    f = 320
    n = len(x) // f
    if n < 10:
        return -1, 0, 0
    e = (x[:n * f].reshape(n, f) ** 2).mean(axis=1) + 1e-12
    s = np.sort(e)
    hi = s[int(0.8 * n):].mean()
    lo = s[:max(1, int(0.1 * n))].mean()
    act = np.nonzero(e > hi * 10 ** (-3.0))[0]          # within 30 dB of the loud part
    a0 = max(0, (act[0] - 5) * f)
    a1 = min(len(x), (act[-1] + 6) * f)
    return 10 * np.log10(hi / lo), a0, a1


def speech_sets(sc, seed):
    def lst(name):
        with open(os.path.join(sc, name)) as fh:
            return set(l.strip() for l in fh if l.strip())
    val, test = lst("validation_list.txt"), lst("testing_list.txt")
    words = sorted(d for d in os.listdir(sc) if os.path.isdir(os.path.join(sc, d)) and not d.startswith("_"))
    by = {"train": {}, "val": {}, "test": {}}
    kept = total = 0
    for w in words:
        for fn in sorted(os.listdir(os.path.join(sc, w))):
            rel = f"{w}/{fn}"
            split = "test" if rel in test else "val" if rel in val else "train"
            x, fs = sf.read(os.path.join(sc, rel), dtype="float64")
            assert fs == 16000
            total += 1
            if np.abs(x).max() > 0.98:
                continue
            q, a0, a1 = clip_quality(x)
            if q < MIN_SNR_DB:
                continue
            kept += 1
            spk = fn.split("_")[0]
            by[split].setdefault(spk, []).append(np.round(x[a0:a1] * 32767).astype(np.int16))
    rng = random.Random(seed)
    out = {}
    for split, spk in by.items():
        sents = []
        for s in sorted(spk):
            n0 = len(sents)
            clips = spk[s]
            rng.shuffle(clips)
            while clips and len(sents) - n0 < MAX_SENT:
                parts, dur = [], 0.0
                while clips and dur < SENT_S:
                    gap = np.zeros(int(16000 * rng.uniform(0.08, 0.5)))
                    c = clips.pop().astype(np.float64)
                    c = c / (np.sqrt((c ** 2).mean()) + 1e-9) * 10 ** (rng.uniform(-4, 4) / 20)
                    parts += [gap, c]
                    dur += (len(gap) + len(c)) / 16000
                parts.append(np.zeros(int(16000 * rng.uniform(0.1, 0.4))))
                y = np.concatenate(parts)
                y = y / np.abs(y).max() * 0.9
                sents.append(np.round(y * 32767).astype(np.int16))
            spk[s] = None
        out[split] = sents
    return out, kept, total, {k: len(v) for k, v in by.items()}


def noise_sets(esc, sc):
    import csv
    out = {"train": [], "val": [], "test": []}
    names = {"train": [], "val": [], "test": []}
    with open(os.path.join(esc, "meta", "esc50.csv")) as fh:
        for r in csv.DictReader(fh):
            if r["category"] in VOCAL:
                continue
            fold = int(r["fold"])
            split = "train" if fold <= 3 else "val" if fold == 4 else "test"
            x, fs = sf.read(os.path.join(esc, "audio", r["filename"]), dtype="float64")
            if np.sqrt((x ** 2).mean()) < 1e-4:
                continue                                  # ESC-50 has a few near-silent clips
            assert fs == 44100
            y = resample_poly(x, 15625, 14112)            # 44.1 kHz -> 48828.125 Hz
            out[split].append(y)
            names[split].append("esc50:" + r["category"])
    bg = os.path.join(sc, "_background_noise_")
    for fn in sorted(os.listdir(bg)):
        if not fn.endswith(".wav"):
            continue
        x, fs = sf.read(os.path.join(bg, fn), dtype="float64")
        y = resample_poly(x, UP, DOWN)
        split = "test" if fn.startswith("running_tap") else "train"
        seg = int(5 * 48828)
        for i in range(0, len(y) - seg, seg):            # 5 s pieces, like ESC-50
            out[split].append(y[i:i + seg])
            names[split].append("sc_bg:" + fn[:-4])
    for k in out:
        out[k] = [np.round(np.clip(v / (np.abs(v).max() + 1e-9) * 0.9, -1, 1) * 32767).astype(np.int16)
                  for v in out[k]]
    return out, names


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sc", required=True)
    ap.add_argument("--esc", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    sp, kept, total, nspk = speech_sets(a.sc, a.seed)
    nz, nn = noise_sets(a.esc, a.sc)
    meta = {"speech_clips_kept": kept, "speech_clips_total": total, "speakers": nspk}
    for k in ("train", "val", "test"):
        np.save(os.path.join(a.out, f"{k}_speech.npy"), np.array(sp[k], dtype=object), allow_pickle=True)
        np.save(os.path.join(a.out, f"{k}_noise.npy"), np.array(nz[k], dtype=object), allow_pickle=True)
        meta[k] = {"sentences": len(sp[k]), "speech_hours": sum(len(v) for v in sp[k]) / 16000 / 3600,
                   "noise_clips": len(nz[k]), "noise_names": sorted(set(nn[k]))}
    with open(os.path.join(a.out, "meta.json"), "w") as fh:
        json.dump(meta, fh, indent=1)
    print(json.dumps({k: (meta[k] if k not in ("train", "val", "test") else {kk: vv for kk, vv in meta[k].items() if kk != "noise_names"}) for k in meta}, indent=1))


if __name__ == "__main__":
    main()
