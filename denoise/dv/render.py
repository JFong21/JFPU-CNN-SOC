#!/usr/bin/env python3
"""A held-out noisy sentence through the whole board top in simulation, from the mic pin to the
audio pin, as WAV files: what the board would play (before the board's analog filter).

  python3 dv/render.py --data /path/work [--index 1] [--sw 0] [--out dir]

Writes <out>/board_in.wav (the sentence at the mic, 48 kHz) and <out>/board_out_sw<sw>.wav (the
audio pin's delta-sigma bits low-passed at 10 kHz and resampled to 48 kHz; 12 ms late).
Takes ~1.5 min per second of audio.
"""
import argparse
import os
import sys

import numpy as np
import soundfile as sf
from scipy import signal

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, "ml"))
import test_dn as T            # noqa: E402
import dn_eval as E            # noqa: E402
import dnmodel as M            # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True)
    ap.add_argument("--index", type=int, default=1)
    ap.add_argument("--sw", type=lambda v: int(v, 0), default=0)
    ap.add_argument("--gain", type=float, default=4.0)
    ap.add_argument("--out", default=os.path.join(T.BUILD, "render"))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    it = E.make_set(a.data, "test", E.TEST_N)[a.index]
    x = it["x"][:int(3.0 * M.FS)]
    name = "render_sw%x" % a.sw
    fn, bits = T.pdm_file(name, x)
    out = T._run(T.build_board(), name, ["+pdm=" + fn, "+out=@OUT", "+sw=%x" % a.sw,
                                         "+run=%d" % ((len(x) + 700) * 2048)])
    S, B = T.read_play(os.path.join(out, "play.txt"))
    pin = np.array([int(c) for b in B for c in b], dtype=float) * 2 - 1        # 1.5625 MHz
    fs_ds = M.FS * 32
    b, aa = signal.butter(6, 10000, fs=fs_ds)
    y = signal.lfilter(b, aa, pin)
    y48 = signal.resample_poly(y, 192, 6250)                                   # 1.5625 MHz -> 48 kHz
    sf.write(os.path.join(a.out, "board_out_sw%x.wav" % a.sw), np.clip(y48 * a.gain, -1, 1), 48000, subtype="PCM_16")
    sf.write(os.path.join(a.out, "board_in.wav"),
             np.clip(signal.resample_poly(x / 32768 * a.gain, 3072, 3125), -1, 1), 48000, subtype="PCM_16")
    print("wrote", a.out)


if __name__ == "__main__":
    main()
