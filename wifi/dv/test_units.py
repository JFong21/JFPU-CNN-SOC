"""Block tests of the receiver's arithmetic against wf_model.py: FFT, CORDIC."""
import os

import numpy as np

from wfdv import BUILD, HERE, M, build, rtl, run


def test_fft_matches_model():
    rng = np.random.default_rng(1)
    wins = []
    for w in range(60):
        if w < 4:                          # extremes: full-scale magnitudes
            ph = rng.uniform(0, 2 * np.pi, 64)
            z = 2896 * np.exp(1j * ph) if w % 2 else 2896 * np.exp(1j * (np.pi / 4 + np.zeros(64)))
        else:
            z = rng.normal(0, rng.uniform(50, 900), 64) + 1j * rng.normal(0, rng.uniform(50, 900), 64)
        z = np.clip(np.round(z.real), -2896, 2896) + 1j * np.clip(np.round(z.imag), -2896, 2896)
        wins.append([(int(v.real), int(v.imag)) for v in z])
    d = os.path.join(BUILD, "fft")
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, "in.txt"), "w") as f:
        for w in wins:
            for a, b in w:
                f.write("%d %d\n" % (a, b))
    exe = build("wf_fft_tb", rtl("wf_pkg.sv", "wf_fft.sv") + [os.path.join(HERE, "tb", "wf_fft_tb.sv")])
    run(exe, "fft", ["+in=in.txt", "+out=out.txt"])
    out = [tuple(int(v) for v in line.split()) for line in open(os.path.join(d, "out.txt"))]
    assert len(out) == 64 * len(wins)
    for w, win in enumerate(wins):
        ref = M.fft64([a for a, _ in win], [b for _, b in win])
        got = out[64 * w:64 * w + 64]
        for j, (pos, re, im) in enumerate(got):
            assert pos == j
            assert (re, im) == ref[M.bitrev6(j)], (w, j, (re, im), ref[M.bitrev6(j)])
        # and the model is a real FFT (to rounding)
        f = np.fft.fft(np.array([a + 1j * b for a, b in win]))
        mr = np.array([complex(*ref[k]) for k in range(64)])
        assert np.max(np.abs(mr - f)) < 8
