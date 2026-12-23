"""The keyword-spotting SoC (soc_top KWS = 1, fw/kws.c) in Verilator, end to end.

  make -C .. kws-sim        (builds sim/obj/kws/Vsoc_top, then runs these)

test_rom:  the 64 ROM test windows through the CNN on the accelerator; fw/kws.c compares every
           score with the integer model (kws/ml/kws_export.py) and passes only if all match.
test_mic:  a real "yes" from the Speech Commands test set (and a "stop"), as PDM bits on the mic
           pin. The firmware listens like on the board and prints every window it ran (rows in,
           top class, margin) and every detection. The test taps the exact samples kws_io took
           (+kws_samples), runs the bit-exact feature model, the integer network and the
           detector on them, and checks the firmware's lines against that, one for one, and that
           the word was found.
"""
import os
import re
import subprocess
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
KWS = os.path.dirname(HERE)
REPO = os.path.dirname(KWS)
sys.path.insert(0, os.path.join(KWS, "model"))
sys.path.insert(0, os.path.join(KWS, "ml"))
sys.path.insert(0, os.path.join(REPO, "beamformer", "model"))
import kwsmodel as K          # noqa: E402
import kws_intmodel as km     # noqa: E402
import kws_stream as S        # noqa: E402
import acoustics as A         # noqa: E402

SIM = os.path.join(REPO, "sim", "obj", "kws", "Vsoc_top")
BUILD = os.path.join(HERE, "build", "soc")
PARAMS = os.path.join(KWS, "golden", "kws_qparams.npz")
CLIPS = os.path.join(KWS, "golden", "clips")


def detector_cfg():
    h = open(os.path.join(REPO, "fw", "kws_params.h")).read()
    return {k: int(re.search(r"#define %s\s+(-?\d+)" % k, h).group(1))
            for k in ("INF_HOP", "N_AVG", "HOLD_FRAMES", "DET_MARGIN")}


def run_sim(args, timeout=3600):
    if not os.path.exists(SIM):
        pytest.skip("build the model first: make sim PROG=kws")
    r = subprocess.run([SIM] + args, capture_output=True, text=True, timeout=timeout)
    return r.returncode, r.stdout


def test_rom():
    rc, out = run_sim(["+sw=0x8000", "+cycles=200000000"])
    print(out)
    assert rc == 0, out[-2000:]
    m = re.search(r"kws rom: (\d+)/64 correct, mismatches vs intmodel 0, accel errors 0", out)
    assert m


def pdm_file(path, audio16k, lead_s=0.4, tail_s=0.6, level=0.5, seed=1):
    """16 kHz audio -> PDM bits at 3.125 MHz on the low clock half (channel 1, the default),
    a little noise on both halves, written as the testbench's hex digits."""
    x = np.concatenate([np.zeros(int(lead_s * 16000)), audio16k, np.zeros(int(tail_s * 16000))])
    up = 3125000 // 1000
    y = np.interp(np.arange(int(len(x) * up / 16)) / (up / 16), np.arange(len(x)), x)
    sig = np.zeros((len(y), 2))
    sig[:, 1] = level * y / max(1e-9, np.abs(y).max())
    sig += 0.002 * np.random.default_rng(seed).standard_normal(sig.shape)
    bits = A.pdm(sig, scale=0.5)
    with open(path, "w") as f:
        f.write("".join("%x\n" % (int(a) | (int(b) << 1)) for a, b in bits))
    return len(x) / 16000


@pytest.mark.parametrize("word", ["yes", "stop"])
def test_mic(word):
    from scipy.io import wavfile
    sr, clip = wavfile.read(os.path.join(CLIPS, word + ".wav"))
    assert sr == 16000
    os.makedirs(BUILD, exist_ok=True)
    pdm = os.path.join(BUILD, word + ".pdm")
    secs = pdm_file(pdm, clip.astype(np.float64) / 32768)
    rows = int(secs * K.FS / K.FHOP) - 2
    aud = os.path.join(BUILD, word + ".audio")
    rc, out = run_sim(["+sw=0x%x" % (0xC000 | (rows // 4)), "+pdm=" + pdm, "+kws_samples=" + aud,
                       "+cycles=%d" % int((secs + 0.5) * 100e6)])
    open(os.path.join(BUILD, word + ".log"), "w").write(out)
    assert rc == 0, out[-2000:]
    # what the firmware did
    infs = [tuple(int(v) for v in m) for m in re.findall(r"inf (\d+) top (\d+) margin (-?\d+)", out)]
    kws = re.findall(r"KW (\w+)", out)
    assert infs, out[-2000:]
    # what it should have done, from the samples kws_io really took
    s = np.array([int(l, 16) for l in open(aud) if l.strip()])
    s = np.where(s >= 32768, s - 65536, s)
    feats = K.features(s)
    cfg = detector_cfg()
    params = km.load_params(PARAMS)
    ends = np.array([f for f, _, _ in infs])
    assert ends[0] == K.T and (np.diff(ends) == cfg["INF_HOP"]).all()     # never fell behind
    wins = np.stack([feats[f - K.T:f] for f in ends])
    sc = km.scores_batch(params, K.net_input_batch(wins))
    dets = S.detector(ends, sc, cfg)
    margins = {}
    hist = []
    for f, row in zip(ends, sc):
        hist.append(row.astype(np.int64))
        hist = hist[-cfg["N_AVG"]:]
        if len(hist) == cfg["N_AVG"]:
            t = np.sum(hist, axis=0)
            top = int(np.argmax(t))
            margins[f] = int(t[top]) - max(int(v) for i, v in enumerate(t) if i != top)
    for f, top, margin in infs:
        assert top == int(np.argmax(sc[list(ends).index(f)])), f
        assert margin == margins.get(f, 0), f
    names = [K_name(c) for _, c, _ in dets]
    assert kws == names
    assert word in kws, out[-3000:]


def K_name(c):
    from kws_netdef import CLASSES
    return CLASSES[c].strip("_")
