"""Tests for the noise-removing microphone: the model on its own, then the RTL bit exact against it.

  python3 -m pytest -q dv/test_dn.py            (make -C denoise test)

Simulator: Verilator (--binary --timing). Stimulus and logs are in dv/tb/*.sv; the checks are here,
against model/dnmodel.py integer for integer.
"""
import math
import os
import subprocess
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
sys.path.insert(0, os.path.join(ROOT, "model"))
import dnmodel as M        # noqa: E402

BUILD = os.path.join(HERE, "build")
MEM = os.path.join(ROOT, "mem")
BFMEM = os.path.join(REPO, "beamformer", "mem")
RTL = [os.path.join(ROOT, l.strip()) for l in open(os.path.join(ROOT, "rtl", "dn.f")) if l.strip()]
VFLAGS = ["--timing", "-O3", "--assert", "-Wno-fatal", "-Wno-lint", "-Wno-style", "--timescale", "1ns/1ps",
          "+define+BF_NMIC_OVERRIDE=2", "-I" + os.path.join(ROOT, "rtl"),
          "-I" + os.path.join(REPO, "beamformer", "rtl"), "-I" + os.path.join(REPO, "synth", "rtl")]
PARAMS = ['-GMEM="%s"' % MEM]


def _build(name, top, srcs, params):
    obj = os.path.join(BUILD, "obj_" + name)
    exe = os.path.join(obj, "V" + top)
    deps = srcs + [os.path.join(ROOT, "rtl", "dn_cfg.svh")]
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in deps):
        return exe
    os.makedirs(obj, exist_ok=True)
    cmd = (["verilator", "--binary"] + VFLAGS + ["--top-module", top, "--Mdir", obj, "-o", "V" + top]
           + list(params) + srcs)
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return exe


def _run(exe, name, args):
    out = os.path.join(BUILD, name)
    os.makedirs(out, exist_ok=True)
    r = subprocess.run([exe] + [a.replace("@OUT", out) for a in args], cwd=out,
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    assert r.returncode == 0 and "%Error" not in r.stdout, r.stdout[-3000:]
    return out


def _hex16(path, vals):
    with open(path, "w") as fh:
        for v in vals:
            fh.write("%04x\n" % (int(v) & 0xFFFF))


def _ints(path):
    return [list(map(int, l.split())) for l in open(path) if l.strip()]


def build_nn():
    srcs = [os.path.join(ROOT, "rtl", f) for f in ("dn_pkg.sv", "dn_mem.sv", "dn_nn.sv")] + [
            os.path.join(HERE, "tb", "dn_nn_tb.sv")]
    return _build("nn", "dn_nn_tb", srcs, PARAMS)


def build_engine():
    srcs = [os.path.join(ROOT, "rtl", f) for f in ("dn_pkg.sv", "dn_mem.sv", "dn_fft.sv", "dn_nn.sv", "dn_engine.sv")]
    srcs.append(os.path.join(HERE, "tb", "dn_engine_tb.sv"))
    return _build("engine", "dn_engine_tb", srcs, PARAMS)


def build_board():
    srcs = RTL + [os.path.join(ROOT, "board", "nexys_a7_dn_top.sv"), os.path.join(HERE, "tb", "dn_board_tb.sv")]
    return _build("board", "dn_board_tb", srcs, PARAMS + ['-GBFMEM="%s"' % BFMEM])


# ---- signals -----------------------------------------------------------------------------------------
def speechlike(n, seed=1, level=3000.0):
    """A deterministic voice-like test signal: a pitch-gliding pulse train through formant
    resonances, switched on and off like words, plus a fan-like noise. No dataset needed."""
    from scipy import signal
    rng = np.random.default_rng(seed)
    t = np.arange(n) / M.FS
    f0 = 140 + 30 * np.sin(2 * math.pi * 1.3 * t)
    ph = np.cumsum(f0 / M.FS)
    src = (np.diff(np.floor(ph), prepend=0) > 0).astype(float)
    v = np.zeros(n)
    for fc, bw in ((700, 130), (1200, 70), (2600, 160)):
        b, a = signal.iirpeak(fc, fc / bw, fs=M.FS)
        v += signal.lfilter(b, a, src)
    gate = (np.sin(2 * math.pi * 2.1 * t) > -0.2).astype(float)
    gate = signal.lfilter([0.002], [1, -0.998], gate)
    v = v * gate
    v = v / (np.abs(v).max() + 1e-9) * level
    noise = signal.lfilter([1], [1, -0.9], rng.standard_normal(n))
    noise = noise / noise.std() * level * 0.25
    return np.clip(np.round(v + noise), -32768, 32767).astype(np.int64)


SPEECH_WAV = os.path.join(HERE, "data", "speech_sc_test.wav")


def speech_mix(n, offset=6000, snr=5.0, level=3000.0, seed=1):
    """Real speech: 1.2 s of one Speech Commands v0.02 test-split speaker (CC BY 4.0, Warden 2018;
    dv/data/README.md), at FS, RMS `level`, plus a fan-like noise `snr` dB below it. The synthetic
    speechlike() signal is turned down almost entirely by the trained network (gains < 0.1), so
    the tests that check the mask's working range use this instead."""
    from scipy import signal
    from scipy.io import wavfile
    fs, s = wavfile.read(SPEECH_WAV)
    assert fs == 16000
    s = signal.resample_poly(s.astype(np.float64), 3125, 1024)
    s = s / math.sqrt((s ** 2).mean()) * level
    v = s[offset:offset + n]
    assert len(v) == n
    rng = np.random.default_rng(seed)
    noise = signal.lfilter([1], [1, -0.9], rng.standard_normal(n))
    noise = noise / noise.std() * level * 10 ** (-snr / 20)
    return np.clip(np.round(v + noise), -32768, 32767).astype(np.int64)


def float_net(P):
    """The committed integer network's weights and biases back to real numbers, run in float64
    with exact tanh and sigmoid: what the integer chain (Q14 activations, Q10 pre-activations,
    tables, 40-bit accumulators) should compute, without needing the float training checkpoint."""
    s1, sg, s2 = int(P["s1"]), int(P["sg"]), int(P["s2"])
    w1, b1 = P["w1"] * 2.0 ** -s1, P["b1"] * 2.0 ** -(s1 + 6)
    wi, wh, bg = P["wih"] * 2.0 ** -sg, P["whh"] * 2.0 ** -sg, P["bg"] * 2.0 ** -(sg + M.ACT_FRAC)
    w2, b2 = P["w2"] * 2.0 ** -s2, P["b2"] * 2.0 ** -(s2 + M.ACT_FRAC)
    H = M.D_H

    def sig(v):
        return 1 / (1 + np.exp(-v))

    def step(f, h):
        a = np.tanh(w1 @ (f / 64.0) + b1)
        r = sig(wi[:H] @ a + wh[:H] @ h + bg[0])
        z = sig(wi[H:2 * H] @ a + wh[H:2 * H] @ h + bg[1])
        n = np.tanh(wi[2 * H:] @ a + bg[2] + r * (wh[2 * H:] @ h + bg[3]))
        h = (1 - z) * n + z * h
        return sig(w2 @ h + b2), h
    return step


# ---- the model on its own ----------------------------------------------------------------------------
def test_model_bypass_is_band_limited_copy():
    """Bypass (gain 1 on bins 0..84): the output is the input low-passed at 8 kHz, within a few
    LSB of the float STFT/inverse with the same mask (fixed-point FFTs and windows)."""
    x = speechlike(16384, seed=2)
    r = M.run(x, sw=1 << 14)
    win = np.sin(math.pi * np.arange(M.N) / M.N)
    xp = np.concatenate([np.zeros(M.N - M.HOP), x.astype(float), np.zeros(M.N)])
    F = len(x) // M.HOP
    y = np.zeros(len(xp))
    for f in range(1, F):
        X = np.fft.rfft(xp[f * M.HOP:f * M.HOP + M.N] * win)
        X[M.NB:] = 0
        y[f * M.HOP:f * M.HOP + M.N] += np.fft.irfft(X, M.N) * win
    y = y[M.N - M.HOP:M.N - M.HOP + len(x)]
    e = r["y"][M.HOP:(F - 1) * M.HOP] - y[M.HOP:(F - 1) * M.HOP]
    assert np.abs(e).max() <= 6 and np.sqrt((e ** 2).mean()) < 1.5


def test_model_play_delay():
    """The played stream is y delayed by LAT samples, times the volume."""
    x = speechlike(4096, seed=3)
    r = M.run(x, sw=(1 << 14) | 1)
    assert np.all(r["play"][:M.LAT] == 0)
    assert np.array_equal(r["play"][M.LAT:], M.sat(r["y"][:len(x) - M.LAT] << 1, 16))


def test_model_network_matches_dequantized_float():
    """The integer chain (dnmodel.net_step, which the RTL matches bit for bit) against the same
    int8 weights run in float64: 2 s of real speech in noise and 1 s of the synthetic signal, the
    GRU state carried across every frame. Checks the fixed point (scales, rounding, tables,
    clamps), not the weight quantization (that is DN_CKPT's test below and make eval)."""
    P = M.load_params()
    step = float_net(P)
    for x in (speech_mix(58000, offset=0), speechlike(48828, seed=4)):
        r = M.run(x, P=P)
        h = np.zeros(M.D_H)
        err = []
        for f in range(1, len(r["feat"])):
            g, h = step(r["feat"][f], h)
            err.append(np.abs(g - r["gain"][f] / 16384))
        err = np.array(err)
        assert err.mean() < 0.002 and err.max() < 0.01, (err.mean(), err.max())
    gs = M.run(speech_mix(58000, offset=0), P=P)["gain"][1:] / 16384
    assert gs.max() > 0.9 and gs.min() < 0.05          # the mask's whole range was exercised


def test_model_network_matches_float():
    """The integer network follows the float one (dn_quant's source) closely on real features.
    Needs the float checkpoint (not committed): DN_CKPT=path/dn_float.pt."""
    torch = pytest.importorskip("torch")
    sys.path.insert(0, os.path.join(ROOT, "ml"))
    import dn_net as D
    ck = os.environ.get("DN_CKPT")
    if not ck or not os.path.exists(ck):
        pytest.skip("set DN_CKPT to the float checkpoint")
    st = torch.load(ck, weights_only=False)
    net = D.Denoiser(st["d"], st["h"])
    net.load_state_dict(st["state"])
    x = speechlike(48828, seed=4)
    r = M.run(x)
    with torch.no_grad():
        g, _ = net(torch.tensor(r["feat"][1:], dtype=torch.float32)[None] / D.L_DIV)
    gi = r["gain"][1:] / 16384
    assert np.abs(g[0].numpy() - gi).mean() < 0.02


# ---- RTL ------------------------------------------------------------------------------------------------
def test_nn_rtl():
    """dn_nn alone: 84 frames (random features, the synthetic clip's, then real speech in noise),
    gains bit exact, and the clock count per frame fits the budget."""
    rng = np.random.default_rng(5)
    x = speechlike(20 * M.HOP + M.N, seed=5)
    feat = M.run(x)["feat"][1:21]
    real = M.run(speech_mix(58000, offset=0))["feat"][20:80]     # real speech: gains 0 .. 0.97
    F = np.concatenate([rng.integers(-192, 210, size=(4, M.NB)), feat, real])
    out = os.path.join(BUILD, "nn")
    os.makedirs(out, exist_ok=True)
    _hex16(os.path.join(out, "x.hex"), F.reshape(-1))
    exe = build_nn()
    _run(exe, "nn", ["+x=@OUT/x.hex", "+frames=%d" % len(F), "+out=@OUT"])
    got = np.array(_ints(os.path.join(out, "g.txt")))
    P = M.load_params()
    h = np.zeros(M.D_H, dtype=np.int64)
    for f in range(len(F)):
        g, h = M.net_step(P, F[f], h)
        assert np.array_equal(got[f], g), f"frame {f}"
    cyc = [c[0] for c in _ints(os.path.join(out, "cycles.txt"))]
    assert max(cyc) < 100000


def _engine(name, x, sw):
    out = os.path.join(BUILD, name)
    os.makedirs(out, exist_ok=True)
    _hex16(os.path.join(out, "x.hex"), x)
    exe = build_engine()
    _run(exe, name, ["+x=@OUT/x.hex", "+n=%d" % len(x), "+sw=%x" % sw, "+out=@OUT"])
    play = np.array([v[0] for v in _ints(os.path.join(out, "play.txt"))])
    gain = np.array(_ints(os.path.join(out, "gain.txt")))
    cyc = [v[0] for v in _ints(os.path.join(out, "cyc.txt"))]
    ovr = _ints(os.path.join(out, "ovr.txt"))[0][0]
    return play, gain, cyc, ovr


@pytest.mark.parametrize("sw", [0, 0b100, 0b001])
def test_engine_rtl(sw):
    """dn_engine from samples (network on with real speech in noise / bypass / -20 dB floor):
    every frame's gains and every played sample bit exact; no overrun; each frame done in time
    for its first output sample."""
    n = 2400 if sw else 9600
    x = speechlike(n, seed=6 + sw, level=6000.0) if sw else speech_mix(n)
    play, gain, cyc, ovr = _engine("engine_%d" % sw, x, sw)
    msw = ((sw >> 2) << 14) | ((sw & 3) << 12)
    r = M.run(x, sw=msw)
    F = n // M.HOP
    assert len(gain) == F - 1
    assert ovr == 0
    assert max(cyc) < 64 * 2048
    assert len(play) == n
    assert np.array_equal(play, r["play"])
    if sw == 0:
        assert np.array_equal(gain, r["gain"][1:])
        assert (gain > 8192).sum() > 50                   # real speech: bins kept, not only cut


def pdm_file(name, audio16):
    """16-bit audio at FS -> the mic's PDM bits (low clock half = channel 1, the default)."""
    sys.path.insert(0, os.path.join(REPO, "modem", "model"))
    import channel as C
    bits = C.to_pdm(audio16)
    path = os.path.join(BUILD, name)
    os.makedirs(path, exist_ok=True)
    fn = os.path.join(path, "pdm.hex")
    with open(fn, "w") as f:
        f.write("".join("%x\n" % (int(a) | (int(b) << 1)) for a, b in bits))
    return fn, bits


def read_play(path, times=False):
    S, B, T = [], [], []
    for line in open(path):
        f = line.split()
        if f[0] == "S":
            S.append(int(f[1]))
            T.append(int(f[2]))
        else:
            B.append(f[1])
    S = np.array(S, dtype=np.int64)
    return (S, B, np.array(T)) if times else (S, B)


def test_board():
    """Mic pin -> front end (beamformer model, bit for bit) -> x2 mic gain -> engine -> volume
    x2 -> audio pin: the samples into the engine, every played sample and every delta-sigma bit
    of the audio pin match the models; LEDs show both levels."""
    sys.path.insert(0, os.path.join(REPO, "spectro", "model"))
    import spmodel as SP
    y = speechlike(5000, seed=9, level=4000.0)
    fn, bits = pdm_file("board", y)
    sw = (1 << 4) | 1
    nsmp = len(bits) // 64
    out = _run(build_board(), "board", ["+pdm=" + fn, "+out=@OUT", "+sw=%x" % sw,
                                        "+run=%d" % ((nsmp + 40) * 2048)])
    xin = np.array([int(l) for l in open(os.path.join(out, "in.txt"))])
    fe = M.sat(SP.audio(bits)[:, 1] << 1, 16)
    n = min(len(xin), len(fe))
    assert n >= nsmp - 2 and np.array_equal(xin[:n], fe[:n])
    S, B = read_play(os.path.join(out, "play.txt"))
    r = M.run(xin, sw=sw & ~0x30)                         # the gain is already in xin
    assert np.array_equal(S, r["play"][:len(S)])
    assert np.count_nonzero(S) > 1000
    pre = int(open(os.path.join(out, "pre.txt")).read())
    # interp_ds's first tick interpolates (0, 0) and its sample t lands at its tick t + 1, so
    # pre - 32 zero steps then S give the pin's pre zero steps then the blocks after each tick
    assert pre >= 32
    ref = M.interp_ds(S, pre - 32)[pre:]
    got = np.array([int(c) for b in B for c in b], dtype=np.uint8)
    assert len(got) >= 32 * (len(S) - 1) and np.array_equal(got, ref[:len(got)])
    led, ovr = open(os.path.join(out, "led.txt")).read().split()
    assert int(ovr) == 0 and int(led, 16) & 0xFF and int(led, 16) >> 8


def test_board_delay():
    """End-to-end delay, mic pin to audio pin, in bypass: a click (8 kHz band-limited) goes in
    as PDM; the time from that PDM bit to the played sample's peak, plus one sample period (the
    output interpolator reaches a sample one period after its tick)."""
    from scipy import signal
    n = 2400
    x = np.zeros(n)
    k0 = 1000
    h = signal.firwin(63, 7500, fs=M.FS)
    x[k0 - 31:k0 + 32] = h / h.max() * 12000
    fn, bits = pdm_file("board_delay", np.round(x))
    out = _run(build_board(), "board_delay", ["+pdm=" + fn, "+out=@OUT", "+sw=4000",
                                              "+run=%d" % ((n + 40) * 2048)])
    S, _, T = read_play(os.path.join(out, "play.txt"), times=True)
    t0 = int(open(os.path.join(out, "t0.txt")).read())
    t_click = t0 + k0 * 64 * 320_000                 # ps: 64 mic clocks of 320 ns per sample
    t_peak = T[int(np.argmax(np.abs(S)))] + 2048 * 10_000
    d_ms = (t_peak - t_click) / 1e9
    with open(os.path.join(out, "delay.txt"), "w") as fh:
        fh.write("%.3f ms\n" % d_ms)
    assert 11.8 < d_ms < 12.1
