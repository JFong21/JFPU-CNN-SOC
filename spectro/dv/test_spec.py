"""RTL tests for the live spectrogram, bit exact against model/spmodel.py.

  python3 -m pytest -q dv/test_spec.py          (make -C spectro test)

Simulator: Verilator (--binary --timing). Stimulus and monitors are in dv/tb/*.sv; the checks
are here: every FFT bin, every column RAM write, the LEDs, and one whole VGA frame grabbed off
the pins, compared with the model (pixel for pixel), plus the FFT's accuracy against numpy.
"""
import os
import subprocess
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(ROOT)
sys.path.insert(0, os.path.join(ROOT, "model"))
sys.path.insert(0, os.path.join(REPO, "beamformer", "model"))
import spmodel as M        # noqa: E402
import acoustics as A      # noqa: E402

BUILD = os.path.join(HERE, "build")
RTL = [os.path.join(ROOT, l.strip()) for l in open(os.path.join(ROOT, "rtl", "sp.f")) if l.strip()]
MEM = os.path.join(ROOT, "mem")
VFLAGS = ["--timing", "-j", "0", "-O3", "--assert", "-Wno-fatal", "-Wno-lint", "-Wno-style",
          "+define+BF_NMIC_OVERRIDE=2", "-I" + os.path.join(ROOT, "rtl"),
          "-I" + os.path.join(REPO, "beamformer", "rtl")]
ROMS = ['-GTW_INIT="%s"' % os.path.join(MEM, "sp_twiddle.hex")]
ALL_ROMS = ROMS + ['-GHANN_INIT="%s"' % os.path.join(MEM, "sp_hann.hex"),
                   '-GCMAP_INIT="%s"' % os.path.join(MEM, "sp_cmap.hex"),
                   '-GCOEF_INIT="%s"' % os.path.join(REPO, "beamformer", "mem", "fir_coef.hex")]


# SP_VCOV=1: build with Verilator line/branch/toggle coverage; every simulation writes
# build/cov/<name>.dat (make -C spectro cov merges them against dv/coverage_waivers.txt)
VCOV = os.environ.get("SP_VCOV") == "1"
COV_MAIN = os.path.join(REPO, "beamformer", "dv", "tb", "bf_cov_main.cpp")


def _build(name, top, srcs, params, extra=()):
    obj = os.path.join(BUILD, "obj_" + name + ("_cov" if VCOV else ""))
    exe = os.path.join(obj, "V" + top)
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in srcs):
        return exe
    if VCOV:      # Verilator 5.020's --binary main never writes coverage: the beamformer's does
        head = ["--cc", "--exe", "--build", COV_MAIN, "-CFLAGS", "-DVTOP=V%s -DVTOP_H=V%s.h" % (top, top),
                "--coverage-line", "--coverage-toggle", "--coverage-underscore"]
    else:
        head = ["--binary"]
    cmd = (["verilator"] + head + VFLAGS + ["--top-module", top, "--Mdir", obj,
           "-o", "V" + top] + list(params) + list(extra) + srcs)
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return exe


def build_fft():
    srcs = [os.path.join(ROOT, "rtl", "sp_pkg.sv"), os.path.join(ROOT, "rtl", "sp_fft.sv"),
            os.path.join(HERE, "tb", "sp_fft_tb.sv")]
    return _build("fft", "sp_fft_tb", srcs, ROMS)


def build_tb(board=False, fpc_base=2):
    srcs = RTL + [os.path.join(HERE, "tb", "sp_tb.sv")]
    extra = ["-GFPC_BASE=%d" % fpc_base]
    if board:
        srcs.append(os.path.join(ROOT, "board", "nexys_a7_spec_top.sv"))
        extra.append("+define+BOARD")
    return _build("%s_f%d" % ("board" if board else "eng", fpc_base), "sp_tb", srcs,
                  ALL_ROMS, extra)


def hex16(v):
    return "%04x" % (int(v) & 0xFFFF)


def run(name, exe, args):
    out = os.path.join(BUILD, name)
    os.makedirs(out, exist_ok=True)
    if VCOV:
        os.makedirs(os.path.join(BUILD, "cov"), exist_ok=True)
        args = args + ["+cov=" + os.path.join(BUILD, "cov", name + ".dat")]
    subprocess.run([exe, "+out=" + out] + args, check=True, stdout=subprocess.DEVNULL)
    return out


def read_rows(path):
    return [tuple(int(v) for v in l.split()) for l in open(path) if l.strip()]


def read_status(out):
    return {l.split()[0]: int(l.split()[1]) for l in open(os.path.join(out, "status.txt"))}


def read_frame(out):
    rows = [l.strip() for l in open(os.path.join(out, "frame.txt")) if l.strip()]
    assert len(rows) == M.V_VIS
    img = np.zeros((M.V_VIS, M.H_VIS, 3), dtype=np.int64)
    for y, r in enumerate(rows):
        assert len(r) == 3 * M.H_VIS
        v = np.array([int(r[i:i + 3], 16) for i in range(0, len(r), 3)])
        img[y] = np.stack([v >> 8, (v >> 4) & 15, v & 15], axis=1)
    return img


# ---- stimulus ---------------------------------------------------------------------------------
def tone(freq, amp, n, phase=0.0):
    t = np.arange(n)
    return np.round(amp * np.sin(2 * np.pi * freq * t / M.FS + phase)).astype(np.int64)


def chirp(f0, f1, amp, n):
    t = np.arange(n) / M.FS
    k = (f1 - f0) / t[-1]
    return np.round(amp * np.sin(2 * np.pi * (f0 * t + 0.5 * k * t * t))).astype(np.int64)


def noise(sigma, n, seed=1):
    return np.clip(np.round(np.random.default_rng(seed).normal(0, sigma, n)), -32768, 32767).astype(np.int64)


def clip16(x):
    return np.clip(x, -32768, 32767)


def demo_signal(nf=600, seed=21):
    """About 3 s of sounds that look like something on a spectrogram: a voice saying "aaah"
    three times with the pitch rising (27 harmonics of 120..220 Hz), a whistle
    sweeping 1.5 -> 3 kHz and back, three hand claps (broadband bursts), room noise."""
    rng = np.random.default_rng(seed)
    n = 512 + 256 * (nf - 1)
    t = np.arange(n) / M.FS
    T = t[-1]
    x = np.zeros(n)
    # voice: three syllables, f0 rising, 5 Hz vibrato, harmonics with a formant-ish roll-off
    f0 = 120 + 100 * t / T + 3 * np.sin(2 * np.pi * 5 * t)
    ph = 2 * np.pi * np.cumsum(f0) / M.FS
    env = np.zeros(n)
    for c0 in (0.08, 0.38, 0.68):
        u = (t / T - c0) / 0.2
        env += np.where((u > 0) & (u < 1), np.sin(np.pi * np.clip(u, 0, 1)) ** 2, 0)
    for k in range(1, 28):
        fk = k * 170
        amp = 1.0 / k * (1.6 if 500 < fk < 1100 else 1.0) * (1.4 if 2200 < fk < 2900 else 1.0)
        x += env * amp * 4000 * np.sin(k * ph)
    # whistle
    fw = 1500 + 1500 * np.sin(np.pi * np.clip((t / T - 0.05) / 0.9, 0, 1))
    ew = ((t / T > 0.05) & (t / T < 0.95)).astype(float)
    x += ew * 2500 * np.sin(2 * np.pi * np.cumsum(fw) / M.FS)
    # claps
    for c in (0.3, 0.6, 0.9):
        i0 = int(c * n)
        L = 1500
        x[i0:i0 + L] += rng.normal(0, 9000, L) * np.exp(-np.arange(L) / 300)
    x += rng.normal(0, 15, n)
    return clip16(np.round(x)).astype(np.int64)


# ---- checks -------------------------------------------------------------------------------------
def check_engine(out, samples, sw=0, fpc_base=2, swchg=None, frame=True):
    """Compare every log of an engine (or board) run with the model. Returns the model run.
    The VGA frame is drawn with the switches as they were at the end (SW10, zoom, is live)."""
    ref = M.run(samples, sw=sw, fpc_base=fpc_base, swchg=swchg)
    st = read_status(out)
    assert st["overruns"] == 0
    got = read_rows(os.path.join(out, "fft.txt"))
    nf = len(ref["ffts"])
    assert len(got) >= nf * M.NBIN, (len(got), nf)
    for i, (re, im) in enumerate(ref["ffts"]):
        g = got[i * M.NBIN:(i + 1) * M.NBIN]
        exp = list(zip(re, im))
        bad = [k for k in range(M.NBIN) if g[k] != exp[k]]
        assert not bad, "frame %d bins %s: got %s want %s" % (i, bad[:4], g[bad[0]], exp[bad[0]])
    cols = read_rows(os.path.join(out, "col.txt"))
    assert len(cols) == M.NBIN * len(ref["columns"]), (len(cols), len(ref["columns"]))
    for i, (col, px) in enumerate(ref["columns"]):
        g = cols[i * M.NBIN:(i + 1) * M.NBIN]
        assert [c for c, _, _ in g] == [col] * M.NBIN
        assert [b for _, b, _ in g] == list(range(M.NBIN))
        assert [p for _, _, p in g] == px, "column %d" % i
    assert st["wcol"] == ref["wcol"]
    leds = [int(l, 16) for l in open(os.path.join(out, "led.txt")) if l.strip()]
    lv = M.levels(samples)
    assert leds[:len(lv)] == [M.led_bar(n) for n in lv]
    if frame:
        img = read_frame(out)
        final = swchg[-1][1] if swchg else sw
        exp = M.render(ref["ram"], ref["wcol"], zoom=(final >> 10) & 1)
        bad = np.argwhere((img != exp).any(axis=2))
        assert len(bad) == 0, "%d pixels differ, first at (y, x) %s" % (len(bad), bad[0])
    return ref


DEMO_SW = 0x400                 # SW10: zoom to 0 .. 11.4 kHz


def peak_bin(px):
    return int(np.argmax(px))


# ================================================================================================
@pytest.mark.parametrize("kind", ["random", "tones", "extremes"])
def test_fft_bitexact(kind):
    """sp_fft alone: every bin of every frame equal to the model, and close to numpy.fft."""
    rng = np.random.default_rng({"random": 1, "tones": 2, "extremes": 3}[kind])
    frames = []
    if kind == "random":
        frames = [rng.integers(-32768, 32768, M.N) for _ in range(12)]
    elif kind == "tones":
        for k in (0.0, 1.0, 37.0, 37.5, 128.25, 255.0, 255.9):
            frames.append(clip16(np.round(30000 * np.cos(2 * np.pi * k * np.arange(M.N) / M.N + 0.3))))
        x = np.zeros(M.N, dtype=np.int64); x[0] = 32767; frames.append(x)       # impulse
        x = np.zeros(M.N, dtype=np.int64); x[311] = -32768; frames.append(x)
    else:
        frames = [np.full(M.N, 32767), np.full(M.N, -32768),
                  np.array([32767, -32768] * (M.N // 2)), np.array([-32768, 32767] * (M.N // 2)),
                  np.where(np.cos(2 * np.pi * 5 * np.arange(M.N) / M.N) >= 0, 32767, -32768),
                  np.where(rng.integers(0, 2, M.N) == 1, 32767, -32768)]
    path = os.path.join(BUILD, "fft_" + kind)
    os.makedirs(path, exist_ok=True)
    with open(os.path.join(path, "in.hex"), "w") as f:
        for fr in frames:
            f.write("".join(hex16(v) + "\n" for v in fr))
    exe = build_fft()
    args = ["+in=" + os.path.join(path, "in.hex")]
    if kind == "random":
        args += ["+gap=25", "+back"]
    out = run("fft_" + kind, exe, args)
    got = read_rows(os.path.join(out, "fft.txt"))
    assert len(got) == M.N * len(frames)
    for i, fr in enumerate(frames):
        re, im = M.fft(fr)
        g = np.array(got[i * M.N:(i + 1) * M.N])
        assert (g[:, 0] == re).all() and (g[:, 1] == im).all(), "frame %d" % i
        ref = np.fft.fft(np.asarray(fr, dtype=float))
        err = np.abs(g[:, 0] + 1j * g[:, 1] - ref).max()
        # 9 stages of rounding: a few LSBs absolute; Q16 twiddles: under 1e-5 (-100 dB) of the peak bin
        assert err <= 16 + 1e-5 * np.abs(ref).max(), err
    cyc = [int(l) for l in open(os.path.join(out, "cycles.txt"))]
    if kind != "random":
        assert cyc == [M.N + M.LOG2N * (M.N + 8)] * len(frames)     # 5192 clocks a transform


def test_engine_tones():
    """Three tones one after another: FFT, columns, LEDs and the VGA frame all bit exact, and
    each column's loudest bin is the tone's."""
    n = 512 + 256 * 39
    third = n // 3
    x = np.concatenate([tone(1000, 8000, third), tone(5000, 20000, third),
                        tone(15000, 2000, n - 2 * third)]) + noise(20, n)
    exe = build_tb()
    out = run("eng_tones", exe, ["+samples=" + write_samples("eng_tones", x), "+period=40"])
    ref = check_engine(out, x)
    pk = [peak_bin(px) for _, px in ref["columns"]]
    want = [round(f * M.N / M.FS) for f in (1000, 5000, 15000)]
    assert pk[0] == want[0] and pk[4] == want[1] and pk[-1] == want[2], pk


def write_samples(name, x):
    path = os.path.join(BUILD, name)
    os.makedirs(path, exist_ok=True)
    fn = os.path.join(path, "samples.hex")
    with open(fn, "w") as f:
        f.write("".join(hex16(v) + "\n" for v in x))
    return fn


def test_engine_scroll_wrap():
    """One frame per column (FPC_BASE=0), 600 columns of a rising chirp: the column RAM wraps
    and the picture scrolls; the whole VGA frame still matches the model pixel for pixel."""
    nf = 600
    n = 512 + 256 * (nf - 1)
    x = chirp(200, 20000, 12000, n) + noise(30, n, seed=4)
    exe = build_tb(fpc_base=0)
    out = run("eng_wrap", exe, ["+samples=" + write_samples("eng_wrap", x), "+period=24"])
    ref = check_engine(out, x, fpc_base=0)
    assert len(ref["columns"]) == nf and ref["wcol"] == (nf - 1) % 512


def test_engine_demo():
    """The picture for the docs (make picture -> docs/img/eng_demo.png): voice, whistle and
    claps, one frame per column, bit exact down to every pixel of the VGA frame."""
    x = demo_signal()
    sw = DEMO_SW
    exe = build_tb(fpc_base=0)
    out = run("eng_demo", exe, ["+samples=" + write_samples("eng_demo", x), "+sw=%x" % sw,
                                "+period=24"])
    ref = check_engine(out, x, sw=sw, fpc_base=0)
    assert len(ref["columns"]) == 600


@pytest.mark.parametrize("sw", [0x01F, 0x060, 0x025, 0x180, 0x0BA])
def test_engine_switches(sw):
    """Floor, gain and speed switches (fixed for the run)."""
    n = 512 + 256 * 70
    x = clip16(tone(3000, 16000, n) + tone(9000, 300, n) + noise(50, n, seed=sw))
    exe = build_tb()
    out = run("eng_sw_%03x" % sw, exe, ["+samples=" + write_samples("eng_sw_%03x" % sw, x),
                                        "+sw=%x" % sw, "+period=24"])
    check_engine(out, x, sw=sw)


@pytest.mark.parametrize("sw,sw2", [(0x000, 0x200), (0x200, 0x000), (0x000, 0x0E5)])
def test_engine_switch_live(sw, sw2):
    """Switches changed mid-run, mid-column: freeze on, freeze off, everything at once."""
    n = 512 + 256 * 40
    at = 512 + 256 * 13 + 100
    x = clip16(chirp(500, 12000, 9000, n) + noise(40, n, seed=9))
    exe = build_tb()
    out = run("eng_live_%x_%x" % (sw, sw2), exe,
              ["+samples=" + write_samples("eng_live_%x_%x" % (sw, sw2), x), "+sw=%x" % sw,
               "+sw2=%x" % sw2, "+sw2_at=%d" % at, "+period=24"])
    ref = check_engine(out, x, sw=sw, swchg=[(at, sw2)])
    if sw2 & 0x200:
        assert ref["columns"] and ref["columns"][-1][0] < 5     # froze early
    if sw & 0x200:
        assert len(ref["columns"]) > 0                          # thawed


def test_engine_fullscale():
    """The largest numbers the datapath can see: full-scale DC (+32767, then -32768: the peak
    meter's 32768) and a full-scale square wave, summed over 32 frames a column (SW8:7 = 3), at
    each gain. The column sums reach bit 50 of 51."""
    n = 512 + 256 * 95
    q = n // 4
    x = np.concatenate([np.full(q, 32767), np.full(q, -32768),
                        np.where((np.arange(q) // 7) % 2 == 0, 32767, -32768),
                        tone(12000, 32767, n - 3 * q)])
    for sw in (0x180, 0x1E0):
        name = "eng_full_%03x" % sw
        exe = build_tb()
        out = run(name, exe, ["+samples=" + write_samples(name, x), "+sw=%x" % sw, "+period=24"])
        ref = check_engine(out, x, sw=sw)
        assert len(ref["columns"]) == 3
    leds = [int(l, 16) for l in open(os.path.join(out, "led.txt")) if l.strip()]
    assert 0xFFFF in leds


def test_engine_overrun():
    """Samples faster than the engine can keep up with: frames are skipped and counted (the
    count stops at 255), never half done. Every frame that does come out is a correct
    transform of its 512 samples, in order."""
    n = 512 + 256 * 420
    x = noise(3000, n, seed=11)
    exe = build_tb()
    out = run("eng_overrun", exe, ["+samples=" + write_samples("eng_overrun", x),
                                   "+period=6", "+noframe"])
    st = read_status(out)
    assert st["overruns"] > 0
    got = read_rows(os.path.join(out, "fft.txt"))
    assert len(got) % M.NBIN == 0
    ffts = [M.fft(M.window(x[t - M.N:t])) for t in range(M.N, n + 1, M.HOP)]
    exp = [list(zip(re[:M.NBIN], im[:M.NBIN])) for re, im in ffts]
    idx = []
    for i in range(len(got) // M.NBIN):
        g = got[i * M.NBIN:(i + 1) * M.NBIN]
        idx.append(exp.index(g))           # raises if it's no frame at all
    assert idx == sorted(idx) and len(set(idx)) == len(idx)
    assert st["overruns"] == 255 and len(idx) + 255 <= len(exp)


def pdm_two(sig0, sig1, n, seed=3):
    """PDM bits for the two halves of the mic clock (column 0 = high phase, 1 = low phase)."""
    x = np.zeros((n, 2))
    t = np.arange(n) / A.M.F_PDM
    for c, sig in enumerate((sig0, sig1)):
        for f, a in sig:
            x[:, c] += a * np.sin(2 * np.pi * f * t)
    x += 0.01 * np.random.default_rng(seed).standard_normal(x.shape)
    return A.pdm(x, scale=0.5)


@pytest.mark.parametrize("sel", [0, 1])
def test_board_chain(sel):
    """Board top from the mic pin: PDM bits -> front end -> engine -> VGA pins. The low-phase
    half carries 2 kHz, the high-phase half 6 kHz; SW15 picks the half. The audio is the
    beamformer model's bit for bit, and everything after it is the spectrogram model's."""
    nfr = 64 * (512 + 256 * 30)
    bits = pdm_two([(6000, 0.8)], [(2000, 0.8), (11000, 0.1)], nfr)
    name = "chain_sel%d" % sel   # (not board_*: cov_report keeps only board/ points of those)
    path = os.path.join(BUILD, name)
    os.makedirs(path, exist_ok=True)
    with open(os.path.join(path, "pdm.hex"), "w") as f:
        f.write("".join("%x\n" % (int(a) | (int(b) << 1)) for a, b in bits))
    exe = build_tb(board=True, fpc_base=0)
    # the other switches change half way (all on but FREEZE, or back off), SW15 stays
    sw, sw2 = (0xFDFF, 0x8000) if sel else (0x0000, 0x7DFF)
    at = 512 + 256 * 15 + 31
    out = run(name, exe, ["+pdm=" + os.path.join(path, "pdm.hex"), "+sw=%x" % sw,
                          "+sw2=%x" % sw2, "+sw2_at=%d" % at])
    aud = [r[0] for r in read_rows(os.path.join(out, "audio.txt"))]
    exp = M.audio(bits)[:, 0 if sel else 1]
    assert len(aud) >= len(exp)
    assert aud[:len(exp)] == list(exp)
    st = read_status(out)
    ref = check_engine(out, aud, sw=sw, fpc_base=0,
                       swchg=[(at, sw2), (st["freeze_at"], sw2 | 0x200)])
    want = round((6000 if sel else 2000) * M.N / M.FS)
    assert len(ref["columns"]) > 15
    pk = [peak_bin(px) for _, px in ref["columns"][2:15]]       # before the switches move
    assert all(p == want for p in pk), pk


def test_lint():
    for top, extra in (("sp_core", []), ("nexys_a7_spec_top", [os.path.join(ROOT, "board", "nexys_a7_spec_top.sv")])):
        subprocess.run(["verilator", "--lint-only", "-Wall", "-Wno-PINCONNECTEMPTY", "-Wno-UNUSEDPARAM",
                        "-Wno-UNUSEDSIGNAL", "+define+BF_NMIC_OVERRIDE=2",
                        "-I" + os.path.join(ROOT, "rtl"), "-I" + os.path.join(REPO, "beamformer", "rtl"),
                        "--top-module", top] + RTL + extra, check=True)
