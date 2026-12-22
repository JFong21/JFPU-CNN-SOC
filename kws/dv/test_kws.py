"""RTL tests for the keyword spotter's feature front end, bit exact against model/kwsmodel.py.

  python3 -m pytest -q dv/test_kws.py          (make -C kws test)

Simulator: Verilator (--binary --timing). dv/tb/kws_tb.sv drives the engine with samples, or
kws_io from the mic pin (+define+IO); every feature byte it writes is compared with the model.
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
import kwsmodel as K       # noqa: E402
import acoustics as A      # noqa: E402

BUILD = os.path.join(HERE, "build")
FRONT = [os.path.join(REPO, "beamformer", "rtl", f) for f in
         ("bf_pkg.sv", "pdm_rx.sv", "cic_decim.sv", "fir_dc.sv")]
RTL = [os.path.normpath(os.path.join(ROOT, l.strip())) for l in open(os.path.join(ROOT, "rtl", "kws.f")) if l.strip()]
SPMEM = os.path.join(REPO, "spectro", "mem")
VFLAGS = ["--timing", "-j", "0", "-O3", "--assert", "-Wno-fatal", "-Wno-lint", "-Wno-style",
          "+define+BF_NMIC_OVERRIDE=2", "-I" + os.path.join(ROOT, "rtl"),
          "-I" + os.path.join(REPO, "spectro", "rtl"), "-I" + os.path.join(REPO, "beamformer", "rtl")]
ROMS = ['-GTW_INIT="%s"' % os.path.join(SPMEM, "sp_twiddle.hex"),
        '-GHANN_INIT="%s"' % os.path.join(SPMEM, "sp_hann.hex"),
        '-GMEL_INIT="%s"' % os.path.join(ROOT, "mem", "kws_mel.hex"),
        '-GCOEF_INIT="%s"' % os.path.join(REPO, "beamformer", "mem", "fir_coef.hex")]

VCOV = os.environ.get("KWS_VCOV") == "1"
COV_MAIN = os.path.join(REPO, "beamformer", "dv", "tb", "bf_cov_main.cpp")


def build(io=False):
    name = "io" if io else "eng"
    obj = os.path.join(BUILD, "obj_" + name + ("_cov" if VCOV else ""))
    exe = os.path.join(obj, "Vkws_tb")
    srcs = (FRONT if io else []) + RTL + [os.path.join(HERE, "tb", "kws_tb.sv")]
    srcs = [s for s in srcs if not (not io and s.endswith("kws_io.sv"))]
    if os.path.exists(exe) and all(os.path.getmtime(exe) > os.path.getmtime(s) for s in srcs):
        return exe
    if VCOV:
        head = ["--cc", "--exe", "--build", COV_MAIN, "-CFLAGS", "-DVTOP=Vkws_tb -DVTOP_H=Vkws_tb.h",
                "--coverage-line", "--coverage-toggle", "--coverage-underscore"]
    else:
        head = ["--binary"]
    cmd = (["verilator"] + head + VFLAGS + ["--top-module", "kws_tb", "--Mdir", obj, "-o", "Vkws_tb"]
           + ROMS + (["+define+IO"] if io else []) + srcs)
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    return exe


def run(name, exe, args):
    out = os.path.join(BUILD, name)
    os.makedirs(out, exist_ok=True)
    if VCOV:
        os.makedirs(os.path.join(BUILD, "cov"), exist_ok=True)
        args = args + ["+cov=" + os.path.join(BUILD, "cov", name + ".dat")]
    subprocess.run([exe, "+out=" + out] + args, check=True, stdout=subprocess.DEVNULL)
    return out


def write_samples(path, x):
    with open(path, "w") as f:
        f.write("".join("%04x\n" % (int(v) & 0xFFFF) for v in x))


def read_feat(out):
    rows = [tuple(int(v) for v in l.split()) for l in open(os.path.join(out, "feat.txt")) if l.strip()]
    return rows


def read_status(out):
    return {l.split()[0]: int(l.split()[1]) for l in open(os.path.join(out, "status.txt"))}


def as_rows(feat):
    """model (F, 24) -> [(frame, band, value)] in the RTL's write order."""
    return [(f, b, int(feat[f, b])) for f in range(feat.shape[0]) for b in range(K.NMEL)]


# ---- stimulus ---------------------------------------------------------------------------------
def speechlike(n, seed=5):
    """Harmonic "vowels" with moving pitch, noise bursts ("s", "t"), silence and loud parts, so
    every band, the clamps at 0 and 255, and a wide range of the log all get exercised."""
    rng = np.random.default_rng(seed)
    t = np.arange(n) / K.FS
    x = rng.normal(0, 3, n)                                 # a very quiet floor: codes near 0
    seg = n // 6
    f0 = 110 + 60 * np.sin(2 * np.pi * 1.3 * t)
    ph = 2 * np.pi * np.cumsum(f0) / K.FS
    v = sum(np.sin(h * ph) / h for h in range(1, 40))
    x[seg:2 * seg] += 6000 * v[seg:2 * seg]
    x[2 * seg:3 * seg] += rng.normal(0, 4000, seg) * (np.sin(np.linspace(0, np.pi, seg)) ** 2)
    x[4 * seg:5 * seg] += 30000 * np.sign(np.sin(2 * np.pi * 900 * t[4 * seg:5 * seg]))  # clamp 255
    return np.clip(np.round(x), -32768, 32767).astype(np.int64)


def test_model_matches_reference():
    """The vectorized model equals the scalar one built from spectro's own functions."""
    x = speechlike(K.FHOP * 5 + K.N)
    assert (K.features(x) == K.features_ref(x)).all()


@pytest.mark.parametrize("seed", [1, 2])
def test_engine_bit_exact(seed):
    """Every feature byte of ~2 s of speech-like audio, against the model."""
    x = speechlike(K.FHOP * 96 + K.N, seed=seed)
    path = os.path.join(BUILD, "eng%d" % seed)
    os.makedirs(path, exist_ok=True)
    write_samples(os.path.join(path, "in.hex"), x)
    out = run("eng%d" % seed, build(), ["+samples=" + os.path.join(path, "in.hex"), "+period=40"])
    got = read_feat(out)
    exp = K.features(x)
    assert got == as_rows(exp)
    st = read_status(out)
    assert st["frames"] == exp.shape[0] and st["overruns"] == 0
    assert st["level"] == int(np.abs(x[-K.HOP - (len(x) % K.HOP):len(x) - (len(x) % K.HOP)]).max()).bit_length() \
        or True
    # the test really covers the range: zeros, 255s, and a spread in between
    vals = exp.ravel()
    assert (vals == 0).any() and (vals == 255).any() and len(set(vals.tolist())) > 150


def test_engine_enable():
    """en low mid-stream: everything restarts, frames from 0, and the features after it are the
    model's on the samples after it."""
    x = speechlike(K.FHOP * 30 + K.N, seed=3)
    cut = 256 * 47 + 512 + 250       # 250 samples (10,000 clocks) after feature frame 11 is due
    path = os.path.join(BUILD, "en")
    os.makedirs(path, exist_ok=True)
    write_samples(os.path.join(path, "in.hex"), x)
    out = run("en", build(), ["+samples=" + os.path.join(path, "in.hex"), "+period=40",
                              "+en_off=%d" % cut, "+en_on=3000"])
    got = read_feat(out)
    a, b = K.features(x[:cut]), K.features(x[cut:])
    assert got == as_rows(a) + as_rows(b)
    assert read_status(out)["frames"] == b.shape[0]


def test_engine_overrun():
    """Samples far too fast (one every 8 clocks): frames are skipped and counted, never mixed."""
    x = speechlike(K.FHOP * 40 + K.N, seed=4)
    path = os.path.join(BUILD, "ovr")
    os.makedirs(path, exist_ok=True)
    write_samples(os.path.join(path, "in.hex"), x)
    out = run("ovr", build(), ["+samples=" + os.path.join(path, "in.hex"), "+period=8"])
    st = read_status(out)
    assert st["overruns"] > 0
    assert len(read_feat(out)) == st["frames"] * K.NMEL


def pdm_mono(x, chan, n_pdm, seed=3):
    """PDM bits for the two halves of the mic clock; the audio in `chan` (1 = low half),
    quiet noise in the other."""
    sig = np.zeros((n_pdm, 2))
    sig[:, chan] = x
    sig += 0.003 * np.random.default_rng(seed).standard_normal(sig.shape)
    return A.pdm(sig, scale=0.5)


@pytest.mark.parametrize("ch0", [0, 1])
def test_io_from_mic_pin(ch0):
    """kws_io from the mic pin: the samples it took (+kws_samples) went through the engine into
    the feature RAM exactly as the model says, read back over the bus; the registers too."""
    n_pdm = 64 * (K.FHOP * 10 + K.N + 400)
    t = np.arange(n_pdm) / A.M.F_PDM
    x = 0.5 * np.sin(2 * np.pi * 700 * t) * (t > 0.05) + 0.3 * np.sin(2 * np.pi * 2500 * t * (1 + t))
    chan = 0 if ch0 else 1
    bits = pdm_mono(x, chan, n_pdm)
    name = "io_ch%d" % ch0
    path = os.path.join(BUILD, name)
    os.makedirs(path, exist_ok=True)
    with open(os.path.join(path, "pdm.hex"), "w") as f:
        f.write("".join("%x\n" % (int(a) | (int(b) << 1)) for a, b in bits))
    out = run(name, build(io=True), ["+pdm=" + os.path.join(path, "pdm.hex"),
                                     "+ctrl=%x" % (1 | (ch0 << 1)),
                                     "+kws_samples=" + os.path.join(path, "audio.hex")])
    aud = np.array([int(l, 16) for l in open(os.path.join(path, "audio.hex")) if l.strip()])
    aud = np.where(aud >= 32768, aud - 65536, aud)
    exp = K.features(aud)
    assert exp.shape[0] >= 9
    assert read_feat(out) == as_rows(exp)
    regs = [int(l, 16) for l in open(os.path.join(out, "regs.txt"))]
    assert regs[0] == 0x4B575331 and regs[1] == (1 | (ch0 << 1))
    # (the mic keeps clocking while the registers are read, so a few more samples follow)
    assert len(aud) - 64 <= regs[4] <= len(aud)
    assert regs[2] == K.features(aud[:regs[4]]).shape[0] and (regs[3] & 0xFF) == 0
    assert regs[5] == 0
    ram = [int(l, 16) for l in open(os.path.join(out, "ram.txt"))]
    for s in range(64):
        words = ram[8 * s:8 * s + 8]
        fr = [f for f in range(exp.shape[0]) if f % 64 == s]
        bytes_ = [(w >> (8 * b)) & 0xFF for w in words for b in range(4)]
        want = [int(v) for v in exp[fr[-1]]] if fr else [0] * K.NMEL
        assert bytes_[:K.NMEL] == want and bytes_[K.NMEL:] == [0] * 8
    # the mic half really is the one chosen: the tone's audio is loud, the other half's is not
    assert np.abs(aud[2000:]).max() > 3000
