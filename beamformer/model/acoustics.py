"""Signal sources for the simulated microphone array, and a PDM modulator like the one inside
a MEMS microphone. Nothing here is bit-exact hardware: it stands in for the air and the mics.

  sources -> per-mic pressure at F_PDM (with exact fractional delays) -> + mic noise
          -> 2nd-order delta-sigma modulator -> 1 bit per mic per PDM clock
"""
import math
import numpy as np
import bfmodel as M


def tone(freq, amp=1.0):
    return dict(kind="tone", freq=freq, amp=amp)


def noise_band(lo, hi, amp=1.0, seed=1):
    return dict(kind="noise", lo=lo, hi=hi, amp=amp, seed=seed)


def voice(f0=160.0, amp=1.0, seed=2):
    """A crude voiced sound: harmonics of f0 up to 4 kHz with a 1/k roll-off and some vibrato."""
    return dict(kind="voice", f0=f0, amp=amp, seed=seed)


def _waveform(src, n, fs):
    t = np.arange(n) / fs
    if src["kind"] == "tone":
        return np.sin(2 * math.pi * src["freq"] * t)
    if src["kind"] == "noise":
        rng = np.random.default_rng(src["seed"])
        spec = np.fft.rfft(rng.standard_normal(n))
        fr = np.fft.rfftfreq(n, 1 / fs)
        spec[(fr < src["lo"]) | (fr > src["hi"])] = 0
        w = np.fft.irfft(spec, n)
        return w / (np.sqrt(np.mean(w ** 2)) * math.sqrt(2))      # same RMS as a unit sine
    if src["kind"] == "voice":
        rng = np.random.default_rng(src["seed"])
        f0 = src["f0"] * (1 + 0.03 * np.sin(2 * math.pi * 5 * t))
        ph = 2 * math.pi * np.cumsum(f0) / fs
        w = np.zeros(n)
        for k in range(1, int(4000 // src["f0"]) + 1):
            w += np.sin(k * ph + rng.uniform(0, 2 * math.pi)) / k
        return w / (np.sqrt(np.mean(w ** 2)) * math.sqrt(2))
    raise ValueError(src["kind"])


def _delay(w, seconds, fs):
    """Delay a whole signal by any (fractional) number of seconds: a phase ramp in frequency."""
    n = len(w)
    spec = np.fft.rfft(w)
    fr = np.fft.rfftfreq(n, 1 / fs)
    return np.fft.irfft(spec * np.exp(-2j * math.pi * fr * seconds), n)


def mic_signals(sources, n, fs=M.F_PDM, noise=0.0, seed=7):
    """sources: list of (source dict, angle_deg). Returns (n, NMIC) pressure, ~unit scale.

    Far field: a plane wave from angle theta reaches mic m x_m*sin(theta)/c early, relative to
    the array centre (on the ring, (p_m . u)/c for the unit vector u towards the source). A
    small fixed lead-in keeps every delay positive."""
    rng = np.random.default_rng(seed)
    out = np.zeros((n, M.NMIC))
    lead = M.MIC_D * M.NMIC / M.SOUND_C
    if M.GEOM == "ring":
        lead = 2 * M.RING_R / M.SOUND_C
    for src, ang in sources:
        w = src["amp"] * _waveform(src, n, fs)
        if M.GEOM == "ring":
            for m, early in enumerate(M.lead_seconds(ang)):
                out[:, m] += _delay(w, lead - early, fs)
            continue
        s = math.sin(math.radians(ang))
        for m in range(M.NMIC):
            out[:, m] += _delay(w, lead - M.mic_x(m) * s / M.SOUND_C, fs)
    out += noise * rng.standard_normal(out.shape)
    return out


def pdm(x, scale=0.3):
    """2nd-order delta-sigma modulator (CIFB, like a MEMS mic's). x: (n, ch) ~[-1, 1].

    Output bit 1 means +1. scale keeps the modulator well inside its stable range."""
    x = np.clip(np.asarray(x) * scale, -0.7, 0.7)
    n, ch = x.shape
    i1 = np.zeros(ch)
    i2 = np.zeros(ch)
    y = np.ones(ch)
    bits = np.zeros((n, ch), dtype=np.uint8)
    for k in range(n):
        i1 += x[k] - y
        i2 += i1 - y
        y = np.where(i2 >= 0, 1.0, -1.0)
        bits[k] = y > 0
    return bits


def scene(sources, seconds=None, n=None, noise=0.02, seed=7, scale=0.3):
    """PDM bits (n, NMIC) for a list of (source, angle) at F_PDM."""
    if n is None:
        n = int(seconds * M.F_PDM)
    return pdm(mic_signals(sources, n, noise=noise, seed=seed), scale=scale)
