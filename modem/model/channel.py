"""The air between the two ends: speaker, room, background noise, mic and clock offset.

Nothing here is hardware. It stands in for the world so mer.py can measure how often a message
gets through, and so the RTL tests can feed the receiver something realistic.

  16-bit TX samples -> speaker (2nd-order high-pass, small speakers have no bass)
                    -> room impulse response: direct sound + a few early reflections + a
                       diffuse tail decaying by 60 dB in RT60 seconds, the direct-to-reverberant
                       ratio (DRR) set per room
                    -> the receiver's clock: off by eps (ppm), so its samples land at
                       t = i (1 + eps) / FS of the sender's time (windowed-sinc interpolation)
                    -> + background noise (pink, i.e. louder at low frequencies like a room),
                       scaled to an in-band SNR (power in 1.1-4.9 kHz, the modem's band)
                    -> mic: to a 16-bit level, the front end's DC blocker, round and clip
"""
import math

import numpy as np
from scipy import signal

import ammodel as M

FS = M.FS
C_SOUND = 343.0
BAND = (M.K0 * FS / M.N, (M.K0 + M.NC) * FS / M.N)

# rooms: name -> (distance m, RT60 s, DRR dB)
ROOMS = {
    "near":   (0.3, 0.3, 12.0),       # phone held next to the board
    "desk":   (1.0, 0.4, 4.0),        # across a desk
    "room":   (2.5, 0.6, -2.0),       # across a living room: more echo than direct sound
}


def rir(room, seed=1):
    dist, rt60, drr = ROOMS[room] if isinstance(room, str) else room
    rng = np.random.default_rng(seed)
    n = int(min(rt60, 1.0) * FS)
    h = np.zeros(n)
    d0 = dist / C_SOUND * FS
    t = np.arange(n)

    def put(delay, amp):
        k = np.arange(-16, 17) + int(delay)
        f = delay - int(delay)
        w = np.sinc(np.arange(-16, 17) - f) * np.kaiser(33, 6)
        ok = (k >= 0) & (k < n)
        h[k[ok]] += amp * w[ok]

    put(d0, 1.0)
    rest = np.zeros(n)
    for _ in range(6):                              # early reflections: walls, desk, ceiling
        dd = d0 + rng.uniform(1e-3, 12e-3) * FS
        k = int(dd)
        if k < n:
            rest[k] += rng.uniform(0.3, 0.8) * rng.choice([-1, 1])
    onset = int(d0 + 2e-3 * FS)                     # diffuse tail
    tail = rng.standard_normal(n) * np.exp(-6.91 * (t - onset) / (rt60 * FS))
    tail[:onset] = 0
    rest += tail * 0.3
    # scale everything after the direct sound to the room's DRR
    e_dir = np.sum(h ** 2)
    rest *= math.sqrt(e_dir * 10 ** (-drr / 10) / np.sum(rest ** 2))
    return h + rest


def speaker(x):
    b, a = signal.butter(2, 300, "highpass", fs=FS)
    return signal.lfilter(b, a, x)


def clock_offset(x, ppm):
    """Resample: receiver sample i is taken at sender time i * (1 + ppm 1e-6)."""
    if ppm == 0:
        return x.copy()
    r = 1 + ppm * 1e-6
    n = int((len(x) - 40) / r)
    t = np.arange(n) * r
    i0 = np.floor(t).astype(np.int64)
    f = t - i0
    taps = np.arange(-15, 17)
    out = np.zeros(n)
    win = np.kaiser(len(taps), 8)
    for j, tap in enumerate(taps):
        idx = np.clip(i0 + tap, 0, len(x) - 1)
        out += x[idx] * np.sinc(tap - f) * win[j]
    return out


def pink(n, seed):
    rng = np.random.default_rng(seed)
    w = rng.standard_normal(n)
    spec = np.fft.rfft(w)
    fr = np.fft.rfftfreq(n, 1 / FS)
    fr[0] = fr[1]
    return np.fft.irfft(spec / np.sqrt(fr), n)


def band_power(x):
    b, a = signal.butter(4, BAND, "bandpass", fs=FS)
    return float(np.mean(signal.lfilter(b, a, x) ** 2))


def air(tx, room="desk", snr_db=20.0, ppm=0.0, seed=1, level=2000.0, lead=0.25, tail=0.25):
    """TX samples -> what the receiver's front end puts out (16-bit ints at FS).
    lead/tail: seconds of background noise before and after the frame. level: rms of the
    received signal in LSB (before the noise)."""
    x = np.concatenate([np.zeros(int(lead * FS)), np.asarray(tx, float) / 32768,
                        np.zeros(int(tail * FS))])
    y = speaker(x)
    if room is not None:
        y = signal.fftconvolve(y, rir(room, seed))[:len(y)]
    y = clock_offset(y, ppm)
    sig_rms = math.sqrt(np.mean(y[int(lead * FS):int(lead * FS) + len(tx)] ** 2))
    y *= level / sig_rms
    nz = pink(len(y), seed + 1000)
    ps = band_power(y[int(lead * FS):int(lead * FS) + len(tx)])
    pn = band_power(nz)
    y += nz * math.sqrt(ps / pn * 10 ** (-snr_db / 10))
    # the front end's DC blocker (1st-order high-pass, pole 1 - 2**-4 at FS/4... ~500 Hz)
    b, a = signal.butter(1, 500, "highpass", fs=FS)
    y = signal.lfilter(b, a, y)
    return np.clip(np.round(y), -32768, 32767).astype(np.int64)


def to_pdm(samples16, scale=0.3):
    """For the end-to-end RTL test: 16-bit audio at FS -> the mic's PDM bit stream at F_PDM
    (64x), 2 channels (the board's mic answers in one clock half; the other half is silence)."""
    import acoustics as AC
    x = signal.resample_poly(np.asarray(samples16, float) / 32768, 64, 1)
    two = np.stack([np.zeros_like(x), x], axis=1)
    return AC.pdm(two, scale=scale)
