"""Simulated sound at the drone's microphone ring: four rotors, prop wash on the mics, and a
person on the ground shouting. Floating point; nothing here is bit-exact hardware. It stands
in for the air and the mics, and hands vdmodel.py what the beamformer front end
(beamformer/rtl/fir_dc.sv) would: 16-bit samples per mic at 48.8 kHz, DC blocker included.

Geometry (metres, body frame: x right, y forward, z up, origin at the ring's centre):
  mics    the ring of vdmodel.mic_pos, flat, under the drone's body
  rotors  an X quad, motors at (+-ARM, +-ARM, ROTOR_Z): front right, back left, front left,
          back right (PX4's quad X order: motor 1..4), 2-blade props
  voice   far away on the ground: a plane wave from (azimuth, degrees off straight down)

Levels are dB SPL at the ring's centre; full scale (+-32768) is 120 dB SPL, as for a
MP34DT01 MEMS mic (-26 dBFS at 94 dB SPL). Assumptions, not measurements:
  rotors    ROTOR_DB in total, tonal (blade-pass harmonics) TONAL_OVER_DB above broadband;
            the tones follow each motor's RPM, which wanders, and steps when the drone
            manoeuvres
  prop wash WASH_DB per mic, uncorrelated between mics, mostly below 300 Hz (wind on the mic
            ports: why real drones put the mics in foam or on a boom)
  mic noise 33 dB SPL (the MP34DT01's 61 dB SNR)
  shout     SHOUT_DB at 1 m, falling 6 dB per doubling of distance
"""
import math
import numpy as np
from scipy.signal import lfilter, butter

import vdmodel as V

FS = V.FS_IN
ARM = 0.25
ROTOR_Z = 0.10
BLADES = 2
HOVER_RPM = 5400
ROTOR_DB = 92.0
TONAL_OVER_DB = 5.0
WASH_DB = 78.0
MIC_NOISE_DB = 33.0
SHOUT_DB = 90.0

ROTORS = [np.array([ARM, ARM, ROTOR_Z]), np.array([-ARM, -ARM, ROTOR_Z]),
          np.array([-ARM, ARM, ROTOR_Z]), np.array([ARM, -ARM, ROTOR_Z])]


def lsb_rms(db):
    """RMS in LSBs of the 16-bit mic samples for a level in dB SPL."""
    return 23170.0 * 10 ** ((db - 120.0) / 20.0)


def shout_db_at(dist_m):
    return SHOUT_DB - 20 * math.log10(max(dist_m, 1.0))


def _rms(x):
    return float(np.sqrt(np.mean(np.asarray(x) ** 2)) + 1e-12)


def _band_noise(n, lo, hi, rng, slope=0.0):
    """Gaussian noise between lo and hi Hz, amplitude ~ f**-slope, unit RMS."""
    spec = np.fft.rfft(rng.standard_normal(n))
    fr = np.fft.rfftfreq(n, 1 / FS)
    g = np.where((fr >= lo) & (fr <= hi), 1.0, 0.0) / np.maximum(fr, 1.0) ** slope
    w = np.fft.irfft(spec * g, n)
    return w / _rms(w)


def _delay(w, sec):
    n = len(w)
    fr = np.fft.rfftfreq(n, 1 / FS)
    return np.fft.irfft(np.fft.rfft(w) * np.exp(-2j * math.pi * fr * sec), n)


# ---- rotors -------------------------------------------------------------------------------------
def rpm_tracks(n, rng, manoeuvre=False, spread=0.02):
    """Each motor's RPM at every sample: a fixed offset, a slow wander (~1 %), and with
    manoeuvre, steps of up to +-12 % over 0.25 s every ~0.8 s (opposite pairs move apart:
    yaw/roll corrections)."""
    t = np.arange(n) / FS
    tracks = np.zeros((4, n))
    for i in range(4):
        base = HOVER_RPM * (1 + rng.uniform(-spread, spread))
        wander = _band_noise(n, 0.05, 2.0, rng) * 0.01 * base
        tracks[i] = base + wander
    if manoeuvre:
        tm = 0.3
        while tm < t[-1]:
            amt = rng.uniform(-0.12, 0.12)
            ramp = np.clip((t - tm) / 0.25, 0, 1)
            sign = np.array([1, 1, -1, -1]) if rng.random() < 0.5 else np.array([1, -1, 1, -1])
            for i in range(4):
                tracks[i] *= 1 + sign[i] * amt * ramp - sign[i] * amt * np.clip((t - tm - 0.5) / 0.25, 0, 1)
            tm += rng.uniform(0.6, 1.0)
    return tracks


def rotor_wave(rpm, rng):
    """One rotor's sound at 1 m: blade-pass harmonics (amplitudes ~ h**-1.3) up to 5 kHz, a
    little shaft-rate (imbalance), and broadband noise modulated at the blade pass rate."""
    n = len(rpm)
    shaft = 2 * math.pi * np.cumsum(rpm / 60.0) / FS
    tonal = np.zeros(n)
    bpf = HOVER_RPM / 60 * BLADES
    for h in range(1, int(5000 // bpf) + 1):
        tonal += h ** -1.3 * np.sin(BLADES * h * shaft + rng.uniform(0, 2 * math.pi))
    for h in (1, 3):
        tonal += 0.08 * np.sin(h * shaft + rng.uniform(0, 2 * math.pi))
    tonal /= _rms(tonal)
    bb = _band_noise(n, 80, 8000, rng, slope=0.5) * (1 + 0.35 * np.sin(BLADES * shaft))
    bb /= _rms(bb)
    g = 10 ** (TONAL_OVER_DB / 20)
    w = (g * tonal + bb) / math.sqrt(1 + g * g)
    return w


def rotor_field(tracks, rng):
    """(n, 8) pressure from the four rotors, near field: each mic hears each rotor delayed by
    its own distance and scaled by 1/r. Total level ROTOR_DB at the centre."""
    n = tracks.shape[1]
    out = np.zeros((n, V.NMIC))
    centre = np.zeros(n)
    for i, pos in enumerate(ROTORS):
        w = rotor_wave(tracks[i], rng)
        r0 = np.linalg.norm(pos)
        centre += w / r0
        for m in range(V.NMIC):
            r = np.linalg.norm(pos - V.mic_pos(m))
            out[:, m] += _delay(w, r / V.SOUND_C) / r
    centre_lvl = _rms(centre)
    return out * (lsb_rms(ROTOR_DB) / centre_lvl)


# ---- the shout ------------------------------------------------------------------------------------
VOWELS = {"e": (550, 1850, 2600), "a": (750, 1250, 2550), "o": (500, 900, 2450),
          "i": (350, 2200, 2900)}


def _resonator(f, bw):
    r = math.exp(-math.pi * bw / FS)
    return [1 - r], [1, -2 * r * math.cos(2 * math.pi * f / FS), r * r]


def syllable(n, f0a, f0b, vowel, rng):
    """One shouted syllable ("help", "here", "hey"): aspiration, a voiced vowel whose pitch
    glides f0a -> f0b with a little jitter and vibrato, through three formants, a plosive end."""
    t = np.arange(n) / FS
    f0 = np.linspace(f0a, f0b, n) * (1 + 0.02 * np.sin(2 * math.pi * 5.5 * t)) \
        * (1 + 0.004 * _band_noise(n, 1, 30, rng))
    ph = 2 * math.pi * np.cumsum(f0) / FS
    src = np.zeros(n)
    for k in range(1, int(4800 // max(f0a, f0b)) + 1):
        src += k ** -1.0 * np.sin(k * ph)
    y = np.zeros(n)
    for f, bw in zip(VOWELS[vowel], (90, 110, 160)):
        b, a = _resonator(f, bw)
        y += lfilter(b, a, src) * (1.0 if f < 1000 else 0.7)
    env = np.minimum(1, t / 0.03) * np.minimum(1, (t[-1] - t) / 0.08)
    y *= env
    asp = int(0.06 * FS)
    noise = _band_noise(n, 800, 4500, rng)
    y[:asp] += 0.25 * _rms(y) * noise[:asp] * np.linspace(0.3, 1, asp)
    pl = int(0.012 * FS)
    y[-pl:] += 0.4 * _rms(y) * noise[-pl:]
    return y


def shout_wave(n, rng, start=0.5, stop=None, f0=(220, 330), dur=(0.3, 0.55), gap=(0.25, 0.6)):
    """Calls for help from start to stop seconds: syllables dur s long, gap s apart.
    Unit RMS over the voiced syllables; returns (wave, mask of samples inside a call)."""
    stop = n / FS if stop is None else stop
    w = np.zeros(n)
    mask = np.zeros(n, dtype=bool)
    t = start
    while True:
        d = rng.uniform(*dur)
        if t + d > stop:
            break
        a = int(t * FS)
        m = int(d * FS)
        lo, hi = f0
        f0a = rng.uniform(lo, hi)
        f0b = f0a * rng.uniform(0.8, 1.15)
        w[a:a + m] += syllable(m, f0a, f0b, rng.choice(list(VOWELS)), rng)
        mask[a:a + m] = True
        t += d + rng.uniform(*gap)
    if mask.any():
        w /= _rms(w[mask])
    return w, mask


def plane_wave(w, az, off):
    """(n, 8): a far source at (azimuth, off-nadir) heard by the ring."""
    u = V.unit(az, off)
    out = np.zeros((len(w), V.NMIC))
    for m in range(V.NMIC):
        out[:, m] = _delay(w, (V.RING_R - V.mic_pos(m) @ u) / V.SOUND_C)
    return out


# ---- a scene -------------------------------------------------------------------------------------
def esc_reports(tracks, rng, rate_hz=10, latency_s=0.05, err=0.005):
    """What the flight controller says the RPM was: every 1/rate_hz s, latency_s old,
    +-err noise, whole RPM. Returns [(sample index, [rpm x 4])]."""
    n = tracks.shape[1]
    out = []
    step = int(FS / rate_hz)
    lat = int(latency_s * FS)
    for i in range(lat, n, step):
        out.append((i, [int(round(tracks[k, i - lat] * (1 + rng.uniform(-err, err))))
                        for k in range(4)]))
    return out


def scene(seconds, voice_db=None, az=90, off=40, seed=1, manoeuvre=False, rotor_db=None,
          wash_db=None, f0=(220, 330), voice_start=0.6, voice_stop=None, gusts=False,
          dur=(0.3, 0.55), gap=(0.25, 0.6)):
    """Returns dict(mic=(n, 8) int16 samples after the DC blocker, mask=voice active,
    esc=RPM reports, tracks=true RPMs)."""
    import sys, os
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                    "..", "..", "beamformer", "model"))
    import bfmodel as B
    rng = np.random.default_rng(seed)
    n = int(seconds * FS)
    global ROTOR_DB, WASH_DB
    saved = ROTOR_DB, WASH_DB
    if rotor_db is not None:
        ROTOR_DB = rotor_db
    if wash_db is not None:
        WASH_DB = wash_db
    try:
        tracks = rpm_tracks(n, rng, manoeuvre)
        x = rotor_field(tracks, rng)
        for m in range(V.NMIC):
            x[:, m] += lsb_rms(WASH_DB) * _band_noise(n, 5, 300, rng, slope=1.0) \
                + lsb_rms(WASH_DB - 12) * _band_noise(n, 300, 3000, rng, slope=0.5) \
                + lsb_rms(MIC_NOISE_DB) * rng.standard_normal(n)
        if gusts:                    # bursts of turbulence on the mics: loud, not voiced
            t = 0.4
            while t < seconds - 0.4:
                a, m = int(t * FS), int(rng.uniform(0.15, 0.4) * FS)
                env = np.sin(np.linspace(0, math.pi, m)) ** 2
                for ch in range(V.NMIC):
                    x[a:a + m, ch] += lsb_rms(WASH_DB + 8) * env * _band_noise(m, 50, 2500, rng, 0.7)
                t += rng.uniform(0.5, 1.2)
        mask = np.zeros(n, dtype=bool)
        if voice_db is not None:
            w, mask = shout_wave(n, rng, voice_start, voice_stop, f0, dur, gap)
            x += plane_wave(w * lsb_rms(voice_db), az, off)
        esc = esc_reports(tracks, rng)
    finally:
        ROTOR_DB, WASH_DB = saved
    q = np.clip(np.round(x), -32768, 32767).astype(np.int64)
    mic = B.dc_block(q)
    return dict(mic=mic, mask=mask, esc=esc, tracks=tracks)
