"""Bit-exact Python model of the drone's human-voice detector (rtl/vd_core.sv).

Every stage does exactly what the RTL does, integer for integer, so dv/test_vd.py can compare
the hardware against it sample by sample. The float scene generator is drone_scene.py and the
accuracy study is evaluate.py.

Input: the beamformer front end's microphone samples (beamformer/rtl/fir_dc.sv: 8 mics,
16-bit, 48.828125 kHz, DC blocker included). The 8 mics are the sound tracker's ring
(radius 6 cm, mic m at 45*m degrees clockwise from the front, seen from above), mounted flat
under the drone. Then, per audio sample:

  8 mics, 48.8 kHz
    -> delay-and-sum, 9 beams: 0 straight down, 1..8 tilted OFF_NADIR degrees towards
       azimuth 0, 45, ..., 315 (clockwise from the drone's nose)      (19-bit sums)
    -> low-pass FIR 32 taps, keep 1 in 4                               (12.2 kHz, 20-bit)
    -> biquad 0: 2nd-order high-pass at HPF_HZ (prop wash and the rotors' fundamental)
    -> biquads 1..16: notches at the rotor harmonics firmware asks for (from the motor RPM
       the flight controller reports), each one on or off
    -> y16 = sat16(y >> AC_SHIFT)
    -> per frame of 256 samples (21 ms) and per beam: energy R0 and the autocorrelation
       R(L) for L = LAG0 .. LAG0 + NLAG - 1 (pitch 81..509 Hz)
    -> frame decision per beam: voiced (R(best L) >= RHO/256 * R0, lags the rotors make
       masked out), louder than the noise floor (16 * E > THR * N), the same pitch as the
       last frame (or an octave off), noise floor update, a 16-frame history of "speech"
    -> event: detected if a beam has >= K speech frames of the last 16; the direction is the
       beam with the most energy above its floor (E - N) this frame, among those hearing
       speech now if any
"""
import math
import numpy as np

try:
    from numba import njit
except ImportError:                     # still bit-exact, just ~50x slower
    def njit(*a, **k):
        if a and callable(a[0]):
            return a[0]
        return lambda f: f

# ---- configuration (gen.py writes rtl/vd_pkg.sv from these) -------------------------------
FS_IN     = 100_000_000 / 32 / 16 / 4     # 48828.125 Hz, beamformer/model/bfmodel.FS
NMIC      = 8
RING_R    = 0.06
SOUND_C   = 343.0
NBEAM     = 9
OFF_NADIR = 40                            # degrees from straight down, beams 1..8
DLY_FRAC  = 8                             # delays Q5.8 samples at FS_IN
HIST      = 32                            # mic history per channel (power of 2)
DEC       = 4
FS        = FS_IN / DEC                   # 12207.03125 Hz
DEC_TAPS  = 32
BH        = 64                            # beam history per beam at FS_IN (power of 2, > taps)
SUM_W     = 19                            # beam sums: 8 x 16-bit
DW        = 20                            # filter data
COEF_FRAC = 14
NSEC      = 17                            # biquad 0 = high-pass, 1..16 = notches
NNOTCH    = NSEC - 1
HPF_HZ    = 250.0
NOTCH_RSH = 6                             # notch pole radius r = 1 - 2**-6 (~61 Hz wide)
NOTCH_A2  = 15876                         # round(r**2 * 2**14), exact for r = 63/64
AC_SHIFT  = 3
FRAME_LOG2 = 8                            # 256 samples = 21 ms
LAG0      = 24
NLAG      = 128                           # lags 24..151: 81..509 Hz
AH        = 256                           # y16 history per beam (power of 2, > LAG0 + NLAG)
HLEN      = 16                            # speech history, frames

# register defaults (rtl reset values; firmware may change them)
THR_DEF   = 24                            # 16 E > 24 N: 1.8 dB above the floor
RHO_DEF   = 80                            # R(L) >= 80/256 R0: correlation 0.31
K_DEF     = 3                             # speech frames out of the last 16
RISE_DEF  = 7                             # floor rises by N/128 + 1 a frame (~2 s per 3 dB)


def beam_dirs():
    """(azimuth, off-nadir) of each beam, degrees."""
    return [(0, 0)] + [(45 * b, OFF_NADIR) for b in range(8)]


def mic_pos(m):
    a = math.radians(45 * m)
    return np.array([RING_R * math.sin(a), RING_R * math.cos(a), 0.0])


def unit(az, off):
    """Unit vector from the array towards (azimuth clockwise from the nose, degrees from
    straight down): x right, y forward, z up."""
    a, t = math.radians(az), math.radians(off)
    return np.array([math.sin(t) * math.sin(a), math.sin(t) * math.cos(a), -math.cos(t)])


def delay_table():
    """Q5.8 delay of mic m for beam b at FS_IN: a plane wave from u reaches mic m
    (p_m . u)/c early; delay it by that plus R/c so nothing is negative."""
    tab = np.zeros((NBEAM, NMIC), dtype=np.int64)
    for b, (az, off) in enumerate(beam_dirs()):
        u = unit(az, off)
        for m in range(NMIC):
            d = (RING_R + mic_pos(m) @ u) / SOUND_C * FS_IN
            tab[b, m] = int(round(d * (1 << DLY_FRAC)))
    assert tab.min() >= 0 and (tab.max() >> DLY_FRAC) + 1 < HIST
    return tab


def dec_coeffs():
    """32-tap low-pass at FS_IN: pass to 3.4 kHz, stop from 6.1 kHz (the new Nyquist), Q15,
    DC gain exactly 1."""
    from scipy.signal import remez
    h = remez(DEC_TAPS, [0, 3400, 6100, FS_IN / 2], [1, 0], weight=[1, 4], fs=FS_IN)
    h = (h + h[::-1]) / 2
    q = np.round(h / h.sum() * 32768).astype(np.int64)
    r = 32768 - q.sum()
    q[DEC_TAPS // 2 - 1] += r // 2
    q[DEC_TAPS // 2] += r - r // 2
    assert q.sum() == 32768 and np.abs(q).max() < 32768
    return q


def hpf_coeffs():
    """Biquad 0: Butterworth high-pass, as the 5 multipliers (k0..k4) of
    acc = k0 x + k1 x1 + k2 x2 + k3 y1 + k4 y2 (Q14)."""
    from scipy.signal import butter
    b, a = butter(2, HPF_HZ, "highpass", fs=FS)
    k = [b[0], b[1], b[2], -a[1], -a[2]]
    return [int(round(v * (1 << COEF_FRAC))) for v in k]


def notch_c(freq):
    """2 cos(2 pi f / FS) in Q14: what firmware writes for a notch at freq Hz."""
    return int(round(2 * math.cos(2 * math.pi * freq / FS) * (1 << COEF_FRAC)))


def notch_k(c):
    """The 5 multipliers of a notch: zeros on the unit circle, poles at radius r."""
    return [1 << COEF_FRAC, -c, 1 << COEF_FRAC, c - (c >> NOTCH_RSH), -NOTCH_A2]


# ---- helpers ---------------------------------------------------------------------------------
def sat(x, bits):
    lo, hi = -(1 << (bits - 1)), (1 << (bits - 1)) - 1
    return np.clip(np.asarray(x, dtype=np.int64), lo, hi)


# ---- stages ----------------------------------------------------------------------------------
def beamform(x, tab=None):
    """x: (n, NMIC) 16-bit mic samples. Returns (n, NBEAM) 19-bit sums (no >> 3).
    term = x0 + (((x1 - x0) * frac) >> 8), x0 = x[n - k], x1 = x[n - k - 1]."""
    tab = delay_table() if tab is None else tab
    x = np.asarray(x, dtype=np.int64)
    n = x.shape[0]
    xp = np.vstack([np.zeros((HIST, NMIC), dtype=np.int64), x])
    k = tab >> DLY_FRAC
    f = tab & ((1 << DLY_FRAC) - 1)
    out = np.zeros((n, NBEAM), dtype=np.int64)
    t = np.arange(n) + HIST
    for b in range(NBEAM):
        s = np.zeros(n, dtype=np.int64)
        for m in range(NMIC):
            x0 = xp[t - k[b, m], m]
            x1 = xp[t - k[b, m] - 1, m]
            s += x0 + (((x1 - x0) * f[b, m]) >> DLY_FRAC)
        out[:, b] = s
    return out


def decimate(beams, h=None):
    """Output j uses beam samples up to 4j + 3: acc = sum h[t] beam[4j + 3 - t],
    v = sat20((acc + 2**13) >> 14)."""
    h = dec_coeffs() if h is None else h
    n = beams.shape[0] // DEC
    bp = np.vstack([np.zeros((DEC_TAPS - 1, beams.shape[1]), dtype=np.int64), beams])
    acc = np.zeros((n, beams.shape[1]), dtype=np.int64)
    newest = DEC * np.arange(n) + DEC - 1 + DEC_TAPS - 1
    for t in range(DEC_TAPS):
        acc += h[t] * bp[newest - t]
    return sat((acc + (1 << (COEF_FRAC - 1))) >> COEF_FRAC, DW)


@njit(cache=True)
def _biquads(v, K, en, out):
    """v: (n, NB) input; K: (n, NSEC, 5) multipliers in force for each sample; en: (n, NSEC)
    0/1. z[s] = the last two values of signal s (signal 0 = input, s = after biquad s)."""
    n, nb = v.shape
    nsec = K.shape[1]
    lo, hi = -(1 << (DW - 1)), (1 << (DW - 1)) - 1
    z1 = np.zeros((nsec + 1, nb), dtype=np.int64)
    z2 = np.zeros((nsec + 1, nb), dtype=np.int64)
    for i in range(n):
        for b in range(nb):
            x = v[i, b]
            for s in range(nsec):
                if en[i, s]:
                    acc = (K[i, s, 0] * x + K[i, s, 1] * z1[s, b] + K[i, s, 2] * z2[s, b]
                           + K[i, s, 3] * z1[s + 1, b] + K[i, s, 4] * z2[s + 1, b])
                    y = (acc + (1 << 13)) >> 14
                    if y < lo:
                        y = lo
                    if y > hi:
                        y = hi
                else:
                    y = x
                z2[s, b] = z1[s, b]
                z1[s, b] = x
                x = y
            z2[nsec, b] = z1[nsec, b]
            z1[nsec, b] = x
            out[i, b] = x


def notch_schedule(n, sched=None, en0=0, c0=None):
    """Per-sample multipliers (n, NSEC, 5) and enables (n, NSEC) from a write schedule.

    sched: {sample index: (enable mask of the 16 notches, list of 16 c values)}: the values
    in force from that 12.2 kHz sample on (the RTL takes them at the start of each sample)."""
    c = list(c0) if c0 is not None else [0] * NNOTCH
    en = en0
    K = np.zeros((n, NSEC, 5), dtype=np.int64)
    E = np.zeros((n, NSEC), dtype=np.int64)
    hp = hpf_coeffs()
    sched = sched or {}
    starts = sorted(set([0] + [i for i in sched if i < n]))
    for j, s in enumerate(starts):
        if s in sched:
            en, c = sched[s][0], list(sched[s][1])
        e = s + 0
        stop = starts[j + 1] if j + 1 < len(starts) else n
        row = [hp] + [notch_k(c[k]) for k in range(NNOTCH)]
        K[e:stop] = np.array(row, dtype=np.int64)
        E[e:stop, 0] = 1
        for k in range(NNOTCH):
            E[e:stop, k + 1] = (en >> k) & 1
    return K, E


def filters(v, sched=None):
    K, E = notch_schedule(v.shape[0], sched)
    out = np.zeros_like(v)
    _biquads(np.ascontiguousarray(v), K, E, out)
    return out


def to_y16(y):
    return sat(np.asarray(y, dtype=np.int64) >> AC_SHIFT, 16)


def frame_stats(y16):
    """Per complete frame and beam: R0 (sum y^2) and R(L) for the NLAG lags (history before
    sample 0 is zero). Returns R0 (nf, NB), R (nf, NB, NLAG)."""
    n, nb = y16.shape
    F = 1 << FRAME_LOG2
    nf = n // F
    yp = np.vstack([np.zeros((LAG0 + NLAG, nb), dtype=np.int64), y16])
    R0 = np.zeros((nf, nb), dtype=np.int64)
    R = np.zeros((nf, nb, NLAG), dtype=np.int64)
    for f in range(nf):
        cur = y16[f * F:(f + 1) * F]
        R0[f] = (cur * cur).sum(axis=0)
        base = f * F + LAG0 + NLAG
        for li in range(NLAG):
            L = LAG0 + li
            R[f, :, li] = (cur * yp[base - L:base - L + F]).sum(axis=0)
    return R0, R


U32 = (1 << 32) - 1


def best_lag_masked(r, mask):
    """The pitch lag: lags scanned upwards, a later one has to beat the best so far by 1/8.
    A periodic signal correlates as well at 2, 3, ... periods as at one; the margin keeps the
    pick on the true period instead of a multiple. Masked lags are skipped. -1: all masked."""
    best = -1
    for i in range(len(r)):
        if (mask >> i) & 1:
            continue
        if best < 0 or r[i] > r[best] + (max(int(r[best]), 0) >> 3):
            best = i
    return best


def near(a, b):
    """|a - b| <= b/8: the same pitch, give or take 12 %."""
    return abs(a - b) <= (b >> 3)


def decide(R0, R, thr=THR_DEF, rho=RHO_DEF, k=K_DEF, rise=RISE_DEF, cfg_at=None, lagmask=0,
           cont=True, on_at=None):
    """Frame decisions, in frame order, as the RTL makes them. cfg_at: {frame: (thr, rho, k,
    rise, lagmask)} changes from that frame's decision on. Returns a list of dicts per frame.
    lagmask: bit i set = lag LAG0 + i is never a pitch (the rotors' own periods).
    on_at: [(12.2 kHz sample, on)] CTRL writes: a frame is judged only if on when its
    decision sample (the next frame's first) starts; any time off forgets the floors, the
    histories and the last pitch. Frames not judged are left out of the list."""
    nf, nb = R0.shape
    N = [0] * nb
    init = [False] * nb
    hist = [0] * nb
    pv = [0] * nb
    pl = [0] * nb
    out = []
    on_at = sorted(on_at or [])
    for f in range(nf):
        if cfg_at and f in cfg_at:
            thr, rho, k, rise, lagmask = cfg_at[f]
        d = (f + 1) << FRAME_LOG2
        prev = f << FRAME_LOG2
        on = 1
        off_seen = False
        for j, v in on_at:
            if j <= d:
                on = v
            if not v and j <= d and (j > prev or f == 0):
                off_seen = True
        if off_seen:
            N, init, hist, pv, pl = [0] * nb, [False] * nb, [0] * nb, [0] * nb, [0] * nb
        if not on:
            continue
        beams = []
        best, bx, bsp, bc = -1, 0, 0, 0
        for b in range(nb):
            r0 = int(R0[f, b])
            li = best_lag_masked(R[f, b], lagmask)
            rb = int(R[f, b, li]) if li >= 0 else 0
            li = max(li, 0)
            E = min(r0 >> FRAME_LOG2, U32)
            Nold = N[b] if init[b] else E
            snr = 16 * E > thr * Nold
            voiced = rb > 0 and rb * 256 >= rho * r0
            lag = LAG0 + li
            steady = pv[b] and (near(lag, pl[b]) or near(lag, 2 * pl[b]) or near(2 * lag, pl[b]))
            sp = snr and voiced and (steady or not cont)
            pv[b], pl[b] = int(voiced), lag
            if not init[b]:
                Nn = E
            elif E < Nold:
                Nn = Nold - ((Nold - E) >> 2)
            else:
                Nn = min(Nold + (Nold >> rise) + 1, U32)
            N[b] = Nn
            init[b] = True
            hist[b] = ((hist[b] << 1) | int(sp)) & ((1 << HLEN) - 1)
            cnt = bin(hist[b]).count("1")
            beams.append(dict(E=E, N=Nn, Nold=Nold, lag=LAG0 + li, rb=rb, r0=r0, snr=int(snr),
                              voiced=int(voiced), speech=int(sp), hist=hist[b], cnt=cnt))
            bc = max(bc, cnt)
            # the direction: the most energy above its floor, among the beams hearing speech
            # in this frame if any (lowest beam on ties)
            ex = E - Nold
            if best < 0 or (sp and not bsp) or (sp == bsp and ex > bx):
                best, bx, bsp = b, ex, int(sp)
        out.append(dict(beams=beams, best=best, cnt=bc, det=int(bc >= k), sp=bsp,
                        lag=beams[best]["lag"]))
    return out


def run(mic, sched=None, cfg_at=None, **kw):
    """The whole chain from 16-bit mic samples (n, 8) at FS_IN. Frame f's decision needs the
    first sample of frame f + 1 (the RTL makes it then), so the last frame is dropped if no
    sample follows it."""
    bm = beamform(mic)
    v = decimate(bm)
    y = filters(v, sched)
    y16 = to_y16(y)
    R0, R = frame_stats(y16)
    nf = R0.shape[0]
    if (nf << FRAME_LOG2) >= y16.shape[0]:
        nf -= 1
    R0, R = R0[:nf], R[:nf]
    return dict(beams=bm, dec=v, filt=y, y16=y16, R0=R0, R=R,
                frames=decide(R0, R, cfg_at=cfg_at, **kw))


def event_word(fr, seq):
    """VD_EVENT as the RTL shows it after frame decision fr (seq = frames decided, wrapped)."""
    return (seq & 0xFF) | (fr["det"] << 8) | (fr["sp"] << 9) | (fr["best"] << 12) | (fr["cnt"] << 16) | \
        ((fr["lag"] & 0xFF) << 24)


def beam_word(bd):
    """Beam table word 2: [0] snr, [1] voiced, [2] speech, [12:8] count, [23:16] lag"""
    return bd["snr"] | (bd["voiced"] << 1) | (bd["speech"] << 2) | (bd["cnt"] << 8) | \
        ((bd["lag"] & 0xFF) << 16)


# ---- firmware's notch planner (fw/voice.h vd_plan, bit for bit) -------------------------------
BLADES     = 2
PLAN_HMAX  = 24                           # blade-pass harmonics considered
PLAN_FMAX  = 3800                         # Hz: no notch above
PLAN_TOL   = 8                            # Hz: a harmonic this close to a notch shares it
PLAN_RPM_MAX = 60000                      # more than this is a bad report: treated as unknown


def plan_notches(rpm):
    """rpm: the four motors' RPM (0 = unknown). Harmonic h = 1, 2, ... of each motor's blade
    pass frequency, lowest first, each one getting a notch unless one already sits within
    PLAN_TOL Hz, until all 16 are used. Frequencies in 1/16 Hz. Returns (enable mask,
    [16 c values], [16 frequencies in 1/16 Hz])."""
    import sys, os
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
    from sar import geo as G
    rpm = [r if 0 < r <= PLAN_RPM_MAX else 0 for r in rpm]
    f16 = [r * BLADES * 16 // 60 if r > 0 else 0 for r in rpm]
    slots = []
    for h in range(1, PLAN_HMAX + 1):
        for i in range(4):
            if not f16[i] or len(slots) == NNOTCH:
                continue
            f = h * f16[i]
            if f > PLAN_FMAX * 16:
                continue
            if any(abs(f - s) <= PLAN_TOL * 16 for s in slots):
                continue
            slots.append(f)
    en = (1 << len(slots)) - 1
    cs, fs = [], []
    for k in range(NNOTCH):
        f = slots[k] if k < len(slots) else 0
        cd = (f * 576 + 1562) // 3125            # centidegrees of 2 pi f / FS
        cs.append(2 * G.cos_cd(cd) if k < len(slots) else 0)
        fs.append(f)
    return en, cs, fs


def schedule_from_esc(esc, n12):
    """{12.2 kHz sample: (mask, cs)} from scene esc reports [(48.8 kHz index, rpm x 4)]."""
    out = {}
    for i, rpm in esc:
        j = i // DEC + 1
        if j < n12:
            en, cs, _ = plan_notches(rpm)
            out[j] = (en, cs)
    return out


def plan_lagmask(rpm):
    """Lags that are a rotor's blade-pass period or twice it (+-1/16, +-1): firmware masks
    them so the rotors' leftover hum never counts as a voice's pitch. Bit i = lag LAG0 + i."""
    mask = 0
    for r in rpm:
        if r <= 0 or r > PLAN_RPM_MAX:
            continue
        p16 = 11718750 // (r * BLADES)          # period in 1/16 samples: FS * 16 * 60 / BPF
        for mult in (1, 2):
            c16 = mult * p16
            tol16 = ((c16 >> 8) + 1) << 4
            for i in range(NLAG):
                if abs(((LAG0 + i) << 4) - c16) <= tol16:
                    mask |= 1 << i
    return mask
