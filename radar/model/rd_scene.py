"""The radar's world and the floating-point reference, written apart from rd_model.py (which is the
board's integer arithmetic): rd_scene makes the ADC samples the PC sends, and processes them the
textbook way in float64 so the board's answers can be checked against it.

The radar (a 77 GHz automotive-style FMCW sensor):
    carrier fc = 77 GHz (lambda = 3.89 mm), sweep B = 150 MHz in T = 25.6 us (slope S = B / T),
    NS = 512 real ADC samples a chirp at fs = 20 MHz, NC = 128 chirps a frame every TC.
    Range bin = c / 2B = 1.0 m (bins 0..255 = 0..255 m); TC is chosen so that a Doppler bin is
    exactly lambda / (2 NC TC) = 0.5 m/s, the speeds -32..+31.5 m/s.
A point target at range R(t) = R0 + v t gives the beat signal
    x(t_c + n/fs) = A cos(2 pi (fc tau + S tau n/fs - S tau^2 / 2) + phi),  tau = 2 R(t) / c
(the transmitted chirp times the delayed echo, low-passed), so a target moving away (v > 0) turns
its phase forward chirp by chirp. Every term is computed exactly per sample (range migration, the
range-Doppler coupling of the beat frequency, all of it).
Also: the transmitter leaking straight into the receiver (a huge echo at 0.3 m), standing clutter
(many scatterers that barely move), receiver noise (white, sigma in ADC steps) and the 12-bit ADC
(rounding, clipping at +-2047).

SNR of a target: the ideal coherent SNR after both FFTs with no window, A^2 / 2 * NS * NC / sigma^2.
The Hann windows cost about 1.76 dB in each dimension (3.5 dB together).
"""
import numpy as np

C0 = 299_792_458.0
FC = 77e9
LAM = C0 / FC
B = 150e6
FS = 20e6
NS, NC = 512, 128
T_CHIRP = NS / FS
SLOPE = B / T_CHIRP
DV = 0.5
TC = LAM / (2 * NC * DV)                    # chirp repetition (30.4 us)
DR = C0 / (2 * B)                           # 0.999 m
ADC_MAX = 2047


def amp_for_snr(snr_db, sigma):
    return np.sqrt(2 * 10 ** (snr_db / 10) * sigma ** 2 / (NS * NC))


def beat(R0, v, A, phi=0.0):
    """(NC, NS) beat signal of one point target"""
    t = np.arange(NC)[:, None] * TC + np.arange(NS)[None, :] / FS
    tf = np.arange(NS)[None, :] / FS
    tau = 2 * (R0 + v * t) / C0
    return A * np.cos(2 * np.pi * (FC * tau + SLOPE * tau * tf - SLOPE * tau ** 2 / 2) + phi)


def scene(rng, targets=(), sigma=2.0, leak=0.0, clutter=0, clutter_amp=0.0, clutter_dv=0.05, adc=True):
    """targets: [(R m, v m/s, SNR dB)]. leak: leakage amplitude (ADC steps). clutter: number of
    standing scatterers at 5..250 m, Rayleigh amplitudes of rms clutter_amp, speeds N(0, clutter_dv).
    -> int16 (NC, NS) if adc, else the float signal"""
    x = sigma * rng.standard_normal((NC, NS))
    for R, v, snr in targets:
        x += beat(R, v, amp_for_snr(snr, sigma), rng.uniform(0, 2 * np.pi))
    if leak:
        x += beat(0.3, 0.0, leak, rng.uniform(0, 2 * np.pi))
    for _ in range(clutter):
        a = clutter_amp * np.sqrt(rng.exponential())
        x += beat(rng.uniform(5, 250), rng.normal(0, clutter_dv), a, rng.uniform(0, 2 * np.pi))
    if not adc:
        return x
    return np.clip(np.rint(x), -ADC_MAX, ADC_MAX).astype(np.int16)


def street(rng, sigma=2.0):
    """the demo scene: cars, a cyclist, people, a parked truck, trees and the leakage"""
    tg = [(18.0, -6.0, 32.0), (42.5, 12.5, 30.0), (77.0, -22.0, 26.0), (120.0, 27.5, 22.0), (160.0, -14.0, 18.0),
          (25.0, 1.5, 20.0), (9.0, -1.0, 24.0), (60.0, 4.0, 19.0), (200.0, 18.0, 16.0)]
    return scene(rng, tg, sigma=sigma, leak=1500.0, clutter=40, clutter_amp=6.0)


# ---- the floating-point reference processing ----------------------------------------------------
def hann(n):
    return 0.5 - 0.5 * np.cos(2 * np.pi * np.arange(n) / n)


def rd_map(x):
    """(NC, NS) samples -> complex range-Doppler map (128 d, 256 r), d = 64 standing still, scaled
    like the board (range: x 4 / 32, Doppler: x 1)"""
    x = np.asarray(x, np.float64)
    X = np.fft.fft(x * hann(NS)[None, :] * 4 / 32, axis=1)[:, :NS // 2]
    Y = np.fft.fft(X * hann(NC)[:, None], axis=0)
    return np.fft.fftshift(Y, axes=0)


def power(x):
    return np.abs(rd_map(x)) ** 2


TRAIN_D = (-6, -5, -4, -3, 3, 4, 5, 6)


def cfar_float(P, a_d, a_r, log=False, go=False, rmin=3, notch=0):
    """the same two-pass detector in float. log=False: classic linear cell averaging (threshold
    a x mean power); log=True: the board's rule on exact log2 powers (threshold mean log + a)."""
    V = np.log2(np.maximum(P, 1e-30)) if log else P
    nd = sum(np.roll(V, -o, axis=0) for o in TRAIN_D) / 8
    thr_d = nd + a_d if log else nd * a_d
    dd = np.abs(np.arange(128) - 64)[:, None]
    cand = (V > thr_d) & (V > np.roll(V, 1, axis=0)) & (V >= np.roll(V, -1, axis=0)) & (dd >= notch)
    nr_ = 256
    Pp = np.pad(V, ((0, 0), (10, 10)))
    sl = sum(Pp[:, 10 - o:10 - o + nr_] for o in range(3, 11)) / 8
    sr = sum(Pp[:, 10 + o:10 + o + nr_] for o in range(3, 11)) / 8
    r = np.arange(nr_)
    lok, rok = (r >= 10)[None, :], (r <= 245)[None, :]
    both = np.maximum(sl, sr) if go else (sl + sr) / 2
    n_r = np.where(lok & rok, both, np.where(lok, sl, sr))
    thr_r = n_r + a_r if log else n_r * a_r
    left = np.concatenate([np.full((128, 1), -np.inf), V[:, :-1]], axis=1)
    right = np.concatenate([V[:, 1:], np.full((128, 1), -np.inf)], axis=1)
    det = cand & (V > thr_r) & (V > left) & (V >= right) & (r[None, :] >= rmin)
    return det


def truth_cells(targets):
    """where each target should show: (d, r) of its nearest bin (the Doppler-shifted beat moves
    range by fd / (S / c * 2) = under half a bin at these speeds)"""
    out = []
    for R, v, _ in targets:
        r = R / DR
        d = v / DV + 64
        out.append((r, d))
    return out


def hits(det, targets, tol_r=1.0, tol_d=1.0):
    """which targets have a detection within tol bins (range, Doppler, Doppler wraps)"""
    ds, rs = np.nonzero(det)
    out = []
    for r, d in truth_cells(targets):
        dd = np.abs(((ds - d) + 64) % 128 - 64)
        out.append(bool(np.any((np.abs(rs - r) <= tol_r) & (dd <= tol_d))))
    return out
