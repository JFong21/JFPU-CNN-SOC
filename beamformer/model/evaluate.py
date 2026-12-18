"""How well does the design work, and why the numbers are what they are. Writes the plots
and tables the docs use (docs/learn/img/).

  python3 evaluate.py           (make eval)

  1. pdm_spectrum.png   a PDM mic's bitstream: the tone, and the noise pushed up high
  2. decimation.png     CIC, FIR, and both together, with the bands that would fold down
  3. beam_pattern.png   how a beam "hears" sound from every direction, at 1, 2 and 4 kHz
  4. doa_sweep.txt/png  direction found by the bit-exact model vs the true direction
"""
import math
import os
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import bfmodel as M
import acoustics as A

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "docs", "learn", "img")
os.makedirs(OUT, exist_ok=True)


def pdm_spectrum():
    n = 1 << 17
    bits = A.scene([(A.tone(1000), 0)], n=n, noise=0.0)[:, 0]
    x = np.where(bits, 1.0, -1.0) * np.hanning(n)
    p = np.abs(np.fft.rfft(x)) ** 2
    f = np.fft.rfftfreq(n, 1 / M.F_PDM)
    p = 10 * np.log10(p / p.max() + 1e-14)
    plt.figure(figsize=(7, 3.5))
    plt.semilogx(f[1:], p[1:], lw=0.6)
    plt.axvspan(20, 5000, color="tab:green", alpha=0.15, label="audio band we keep")
    plt.xlabel("frequency (Hz)")
    plt.ylabel("power (dB)")
    plt.title("PDM bitstream of a 1 kHz tone (3.125 MHz, 1 bit)")
    plt.ylim(-140, 5)
    plt.legend(loc="lower right")
    plt.grid(True, which="both", alpha=0.3)
    plt.tight_layout()
    plt.savefig(os.path.join(OUT, "pdm_spectrum.png"), dpi=110)
    plt.close()


def decimation():
    f = np.linspace(1, M.F_CIC * 1.5, 4000)
    w = np.pi * f / M.F_PDM
    cic = np.abs(np.sin(w * M.CIC_R) / (M.CIC_R * np.sin(w))) ** M.CIC_N
    h = M.fir_coeffs() / 32768.0
    fir = np.abs(np.exp(-2j * np.pi * np.outer(f, np.arange(M.FIR_TAPS)) / M.F_CIC) @ h)
    db = lambda x: 20 * np.log10(np.maximum(x, 1e-9))
    plt.figure(figsize=(7, 4))
    plt.plot(f / 1e3, db(cic), label="CIC (order 4, R=16)")
    plt.plot(f / 1e3, db(fir), label="FIR (48 taps)")
    plt.plot(f / 1e3, db(cic * fir), "k", lw=1.5, label="both")
    for k in (1, 2, 3, 4, 5, 6):
        c = k * M.FS
        plt.axvspan((c - 5000) / 1e3, (c + 5000) / 1e3, color="tab:red", alpha=0.1)
    plt.axvspan(0, 5, color="tab:green", alpha=0.15)
    plt.ylim(-120, 5)
    plt.xlabel("frequency (kHz)")
    plt.ylabel("gain (dB)")
    plt.title("Decimation filters. Red: bands that fold onto 0-5 kHz at 48.8 kHz")
    plt.legend(loc="lower left")
    plt.grid(alpha=0.3)
    plt.tight_layout()
    plt.savefig(os.path.join(OUT, "decimation.png"), dpi=110)
    plt.close()
    stop = f >= 20000
    pas = f <= 5000
    return db(cic * fir)[stop].max(), db(cic * fir)[pas].min()


def beam_pattern():
    ang = np.linspace(-90, 90, 721)
    fig, axs = plt.subplots(1, 2, figsize=(9, 3.6), sharey=True)
    for ax, steer in zip(axs, (0, 45)):
        for fr in (1000, 2000, 4000):
            af = np.zeros_like(ang, dtype=complex)
            for m in range(M.NMIC):
                tau = M.mic_x(m) * (np.sin(np.radians(ang)) - math.sin(math.radians(steer))) / M.SOUND_C
                af += np.exp(2j * np.pi * fr * tau)
            ax.plot(ang, 20 * np.log10(np.abs(af) / M.NMIC + 1e-6), label="%d kHz" % (fr // 1000))
        ax.set_title("beam steered to %d deg" % steer)
        ax.set_xlabel("sound direction (deg)")
        ax.set_ylim(-30, 1)
        ax.grid(alpha=0.3)
    axs[0].set_ylabel("gain (dB)")
    axs[1].legend()
    plt.tight_layout()
    plt.savefig(os.path.join(OUT, "beam_pattern.png"), dpi=110)
    plt.close()


def doa_sweep(step=7):
    truths = list(range(-90, 91, step))
    if truths[-1] != 90:
        truths.append(90)
    rows = []
    for i, t in enumerate(truths):
        src = A.voice(f0=120 + 7 * i, seed=i) if i % 2 else A.noise_band(500, 4000, seed=i)
        bits = A.scene([(src, t)], n=M.CIC_R * M.FIR_DEC * ((1 << M.BLOCK_LOG2) + 64),
                       noise=0.05, seed=100 + i)
        r = M.run_chain(bits)
        got = M.beam_angles()[r["doa"][-1]]
        rows.append((t, src["kind"], got, got - t))
        print("true %4d  %-5s  found %4d  error %3d" % rows[-1])
    errs = np.array([r[3] for r in rows])
    with open(os.path.join(OUT, "doa_sweep.txt"), "w") as f:
        f.write("true_deg source found_deg error_deg  (bit-exact model, 42 ms block, mic noise 0.05)\n")
        for r in rows:
            f.write("%4d %-5s %4d %3d\n" % r)
        f.write("max |error| %d deg, rms %.2f deg\n" % (np.abs(errs).max(), np.sqrt((errs ** 2).mean())))
    plt.figure(figsize=(5, 4))
    plt.plot([-90, 90], [-90, 90], "k:", lw=1)
    plt.plot([r[0] for r in rows], [r[2] for r in rows], "o")
    plt.xlabel("true direction (deg)")
    plt.ylabel("found (deg)")
    plt.title("Direction of arrival, bit-exact model")
    plt.grid(alpha=0.3)
    plt.tight_layout()
    plt.savefig(os.path.join(OUT, "doa_sweep.png"), dpi=110)
    plt.close()
    return errs


if __name__ == "__main__":
    pdm_spectrum()
    stop, pas = decimation()
    print("decimation: worst stopband (>=20 kHz) %.1f dB, passband ripple floor %.2f dB" % (stop, pas))
    beam_pattern()
    errs = doa_sweep()
    print("DOA max |error| %d deg, rms %.2f deg" % (np.abs(errs).max(), np.sqrt((errs ** 2).mean())))
