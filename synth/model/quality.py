"""Sound-quality measurements of the synthesizer, on the bit-exact model (the RTL tests show the
RTL makes the same samples and the same audio-pin bits). Writes docs/quality.md, quality.json
and docs/img/*.png.

  python3 quality.py          (make -C synth quality, ~3 min)

  1. pitch: every piano key's frequency from the note table, and measured from the output
  2. aliasing: saw and square at high notes, PolyBLEP on vs off
  3. the output chain: sine purity, the audio pin's in-band noise, idle noise, the copies
     ("images") around 48.8 kHz left by the interpolator
  4. envelope times, 5. filter response, 6. engine clocks per sample (from the RTL test log)
"""
import json
import math
import os

import numpy as np
from scipy import signal

import symodel as M

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
DOCS = os.path.join(ROOT, "docs")
IMG = os.path.join(DOCS, "img")
FS = M.FS
FS_DS = M.CLK / M.DS_DIV


def tone(note, wave, aa=True, secs=0.5, env=0, sw_extra=0, vol=0):
    sw = wave | env << 3 | vol << 12 | (0 if aa else 1 << 15) | sw_extra
    n = int(secs * FS)
    return M.run(n, {0: (M.EV_ON, 0, note)}, sw=sw).astype(np.float64)


def spectrum(x, fs):
    w = signal.windows.blackmanharris(len(x))
    X = np.abs(np.fft.rfft(x * w)) ** 2
    f = np.fft.rfftfreq(len(x), 1 / fs)
    return f, X


def cents(fa, fb):
    return 1200 * math.log2(fa / fb)


# ---- 1. pitch ---------------------------------------------------------------------------------
def pitch():
    tab = [abs(cents(M.INC[n] * FS / 2 ** 32, M.note_freq(n))) for n in range(21, 109)]
    meas = {}
    for n in (33, 57, 69, 93, 108):              # A1, A3, A4, A6, C8
        x = tone(n, M.W_SINE, secs=1.0)[int(0.1 * FS):]
        # frequency from the phase slope of the analytic signal (least squares)
        ph = np.unwrap(np.angle(signal.hilbert(x)))[1000:-1000]
        k = np.arange(len(ph))
        slope = np.polyfit(k, ph, 1)[0]
        f = slope * FS / (2 * np.pi)
        meas[n] = dict(ideal=M.note_freq(n), measured=f, cents=cents(f, M.note_freq(n)))
    return dict(table_max_cents=max(tab), measured=meas)


# ---- 2. aliasing ------------------------------------------------------------------------------
def alias_ratio(x, f0, fs=FS, band=20000.0):
    """Power not at a harmonic of f0 (within +-3 bins) / harmonic power, 20 Hz..band, in dB;
    and the strongest alias relative to the fundamental."""
    f, X = spectrum(x, fs)
    df = f[1]
    harm = np.zeros(len(f), bool)
    for k in range(1, int(fs / 2 / f0) + 1):
        i = int(round(k * f0 / df))
        harm[max(0, i - 4): i + 5] = True
    inb = (f > 20) & (f < band)
    p_h = X[harm & inb].sum()
    p_a = X[~harm & inb].sum()
    i0 = int(round(f0 / df))
    a_max = X[~harm & inb].max()
    return 10 * np.log10(p_a / p_h), 10 * np.log10(a_max / X[i0 - 4:i0 + 5].max())


def aliasing():
    res = {}
    for wave, name in ((M.W_SAW, "saw"), (M.W_SQR, "square")):
        for n in (72, 84, 96, 103, 108):
            r = {}
            for aa in (False, True):
                x = tone(n, wave, aa=aa, secs=0.4)[int(0.05 * FS):]
                tot, worst = alias_ratio(x, M.note_freq(n))
                r["polyblep" if aa else "plain"] = dict(total_db=tot, worst_db=worst)
            res["%s %d" % (name, n)] = r
    return res


def alias_plot():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    n = 96
    fig, ax = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
    for a, aa in zip(ax, (False, True)):
        x = tone(n, M.W_SAW, aa=aa, secs=0.4)[int(0.05 * FS):]
        f, X = spectrum(x, FS)
        X = 10 * np.log10(X / X.max() + 1e-20)
        a.plot(f / 1000, X, lw=0.6, color="#3a6ea5")
        for k in range(1, 12):
            a.axvline(k * M.note_freq(n) / 1000, color="#c44", lw=0.4, alpha=0.4)
        a.set_ylim(-120, 5)
        a.set_ylabel("dB")
        a.set_title("saw at C7 (2093 Hz), %s" % ("PolyBLEP" if aa else "plain (SW15 up)"))
    ax[1].set_xlabel("kHz  (red lines: the harmonics; everything else is aliasing)")
    fig.tight_layout()
    fig.savefig(os.path.join(IMG, "alias.png"), dpi=110)
    plt.close(fig)


# ---- 3. output chain --------------------------------------------------------------------------
def inband(bits_or_x, fs, f0=None, band=(20.0, 20000.0)):
    """SNR / THD+N in band: power at f0 (+-4 bins) vs the rest of the band, dB."""
    x = bits_or_x
    f, X = spectrum(x - x.mean(), fs)
    df = f[1]
    inb = (f >= band[0]) & (f <= band[1])
    if f0 is None:
        return 10 * np.log10(X[inb].sum())
    i0 = int(round(f0 / df))
    sig = np.zeros(len(f), bool)
    sig[i0 - 6:i0 + 7] = True
    return 10 * np.log10(X[sig].sum() / X[inb & ~sig].sum())


def output_chain():
    r = {}
    n = 81                                        # A5, 880 Hz
    f0 = M.note_freq(n)
    y = tone(n, M.W_SINE, secs=0.7, vol=1)        # loud: one voice at +-16384 (-6 dB of the pin's range)
    ys = y[int(0.1 * FS):]
    r["digital_thdn_db"] = inband(ys, FS, f0)
    bits = M.interp_ds(y.astype(np.int64)).astype(np.float64) * 2 - 1
    b = bits[int(0.1 * FS) * M.DS_OSR:]
    b = b[:1 << 19]
    r["pin_snr_db"] = inband(b, FS_DS, f0)
    # the same tone 24 dB quieter (volume "softer"): the noise stays, so SNR drops ~ by as much
    yq = tone(n, M.W_SINE, secs=0.7, vol=3)
    bq = (M.interp_ds(yq.astype(np.int64)).astype(np.float64) * 2 - 1)[int(0.1 * FS) * M.DS_OSR:][:1 << 19]
    r["pin_snr_quiet_db"] = inband(bq, FS_DS, f0)
    r["quiet_level_db"] = 20 * np.log10(np.abs(yq).max() / np.abs(y).max())
    # noise + distortion relative to the largest sine the pin can carry (OUT_LIM)
    r["pin_dynamic_range_db"] = r["pin_snr_db"] + 20 * np.log10(M.OUT_LIM / np.abs(y).max())
    # images: a 5 kHz-ish tone (D#8 is too high: use note 111, 4978 Hz)
    n5 = 111
    f5 = M.note_freq(n5)
    y5 = tone(n5, M.W_SINE, secs=0.4, vol=1).astype(np.int64)
    b5 = (M.interp_ds(y5).astype(np.float64) * 2 - 1)[int(0.1 * FS) * M.DS_OSR:][:1 << 19]
    f, X = spectrum(b5, FS_DS)

    def peak(fc):
        i = int(round(fc / f[1]))
        return X[i - 6:i + 7].max()
    img = FS - f5
    r["image_db_pin"] = 10 * np.log10(peak(img) / peak(f5))
    r["image_db_zoh_theory"] = 20 * np.log10(abs(np.sinc(img / FS) / np.sinc(f5 / FS)))
    sos = signal.butter(4, 15000, fs=FS_DS, output="sos")
    _, h1 = signal.sosfreqz(sos, [f5, img], fs=FS_DS)
    r["image_db_after_filter"] = r["image_db_pin"] + 20 * np.log10(abs(h1[1]) / abs(h1[0]))
    r["image_freqs"] = [f5, img]
    return r


# ---- 4. envelopes -----------------------------------------------------------------------------
def envelopes():
    r = {}
    for e, name in enumerate(M.ENV_NAMES):
        s = M.Synth()
        lv = []
        n = int(12 * FS)
        for t in range(n):
            ev = (M.EV_ON, 0, 60) if t == 0 else (M.EV_OFF, 0, 0) if t == int(3.0 * FS) else None
            s.step(e << 3, ev)
            lv.append(s.lvl[0])
            if s.stage[0] == M.ST_IDLE and t > 10:
                break
        lv = np.array(lv, float) / M.L_MAX
        att = np.argmax(lv >= 0.999) / FS
        # time from note off until the voice is free again
        off = int(3.0 * FS)
        free = (len(lv) - off) / FS if len(lv) > off else None
        dec = None
        if M.ENV[e]["sus"] == 0:
            i0 = np.argmax(lv >= 0.999)
            dec = (np.argmax(lv[i0:] <= math.exp(-1)) if (lv[i0:] <= math.exp(-1)).any() else 0) / FS
        r[name] = dict(attack_s=att, decay_tau_s=dec, free_after_off_s=free,
                       release_tau_design_s=2 ** M.ENV[e]["kr"] / FS)
    return r


# ---- 5. filter --------------------------------------------------------------------------------
def filter_response():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    notes = list(range(36, 116, 3))
    res = {}
    fig, ax = plt.subplots(figsize=(8, 4.5))
    ref = {n: np.std(tone(n, M.W_SINE, secs=0.12)[int(0.06 * FS):]) for n in notes}
    for cut in (3, 7, 11):
        for q in (0, 3):
            g = []
            for n in notes:
                x = tone(n, M.W_SINE, secs=0.12, sw_extra=cut << 5 | q << 9)[int(0.06 * FS):]
                g.append(20 * np.log10(np.std(x) / ref[n]))
            fr = [M.note_freq(n) for n in notes]
            ax.semilogx(fr, g, label="cut %d (%.0f Hz), %s" % (cut, M.FC_HZ[cut - 1],
                        "no resonance" if q == 0 else "q = 0.25"))
            res["cut %d q %d" % (cut, q)] = dict(design_hz=M.FC_HZ[cut - 1],
                                                 peak_db=max(g),
                                                 minus3_hz=next((f for f, v in zip(fr, g) if v < -3), None))
    ax.set_xlabel("Hz")
    ax.set_ylabel("gain, dB")
    ax.set_ylim(-40, 15)
    ax.grid(True, which="both", alpha=0.3)
    ax.legend(fontsize=8)
    ax.set_title("Voice filter (Chamberlin SVF), measured with sine notes")
    fig.tight_layout()
    fig.savefig(os.path.join(IMG, "filter.png"), dpi=110)
    plt.close(fig)
    return res


def main():
    os.makedirs(IMG, exist_ok=True)
    q = dict(pitch=pitch(), aliasing=aliasing(), output=output_chain(), envelopes=envelopes(),
             filter=filter_response())
    alias_plot()
    json.dump(q, open(os.path.join(DOCS, "quality.json"), "w"), indent=1, default=float)
    L = ["# Synthesizer sound quality (from the bit-exact model)", "",
         "Generated by `make -C synth quality` (model/quality.py). The RTL tests show the RTL makes",
         "the same samples and the same audio-pin bits, so these numbers are the RTL's. Not measured",
         "on a board: the analog side (the board's filter, amplifier, headphones) is a model.", "",
         "## Pitch", "",
         "Note table (phase increment per sample, 32-bit phase): worst error over the 88 piano keys "
         "**%.5f cents** (a trained ear hears ~5 cents). The board's 100 MHz oscillator adds its "
         "own tolerance (50 ppm would be 0.09 cents)." % q["pitch"]["table_max_cents"], "",
         "| note | ideal Hz | measured Hz | error, cents |", "|---|---|---|---|"]
    for n, v in q["pitch"]["measured"].items():
        L.append("| %d | %.3f | %.3f | %+.4f |" % (n, v["ideal"], v["measured"], v["cents"]))
    L += ["", "## Aliasing", "",
          "Power at frequencies that are not harmonics (aliases folded back from above 24.4 kHz), "
          "20 Hz..20 kHz, relative to the harmonics; and the strongest single alias relative to "
          "the fundamental. *plain* = SW15 up.", "",
          "| tone | plain: total | PolyBLEP: total | plain: worst | PolyBLEP: worst |",
          "|---|---|---|---|---|"]
    for k, v in q["aliasing"].items():
        L.append("| %s (%.0f Hz) | %.1f dB | %.1f dB | %.1f dB | %.1f dB |" % (
            k, M.note_freq(int(k.split()[1])), v["plain"]["total_db"], v["polyblep"]["total_db"],
            v["plain"]["worst_db"], v["polyblep"]["worst_db"]))
    o = q["output"]
    L += ["", "![saw spectrum](img/alias.png)", "", "## Output chain", "",
          "- Sine (A5, 880 Hz, one voice, loud) THD+N of the samples: **%.1f dB**" % o["digital_thdn_db"],
          "- Same tone at the audio pin (interpolation + delta-sigma bit stream), signal to noise "
          "and distortion in 20 Hz..20 kHz: **%.1f dB**" % o["pin_snr_db"],
          "- The same tone %.0f dB quieter: **%.1f dB** (the noise doesn't scale down with the "
          "signal)" % (-o["quiet_level_db"], o["pin_snr_quiet_db"]),
          "- Noise + distortion below the largest sine the pin carries (+-OUT_LIM): **%.1f dB**, "
          "about %.0f bits. That's the 2nd-order modulator at 32x oversampling (1.5625 MHz, as the "
          "modem): every doubling of its rate would add ~15 dB, at the price of faster edges on "
          "the open-drain pin." % (o["pin_dynamic_range_db"], (o["pin_dynamic_range_db"] - 1.76) / 6.02),
          "- Image of a %.0f Hz tone at %.0f Hz: %.1f dB at the pin (a staircase would leave %.1f dB); "
          "%.1f dB after the board's filter (assumed 4th-order Butterworth at 15 kHz: the cutoff "
          "isn't in Digilent's manual text)" % (o["image_freqs"][0], o["image_freqs"][1],
                                               o["image_db_pin"], o["image_db_zoh_theory"],
                                               o["image_db_after_filter"]),
          "", "## Envelopes", "", "| preset | attack | decay time constant | free after key up | release design tau |",
          "|---|---|---|---|---|"]
    for k, v in q["envelopes"].items():
        L.append("| %s | %.1f ms | %s | %s | %.0f ms |" % (
            k, v["attack_s"] * 1000, "%.2f s" % v["decay_tau_s"] if v["decay_tau_s"] else "(sustains)",
            "%.2f s" % v["free_after_off_s"] if v["free_after_off_s"] is not None else "(before key up)",
            v["release_tau_design_s"] * 1000))
    L += ["", "## Filter", "", "![filter](img/filter.png)", "",
          "| setting | design cutoff | first note below -3 dB | resonance peak |", "|---|---|---|---|"]
    for k, v in q["filter"].items():
        L.append("| %s | %.0f Hz | %s | %+.1f dB |" % (k, v["design_hz"],
                 "%.0f Hz" % v["minus3_hz"] if v["minus3_hz"] else "-", v["peak_db"]))
    open(os.path.join(DOCS, "quality.md"), "w").write("\n".join(L) + "\n")
    print("\n".join(L))


if __name__ == "__main__":
    main()
