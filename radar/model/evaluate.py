"""How well the board's radar processor detects, against the floating-point reference (rd_scene.py)
and against textbook detectors. Writes results.md and results.png.

    python3 evaluate.py            (make -C radar eval, ~10 min)
    python3 evaluate.py --quick    (fewer trials, ~1 min)

1. The map. The board's log map vs 256 log2 of the float power, cell by cell, on the street scene.
2. False alarms. Noise-only frames through the board model: false targets per cell for each
   threshold (thr_d = thr_r = t). The default threshold is the one nearest 1e-5 a cell (0.33 a
   frame). The float detectors (the same two passes on exact log2 powers, and classic linear cell
   averaging) are calibrated to the same false-alarm rate on the same frames.
3. Detection. One target at a random range (20..235 m), speed (|v| 3..30 m/s), phase and
   sub-bin offset, at each SNR: the board vs the float detectors vs an ideal detector that knows
   the noise power exactly (a fixed threshold on the cell, same false-alarm rate).
4. The street scene (cars, cyclist, people, standing clutter, the leakage): which targets the
   board finds and which the float log detector finds, and how many cells they agree on.
5. The leakage: frames with the street's leakage and a target in the bins that share its
   butterflies: the range FFT must not clip, the target must be found, no ghosts.
"""
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import rd_model as M   # noqa: E402
import rd_scene as S   # noqa: E402

QUICK = "--quick" in sys.argv
SIGMA = 2.0
NOISE_FRAMES = 60 if QUICK else 600
TRIALS = 60 if QUICK else 300
SNRS = list(range(8, 27, 2))
PFA_GOAL = 1e-5
CELLS = M.ND * M.NR


def noise_frames(rng, n):
    lms, ps = [], []
    for _ in range(n):
        x = S.scene(rng, [], sigma=SIGMA)
        cr, ci = M.range_fft(x)
        lm, _ = M.doppler(cr, ci)
        lms.append(lm.astype(np.int32))
        ps.append(S.power(x).astype(np.float32))
    return lms, ps


def pfa_board(lms, t, base):
    cfg = dict(base, thr_d=t, thr_r=t)
    return sum(int(M.cfar(lm.astype(np.int64), cfg)["det"].sum()) for lm in lms) / (len(lms) * CELLS)


def pfa_float(ps, a, log, base):
    return sum(int(S.cfar_float(p.astype(np.float64), a, a, log=log, rmin=base["rmin"]).sum())
               for p in ps) / (len(ps) * CELLS)


def calibrate(f, lo, hi, iters=14):
    """the threshold in [lo, hi] whose false-alarm rate is nearest PFA_GOAL (rate falls with t)"""
    for _ in range(iters):
        mid = (lo + hi) / 2
        if f(mid) > PFA_GOAL:
            lo = mid
        else:
            hi = mid
    return hi


def detect_trial(rng, snr, dets):
    R = rng.uniform(20, 235)
    v = rng.uniform(3, 30) * rng.choice([-1, 1])
    tg = [(R, v, snr)]
    x = S.scene(rng, tg, sigma=SIGMA)
    out = {}
    lm_board = M.frame(x, dets["board"])["det"]
    out["board"] = S.hits(lm_board, tg)[0]
    P = S.power(x)
    out["float log"] = S.hits(S.cfar_float(P, dets["log"], dets["log"], log=True), tg)[0]
    out["float linear"] = S.hits(S.cfar_float(P, dets["lin"], dets["lin"], log=False), tg)[0]
    out["ideal"] = S.hits(P > dets["ideal"], tg)[0]
    return out


def main():
    t0 = time.time()
    rng = np.random.default_rng(2026)
    base = dict(M.CFG_DEF)
    lines = ["# Radar processor: detection results", "",
             "Made by `radar/model/evaluate.py`%s. Noise sigma = %.1f ADC steps (12-bit ADC)." %
             (" --quick" if QUICK else "", SIGMA), ""]

    # 1. the map
    x = S.street(np.random.default_rng(7), sigma=SIGMA)
    f = M.frame(x, base)
    L = (f["lm"] & M.LMASK).astype(np.float64)
    Lf = 256 * np.log2(np.maximum(S.power(x), 1e-30))
    strong = Lf > np.median(Lf) + 256 * 20 / 3.0103
    noisy = (Lf > np.median(Lf)) & ~strong
    e_db = (L - Lf) / 256 * 3.0103
    off = np.median(e_db[strong])                     # the board's fixed scale against rd_map's
    e = e_db - off

    def row(name, m):
        return "| %s | %d | %.3f | %.3f | %.3f |" % (name, m.sum(), e[m].mean(), np.sqrt((e[m] ** 2).mean()),
                                                     np.abs(e[m]).max())
    lines += ["## 1. The map against float", "",
              "Street scene: the board's log map against 10 log10 of the float power, in dB, after "
              "taking out one constant for the whole map (%.2f dB: the board's power is a fixed "
              "multiple of the float reference's, which is scaled differently). The log is piecewise "
              "linear, so it reads up to 0.26 dB low between powers of two; the noise cells also "
              "carry the fixed-point rounding of two FFTs." % off, "",
              "| cells | count | mean | rms | max abs |", "|---|---|---|---|---|",
              row("20 dB or more over the median", strong),
              row("over the median, under 20 dB", noisy), ""]
    print("map done %.0f s" % (time.time() - t0))

    # 2. false alarms
    lms, ps = noise_frames(rng, NOISE_FRAMES)
    print("noise frames %.0f s" % (time.time() - t0))
    sweep = list(range(1024, 1665, 64))
    rates = [pfa_board(lms, t, base) for t in sweep]
    best = min(zip(sweep, rates), key=lambda tr: abs(np.log10(max(tr[1], 1e-9)) - np.log10(PFA_GOAL)))
    t_b = best[0]
    a_log = calibrate(lambda a: pfa_float(ps, a, True, base), 2.0, 9.0)
    a_lin = calibrate(lambda a: pfa_float(ps, a, False, base), 2.0, 60.0)
    # the ideal detector: the exact noise power of a cell (scene noise through the float chain)
    pn = np.mean([p.mean() for p in ps])
    a_id = calibrate(lambda a: sum(int((p > a * pn).sum()) for p in ps) / (len(ps) * CELLS), 2.0, 40.0)
    pf = {"board": pfa_board(lms, t_b, base), "float log": pfa_float(ps, a_log, True, base),
          "float linear": pfa_float(ps, a_lin, False, base),
          "ideal": sum(int((p > a_id * pn).sum()) for p in ps) / (len(ps) * CELLS)}
    lines += ["## 2. False alarms (noise only, %d frames, %.1f M cells)" % (len(lms), len(lms) * CELLS / 1e6), "",
              "Board, thr_d = thr_r = t (1/256 log2 units; 256 = 3.01 dB):", "",
              "| t | dB | false targets a cell | a frame |", "|---|---|---|---|"]
    for t, r in zip(sweep, rates):
        lines.append("| %d | %.1f | %.2e | %.2f |" % (t, t / 256 * 3.0103, r, r * CELLS))
    lines += ["", "Chosen: t = %d (CFG_DEF). Float detectors calibrated to the same rate on the same frames:" % t_b, "",
              "| detector | threshold | false targets a cell |", "|---|---|---|",
              "| board (log, integer) | %d / 256 log2 | %.2e |" % (t_b, pf["board"]),
              "| float log, same rule | %.3f log2 | %.2e |" % (a_log, pf["float log"]),
              "| float linear cell averaging | %.2f x mean | %.2e |" % (a_lin, pf["float linear"]),
              "| ideal (known noise power, one cell) | %.2f x noise | %.2e |" % (a_id, pf["ideal"]), ""]
    print("false alarms %.0f s: t %d" % (time.time() - t0, t_b))

    # 3. detection
    dets = {"board": dict(base, thr_d=t_b, thr_r=t_b), "log": a_log, "lin": a_lin, "ideal": a_id * pn}
    names = ["board", "float log", "float linear", "ideal"]
    pd = {n: [] for n in names}
    for snr in SNRS:
        cnt = {n: 0 for n in names}
        for _ in range(TRIALS):
            for n, h in detect_trial(rng, snr, dets).items():
                cnt[n] += h
        for n in names:
            pd[n].append(cnt[n] / TRIALS)
        print("snr %d: %s  %.0f s" % (snr, " ".join("%.2f" % pd[n][-1] for n in names), time.time() - t0))

    def snr_at(p, goal):
        for i in range(1, len(SNRS)):
            if p[i - 1] < goal <= p[i]:
                return SNRS[i - 1] + (goal - p[i - 1]) / (p[i] - p[i - 1]) * (SNRS[i] - SNRS[i - 1])
        return float("nan")

    lines += ["## 3. Detection probability (%d trials an SNR)" % TRIALS, "",
              "SNR = ideal coherent SNR of the target (both FFTs, no windows). A hit = a target within "
              "1 bin in range and Doppler.", "",
              "| SNR dB | " + " | ".join(names) + " |", "|---|" + "---|" * len(names)]
    for i, s in enumerate(SNRS):
        lines.append("| %d | " % s + " | ".join("%.2f" % pd[n][i] for n in names) + " |")
    lines += ["", "| detector | SNR for Pd 0.5 | Pd 0.9 |", "|---|---|---|"]
    for n in names:
        lines.append("| %s | %.1f dB | %.1f dB |" % (n, snr_at(pd[n], 0.5), snr_at(pd[n], 0.9)))
    lines.append("")

    # 4. the street scene
    tg = [(18.0, -6.0, 32.0), (42.5, 12.5, 30.0), (77.0, -22.0, 26.0), (120.0, 27.5, 22.0), (160.0, -14.0, 18.0),
          (25.0, 1.5, 20.0), (9.0, -1.0, 24.0), (60.0, 4.0, 19.0), (200.0, 18.0, 16.0)]
    lines += ["## 4. The street scene (seed 7)", "",
              "Targets (range m, speed m/s, SNR dB) and whether each is found; standing clutter "
              "(40 scatterers) and the leakage are there too.", "",
              "| target | board, notch 0 | board, notch 1 | float log, notch 1 |", "|---|---|---|---|"]
    fb0 = M.frame(x, dict(base, thr_d=t_b, thr_r=t_b))
    fb1 = M.frame(x, dict(base, thr_d=t_b, thr_r=t_b, notch=1))
    P = S.power(x)
    fl1 = S.cfar_float(P, a_log, a_log, log=True, notch=1)
    h0, h1, hl = S.hits(fb0["det"], tg), S.hits(fb1["det"], tg), S.hits(fl1, tg)
    for i, t in enumerate(tg):
        lines.append("| %g m, %+g m/s, %g dB | %s | %s | %s |" % (t[0], t[1], t[2], "yes" if h0[i] else "no",
                                                               "yes" if h1[i] else "no", "yes" if hl[i] else "no"))
    agree = int((fb1["det"] & fl1).sum())
    lines += ["", "Targets reported: board %d (notch 0: %d, most of the rest standing clutter at 0 m/s), "
              "float log %d, the same cells %d." % (int(fb1["det"].sum()), int(fb0["det"].sum()), int(fl1.sum()), agree),
              ""]
    # 5. the leakage (the street scene's 1500-step echo at 0.3 m, nearly DC): it must not clip the
    # range FFT, or the clipping spreads into the bins that share its butterflies (64, 128, 192 m).
    # The same frames through the earlier version's scaling (only the last 3 range stages halving)
    # and without the leakage, for comparison.
    nl = 30 if QUICK else 100
    lim = (1 << (M.WR - 1)) - 1
    lines += ["## 5. The leakage", "",
              "%d frames with one 24 dB target at 64, 128 or 192 m (the range bins that share the "
              "leakage's butterflies, so clipping lands on them), the street scene's leakage (1500 ADC "
              "steps at 0.3 m, nearly DC), notch 1. The same frames through the earlier version's range "
              "scaling (only the last 3 stages halving), and without the leakage:" % nl, "",
              "| range FFT | leakage | frames where it clipped | target found | other targets a frame |",
              "|---|---|---|---|---|"]
    rscale = M.RSCALE
    for name, sc, leak in (("last 4 stages halve (board)", rscale, 1500.0),
                           ("last 3 stages halve (earlier version)", 0b111000000, 1500.0),
                           ("last 4 stages halve (board)", rscale, 0.0)):
        lrng = np.random.default_rng(84)
        clipped, found, extra = 0, 0, 0
        M.RSCALE = sc
        orig = M.sat
        try:
            for _ in range(nl):
                R = lrng.choice([64.0, 128.0, 192.0]) + lrng.uniform(-0.4, 0.4)
                tgl = [(R, lrng.uniform(5, 25) * lrng.choice([-1, 1]), 24.0)]
                xl = S.scene(lrng, tgl, sigma=SIGMA, leak=1500.0) if leak else S.scene(lrng, tgl, sigma=SIGMA)
                xw = (np.asarray(xl, np.int64) * M.WIN_R + 4096) >> 13
                peak = []
                M.sat = lambda v, w: (peak.append(int(np.abs(v).max())) if w == M.WR else None, orig(v, w))[1]
                M.fft_sdf(xw, np.zeros_like(xw), M.WR, M.RSCALE, M.TW_R)
                M.sat = orig
                clipped += max(peak) > lim
                det = M.frame(xl, dict(base, thr_d=t_b, thr_r=t_b, notch=1))["det"]
                h = S.hits(det, tgl)[0]
                found += h
                extra += int(det.sum()) - h
        finally:
            M.sat = orig
            M.RSCALE = rscale
        lines.append("| %s | %s | %d | %d / %d | %.2f |" % (name, "yes" if leak else "no", clipped, found, nl, extra / nl))
    lines.append("")
    print("leakage %.0f s" % (time.time() - t0))

    lines.append("Run time %.0f s." % (time.time() - t0))
    open(os.path.join(HERE, "results.md"), "w").write("\n".join(lines) + "\n")
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, 2, figsize=(11, 4))
        for n in names:
            ax[0].plot(SNRS, pd[n], marker="o", label=n)
        ax[0].set_xlabel("target SNR (dB)")
        ax[0].set_ylabel("probability of detection")
        ax[0].set_title("Pd at %.0e false targets a cell" % PFA_GOAL)
        ax[0].grid(True)
        ax[0].legend()
        ax[1].semilogy([t / 256 * 3.0103 for t in sweep], [max(r, 1e-8) for r in rates], marker="o")
        ax[1].axhline(PFA_GOAL, color="grey", ls="--")
        ax[1].set_xlabel("threshold t (dB)")
        ax[1].set_ylabel("false targets a cell")
        ax[1].set_title("board, noise only")
        ax[1].grid(True)
        fig.tight_layout()
        fig.savefig(os.path.join(HERE, "results.png"), dpi=100)
    except ImportError:
        pass
    print("\n".join(lines))


if __name__ == "__main__":
    main()
