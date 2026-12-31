"""How good the board's reconstruction is, on simulated scans (the board = ct_model.Board, bit exact):

  1. accuracy: noiseless scans, the board vs float filtered backprojection of the same counts vs
     scikit-image's iradon vs the phantom
  2. dose: noise (HU standard deviation in the brain) against the air photon count, Ram-Lak and Hann
  3. filters: resolution (contrast of the 1.5 / 2 / 3 pixel rods) against noise for each window
  4. views: error against the phantom for 30 .. 720 views (streaks when there are few)
  5. calibration: the air scan corrects each detector's gain; without it, rings
  6. metal: steel hip implants starve the detectors behind them of photons: streaks

    python3 evaluate.py            (make -C ct eval, ~1 min) -> results.md, results.png
"""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import ct_model as M   # noqa: E402
import ct_scene as S   # noqa: E402

X = np.arange(M.NI) - (M.NI - 1) / 2
XX, YY = np.meshgrid(X, -X)


def disc(x0, y0, r):
    return np.hypot(XX - x0, YY - y0) < r


BODY = disc(0, 0, 105)


def board(dgs, filt=0):
    b = M.Board()
    b.set_cfg(dict(M.CFG_DEF, filt=filt))
    for dg in dgs:
        b.feed(dg)
    return b.mu()


def run(ph, views=360, i0=S.I0, filt=0, noise=True, seed=1, gain_sd=S.GAIN_SD, air="cal", arc=180.0):
    sc = S.Scanner(seed, i0=i0, gain_sd=gain_sd)
    th, c = sc.scan(ph, views, noise=noise, arc=arc)
    if air == "cal":
        a = sc.air() if noise else np.rint(sc.i0 * sc.gain).astype(np.int64)
    else:                                      # an ideal detector's air count: no gain correction
        a = np.full(M.ND, int(round(i0)))
    return board(S.datagrams(th, c, air=a), filt), th, c, a


def rms(a, b, m):
    return float(np.sqrt(np.mean((S.hu(a) - S.hu(b))[m] ** 2)))


def main(out_md=os.path.join(HERE, "results.md"), out_png=os.path.join(HERE, "results.png")):
    L = ["# CT scanner: results (ct/model/evaluate.py)", "",
         "The board's image is ct_model.Board's (the RTL matches it bit for bit, ct/dv/test_core.py).",
         "Units: HU (water 0, air -1000), 1 pixel = 1 detector width = 1 mm, water mu 0.0192 / mm.", ""]
    figs = {}

    # 1. accuracy
    L += ["## 1. Accuracy (noiseless, 360 views over 180 degrees, Ram-Lak)", "",
          "| phantom | board vs float FBP | board vs scikit-image | float FBP vs phantom |", "|---|---|---|---|"]
    try:
        from skimage.transform import iradon
    except ImportError:
        iradon = None
    for name in ["head", "chest", "bars", "hip"]:
        ph = S.PHANTOMS[name]()
        mu, th, c, a = run(ph, noise=False)
        p = np.log(a)[None, :] - np.log(np.maximum(c, 1))
        ref = M.fbp_float(p, th)
        gt = S.image(ph)
        sk = "-"
        if iradon is not None:
            s = iradon(((p[:, :-1] + p[:, 1:]) / 2).T, theta=np.degrees(th), filter_name="ramp", output_size=255,
                       circle=True)
            m4 = (mu[:-1, :-1] + mu[1:, :-1] + mu[:-1, 1:] + mu[1:, 1:]) / 4
            sk = "%.2f" % rms(m4, s, BODY[:-1, :-1])
        L.append("| %s | %.2f | %s | %.1f |" % (name, rms(mu, ref, BODY), sk, rms(ref, gt, BODY)))
        if name == "head":
            figs["phantom (head)"] = (gt, 400, 40)
            figs["board, noiseless"] = (mu, 400, 40)
    L += ["", "The board's fixed point (16-bit log, 25-bit FFTs, 18-bit filtered views, 8-bit interpolation, "
          "27-bit sums) costs under 1 HU rms; filtered backprojection itself (edges, partial volume) costs "
          "far more against the phantom. scikit-image's iradon, an independent implementation, agrees to a "
          "few HU (its sinogram had to be resampled by half a detector: it centres the detectors at n/2).", ""]

    # 2. dose
    brain = disc(-40, -40, 12) | disc(40, -40, 12)
    L += ["## 2. Dose and noise (head, 360 views; brain ROIs)", "",
          "| air photons a detector | Ram-Lak sd (HU) | Hann sd (HU) | Ram-Lak sd x sqrt(photons / 60000) |",
          "|---|---|---|---|"]
    for i0 in [1000, 4000, 15000, 60000]:
        sds = []
        for f in (0, 3):
            mu, *_ = run(S.head(), i0=i0, filt=f, seed=5)
            sds.append(float(S.hu(mu)[brain].std()))
        L.append("| %d | %.1f | %.1f | %.1f |" % (i0, sds[0], sds[1], sds[0] * np.sqrt(i0 / 60000)))
        if i0 == 4000:
            figs["low dose (4000), Ram-Lak"] = (run(S.head(), i0=i0, filt=0, seed=5)[0], 400, 40)
            figs["low dose (4000), Hann"] = (run(S.head(), i0=i0, filt=3, seed=5)[0], 400, 40)
    L += ["", "Noise goes as 1 / sqrt(dose) (the last column stays put): a quarter of the dose doubles it. "
          "The Hann window cuts the noise about in half at the cost of sharpness (section 3).", ""]

    # 3. filters: resolution vs noise
    L += ["## 3. Filters: resolution against noise (bars phantom, 360 views)", "",
          "| window | rods 1.5 px | rods 2 px | rods 3 px | noise sd (HU) at 60000 |", "|---|---|---|---|---|"]
    for f, nm in enumerate(M.FILTERS):
        mu, *_ = run(S.bars(), noise=False, filt=f)
        hu = S.hu(mu)
        mods = []
        for row, d in enumerate([1.5, 2.0, 3.0]):
            y = 70 - 22 * row
            yi = int(round(127.5 - y))
            xs = [int(round(127.5 + (-60 + 2 * d * j))) for j in range(5)]
            mid = [int(round(127.5 + (-60 + 2 * d * j + d))) for j in range(4)]
            mods.append((hu[yi, xs].mean() - hu[yi, mid].mean()) / 1000)
        mun, *_ = run(S.bars(), filt=f, seed=7)
        sd = float(S.hu(mun)[disc(0, 10, 15)].std())
        L.append("| %s | %.2f | %.2f | %.2f | %.1f |" % (nm, mods[0], mods[1], mods[2], sd))
    L += ["", "Rod contrast is peak minus gap over the rods' true 1000 HU. Ram-Lak keeps the most detail and "
          "the most noise; Shepp-Logan, cosine and Hann trade detail for less noise in that order.", ""]

    # 4. views
    L += ["## 4. Number of views (head, noiseless, Ram-Lak)", "", "| views | rms error vs phantom (HU) |", "|---|---|"]
    gt = S.image(S.head())
    for v in [30, 60, 120, 240, 360, 720]:
        mu, *_ = run(S.head(), views=v, noise=False)
        L.append("| %d | %.1f |" % (v, rms(mu, gt, BODY)))
        if v == 60:
            figs["60 views: streaks"] = (mu, 400, 40)
    L += ["", "From about 120 views on, the error is filtered backprojection's own (edges, partial volume); "
          "below that, streaks fan out from the skull's edges (the textbook full sampling, pi/2 x 256 ~ 400 "
          "views, matters for the finest detail, not for this phantom's smooth insides).", ""]

    # 5. calibration
    mu_c, *_ = run(S.head(), noise=False, gain_sd=0.03)
    mu_n, *_ = run(S.head(), noise=False, gain_sd=0.03, air="ideal")
    mu_0, *_ = run(S.head(), noise=False, gain_sd=0.0)
    L += ["## 5. Air calibration (head, noiseless, detector gains spread 3 %)", "",
          "| air scan | rms vs perfect detectors (HU) |", "|---|---|",
          "| the detectors' own (the board's L(air)) | %.2f |" % rms(mu_c, mu_0, BODY),
          "| none (one count for all) | %.1f |" % rms(mu_n, mu_0, BODY), "",
          "Each uncorrected detector adds the same error to every view, which backprojects into a ring "
          "about the centre at that detector's radius.", ""]
    figs["no air calibration: rings"] = (mu_n, 400, 40)

    # 6. metal
    mu_m, *_ = run(S.hip(), seed=9)
    nometal = [e if e[5] < 10000 else (e[0], e[1], e[2], e[3], e[4], 0) for e in S.hip()]
    mu_s, *_ = run(nometal, seed=9)
    soft = disc(0, 40, 15) | disc(0, -40, 15)
    L += ["## 6. Metal (hip implants, steel +20000 HU)", "",
          "| | soft tissue rms vs no metal (HU) |", "|---|---|",
          "| with the implants | %.0f |" % rms(mu_m, mu_s, soft), "",
          "Behind the steel almost no photons arrive (a count of 0 is taken as 1: the log saturates), so "
          "those line integrals are wrong and noisy, and the filter spreads the error along their lines: "
          "dark and bright streaks between the implants. Real scanners fill those lines in before filtering "
          "(metal artefact reduction), which this design does not do.", ""]
    figs["metal implants: streaks"] = (mu_m, 600, 50)

    open(out_md, "w").write("\n".join(L) + "\n")
    print("\n".join(L))
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        n = len(figs)
        fig, ax = plt.subplots(2, (n + 1) // 2, figsize=(3.2 * ((n + 1) // 2), 6.8))
        for a, (t, (mu, w, l)) in zip(ax.flat, figs.items()):
            a.imshow(np.clip((S.hu(mu) - (l - w / 2)) / w, 0, 1), cmap="gray", vmin=0, vmax=1)
            a.set_title(t, fontsize=9)
            a.axis("off")
        for a in list(ax.flat)[n:]:
            a.axis("off")
        fig.tight_layout()
        fig.savefig(out_png, dpi=110)
        print("wrote", out_png)
    except ImportError:
        print("(no matplotlib: no picture)")


if __name__ == "__main__":
    main()
