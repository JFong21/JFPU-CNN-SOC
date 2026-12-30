"""Accuracy of the stereo depth engine (the bit-exact model = the hardware) against ground truth,
next to OpenCV's matchers run on the same grey pictures at the same size.

    python3 evaluate.py            the test table (writes results.md next to this file)
    python3 evaluate.py --tune     the settings grids on the tuning sets (ours and OpenCV's)

Data (stereo/data/fetch.sh; nothing of it is committed):
  Middlebury 2001 + 2003 (Scharstein & Szeliski), from OpenCV's own test data on GitHub:
    tuning: sawtooth, poster, bull, barn2      test: tsukuba, venus, teddy, cones
  KITTI 2015 stereo training set (Menze & Geiger, CC BY-NC-SA 3.0), 200 pairs with LIDAR
    ground truth: pairs 0-39 tune, 40-199 test. Shrunk 4x (310 x 93) to fit the board's
    320 x 240 frame and its 64 disparities; scored at full size (disparity x 4) with KITTI's D1.
Every setting (our P1/P2 presets, OpenCV's block size, penalties, uniqueness and speckle filter)
was chosen on the tuning sets only; the test sets chose nothing.

Metrics:
  Middlebury  bad 1.0: % of pixels with ground truth whose disparity is off by more than 1 px.
              non-occluded (seen by both cameras; occlusion found by warping the ground truth to
              the right view) and all. Middlebury's own masks aren't in the copy we can reach.
  KITTI       D1: % of pixels with LIDAR ground truth off by more than 3 px and 5 %, all / non-
              occluded (disp_occ_0 / disp_noc_0).
  Two ways for pixels a matcher leaves out (ours: failed the left-right check; OpenCV: same,
  plus uniqueness and speckle filters): counted as wrong ("raw", with the density), or filled
  from the nearer-depth valid neighbour on the row, as KITTI's devkit does ("filled").
"""
import argparse
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
DATA = os.path.join(ROOT, "data")
sys.path.insert(0, HERE)
import sd_model as M   # noqa: E402

MB_SCALE = {"tsukuba": 16, "venus": 8, "teddy": 4, "cones": 4, "sawtooth": 8, "poster": 8, "bull": 8, "barn2": 8}
MB_TUNE = ["sawtooth", "poster", "bull", "barn2"]
MB_TEST = ["tsukuba", "venus", "teddy", "cones"]
KITTI_TUNE = list(range(0, 40))
KITTI_TEST = list(range(40, 200))


def grey(path):
    from PIL import Image
    return np.asarray(Image.open(path).convert("L"))


# ---- data ------------------------------------------------------------------------------------
def mb_load(s):
    from PIL import Image
    d = os.path.join(DATA, "mb", s)
    g = np.asarray(Image.open(os.path.join(d, "disp2.png")).convert("L")).astype(np.float64) / MB_SCALE[s]
    return grey(os.path.join(d, "im2.png")), grey(os.path.join(d, "im6.png")), g


def mb_occluded(g):
    """left pixels the right camera can't see: warp the ground truth right, nearest wins"""
    h, w = g.shape
    occ = np.zeros((h, w), bool)
    for y in range(h):
        xr = np.round(np.arange(w) - g[y]).astype(int)
        zb = np.full(w, -1.0)
        ok = (g[y] > 0) & (xr >= 0) & (xr < w)
        np.maximum.at(zb, xr[ok], g[y][ok])
        occ[y] = (g[y] > 0) & (~ok | (zb[np.clip(xr, 0, w - 1)] > g[y] + 1))
    return occ


def kitti_load(i):
    import cv2
    k = os.path.join(DATA, "kitti", "training")
    f = "%06d_10.png" % i
    L = cv2.imread(os.path.join(k, "image_2", f), cv2.IMREAD_GRAYSCALE)
    R = cv2.imread(os.path.join(k, "image_3", f), cv2.IMREAD_GRAYSCALE)
    g = cv2.imread(os.path.join(k, "disp_occ_0", f), cv2.IMREAD_UNCHANGED).astype(np.float64) / 256
    gn = cv2.imread(os.path.join(k, "disp_noc_0", f), cv2.IMREAD_UNCHANGED).astype(np.float64) / 256
    return L, R, g, gn


def shrink4(img):
    import cv2
    h, w = img.shape
    return cv2.resize(img, (w // 4, h // 4), interpolation=cv2.INTER_AREA)


def grow4(d, shape):
    """a quarter-size map back to full size (disparity x 4), edge rows/columns repeated"""
    h, w = shape
    u = np.repeat(np.repeat(np.asarray(d, np.float64), 4, 0), 4, 1) * 4
    u = np.pad(u, ((0, max(0, h - u.shape[0])), (0, max(0, w - u.shape[1]))), mode="edge")
    return u[:h, :w]


def fill(d, v):
    """invalid pixels take the smaller (farther) of the nearest valid disparities left and right"""
    d = np.asarray(d, np.float64).copy()
    h, w = d.shape
    for y in range(h):
        idx = np.where(v[y])[0]
        if len(idx) == 0:
            d[y] = 0
            continue
        lft = np.full(w, -1)
        lft[idx] = idx
        lft = np.maximum.accumulate(lft)
        rgt = np.full(w, w)
        rgt[idx] = idx
        rgt = np.minimum.accumulate(rgt[::-1])[::-1]
        dl = np.where(lft >= 0, d[y, np.clip(lft, 0, w - 1)], np.inf)
        dr = np.where(rgt < w, d[y, np.clip(rgt, 0, w - 1)], np.inf)
        d[y] = np.where(v[y], d[y], np.minimum(dl, dr))
    return d


# ---- matchers ----------------------------------------------------------------------------------
def ours(preset=0, med=True):
    def f(L, R):
        p1, p2 = M.PRESETS[preset] if isinstance(preset, int) else preset
        d4, v = M.match(L, R, p1, p2, med=med)
        return d4 / 4.0, v
    return f


def opencv(kind="sgbm", bs=5, k1=8, k2=32, uniq=10, speckle=True):
    import cv2

    def f(L, R):
        if kind == "bm":
            m = cv2.StereoBM_create(numDisparities=M.D, blockSize=bs)
            m.setUniquenessRatio(uniq)
            if speckle:
                m.setSpeckleWindowSize(100)
                m.setSpeckleRange(2)
            m.setDisp12MaxDiff(1)
        else:
            mode = {"sgbm": cv2.STEREO_SGBM_MODE_SGBM, "hh": cv2.STEREO_SGBM_MODE_HH}[kind]
            m = cv2.StereoSGBM_create(0, M.D, bs, P1=k1 * bs * bs, P2=k2 * bs * bs, disp12MaxDiff=1,
                                      uniquenessRatio=uniq, speckleWindowSize=100 if speckle else 0,
                                      speckleRange=2, mode=mode)
        d = m.compute(L, R).astype(np.float64) / 16
        return d, d >= 0
    return f


# ---- scoring -------------------------------------------------------------------------------------
_mb_cache, _k_cache = {}, {}


def mb_score(fn, sets, crop=None, x0=0):
    """mean over sets of (bad1 nonocc raw, bad1 all raw, density %, bad1 nonocc filled, bad1 all filled);
    x0: score only columns x >= x0 (the matchers still see the whole picture)"""
    out = []
    for s in sets:
        if s not in _mb_cache:
            L, R, g = mb_load(s)
            _mb_cache[s] = (L, R, g, mb_occluded(g))
        L, R, g, occ = _mb_cache[s]
        if crop:
            h, w = g.shape
            y0, x0 = (h - crop[1]) // 2, (w - crop[0]) // 2
            sl = (slice(y0, y0 + crop[1]), slice(x0, x0 + crop[0]))
            L, R, g, occ = L[sl], R[sl], g[sl], occ[sl]
        d, v = fn(L, R)
        m = g > 0
        m[:, :x0] = False
        no = m & ~occ
        err = np.abs(d - g) > 1
        bad = err | ~v
        ferr = np.abs(fill(d, v) - g) > 1
        out.append((100 * bad[no].mean(), 100 * bad[m].mean(), 100 * v[m].mean(),
                    100 * ferr[no].mean(), 100 * ferr[m].mean()))
    return np.array(out)


def kitti_score(fn, ids, x0=0):
    """mean over pairs of (D1 all raw, D1 noc raw, density %, D1 all filled, D1 noc filled);
    x0: score only columns x >= x0 of the shrunk picture (x >= 4 x0 at full size)"""
    out = []
    for i in ids:
        if i not in _k_cache:
            L, R, g, gn = kitti_load(i)
            _k_cache[i] = (L, R, g, gn, shrink4(L), shrink4(R))
        L, R, g, gn, Lq, Rq = _k_cache[i]
        d, v = fn(Lq, Rq)
        df = fill(d, v)
        du, vu, dfu = grow4(d, g.shape), grow4(v, g.shape) > 0, grow4(df, g.shape)
        r = []
        for gt in (g, gn):
            m = gt > 0
            m[:, :4 * x0] = False
            e = np.abs(du - gt)
            bad = ((e > 3) & (e > 0.05 * gt)) | ~vu
            ef = np.abs(dfu - gt)
            badf = (ef > 3) & (ef > 0.05 * gt)
            r.append((100 * bad[m].mean(), 100 * vu[m].mean(), 100 * badf[m].mean()))
        out.append((r[0][0], r[1][0], r[0][1], r[0][2], r[1][2]))
    return np.array(out)


# ---- tuning --------------------------------------------------------------------------------------
def tune():
    print("ours: P1/P2 on the tuning sets (median on). Middlebury bad1 nonocc raw/filled, KITTI D1 raw/filled")
    for p1, p2 in [(2, 24), (4, 32), (4, 48), (6, 48), (6, 64), (8, 48), (8, 64), (8, 96), (12, 96), (16, 120),
                   (16, 160), (24, 160)]:
        if M.CMAX + p2 >= 256:
            continue
        a = mb_score(ours((p1, p2)), MB_TUNE).mean(0)
        b = kitti_score(ours((p1, p2)), KITTI_TUNE).mean(0)
        print("  P1 %2d P2 %3d   MB %5.2f / %5.2f   KITTI %5.2f / %5.2f" % (p1, p2, a[0], a[3], b[0], b[3]), flush=True)
    print("OpenCV: block size, P1/P2 factors, uniqueness, speckle filter (score = MB filled + KITTI filled)")
    best = {}
    for kind in ("bm", "sgbm", "hh"):
        for bs in ((5, 7, 9, 11, 15) if kind == "bm" else (3, 5, 7)):
            for k1, k2 in (((8, 32),) if kind == "bm" else ((2, 16), (4, 32), (8, 32), (8, 64))):
                for uniq in (5, 10, 15):
                    for sp in (False, True):
                        fn = opencv(kind, bs, k1, k2, uniq, sp)
                        a = mb_score(fn, MB_TUNE).mean(0)
                        b = kitti_score(fn, KITTI_TUNE).mean(0)
                        sc = a[3] + b[3]
                        print("  %-4s bs %2d k %d/%2d uniq %2d speckle %d   MB %5.2f / %5.2f   KITTI %5.2f / %5.2f"
                              % (kind, bs, k1, k2, uniq, sp, a[0], a[3], b[0], b[3]), flush=True)
                        if kind not in best or sc < best[kind][0]:
                            best[kind] = (sc, (kind, bs, k1, k2, uniq, sp))
    for k, v in best.items():
        print("best %s: %s" % (k, v))


# OpenCV settings chosen by tune() (score = Middlebury filled + KITTI filled on the tuning sets)
CV_BEST = {
    "bm": ("bm", 7, 8, 32, 15, False),
    "sgbm": ("sgbm", 5, 2, 16, 5, True),
    "hh": ("hh", 3, 8, 32, 10, True),
}


def table():
    rows = [("this engine, preset 0 (P1 4, P2 32) = the hardware's default", ours(0)),
            ("this engine, preset 1 (P1 8, P2 48)", ours(1)),
            ("this engine, preset 2 (P1 16, P2 120)", ours(2)),
            ("this engine, preset 3 (P1 2, P2 24)", ours(3)),
            ("this engine, preset 0 without the median stage", ours(0, med=False)),
            ("OpenCV StereoSGBM (5 paths), tuned", opencv(*CV_BEST["sgbm"])),
            ("OpenCV StereoSGBM MODE_HH (8 paths, 2 passes), tuned", opencv(*CV_BEST["hh"])),
            ("OpenCV StereoBM (block matching), tuned", opencv(*CV_BEST["bm"]))]
    lines = []

    def out(s=""):
        print(s, flush=True)
        lines.append(s)
    out("# Stereo depth engine: accuracy")
    out()
    out("Generated by `python3 stereo/model/evaluate.py`. Test sets only (no setting was chosen on them).")
    out("Raw = pixels a matcher leaves out count as wrong; filled = filled from the farther valid neighbour.")
    out("Read the last table too: over the whole picture this engine wins mostly because OpenCV leaves the")
    out("leftmost 64 columns empty; elsewhere OpenCV's SGBM is better on Middlebury and level on KITTI.")
    out()
    out("## Middlebury 2001/2003 (bad 1.0 %, full size, 64 disparities)")
    out()
    out("| matcher | non-occ raw | all raw | density | non-occ filled | all filled |")
    out("|---|---|---|---|---|---|")
    res = {}
    for name, fn in rows:
        r = mb_score(fn, MB_TEST).mean(0)
        res[name] = r
        out("| %s | %.2f | %.2f | %.1f %% | %.2f | %.2f |" % (name, r[0], r[1], r[2], r[3], r[4]))
    out()
    out("Per picture, preset 0 (non-occ raw / filled):")
    out()
    out("| | " + " | ".join(MB_TEST) + " |")
    out("|---|" + "---|" * len(MB_TEST))
    for name, fn in [rows[0], rows[5], rows[6], rows[7]]:
        r = mb_score(fn, MB_TEST)
        out("| %s | " % name.replace(", tuned", "").split(" = ")[0] + " | ".join("%.2f / %.2f" % (a[0], a[3]) for a in r) + " |")
    out()
    out("## Middlebury at the board's size (320 x 240 centre crops)")
    out()
    out("| matcher | non-occ raw | density | non-occ filled |")
    out("|---|---|---|---|")
    for name, fn in [rows[0], rows[5], rows[6], rows[7]]:
        r = mb_score(fn, MB_TEST, crop=(M.W, M.H)).mean(0)
        out("| %s | %.2f | %.1f %% | %.2f |" % (name, r[0], r[2], r[3]))
    out()
    out("## KITTI 2015 training pairs 40-199 (D1 %, shrunk 4x to 310 x 93, scored at full size)")
    out()
    out("| matcher | D1 all raw | D1 noc raw | density | D1 all filled | D1 noc filled |")
    out("|---|---|---|---|---|---|")
    for name, fn in rows:
        r = kitti_score(fn, KITTI_TEST).mean(0)
        out("| %s | %.2f | %.2f | %.1f %% | %.2f | %.2f |" % (name, r[0], r[1], r[2], r[3], r[4]))
    out()
    out("## Without the left 64 columns")
    out()
    out("OpenCV's matchers give no answer at all in the leftmost %d columns (x < numDisparities), so" % M.D)
    out("in the tables above those pixels count as wrong (raw) or get filled from the right. This engine")
    out("does answer there (with the disparities that fit, d <= x). Scoring only x >= %d (x >= %d at" % (M.D, 4 * M.D))
    out("KITTI's full size) compares the matching itself:")
    out()
    out("| matcher | MB non-occ raw | MB density | MB non-occ filled | KITTI D1-all raw | KITTI density | KITTI D1-all filled |")
    out("|---|---|---|---|---|---|---|")
    for name, fn in [rows[0], rows[1], rows[5], rows[6], rows[7]]:
        a = mb_score(fn, MB_TEST, x0=M.D).mean(0)
        b = kitti_score(fn, KITTI_TEST, x0=M.D).mean(0)
        out("| %s | %.2f | %.1f %% | %.2f | %.2f | %.1f %% | %.2f |" % (name, a[0], a[2], a[3], b[0], b[2], b[3]))
    out()
    out("OpenCV's settings were tuned for the filled score. Tuned for the raw score instead (same grid plus")
    out("uniqueness 0), its test results barely move (SGBM_HH Middlebury non-occ raw 15.52, KITTI D1-all raw")
    out("26.94): its missing pixels are the left band, not its filters.")
    open(os.path.join(HERE, "results.md"), "w").write("\n".join(lines) + "\n")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--tune", action="store_true")
    a = ap.parse_args()
    t = time.time()
    tune() if a.tune else table()
    print("(%.0f s)" % (time.time() - t))
