"""How well the stabilizer works, on clips with known shake (clips.py): the bit-exact hardware
model (vs_model.py) against a floating-point software reference built from OpenCV (corners +
pyramidal Lucas-Kanade + RANSAC similarity, the same smoothing filter, bilinear warp), and
against the same filter fed the true motion.

    python3 stab/model/evaluate.py [clip ...]      (all clips if none)

Measures, per clip:
  motion err   RMS error (pixels) of each frame's estimated motion, at the frame's corners
  jitter       how much the shown picture still shakes: the world position of the output's
               centre (pixels) and its roll (degrees) over time, minus a zero-phase smoothed
               (Gaussian, sigma 6 frames) copy of itself; RMS. The raw video's is the shake.
  ITF          inter-frame transformation fidelity: mean PSNR (dB) between consecutive output
               frames' luma, over the pixels inside both (higher = steadier)
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import clips          # noqa: E402
import vs_model as M  # noqa: E402

W, H = M.W, M.H
SIGMA = 6.0


# ---- floating-point software reference ----------------------------------------------------------
def ref_motion(prev, cur):
    """OpenCV: Shi-Tomasi corners, pyramidal LK, RANSAC similarity (2 px). (a, b, tx, ty) or None"""
    import cv2
    p0 = cv2.goodFeaturesToTrack(prev, maxCorners=200, qualityLevel=0.01, minDistance=10, blockSize=7)
    if p0 is None or len(p0) < 6:
        return None
    p1, st, _ = cv2.calcOpticalFlowPyrLK(prev, cur, p0, None, winSize=(21, 21), maxLevel=3)
    ok = st.ravel() == 1
    if ok.sum() < 6:
        return None
    c = np.array([W / 2, H / 2], np.float32)
    A, inl = cv2.estimateAffinePartial2D(p0[ok] - c, p1[ok] - c, method=cv2.RANSAC,
                                         ransacReprojThreshold=2.0, maxIters=2000, confidence=0.999)
    if A is None:
        return None
    return A[0, 0], A[1, 0], A[0, 2], A[1, 2]


class FloatSmoother:
    """vs_model.smooth_step in floating point (same alpha, beta, margins)"""

    def __init__(self, ash=4):
        self.a, self.b = 2.0 ** -ash, 2.0 ** -(2 * ash + 1)
        self.D = np.zeros(4)
        self.V = np.zeros(4)
        self.lim = np.array([M.MARGIN[0] / 16, M.MARGIN[1] / 16, M.MARGIN[2] / 65536, M.MARGIN[3] / 65536])

    def step(self, m):
        e = np.asarray(m, float) - self.D - self.V
        self.D = np.clip(self.a * e - e, -self.lim, self.lim)
        self.V = self.V + self.b * e
        return -self.D


def float_map(corr, zoom=True):
    """corr (tx, ty px, r, z) -> sampling map (2x2 A, t)"""
    zf = M.ZOOM_IN / 65536 if zoom else 1.0
    tx, ty, r, z = corr
    A = zf * np.array([[1 + z, -r], [r, 1 + z]])
    return A, np.array([tx, ty])


def fixed_map(coeffs):
    a00, a10, tx16, ty16 = coeffs
    return np.array([[a00, -a10], [a10, a00]]) / 65536.0, np.array([tx16, ty16]) / 65536.0


def float_warp(Y, A, t):
    import cv2
    Mx = np.zeros((2, 3))
    Mx[:, :2] = A
    Mx[:, 2] = t + np.array([W / 2, H / 2]) - A @ np.array([W / 2, H / 2])
    out = cv2.warpAffine(Y.astype(np.float32), Mx, (W, H), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP,
                         borderMode=cv2.BORDER_CONSTANT, borderValue=-1)
    return out


# ---- measures -----------------------------------------------------------------------------------
def gauss_smooth(x, sigma=SIGMA):
    n = len(x)
    r = int(3 * sigma)
    k = np.exp(-0.5 * (np.arange(-r, r + 1) / sigma) ** 2)
    out = np.empty_like(x)
    for i in range(n):
        lo, hi = max(0, i - r), min(n, i + r + 1)
        w = k[lo - i + r:hi - i + r]
        out[i] = (w[:, None] * x[lo:hi]).sum(0) / w.sum()
    return out


def view_path(cam, maps):
    """world position of the output's centre and its roll, per frame, for sampling maps (A, t)"""
    out = []
    for (cx, cy, th, s), (A, t) in zip(cam, maps):
        # frame point t -> world: c + R(-th) t / s; roll: -th + angle(A)
        c, sn = np.cos(-th) / s, np.sin(-th) / s
        wx = cx + c * t[0] - sn * t[1]
        wy = cy + sn * t[0] + c * t[1]
        out.append((wx, wy, np.rad2deg(np.arctan2(A[1, 0], A[0, 0]) - th)))
    return np.array(out)


def jitter(path, skip=10):
    hp = path - gauss_smooth(path)
    hp = hp[skip:-skip]
    return float(np.sqrt((hp[:, 0] ** 2 + hp[:, 1] ** 2).mean())), float(np.sqrt((hp[:, 2] ** 2).mean()))


def motion_err(est, true):
    corners = np.array([[-W / 2, -H / 2], [W / 2, -H / 2], [-W / 2, H / 2], [W / 2, H / 2]])
    errs = []
    for e, t in zip(est, true):
        if e is None:
            e = (1.0, 0.0, 0.0, 0.0)
        for x, y in corners:
            px = e[0] * x - e[1] * y + e[2] - (t[0] * x - t[1] * y + t[2])
            py = e[1] * x + e[0] * y + e[3] - (t[1] * x + t[0] * y + t[3])
            errs.append(px * px + py * py)
    return float(np.sqrt(np.mean(errs)))


def itf(frames, skip=10):
    """mean PSNR between consecutive frames, over pixels valid (>= 0) in both"""
    ps = []
    for a, b in zip(frames[skip:-1], frames[skip + 1:]):
        ok = (a >= 0) & (b >= 0)
        if ok.sum() < 1000:
            continue
        mse = np.mean((a[ok].astype(float) - b[ok].astype(float)) ** 2)
        ps.append(10 * np.log10(255 ** 2 / max(mse, 1e-6)))
    return float(np.mean(ps))


# ---- runs ---------------------------------------------------------------------------------------
def run_model(c, ash=4):
    st = M.Stabilizer()
    est, maps, outs, infos = [], [], [], []
    for k, (Y, C) in enumerate(zip(c["Y"], c["C"])):
        r = st.process(Y, C, ash=ash)
        infos.append(r)
        if k > 0:
            f = r["fit"]
            est.append(None if f is None else (f[0] / 65536, f[1] / 65536, f[2] / 16, f[3] / 16))
        A, t = fixed_map(r["coeffs"])
        maps.append((A, t))
        outs.append(float_warp(Y, A, t))
    return est, maps, outs, infos


def run_ref(c, ash=4, truth=False):
    import cv2
    sm = FloatSmoother(ash)
    est, maps, outs = [], [], []
    for k, Y in enumerate(c["Y"]):
        if k == 0:
            m = None
        elif truth:
            m = clips.true_motion(c["cam"], k)
        else:
            m = ref_motion(c["Y"][k - 1], Y)
        if k > 0:
            est.append(m)
        mv = (0, 0, 0, 0) if m is None else (m[2], m[3], m[1], m[0] - 1)
        corr = sm.step(mv)
        A, t = float_map(corr)
        maps.append((A, t))
        outs.append(float_warp(Y, A, t))
    return est, maps, outs


def evaluate(name, ash=4, verbose=True):
    c = clips.clip(name)
    true = [clips.true_motion(c["cam"], k) for k in range(1, len(c["Y"]))]
    raw_maps = [(np.eye(2), np.zeros(2))] * len(c["Y"])
    rows = {}
    rows["raw"] = dict(err=float("nan"), jit=jitter(view_path(c["cam"], raw_maps)),
                       itf=itf([Y.astype(np.float32) for Y in c["Y"]]))
    est, maps, outs, infos = run_model(c, ash)
    rows["hw model"] = dict(err=motion_err(est, true), jit=jitter(view_path(c["cam"], maps)), itf=itf(outs),
                            inl=np.mean([r["ninl"] for r in infos[1:]]),
                            nm=np.mean([len(r["matches"]) for r in infos[1:]]),
                            fails=sum(1 for r in infos[1:] if not r["ok"]))
    est, maps, outs = run_ref(c, ash)
    rows["opencv"] = dict(err=motion_err(est, true), jit=jitter(view_path(c["cam"], maps)), itf=itf(outs))
    est, maps, outs = run_ref(c, ash, truth=True)
    rows["true motion"] = dict(err=0.0, jit=jitter(view_path(c["cam"], maps)), itf=itf(outs))
    if verbose:
        print("%-8s %-12s %9s %9s %9s %8s" % ("clip", "", "motion", "jitter", "jitter", "ITF"))
        print("%-8s %-12s %9s %9s %9s %8s" % ("", "", "err px", "px", "deg", "dB"))
        for k, v in rows.items():
            extra = ""
            if "inl" in v:
                extra = "  matches %.1f inliers %.1f fails %d" % (v["nm"], v["inl"], v["fails"])
            print("%-8s %-12s %9.3f %9.3f %9.3f %8.2f%s" % (name, k, v["err"], v["jit"][0], v["jit"][1], v["itf"], extra))
    return rows


if __name__ == "__main__":
    names = sys.argv[1:] or list(clips.SPECS)
    for n in names:
        evaluate(n)
