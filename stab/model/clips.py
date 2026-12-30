"""Test clips with known camera shake, for the stabilizer's tests and measurements.

A clip is rendered from a still "world" picture through a moving virtual camera, so the true
camera path is known exactly. Frame k shows world point w at frame position (centred pixels)
    q = s_k R(th_k) (w - c_k)
with c_k the camera's centre in the world, th_k its roll and s_k its zoom. Each path is an
intended motion (still, a pan, a slow turn) plus shake (a few sinusoids between 1 and 8 Hz and
some white jitter), at 30 frames a second. Some clips add moving objects (outliers for the
motion fit) and sensor noise.

    clip(name) -> dict(Y=[...], C=[...], rgb=[...], cam=[(cx, cy, th, s)], intended=[...])

Frames are cached in stab/dv/build/clips/<name>.npz.
"""
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
CACHE = os.path.join(os.path.dirname(HERE), "dv", "build", "clips")
W, H = 320, 240
FPS = 30.0


def rgb_to_ycc420(rgb):
    """JFIF (full-range) RGB -> Y (HxW uint8) and C (H/2 x W/2 x 2: Cb, Cr, each the rounded mean
    of a 2x2 block): what the PC sends (stab/host/vs_send.py uses this)"""
    f = rgb.astype(np.float64)
    r, g, b = f[..., 0], f[..., 1], f[..., 2]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    cb = 128 - 0.168736 * r - 0.331264 * g + 0.5 * b
    cr = 128 + 0.5 * r - 0.418688 * g - 0.081312 * b
    Y = np.clip(np.rint(y), 0, 255).astype(np.uint8)
    cbq = np.clip(np.rint(cb), 0, 255).astype(np.int64)
    crq = np.clip(np.rint(cr), 0, 255).astype(np.int64)
    sub = lambda c: ((c[0::2, 0::2] + c[0::2, 1::2] + c[1::2, 0::2] + c[1::2, 1::2] + 2) >> 2)
    C = np.stack([sub(cbq), sub(crq)], -1).astype(np.uint8)
    return Y, C


def world(name):
    """a big still picture (float32 RGB) from scikit-image's sample data"""
    import cv2
    from skimage import data
    if name == "city":
        parts = [data.coffee(), data.rocket(), data.chelsea(), data.astronaut()]
        hh = 540
        parts = [cv2.resize(p, (int(p.shape[1] * hh / p.shape[0]), hh), interpolation=cv2.INTER_CUBIC) for p in parts]
        img = np.concatenate(parts, 1)
    elif name == "astro":
        img = cv2.resize(data.astronaut(), (900, 900), interpolation=cv2.INTER_CUBIC)
    elif name == "coffee":
        img = cv2.resize(data.coffee(), (1050, 700), interpolation=cv2.INTER_CUBIC)
    elif name == "hubble":
        img = data.hubble_deep_field()
    elif name == "retina":
        img = data.retina()[200:1200, 200:1200]       # smooth, low contrast: few strong corners
    else:
        raise ValueError(name)
    return img.astype(np.float32)


def shake(rng, n, amp, freqs=(1.1, 2.3, 4.7, 7.9), weights=(1.0, 0.7, 0.45, 0.25), jitter=0.12):
    t = np.arange(n) / FPS
    s = np.zeros(n)
    for f, w in zip(freqs, weights):
        f = f * rng.uniform(0.85, 1.15)
        s += w * np.sin(2 * np.pi * f * t + rng.uniform(0, 2 * np.pi))
    s += jitter * rng.standard_normal(n)
    return amp * s / np.sqrt(np.sum(np.square(weights)) / 2)


SPECS = {
    # name: world, frames, pan px/frame (x, y), turn deg/frame, shake px rms, shake deg rms,
    #       zoom shake, movers, noise sigma
    "still":   dict(world="astro",  n=120, pan=(0.0, 0.0), turn=0.0,  sh=4.0, rot=0.5, zs=0.0,   movers=0, noise=1.5),
    "pan":     dict(world="city",   n=150, pan=(2.5, 0.0), turn=0.0,  sh=4.0, rot=0.5, zs=0.0,   movers=0, noise=1.5),
    "movers":  dict(world="coffee", n=120, pan=(0.8, 0.3), turn=0.0,  sh=4.0, rot=0.5, zs=0.0,   movers=3, noise=1.5),
    "rough":   dict(world="astro",  n=120, pan=(0.0, 0.5), turn=0.03, sh=7.0, rot=1.0, zs=0.006, movers=0, noise=2.0),
    "dark":    dict(world="hubble", n=90,  pan=(1.0, 0.0), turn=0.0,  sh=3.0, rot=0.3, zs=0.0,   movers=0, noise=3.0),
    # added in review, not used to tune anything: a smooth, low-contrast picture (weak corners)
    "lowcon":  dict(world="retina", n=90,  pan=(0.0, 0.0), turn=0.0,  sh=4.0, rot=0.5, zs=0.0,   movers=0, noise=3.0),
}


def camera_path(spec, seed):
    rng = np.random.default_rng(seed)
    n = spec["n"]
    k = np.arange(n)
    ix = spec["pan"][0] * k
    iy = spec["pan"][1] * k
    ith = np.deg2rad(spec["turn"]) * k
    sx = shake(rng, n, spec["sh"])
    sy = shake(rng, n, spec["sh"] * 0.8)
    sth = shake(rng, n, np.deg2rad(spec["rot"]))
    ss = 1.0 + shake(rng, n, spec["zs"])
    return ([(ix[i] + sx[i], iy[i] + sy[i], ith[i] + sth[i], ss[i]) for i in range(n)],
            [(ix[i], iy[i], ith[i], 1.0) for i in range(n)])


def render(img, cam, origin):
    """frame for camera (cx, cy, th, s): w = c + R(-th) q / s, q centred frame pixels"""
    import cv2
    cx, cy, th, s = cam
    c, sn = np.cos(-th) / s, np.sin(-th) / s
    wx, wy = origin[0] + cx, origin[1] + cy
    # world = M @ [x, y, 1] with x, y absolute frame pixels
    M = np.array([[c, -sn, wx - c * (W / 2) + sn * (H / 2)],
                  [sn, c, wy - sn * (W / 2) - c * (H / 2)]], np.float64)
    return cv2.warpAffine(img, M, (W, H), flags=cv2.INTER_CUBIC | cv2.WARP_INVERSE_MAP,
                          borderMode=cv2.BORDER_REFLECT)


def movers(img, k, n_mov, seed):
    """paint moving textured blocks into a copy of the world (they move on their own)"""
    if n_mov == 0:
        return img
    import cv2
    out = img.copy()
    rng = np.random.default_rng(seed + 99)
    from skimage import data
    tex = cv2.resize(data.chelsea(), (90, 70)).astype(np.float32)
    for m in range(n_mov):
        x0, y0 = rng.uniform(0.2, 0.6) * img.shape[1], rng.uniform(0.3, 0.6) * img.shape[0]
        vx, vy = rng.uniform(-6, 6), rng.uniform(-3, 3)
        x, y = int(x0 + vx * k), int(y0 + vy * k)
        x = x % (img.shape[1] - 100)
        y = y % (img.shape[0] - 80)
        out[y:y + 70, x:x + 90] = tex[:, :, :] * (0.6 + 0.2 * m)
    return out


def clip(name, seed=1):
    os.makedirs(CACHE, exist_ok=True)
    path = os.path.join(CACHE, "%s_%d.npz" % (name, seed))
    spec = SPECS[name]
    cam, intended = camera_path(spec, seed)
    if os.path.exists(path):
        z = np.load(path)
        return dict(Y=list(z["Y"]), C=list(z["C"]), rgb=list(z["rgb"]), cam=cam, intended=intended)
    img = world(spec["world"])
    # start the camera where the whole path stays inside the world
    xs = [c[0] for c in cam]
    ys = [c[1] for c in cam]
    origin = ((img.shape[1] - (max(xs) + min(xs))) / 2, (img.shape[0] - (max(ys) + min(ys))) / 2)
    rng = np.random.default_rng(seed + 7)
    Ys, Cs, rgbs = [], [], []
    for k in range(spec["n"]):
        fr = render(movers(img, k, spec["movers"], seed), cam[k], origin)
        fr = fr + rng.normal(0, spec["noise"], fr.shape)
        fr = np.clip(np.rint(fr), 0, 255).astype(np.uint8)
        Y, C = rgb_to_ycc420(fr)
        Ys.append(Y); Cs.append(C); rgbs.append(fr)
    np.savez_compressed(path, Y=np.array(Ys), C=np.array(Cs), rgb=np.array(rgbs))
    return dict(Y=Ys, C=Cs, rgb=rgbs, cam=cam, intended=intended)


def true_motion(cam, k):
    """the similarity (a, b, tx, ty) (floats; tx, ty in pixels, centred coordinates) that takes
    frame k-1's positions to frame k's"""
    c0x, c0y, t0, s0 = cam[k - 1]
    c1x, c1y, t1, s1 = cam[k]
    sc = s1 / s0
    a, b = sc * np.cos(t1 - t0), sc * np.sin(t1 - t0)
    dx, dy = c0x - c1x, c0y - c1y
    tx = s1 * (np.cos(t1) * dx - np.sin(t1) * dy)
    ty = s1 * (np.sin(t1) * dx + np.cos(t1) * dy)
    return a, b, tx, ty
