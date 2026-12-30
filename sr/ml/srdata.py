"""Pictures for the super-resolution network: loading, the luma channel the papers score on, and
MATLAB-compatible bicubic resizing (down with antialiasing to make low-resolution inputs, up for
the bicubic baseline and the hardware's own bicubic path).

The test sets come with their low-resolution inputs already made by MATLAB's imresize; the
training pictures are shrunk here by imresize_down(), which matches MATLAB to within rounding
(check_matlab() compares it with the test sets' own LR files).
"""
import glob
import os

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(HERE, "data")
TEST_SETS = ("Set5", "Set14", "BSD100", "Urban100")


def rgb2y(rgb):
    """MATLAB rgb2ycbcr's Y (BT.601, 16..235) as float, from uint8 RGB"""
    rgb = rgb.astype(np.float64)
    return 16.0 + (65.481 * rgb[..., 0] + 128.553 * rgb[..., 1] + 24.966 * rgb[..., 2]) / 255.0


def load_y(path):
    im = Image.open(path)
    if im.mode == "L":
        return np.asarray(im).astype(np.float64)     # grey pictures: Y is the picture itself
    return rgb2y(np.asarray(im.convert("RGB")))


def to_u8(x):
    return np.clip(np.round(x), 0, 255).astype(np.uint8)


def _cubic(x):
    a = np.abs(x)
    return np.where(a <= 1, 1.5 * a**3 - 2.5 * a**2 + 1,
                    np.where(a <= 2, -0.5 * a**3 + 2.5 * a**2 - 4 * a + 2, 0.0))


def _contrib(n_in, n_out, scale):
    """MATLAB imresize's weights and indices along one axis (cubic kernel, antialiased when
    shrinking), indices mirrored at the edges as MATLAB does"""
    kw = 4.0
    if scale < 1:
        kw /= scale
    u = np.arange(1, n_out + 1) / scale + 0.5 * (1 - 1 / scale)
    left = np.floor(u - kw / 2)
    p = int(np.ceil(kw)) + 2
    idx = left[:, None] + np.arange(p)[None, :]
    d = u[:, None] - idx
    w = scale * _cubic(d * scale) if scale < 1 else _cubic(d)
    w = w / w.sum(axis=1, keepdims=True)
    aux = np.concatenate([np.arange(n_in), np.arange(n_in - 1, -1, -1)])
    idx = aux[np.mod(idx - 1, 2 * n_in).astype(int)]
    keep = np.any(w != 0, axis=0)
    return w[:, keep], idx[:, keep]


def imresize(x, scale):
    """MATLAB imresize(x, scale, 'bicubic') on a float picture (no rounding)"""
    h, w = x.shape
    oh, ow = int(np.ceil(h * scale)), int(np.ceil(w * scale))
    wv, iv = _contrib(h, oh, scale)
    x = (x[iv] * wv[:, :, None]).sum(axis=1)
    wh, ih = _contrib(w, ow, scale)
    return (x[:, ih] * wh[None, :, :]).sum(axis=2)


def bicubic_up2(lr):
    """x2 bicubic of a uint8 (or float) picture, as MATLAB does it, rounded to uint8"""
    return to_u8(imresize(lr.astype(np.float64), 2.0))


def mod_crop(x, m=2):
    h, w = x.shape[:2]
    return x[:h - h % m, :w - w % m]


def psnr(a, b, border=2):
    a = a.astype(np.float64)[border:-border, border:-border]
    b = b.astype(np.float64)[border:-border, border:-border]
    mse = np.mean((a - b) ** 2)
    return 10 * np.log10(255.0**2 / mse)


def ssim(a, b, border=2):
    """SSIM as in the SR papers (Wang et al. 2004: 11x11 Gaussian, sigma 1.5, on Y)"""
    from scipy.ndimage import gaussian_filter
    a = a.astype(np.float64)[border:-border, border:-border]
    b = b.astype(np.float64)[border:-border, border:-border]
    c1, c2 = (0.01 * 255) ** 2, (0.03 * 255) ** 2
    f = lambda z: gaussian_filter(z, 1.5, truncate=3.5)  # noqa: E731
    ma, mb = f(a), f(b)
    va, vb, cab = f(a * a) - ma**2, f(b * b) - mb**2, f(a * b) - ma * mb
    m = ((2 * ma * mb + c1) * (2 * cab + c2)) / ((ma**2 + mb**2 + c1) * (va + vb + c2))
    return float(m[5:-5, 5:-5].mean())


def test_set(name):
    """[(name, lr_y uint8, hr_y uint8)]: Y rounded to 8 bits as the papers do"""
    d = os.path.join(DATA, "test", name)
    out = []
    for hp in sorted(glob.glob(os.path.join(d, "*_HR.png"))):
        lp = hp.replace("_HR.png", "_LR.png")
        hr = mod_crop(to_u8(load_y(hp)))
        lr = to_u8(load_y(lp))
        hr = hr[:lr.shape[0] * 2, :lr.shape[1] * 2]
        out.append((os.path.basename(hp)[:-7], lr, hr))
    return out


def train_pictures():
    """the training pictures' Y (float) and their names"""
    fs = sorted(glob.glob(os.path.join(DATA, "train", "*", "*")))
    return [(os.path.basename(f), load_y(f)) for f in fs]


def check_disjoint():
    """BSD100 (test) and BSD200 (train) are the Berkeley set's test and training splits: check
    that no picture is in both, by comparing tiny thumbnails"""
    def thumb(y):
        return imresize(y, 16.0 / max(y.shape))[:10, :10]
    tr = [thumb(y) for _, y in train_pictures()]
    hits = 0
    for s in TEST_SETS:
        for n, lr, hr in test_set(s):
            t = thumb(hr.astype(np.float64))
            for u in tr:
                if u.shape == t.shape and np.abs(u - t).mean() < 2.0:
                    hits += 1
    return hits


def check_matlab():
    """our imresize_down vs the test sets' MATLAB LR files: mean |difference| of Y"""
    errs = []
    for n, lr, hr in test_set("Set14")[:5]:
        mine = to_u8(imresize(hr.astype(np.float64), 0.5))
        errs.append(np.abs(mine.astype(int) - lr.astype(int)).mean())
    return float(np.mean(errs))


if __name__ == "__main__":
    print("MATLAB check: mean |dY| between our downscale and the test sets' LR: %.3f" % check_matlab())
    for s in TEST_SETS:
        ts = test_set(s)
        p = np.mean([psnr(bicubic_up2(lr), hr) for _, lr, hr in ts])
        q = np.mean([ssim(bicubic_up2(lr), hr) for _, lr, hr in ts])
        print("%-9s %3d pictures  bicubic PSNR %.2f dB  SSIM %.4f" % (s, len(ts), p, q))
