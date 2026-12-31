"""The simulated CT scanner on the PC: phantoms made of ellipses (exact line integrals, so the test
data doesn't come from the reconstruction's own pixel grid), X-ray photons through them (Beer-Lambert
with Poisson noise), a row of 256 detectors that each average 4 rays across their width and have
their own gain, and the air (calibration) scan.

Units: lengths in pixels = detector widths (1 mm for the HU numbers: water mu = 0.0192 / mm at
~70 keV, ct_model.MU_W). A phantom is a list of ellipses (x0, y0, a, b, phi degrees, HU change);
overlapping ellipses add, as in the Shepp-Logan phantom. Densities in HU: mu = MU_W (1 + HU / 1000),
an ellipse adds MU_W HU / 1000 to the attenuation inside it, the outside is air (-1000 HU).
"""
import numpy as np

import ct_model as M

MU_W = M.MU_W
I0 = 60000                      # air photons a detector a view (the dose knob)
SUB = 4                         # rays a detector
GAIN_SD = 0.03                  # detector gain spread (the air scan corrects it)
NAIR = 64                       # air frames averaged into the calibration


def head():
    """a head after the Shepp-Logan phantom, with realistic HU: skull, brain, ventricles, two
    low-contrast lesions (+15 HU, -10 HU) and three small bright spots"""
    s = 120.0                                             # half the phantom's height in pixels
    return [
        (0, 0, 0.69 * s, 0.92 * s, 0, 2000),               # skull outer (bone +1000 HU over water)
        (0, -0.0184 * s, 0.6624 * s, 0.874 * s, 0, -960),   # inside: brain 40 HU
        (0.22 * s, 0, 0.11 * s, 0.31 * s, -18, -30),       # ventricles (CSF ~0 HU)
        (-0.22 * s, 0, 0.16 * s, 0.41 * s, 18, -30),
        (0, 0.35 * s, 0.21 * s, 0.25 * s, 0, 15),          # lesion +15
        (0, 0.1 * s, 0.046 * s, 0.046 * s, 0, 30),
        (0, -0.1 * s, 0.046 * s, 0.046 * s, 0, -10),       # lesion -10
        (-0.08 * s, -0.605 * s, 0.046 * s, 0.023 * s, 0, 200),
        (0, -0.605 * s, 0.023 * s, 0.023 * s, 0, 200),
        (0.06 * s, -0.605 * s, 0.023 * s, 0.046 * s, 0, 200),
    ]


def chest():
    """a chest: water body, two lungs (-800 HU), the heart (+40), the spine (+700) and ribs (+900)"""
    out = [(0, 0, 118, 85, 0, 1000),
           (-50, 5, 38, 58, 8, -800), (50, 5, 38, 58, -8, -800),
           (10, 18, 30, 26, 20, 40), (0, -62, 13, 12, 0, 700), (0, -46, 6, 9, 0, 300)]
    for k in range(-3, 4):
        if k == 0:
            continue
        a = np.pi / 2 + k * 0.38
        out.append((112 * np.cos(a) * 0.86, 80 * np.sin(a) * 0.86 - 4, 5, 3.5, np.degrees(a), 900))
        out.append((112 * np.cos(-a) * 0.86, 80 * np.sin(-a) * 0.86 - 4, 5, 3.5, np.degrees(-a), 900))
    return out


def hip():
    """a pelvis with two steel hip implants (+20000 HU): photon starvation behind the metal gives
    the streaks real scanners show"""
    return [(0, 0, 120, 80, 0, 1000), (-55, 0, 22, 22, 0, 600), (55, 0, 22, 22, 0, 600),
            (-55, 0, 9, 9, 0, 19400), (55, 0, 9, 9, 0, 19400), (0, -40, 10, 10, 0, 50)]


def bars():
    """resolution and contrast: water disc with rows of holes and rods of 1.5, 2, 3, 4 pixels and
    four low-contrast discs (+5, +10, +20, +40 HU)"""
    out = [(0, 0, 115, 115, 0, 1000)]
    for row, d in enumerate([1.5, 2.0, 3.0, 4.0]):
        y = 70 - 22 * row
        for j in range(5):
            out.append((-60 + 2 * d * j, y, d / 2, d / 2, 0, 1000))     # rods, a diameter apart
    for j, c in enumerate([5, 10, 20, 40]):
        out.append((-60 + 40 * j, -40, 12, 12, 0, c))
    return out


PHANTOMS = dict(head=head, chest=chest, hip=hip, bars=bars)


def ellipse_proj(e, th, s):
    """line integral of one ellipse (density in mu a pixel) along s at angle th"""
    x0, y0, a, b, phi, hu = e
    rho = MU_W * hu / 1000.0
    sp = s - (x0 * np.cos(th) + y0 * np.sin(th))
    tp = th - np.radians(phi)
    a2 = (a * np.cos(tp)) ** 2 + (b * np.sin(tp)) ** 2
    r = a2 - sp * sp
    return np.where(r > 0, 2 * rho * a * b * np.sqrt(np.maximum(r, 0)) / a2, 0.0)


def line_integrals(ph, th, sub=SUB):
    """(ND, sub) natural-log line integrals at the detectors' sub-rays"""
    d = np.arange(M.ND)[:, None] - (M.ND - 1) / 2
    off = (np.arange(sub) + 0.5) / sub - 0.5
    s = d + off[None, :]
    return sum(ellipse_proj(e, th, s) for e in ph)


def image(ph, n=M.NI, sup=4):
    """the phantom's mu a pixel on the reconstruction grid (sup x sup samples a pixel averaged)"""
    o = (np.arange(sup) + 0.5) / sup - 0.5
    X = np.arange(n) - (n - 1) / 2
    out = np.zeros((n, n))
    for dy in o:
        for dx in o:
            xg, yg = np.meshgrid(X + dx, -(X + dy))
            m = np.zeros((n, n))
            for x0, y0, a, b, phi, hu in ph:
                c, s_ = np.cos(np.radians(phi)), np.sin(np.radians(phi))
                u = (xg - x0) * c + (yg - y0) * s_
                v = -(xg - x0) * s_ + (yg - y0) * c
                m += np.where((u / a) ** 2 + (v / b) ** 2 <= 1, MU_W * hu / 1000.0, 0.0)
            out += m
    return out / (sup * sup)


def hu(mu):
    return 1000.0 * (mu - MU_W) / MU_W


class Scanner:
    """one simulated scanner: its detectors' gains are fixed (seed), every view draws new photons"""

    def __init__(self, seed=1, i0=I0, gain_sd=GAIN_SD):
        self.rng = np.random.default_rng(seed)
        self.i0 = i0
        self.gain = 1.0 + gain_sd * np.random.default_rng(seed + 1000).standard_normal(M.ND)

    def counts(self, ph, th, noise=True):
        p = line_integrals(ph, th)
        lam = self.i0 * self.gain * np.mean(np.exp(-p), axis=1)
        c = self.rng.poisson(lam) if noise else np.rint(lam)
        return np.clip(c, 0, 65535).astype(np.int64)

    def air(self, n=NAIR):
        """the calibration: the mean of n air frames, rounded"""
        lam = self.i0 * self.gain
        c = self.rng.poisson(lam[None, :], size=(n, M.ND)).mean(axis=0)
        return np.clip(np.rint(c), 0, 65535).astype(np.int64)

    def scan(self, ph, views=360, arc=180.0, noise=True, start=0.0):
        """-> (thetas, counts (views, ND)): views equally spaced over arc degrees"""
        th = np.radians(start + arc * np.arange(views) / views)
        return th, np.array([self.counts(ph, t, noise) for t in th])


def datagrams(th, counts, scan=1, air=None):
    """the datagrams of one scan (an air view first when air is given): first flag on view 0, last
    on the last"""
    out = []
    if air is not None:
        out.append(M.view_dgram(0, scan, 0, 0, air, M.F_AIR))
    n = len(th)
    for i, (t, c) in enumerate(zip(th, counts)):
        cs, sn = M.angle_cs(t)
        fl = (M.F_FIRST if i == 0 else 0) | (M.F_LAST if i == n - 1 else 0)
        out.append(M.view_dgram(i, scan, cs, sn, c, fl))
    return out
