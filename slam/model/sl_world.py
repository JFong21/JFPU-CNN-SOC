"""The robot's world, simulated on the PC (written apart from sl_model.py, in floating point): a
building floor plan, a two-wheeled robot driving a tour through it, its wheel odometry (with a
systematic error and slip noise, so it drifts) and its laser scanner (a 360-beam 2D lidar like the
cheap spinning ones: range noise, a few dropped beams, nothing past 12 m).

Frames: the world frame has the robot's start at (0, 0) facing +x, in metres. The odometry frame
also starts there, but the odometry pose is where the wheels *think* the robot is. The board's map
frame puts the start at the configured start pose (sl_model.START: the map's middle).

    python3 sl_world.py           draws the floor plan, the true path and the odometry path
                                  (build/world.png)
"""
import math

import numpy as np

# ---- the building: wall segments (x1, y1, x2, y2), metres ------------------------------------------


def _box(x0, y0, x1, y1):
    return [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]


def _wall_with_doors(x0, y0, x1, y1, doors, w=0.9):
    """a straight wall from (x0, y0) to (x1, y1) (along x or along y) with door gaps of width w
    centred at the given x (or y) positions"""
    L = math.hypot(x1 - x0, y1 - y0)
    ux, uy = (x1 - x0) / L, (y1 - y0) / L
    segs, s = [], 0.0
    for d in sorted(abs(p - x0) if ux else abs(p - y0) for p in doors):
        a, b = d - w / 2, d + w / 2
        if a > s:
            segs.append((x0 + ux * s, y0 + uy * s, x0 + ux * a, y0 + uy * a))
        s = b
    if s < L:
        segs.append((x0 + ux * s, y0 + uy * s, x1, y1))
    return segs


def _pillar(cx, cy, r, n=12):
    pts = [(cx + r * math.cos(2 * math.pi * k / n), cy + r * math.sin(2 * math.pi * k / n)) for k in range(n)]
    return [(pts[k][0], pts[k][1], pts[(k + 1) % n][0], pts[(k + 1) % n][1]) for k in range(n)]


def building():
    """an office floor, 20 m x 14 m: a corridor east-west through the middle (y -1..+1), four rooms
    north of it, three south, a hall at the east end with pillars, furniture in the rooms"""
    W = []
    W += _box(-10.0, -7.0, 10.0, 7.0)                                   # outer walls
    # corridor walls with doors into the rooms
    W += _wall_with_doors(-10.0, 1.0, 5.0, 1.0, [-7.5, -3.0, 1.2, 3.8])
    W += _wall_with_doors(-10.0, -1.0, 5.0, -1.0, [-6.0, -0.5, 3.0])
    # room dividers north (x = -5, -1, 2.5) and south (x = -3.5, 1.5)
    for x in (-5.0, -1.0, 2.5):
        W.append((x, 1.0, x, 7.0))
    for x in (-3.5, 1.5):
        W.append((x, -1.0, x, -7.0))
    # the hall (x 5..10): open to the corridor, pillars
    W += _pillar(7.0, 3.5, 0.3)
    W += _pillar(7.0, -3.5, 0.3)
    W += _pillar(8.6, 0.0, 0.25)
    # furniture: tables and cabinets
    W += _box(-8.5, 3.0, -6.5, 4.2)
    W += _box(-3.8, 5.2, -2.2, 6.4)
    W += _box(0.0, 3.0, 1.0, 4.5)
    W += _box(-8.0, -5.5, -6.8, -3.5)
    W += _box(-2.2, -4.5, 0.2, -3.6)
    W += _box(3.0, -6.2, 4.6, -5.6)
    W += _box(8.8, 5.6, 9.6, 6.6)
    return np.array(W, dtype=np.float64)


# the tour: waypoints (metres) from the start (0, 0) facing east; back to the start at the end
TOUR = [(6.5, 0.0), (6.0, 2.5), (6.0, 4.6), (8.0, 4.6), (8.0, 2.0), (7.5, 0.0), (7.5, -2.0), (6.0, -4.6),
        (8.0, -4.6), (8.0, -2.5), (4.5, 0.0), (1.2, 0.0), (1.2, 2.2), (1.8, 5.5), (-0.5, 5.8), (-0.5, 2.5),
        (1.2, 2.0), (1.2, 0.0), (-6.0, 0.0), (-6.0, -2.5), (-5.0, -5.5), (-5.6, -6.2), (-6.0, -2.0),
        (-6.0, 0.0), (-7.5, 0.0), (-7.5, 2.2), (-9.2, 2.6), (-9.2, 5.8), (-6.0, 5.8), (-5.8, 2.5),
        (-7.5, 2.0), (-7.5, 0.0), (0.0, 0.0)]

# ---- the robot ----------------------------------------------------------------------------------------
WHEEL_BASE = 0.30          # m
SPEED = 0.5                # m/s
TURN_MAX = 1.5             # rad/s
DT = 0.01                  # simulation step, s
SCAN_DT = 0.1              # a scan every 0.1 s (10 Hz)

# odometry errors: the right wheel's radius 0.3 % off (a steady curve), slip noise 2 % of each
# wheel's travel, as the wheel odometry of a small indoor robot does
ODO_SCALE_L, ODO_SCALE_R = 1.000, 1.003
ODO_SLIP = 0.02

# the lidar
NBEAM = 360
A0 = 0                     # first beam's angle, 1/65536 of a turn (robot frame, 0 = ahead, ccw)
DA = 182                   # between beams (182/65536 turn = 0.9998 degree)
R_MIN, R_MAX = 0.15, 12.0  # m: nothing comes back from nearer or further
R_SIGMA = 0.010            # m, range noise
R_DROP = 0.02              # chance a beam returns nothing


def raycast(walls, x, y, angles):
    """distance from (x, y) to the nearest wall along each angle (inf if none)"""
    dx, dy = np.cos(angles)[:, None], np.sin(angles)[:, None]
    x1, y1, x2, y2 = walls[:, 0][None], walls[:, 1][None], walls[:, 2][None], walls[:, 3][None]
    ex, ey = x2 - x1, y2 - y1
    den = dx * ey - dy * ex
    with np.errstate(divide="ignore", invalid="ignore"):
        t = ((x1 - x) * ey - (y1 - y) * ex) / den           # along the beam
        u = ((x1 - x) * dy - (y1 - y) * dx) / den           # along the wall, 0..1
    ok = (np.abs(den) > 1e-12) & (t > 1e-9) & (u >= 0) & (u <= 1)
    t = np.where(ok, t, np.inf)
    return t.min(axis=1)


def beam_angles(th, nbeam=NBEAM, a0=A0, da=DA):
    return th + (a0 + da * np.arange(nbeam)) * (2 * math.pi / 65536)


class Run:
    """one drive of the tour: lists of true poses, odometry poses and scans, one entry per scan"""

    def __init__(self, seed=1, tour=TOUR, walls=None, nbeam=NBEAM, da=DA, slip=ODO_SLIP,
                 scale=(ODO_SCALE_L, ODO_SCALE_R), r_sigma=R_SIGMA, r_drop=R_DROP, max_scans=None):
        rng = np.random.default_rng(seed)
        self.walls = building() if walls is None else walls
        self.nbeam, self.da = nbeam, da
        x = y = th = 0.0                      # true
        ox = oy = oth = 0.0                   # odometry
        t_next = 0.0
        t = 0.0
        self.truth, self.odo, self.ranges = [], [], []
        wp = 0
        while True:
            if t >= t_next - 1e-9:
                self.truth.append((x, y, th))
                self.odo.append((ox, oy, oth))
                d = raycast(self.walls, x, y, beam_angles(th, nbeam, A0, da))
                d = d + rng.normal(0.0, r_sigma, d.shape)
                r = np.round(d * 1000.0)
                r[(d < R_MIN) | (d > R_MAX) | ~np.isfinite(d) | (rng.random(d.shape) < r_drop)] = 0
                self.ranges.append(r.astype(np.int64))
                t_next += SCAN_DT
                if max_scans and len(self.truth) >= max_scans:
                    break
            if wp >= len(tour):
                break
            gx, gy = tour[wp]
            dist = math.hypot(gx - x, gy - y)
            if dist < 0.05:
                wp += 1
                continue
            err = math.atan2(gy - y, gx - x) - th
            err = (err + math.pi) % (2 * math.pi) - math.pi
            w = max(-TURN_MAX, min(TURN_MAX, 3.0 * err))
            v = SPEED * max(0.0, math.cos(err)) ** 4 * min(1.0, dist / 0.3 + 0.2)
            # wheels (true travel), then what the encoders say
            dl = (v - w * WHEEL_BASE / 2) * DT
            dr = (v + w * WHEEL_BASE / 2) * DT
            ml = dl * scale[0] * (1 + slip * rng.normal())
            mr = dr * scale[1] * (1 + slip * rng.normal())
            x, y, th = _drive(x, y, th, dl, dr)
            ox, oy, oth = _drive(ox, oy, oth, ml, mr)
            t += DT
        self.truth = np.array(self.truth)
        self.odo = np.array(self.odo)

    def __len__(self):
        return len(self.truth)

    def scan_record(self, i):
        """what the robot sends for scan i: odometry pose (mm, mm, 1/65536 turn) and the ranges (mm)"""
        ox, oy, oth = self.odo[i]
        return dict(seq=i, ox=int(round(ox * 1000)), oy=int(round(oy * 1000)),
                    oth=int(round(oth * 65536 / (2 * math.pi))) & 0xFFFF,
                    a0=A0, da=self.da, ranges=[int(v) for v in self.ranges[i]])


def _drive(x, y, th, dl, dr):
    ds = (dl + dr) / 2
    dth = (dr - dl) / WHEEL_BASE
    x += ds * math.cos(th + dth / 2)
    y += ds * math.sin(th + dth / 2)
    return x, y, th + dth


def truth_raster(walls, n=512, cell=0.05, origin=(12.8, 12.8), th0=0.0):
    """the true occupancy of the map's cells: True where a wall passes through the cell (the
    walls drawn densely into the map frame)"""
    occ = np.zeros((n, n), dtype=bool)
    c, s = math.cos(th0), math.sin(th0)
    for x1, y1, x2, y2 in walls:
        L = math.hypot(x2 - x1, y2 - y1)
        k = max(2, int(L / (cell / 8)))
        u = np.linspace(0, 1, k)
        wx, wy = x1 + (x2 - x1) * u, y1 + (y2 - y1) * u
        mx = (c * wx - s * wy + origin[0]) / cell
        my = (s * wx + c * wy + origin[1]) / cell
        ix, iy = np.floor(mx).astype(int), np.floor(my).astype(int)
        ok = (ix >= 0) & (ix < n) & (iy >= 0) & (iy < n)
        occ[iy[ok], ix[ok]] = True
    return occ


if __name__ == "__main__":
    import os
    from PIL import Image, ImageDraw
    run = Run()
    print("%d scans, %.1f s" % (len(run), len(run) * SCAN_DT))
    e = np.hypot(run.truth[:, 0] - run.odo[:, 0], run.truth[:, 1] - run.odo[:, 1])
    print("odometry error at the end %.2f m, max %.2f m, heading %.1f deg" %
          (e[-1], e.max(), math.degrees(run.odo[-1, 2] - run.truth[-1, 2])))
    S = 30
    img = Image.new("RGB", (22 * S, 16 * S), "white")
    dr = ImageDraw.Draw(img)

    def p(x, y):
        return ((x + 11) * S, (8 - y) * S)
    for x1, y1, x2, y2 in run.walls:
        dr.line([p(x1, y1), p(x2, y2)], fill="black", width=2)
    dr.line([p(x, y) for x, y, _ in run.truth], fill=(0, 160, 0), width=2)
    dr.line([p(x, y) for x, y, _ in run.odo], fill=(255, 128, 0), width=2)
    os.makedirs("build", exist_ok=True)
    img.save("build/world.png")
