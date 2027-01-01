"""A second world for the robot mapper: a warehouse (written apart from sl_model.py, floating point,
like sl_world.py, whose lidar and wheel code it reuses).

22 m x 16 m, four rows of 12 m shelves (1 m deep) with long, even aisles between them, a few round
pillars, a 540-beam lidar that sees 10 m, and odometry whose wheel base is 3 % off (its turns come
out wrong) on top of sl_world's wheel-size error and slip. Optionally people walk loops around the
shelf rows at walking pace (40 cm wide), crossing the robot's aisles.

This is the case an independent review of the first version found hard: along an aisle the lidar
sees two long, even walls, so only the aisle's far ends and the pillars tell the scan matcher where
along it the robot is.

    python3 sl_warehouse.py        draws it: build/warehouse.png
"""
import math

import numpy as np

import sl_world as Wd

XW, YW = 11.0, 8.0                          # half size
SHELF_Y = (-5.25, -1.75, 1.75, 5.25)        # shelf rows' centre lines, 12 m long (x -6..6), 1 m deep
SHELF_X = 6.0
PILLARS = [(-8.5, -4.0), (-8.5, 4.0), (8.5, -4.0), (8.5, 4.0), (0.0, -7.2), (0.0, 7.2)]


def building():
    W = Wd._box(-XW, -YW, XW, YW)
    for y in SHELF_Y:
        W += Wd._box(-SHELF_X, y - 0.5, SHELF_X, y + 0.5)
    for (x, y) in PILLARS:
        W += Wd._pillar(x, y, 0.25)
    return np.array(W, dtype=np.float64)


# aisles' centre lines: y = 0 (between the middle rows), +-3.5, and the outer ones +-6.9
# the tour: from the start (0, 0) facing east, through every aisle, back to the start
TOUR = [(8.5, 0.0), (8.5, 3.5), (-9.5, 3.5), (-9.5, 6.9), (8.0, 6.9), (9.5, 5.5), (9.5, -3.5),
        (-9.5, -3.5), (-9.5, -6.9), (8.0, -6.9), (9.8, -5.0), (9.8, 0.0), (-9.0, 0.0), (-9.5, 1.5),
        (-9.5, -1.5), (-9.0, 0.0), (0.0, 0.0)]

NBEAM = 540
DA = 121                                     # 121/65536 turn = 0.665 degree
R_MAX = 10.0
WHEEL_BASE_ODO = Wd.WHEEL_BASE * 1.03        # what the odometry thinks the wheel base is

# people: loops around a shelf row (or two), walking at about 1.2 m/s
LOOPS = [
    [(-7.0, 0.0), (7.0, 0.0), (7.0, 3.5), (-7.0, 3.5)],          # around the row at y 1.75
    [(7.0, -3.5), (-7.0, -3.5), (-7.0, 0.0), (7.0, 0.0)],         # around the row at y -1.75
    [(-7.0, 3.5), (7.0, 3.5), (7.0, -3.5), (-7.0, -3.5)],         # around the two middle rows
    [(7.5, 6.9), (-7.5, 6.9), (-7.5, 3.5), (7.5, 3.5)],
    [(-7.5, -6.9), (7.5, -6.9), (7.5, -3.5), (-7.5, -3.5)],
]
PERSON_R = 0.2
PASS = 0.8                                   # m to the side of the robot when passing it


class Person:
    def __init__(self, loop, rng, speed=None, reverse=False):
        self.pts = list(reversed(loop)) if reverse else list(loop)
        seg = [math.dist(self.pts[i], self.pts[(i + 1) % len(self.pts)]) for i in range(len(self.pts))]
        self.cum = np.concatenate([[0.0], np.cumsum(seg)])
        self.len = self.cum[-1]
        self.s = rng.uniform(0, self.len)
        self.v = speed if speed is not None else rng.uniform(1.0, 1.4)

    def step(self, dt):
        self.s = (self.s + self.v * dt) % self.len

    def pos(self, rx=None, ry=None):
        """where the person is; near the robot at (rx, ry) they step aside to pass it at least
        PASS m to the side, as people in an aisle do (the aisles leave room for that)"""
        i = int(np.searchsorted(self.cum, self.s, side="right") - 1)
        a, b = self.pts[i], self.pts[(i + 1) % len(self.pts)]
        f = (self.s - self.cum[i]) / (self.cum[i + 1] - self.cum[i])
        x, y = a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])
        if rx is not None:
            L = math.dist(a, b)
            ux, uy = (b[0] - a[0]) / L, (b[1] - a[1]) / L
            along = (x - rx) * ux + (y - ry) * uy
            side = -(x - rx) * uy + (y - ry) * ux
            if abs(along) < 1.5 and abs(side) < PASS:
                sh = (PASS - abs(side)) * (1.0 - abs(along) / 1.5) * (1 if side >= 0 else -1)
                x, y = x - uy * sh, y + ux * sh
        return x, y


class Run:
    """one drive of the warehouse tour, the same interface as sl_world.Run (truth, odo, scan_record);
    people = how many walk (0..5); wb_err = the odometry's wheel-base error"""

    def __init__(self, seed=1, people=0, tour=TOUR, wb_err=0.03, slip=Wd.ODO_SLIP,
                 scale=(Wd.ODO_SCALE_L, Wd.ODO_SCALE_R), max_scans=None):
        rng = np.random.default_rng(seed)
        self.walls = building()
        self.nbeam, self.da = NBEAM, DA
        self.people = [Person(LOOPS[i % len(LOOPS)], rng, reverse=bool(i % 2)) for i in range(people)]
        wb_odo = Wd.WHEEL_BASE * (1 + wb_err)
        x = y = th = 0.0
        ox = oy = oth = 0.0
        t = t_next = 0.0
        self.truth, self.odo, self.ranges, self.crowd = [], [], [], []
        wp = 0
        while True:
            if t >= t_next - 1e-9:
                self.truth.append((x, y, th))
                self.odo.append((ox, oy, oth))
                walls = self.walls
                if self.people:
                    ppl = [p.pos(x, y) for p in self.people]
                    self.crowd.append(ppl)
                    walls = np.concatenate([walls] + [np.array(Wd._pillar(px, py, PERSON_R, 8)) for px, py in ppl])
                d = Wd.raycast(walls, x, y, Wd.beam_angles(th, NBEAM, Wd.A0, DA))
                d = d + rng.normal(0.0, Wd.R_SIGMA, d.shape)
                r = np.round(d * 1000.0)
                r[(d < Wd.R_MIN) | (d > R_MAX) | ~np.isfinite(d) | (rng.random(d.shape) < Wd.R_DROP)] = 0
                self.ranges.append(r.astype(np.int64))
                t_next += Wd.SCAN_DT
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
            w = max(-Wd.TURN_MAX, min(Wd.TURN_MAX, 3.0 * err))
            v = Wd.SPEED * max(0.0, math.cos(err)) ** 4 * min(1.0, dist / 0.3 + 0.2)
            dl = (v - w * Wd.WHEEL_BASE / 2) * Wd.DT
            dr = (v + w * Wd.WHEEL_BASE / 2) * Wd.DT
            ml = dl * scale[0] * (1 + slip * rng.normal())
            mr = dr * scale[1] * (1 + slip * rng.normal())
            x, y, th = Wd._drive(x, y, th, dl, dr)
            ox, oy, oth = _drive_wb(ox, oy, oth, ml, mr, wb_odo)
            for p in self.people:
                p.step(Wd.DT)
            t += Wd.DT
        self.truth = np.array(self.truth)
        self.odo = np.array(self.odo)

    def __len__(self):
        return len(self.truth)

    def scan_record(self, i):
        ox, oy, oth = self.odo[i]
        return dict(seq=i, ox=int(round(ox * 1000)), oy=int(round(oy * 1000)),
                    oth=int(round(oth * 65536 / (2 * math.pi))) & 0xFFFF,
                    a0=Wd.A0, da=DA, ranges=[int(v) for v in self.ranges[i]])


def _drive_wb(x, y, th, dl, dr, wb):
    ds = (dl + dr) / 2
    dth = (dr - dl) / wb
    x += ds * math.cos(th + dth / 2)
    y += ds * math.sin(th + dth / 2)
    return x, y, th + dth


if __name__ == "__main__":
    import os
    from PIL import Image, ImageDraw
    run = Run(people=3)
    print("%d scans, %.1f s" % (len(run), len(run) * Wd.SCAN_DT))
    e = np.hypot(run.truth[:, 0] - run.odo[:, 0], run.truth[:, 1] - run.odo[:, 1])
    print("odometry error at the end %.2f m, max %.2f m" % (e[-1], e.max()))
    S = 30
    img = Image.new("RGB", (24 * S, 18 * S), "white")
    dr = ImageDraw.Draw(img)

    def p(x, y):
        return ((x + 12) * S, (9 - y) * S)
    for x1, y1, x2, y2 in run.walls:
        dr.line([p(x1, y1), p(x2, y2)], fill="black", width=2)
    dr.line([p(x, y) for x, y, _ in run.truth], fill=(0, 160, 0), width=2)
    dr.line([p(x, y) for x, y, _ in run.odo], fill=(255, 128, 0), width=2)
    for k in range(len(run.people)):
        dr.line([p(*c[k]) for c in run.crowd[::5]], fill=(200, 0, 200), width=1)
    os.makedirs("build", exist_ok=True)
    img.save("build/warehouse.png")
