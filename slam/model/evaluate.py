"""How well the board maps: the bit-exact model (what the board computes) on whole tours of the
simulated building, against the truth the simulator knows.

    python3 evaluate.py        (make -C slam eval, ~3 min on 4 cores) -> results.md, results.png

  * position and heading error of every scan against the true pose, for three drives (different
    noise and odometry drift), next to the odometry alone
  * the map: of the cells the board calls a wall (L > 20), how many lie within one cell of a real
    wall (precision); of the real wall cells the robot saw, how many the board has as a wall within
    one cell (recall); the same for a map built with the odometry alone (match off)
  * a harder drive: 3x the wheel slip and a 1 % wheel-size error
"""
import math
import os
import sys
from multiprocessing import Pool

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sl_model as M   # noqa: E402
import sl_world as Wd  # noqa: E402

WALL = 20


def drive(args):
    seed, match, hard = args
    kw = dict(slip=0.06, scale=(1.0, 1.01)) if hard else {}
    run = Wd.Run(seed=seed, **kw)
    s = M.Slam(match=match)
    e, h, o = [], [], []
    for i in range(len(run)):
        r = s.scan(run.scan_record(i))
        tx, ty, tth = run.truth[i]
        x, y, th = M.pose_m(r["pose"])
        e.append(math.hypot(x - tx, y - ty))
        h.append(math.degrees(abs((th - tth + math.pi) % (2 * math.pi) - math.pi)))
        dx, dy, _ = M.pose_m(r["dr"])
        o.append(math.hypot(dx - tx, dy - ty))
    truth = Wd.truth_raster(run.walls)
    return dict(seed=seed, match=match, hard=hard, n=len(run), e=np.array(e), h=np.array(h), o=np.array(o),
                L=s.L, ov=s.ov, truth=truth, prec_rec=map_quality(s.L, truth))


def dilate(m):
    d = m.copy()
    for ax in (0, 1):
        for sh in (-1, 1):
            d |= np.roll(m, sh, axis=ax)
    d |= np.roll(np.roll(m, 1, 0), 1, 1) | np.roll(np.roll(m, 1, 0), -1, 1)
    d |= np.roll(np.roll(m, -1, 0), 1, 1) | np.roll(np.roll(m, -1, 0), -1, 1)
    return d


def map_quality(L, truth):
    occ = L > WALL
    seen = dilate(L != 0)
    prec = (occ & dilate(truth)).sum() / max(1, occ.sum())
    tw = truth & seen
    rec = (tw & dilate(occ)).sum() / max(1, tw.sum())
    return prec, rec


def picture(res, path):
    from PIL import Image
    tiles = []
    for r in res:
        L = r["L"]
        g = ((7 - (L >> 4)) * 17).astype(np.uint8)
        img = np.stack([g, g, g], -1)
        img[r["ov"][2] == 1] = (255, 128, 0)
        img[r["ov"][1] == 1] = (0, 190, 0)
        tiles.append(img[::-1][40:480, 40:480])
    Image.fromarray(np.concatenate(tiles, axis=1)).save(path)


def main():
    jobs = [(s, 1, False) for s in (1, 2, 3)] + [(1, 0, False), (1, 1, True), (1, 0, True)]
    with Pool(4) as p:
        res = p.map(drive, jobs)
    lines = ["# Robot mapper: how well it maps", "",
             "`make -C slam eval` (model/evaluate.py): the bit-exact model, so exactly what the board computes,",
             "on whole tours of the simulated office floor (model/sl_world.py), against the true poses and walls.",
             "Position error: metres from the true pose at every scan; heading error: degrees. Map: cells with",
             "L > %d are walls; precision = walls within a cell of a real wall, recall = real walls the robot saw" % WALL,
             "that have a wall cell within a cell.", "",
             "| drive | scans | mode | position rms | position max | heading max | odometry alone: rms / max | map precision | map recall |",
             "|---|---|---|---|---|---|---|---|---|"]
    for r in res:
        e, h, o = r["e"], r["h"], r["o"]
        lines.append("| %s seed %d | %d | %s | %.3f m | %.3f m | %.2f | %.2f m / %.2f m | %.1f %% | %.1f %% |" % (
            "harder odometry," if r["hard"] else "", r["seed"], r["n"], "SLAM" if r["match"] else "odometry only",
            np.sqrt((e ** 2).mean()), e.max(), h.max(), np.sqrt((o ** 2).mean()), o.max(),
            100 * r["prec_rec"][0], 100 * r["prec_rec"][1]))
    lines += ["", "results.png: the maps of seed 1 (SLAM, odometry only), then the harder drive (SLAM, odometry only);",
              "green the board's path, orange the odometry's."]
    open(os.path.join(HERE, "results.md"), "w").write("\n".join(lines) + "\n")
    picture([res[0], res[3], res[4], res[5]], os.path.join(HERE, "results.png"))
    print("\n".join(lines))


if __name__ == "__main__":
    main()
