"""How well the board tracks in a warehouse: the bit-exact model on whole tours of the warehouse
(model/sl_warehouse.py: 12 m shelf aisles, 10 m lidar, odometry whose turns come out 3 % wrong),
five drives with nobody about, five with three people walking and five with five, against the truth.

    python3 evaluate_warehouse.py          (make -C slam eval-wh, ~25 min on 4 cores)
                                           -> results_warehouse.md, results_warehouse.png
    python3 evaluate_warehouse.py lth=2 gap=0 people=5 ...   settings changed, or only some
                                           crowds (prints only)

"Lost" is the first scan more than 0.5 m from the truth (none: it never was).
"""
import math
import os
import sys
from multiprocessing import Pool

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sl_model as M       # noqa: E402
import sl_warehouse as WH  # noqa: E402
from evaluate import map_quality  # noqa: E402

SEEDS = (1, 2, 3, 4, 5)
PEOPLE = (0, 3, 5)


def drive(args):
    seed, people, cfg = args
    run = WH.Run(seed=seed, people=people)
    s = M.Slam(**cfg)
    e, h, o = [], [], []
    for i in range(len(run)):
        r = s.scan(run.scan_record(i))
        tx, ty, tth = run.truth[i]
        x, y, th = M.pose_m(r["pose"])
        e.append(math.hypot(x - tx, y - ty))
        h.append(math.degrees(abs((th - tth + math.pi) % (2 * math.pi) - math.pi)))
        dx, dy, _ = M.pose_m(r["dr"])
        o.append(math.hypot(dx - tx, dy - ty))
    e = np.array(e)
    lost = np.flatnonzero(e > 0.5)
    truth = WH.Wd.truth_raster(run.walls)
    return dict(seed=seed, people=people, n=len(run), e=e, h=np.array(h), o=np.array(o),
                lost=int(lost[0]) if len(lost) else None, L=s.L, ov=s.ov, q=map_quality(s.L, truth))


def row(r):
    e = r["e"]
    return "| %d | %d | %.3f m | %.3f m | %.2f | %s | %.2f m / %.2f m | %.1f %% | %.1f %% |" % (
        r["seed"], r["people"], np.sqrt((e ** 2).mean()), e.max(), r["h"].max(),
        "never" if r["lost"] is None else "%.1f s" % (r["lost"] * 0.1),
        np.sqrt((r["o"] ** 2).mean()), r["o"].max(), 100 * r["q"][0], 100 * r["q"][1])


def main():
    cfg, people = {}, PEOPLE
    for a in sys.argv[1:]:
        k, v = a.split("=")
        if k == "people":
            people = tuple(int(x) for x in v.split(","))
        else:
            cfg[k] = int(v)
    jobs = [(s, p, cfg) for p in people for s in SEEDS]
    with Pool(4) as pool:
        res = pool.map(drive, jobs)
    head = ["| seed | people | position rms | position max | heading max | lost (> 0.5 m) | odometry alone: rms / max | map precision | map recall |",
            "|---|---|---|---|---|---|---|---|---|"]
    rows = [row(r) for r in res]
    if cfg or people != PEOPLE:
        print("settings:", cfg, "people", people)
        print("\n".join(head + rows))
        return
    lines = ["# Robot mapper in a warehouse", "",
             "`make -C slam eval-wh` (model/evaluate_warehouse.py): the bit-exact model, so exactly what the board",
             "computes, on whole tours (%d scans, 5 minutes) of the simulated warehouse (model/sl_warehouse.py):" % res[0]["n"],
             "22 m x 16 m, four rows of 12 m shelves, a 540-beam lidar that sees 10 m, odometry whose turns come out",
             "3 % wrong. People walk loops around the shelves at 1.0-1.4 m/s and step aside to pass the robot.",
             "Map precision and recall as in results.md (people aren't in the truth, so their marks count against",
             "precision).", ""] + head + rows
    lines += ["", "results_warehouse.png: seed 1 with nobody about, then with five people; green the board's path,",
              "orange the odometry's."]
    open(os.path.join(HERE, "results_warehouse.md"), "w").write("\n".join(lines) + "\n")
    from evaluate import picture
    picture([res[0], res[10]], os.path.join(HERE, "results_warehouse.png"))
    print("\n".join(lines))


if __name__ == "__main__":
    main()
