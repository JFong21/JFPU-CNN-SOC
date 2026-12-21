#!/usr/bin/env python3
"""Merge the functional coverage JSONs (build/fcov/<run>.json) and score them against
tb/fcov.py's ALL_BINS.

    func_report.py [--model fcov.py] [--json out.json] [--holes] build/fcov/*.json

Bins are summed over every run, so a bin closes if any block, fabric or firmware run
hit it. The per-group table also says which runs contributed to it.
"""

import argparse
import collections
import json
import os
import sys



def load_bins(model):
    """ALL_BINS of a coverage model: the SoC's dv/tb/fcov.py by default, or another
    subproject's (--model netstack/dv/fcov.py, beamformer/dv/fcov.py)"""
    import importlib.util
    spec = importlib.util.spec_from_file_location("fcov_model", model)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.ALL_BINS


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="+")
    ap.add_argument("--json")
    ap.add_argument("--holes", action="store_true")
    ap.add_argument("--model", default=os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                    "..", "tb", "fcov.py"),
                    help="the fcov.py whose ALL_BINS to score against")
    a = ap.parse_args()
    ALL_BINS = load_bins(a.model)

    hits = collections.Counter()
    by_run = collections.defaultdict(set)
    for f in a.files:
        with open(f) as fh:
            rep = json.load(fh)
        for b, n in rep["bins"].items():
            if n:
                hits[b] += n
                by_run[b.split(":")[0]].add(rep["run"])

    groups = collections.OrderedDict()
    for b in ALL_BINS:
        groups.setdefault(b.split(":")[0], []).append(b)
    print(f"{'group':8s} {'bins':>13s}  runs")
    tot_h = 0
    out = {"groups": {}, "holes": []}
    for g, bins in groups.items():
        h = sum(1 for b in bins if hits[b])
        tot_h += h
        holes = [b for b in bins if not hits[b]]
        out["groups"][g] = {"hit": h, "total": len(bins), "holes": holes}
        out["holes"] += holes
        print(f"{g:8s} {h:>5d}/{len(bins):<5d}{100.0 * h / len(bins):5.1f}%  "
              f"{','.join(sorted(by_run[g]))}")
    n = len(ALL_BINS)
    print(f"{'TOTAL':8s} {tot_h:>5d}/{n:<5d}{100.0 * tot_h / n:5.1f}%")
    out["total"] = {"hit": tot_h, "total": n}
    if a.holes:
        for b in out["holes"]:
            print(f"  HOLE {b}")
    if a.json:
        with open(a.json, "w") as fo:
            json.dump(out, fo, indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
