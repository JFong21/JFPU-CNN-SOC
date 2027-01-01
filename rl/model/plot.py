"""Learning curves from compare.py's results.json -> a PNG (greedy hit rate vs decisions).

  python3 plot.py results.json out.png
"""
import json
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402


def main():
    d = json.load(open(sys.argv[1]))
    fig, axes = plt.subplots(1, 2, figsize=(11, 4), sharey=True)
    for ax, fixed, name in ((axes[0], True, "chip (fixed point)"), (axes[1], False, "float64")):
        for r in d["runs"]:
            if r["fixed"] != fixed:
                continue
            xs = [0] + [p[0] / 1000 for p in r["curve"]]
            ys = [0] + [p[1] for p in r["curve"]]
            bad = r["final"] < 90
            ax.plot(xs, ys, lw=2 if bad else 1, color=("#d1495b" if r["seed"] % 2 else "#e6a817") if bad else "#2e86ab",
                    alpha=1 if bad else 0.6, label=("seed %d (failed)" % r["seed"]) if bad else None)
        for y, lab in ((73.5, "follow the ball"), (11.5, "random")):
            ax.axhline(y, color="gray", ls="--", lw=1)
            ax.text(2, y + 1.5, lab, color="gray", fontsize=8)
        ax.set_title(name)
        ax.set_xlabel("decisions (thousands)")
        ax.set_ylim(0, 102)
        ax.grid(alpha=0.3)
        ax.legend(loc="lower right", fontsize=8)
    axes[0].set_ylabel("greedy hit rate, 4 unseen games (%)")
    fig.tight_layout()
    fig.savefig(sys.argv[2], dpi=110)


if __name__ == "__main__":
    main()
