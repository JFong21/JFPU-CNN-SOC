"""The fair comparison: the chip's fixed-point learner against the same learner in float64, a
random player and two hand-written players, over several seeds. Every learner plays the same
integer game and is measured the same way: greedy play (no exploration) on four evaluation games
it never trained on, 5,000 decisions each.

  python3 compare.py [--seeds 1-8] [--decisions 400000] [--jobs 4] [--out results.json]

Writes the table as Markdown to stdout (rl/EVAL.md is a saved copy) and the learning curves to
--out. A seed "learned" if its final greedy hit rate is at least 90%.
"""
import argparse
import json
import random
import statistics
from multiprocessing import Pool

import rl_game as G
import rl_model as M

EVAL_SEEDS = (0x5EED, 0xBEEF, 0xCAFE, 0xF00D)
EVAL_DECISIONS = 5000
LEARNED = 90.0


def eval_policy(policy, skip):
    """policy(state) -> action, decided every skip steps. Hit rate % over the four games."""
    hits = miss = 0
    for s in EVAL_SEEDS:
        g = G.Game(s)
        for _ in range(EVAL_DECISIONS * 4 // skip):
            r, _ = M.act(g, policy(g.state()), skip)
            hits += r > 0
            miss += r < 0
    return 100.0 * hits / max(1, hits + miss), hits, miss


def eval_agent(ag):
    return eval_policy(lambda st: ag.greedy(M.pack(st)), ag.c.SKIP)


def one(job):
    seed, fixed, decisions, every = job
    ag = M.Agent(M.Cfg(), seed, fixed)
    curve = []
    first = None
    for t in range(decisions):
        ag.decide()
        if (t + 1) % every == 0:
            rate = eval_agent(ag)[0]
            curve.append([t + 1, round(rate, 2)])
            if first is None and rate >= LEARNED:
                first = t + 1
    final = eval_agent(ag)
    return dict(seed=seed, fixed=fixed, final=round(final[0], 2), hits=final[1], miss=final[2],
                first90=first, curve=curve)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", default="1-8")
    ap.add_argument("--decisions", type=int, default=400_000)
    ap.add_argument("--every", type=int, default=25_000)
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--out", default="results.json")
    a = ap.parse_args()
    lo, _, hi = a.seeds.partition("-")
    seeds = list(range(int(lo), int(hi or lo) + 1))
    jobs = [(s, fx, a.decisions, a.every) for s in seeds for fx in (True, False)]
    with Pool(a.jobs) as p:
        res = p.map(one, jobs)
    rnd = random.Random(1)
    base = {
        "random (every step)": eval_policy(lambda st: rnd.randrange(3), 1),
        "follow the ball (every step)": eval_policy(G.follow, 1),
        "follow the ball (every 4 steps)": eval_policy(G.follow, 4),
        "predict the landing (every step)": eval_policy(G.predict, 1),
        "predict the landing (every 4 steps)": eval_policy(G.predict, 4),
    }
    json.dump(dict(baselines={k: v[0] for k, v in base.items()}, runs=res,
                   decisions=a.decisions), open(a.out, "w"), indent=1)
    print("| player | hit rate (greedy, 4 eval games) |\n|---|---:|")
    for k, v in base.items():
        print(f"| {k} | {v[0]:.1f}% |")
    print()
    print(f"Learners after {a.decisions:,} decisions (each seed: own first weights, game and random streams).\n")
    print("| seed | chip (fixed point) | float64 | chip first >= 90% at | float first >= 90% at |")
    print("|---:|---:|---:|---:|---:|")
    by = {(r["seed"], r["fixed"]): r for r in res}
    for s in seeds:
        f, q = by[(s, True)], by[(s, False)]
        fmt = lambda r: f"{r['first90']:,}" if r["first90"] else "never"
        print(f"| {s} | {f['final']:.1f}% | {q['final']:.1f}% | {fmt(f)} | {fmt(q)} |")
    for fx, name in ((True, "chip"), (False, "float")):
        v = [by[(s, fx)]["final"] for s in seeds]
        ok = sum(x >= LEARNED for x in v)
        print(f"\n{name}: mean {sum(v) / len(v):.1f}%, median {statistics.median(v):.1f}%, "
              f"learned (>= {LEARNED:.0f}%) {ok} of {len(v)}; failed seeds "
              f"{[s for s in seeds if by[(s, fx)]['final'] < LEARNED] or 'none'}")


if __name__ == "__main__":
    main()
