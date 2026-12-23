#!/usr/bin/env python3
"""The keyword spotter on a continuous stream, the way the board runs it: words, other words and
pauses one after another over background noise; features over the whole stream (the bit-exact
model), a window every INF_HOP rows, the integer network, and fw/kws.c's detector exactly.

  python3 kws_stream.py --data DIR --tune            validation stream: pick N_AVG, DET_MARGIN -> detector.json
  python3 kws_stream.py --data DIR                   test stream: hits, wrong words, false alarms

A word counts as found if the same word is detected between its start and 0.7 s after its end;
any other detection is a false alarm (a wrong word if it lands on a keyword).
"""
import argparse
import json
import os
import sys

import numpy as np
from scipy.signal import resample_poly

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "model"))
import kwsmodel as K                      # noqa: E402
import kws_intmodel as km                 # noqa: E402
import kws_prep as P                      # noqa: E402
from kws_netdef import CLASSES, WORDS     # noqa: E402

DEFAULT = dict(INF_HOP=2, N_AVG=3, HOLD_FRAMES=40, DET_MARGIN=0)
RATIO = 3125 / 1024                       # board samples per 16 kHz sample


def make_stream(root, which, minutes, seed):
    """16 kHz float stream + events [(start_s, end_s, class)]: 50% keywords, 30% other words,
    20% pauses, 0.4..1.2 s apart, over background noise (a random recording, random level)."""
    rng = np.random.default_rng(seed)
    lst = set(open(os.path.join(root, which)).read().split())
    by = {c: [] for c in range(len(CLASSES))}
    for rel in sorted(lst):
        w = rel.split('/')[0]
        by[CLASSES.index(w) if w in WORDS else 1].append(os.path.join(root, rel))
    n = int(minutes * 60 * P.SR)
    x = np.zeros(n)
    ev, t = [], int(0.5 * P.SR)
    while t + P.SR < n:
        r = rng.random()
        if r < 0.2:
            t += int(rng.uniform(0.5, 1.0) * P.SR)
            continue
        c = int(rng.integers(2, 12)) if r < 0.7 else 1
        clip = P.load(by[c][int(rng.integers(len(by[c])))])[:P.SR]
        x[t:t + len(clip)] += clip
        ev.append((t / P.SR, (t + len(clip)) / P.SR, c))
        t += len(clip) + int(rng.uniform(0.4, 1.2) * P.SR)
    noise = P.noises(root)
    pos = 0
    while pos < n:                                 # a new noise recording and level every 10 s
        seg = min(n - pos, 10 * P.SR)
        nz = noise[int(rng.integers(len(noise)))]
        s = int(rng.integers(0, len(nz) - seg))
        x[pos:pos + seg] += rng.uniform(0, 0.08) * nz[s:s + seg]
        pos += seg
    return x, ev


def stream_features(x16k, seed, chunk=2000):
    """K.features over the whole stream, chunk feature rows at a time so that a 2-hour stream
    fits in memory: feature row j only needs samples 1024 j .. 1024 j + 1279."""
    s = P.to_board(x16k, 0.0, -70.0, np.random.default_rng(seed))
    n = (len(s) - (K.N - K.HOP)) // K.FHOP
    return np.concatenate([K.features(s[K.FHOP * k:K.FHOP * min(k + chunk, n) + K.N - K.HOP])
                           for k in range(0, n, chunk)])


def row_time(j):
    """Seconds at which feature row j is complete."""
    return (1024 * j + 1279) / K.FS


def window_scores(params, feats, inf_hop):
    ends = np.arange(K.T, feats.shape[0] + 1, inf_hop)      # rows in = f; window = f-48 .. f-1
    sc = []
    for i in range(0, len(ends), 4000):
        wins = np.stack([feats[f - K.T:f] for f in ends[i:i + 4000]])
        sc.append(km.scores_batch(params, K.net_input_batch(wins)))
    return ends, np.concatenate(sc)


def detector(ends, scores, cfg):
    """fw/kws.c detect(), step by step. Returns [(row count f, class, margin)]."""
    out, hist, last_f, last_w = [], [], None, -1
    for f, sc in zip(ends, scores):
        hist.append(sc.astype(np.int64))
        if len(hist) > cfg['N_AVG']:
            hist.pop(0)
        if len(hist) < cfg['N_AVG']:
            continue
        s = np.sum(hist, axis=0)
        s = ((s + (1 << 31)) & 0xFFFFFFFF) - (1 << 31)       # int32 like the firmware
        top = int(np.argmax(s))
        second = max(int(v) for i, v in enumerate(s) if i != top)
        margin = int(s[top]) - second
        if top < 2 or margin < cfg['DET_MARGIN']:
            continue
        if last_w >= 0 and f - last_f < cfg['HOLD_FRAMES']:
            continue
        last_f, last_w = f, top
        out.append((int(f), top, margin))
    return out


def score(dets, ev, minutes, slack=0.7):
    kw = [(s, e, c) for s, e, c in ev if c >= 2]
    used = set()
    hits = wrong = fa = 0
    for f, c, _ in dets:
        t = row_time(f - 1)
        match = [i for i, (s, e, cc) in enumerate(kw) if s <= t <= e + slack and i not in used]
        good = [i for i in match if kw[i][2] == c]
        if good:
            used.add(good[0])
            hits += 1
        elif match:
            wrong += 1
        else:
            fa += 1
    return dict(keywords=len(kw), hits=hits, hit_rate=hits / max(1, len(kw)), wrong=wrong,
                false_alarms=fa, fa_per_hour=fa / (minutes / 60))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--data', required=True, help='extracted speech_commands_v0.02')
    ap.add_argument('--params', default=os.path.join(HERE, 'build', 'kws_qparams.npz'))
    # 2 hours: a 20-minute stream has ~7 false alarms, too few to tune on (21/h on 20 minutes
    # was 41/h on 2 hours with the same setting)
    ap.add_argument('--minutes', type=float, default=120)
    ap.add_argument('--tune', action='store_true')
    ap.add_argument('--detector', default=os.path.join(HERE, 'detector.json'))
    ap.add_argument('--err_target', type=float, default=30.0,
                    help='--tune: false alarms + wrong words per hour')
    a = ap.parse_args()
    params = km.load_params(a.params)
    which = 'validation_list.txt' if a.tune else 'testing_list.txt'
    x, ev = make_stream(a.data, which, a.minutes, seed=11 if a.tune else 12)
    feats = stream_features(x, seed=13)
    cfg = dict(DEFAULT) if a.tune else json.load(open(a.detector))
    ends, sc = window_scores(params, feats, cfg['INF_HOP'])
    if a.tune:
        # every N_AVG in 1..3 and margins in steps of 250: the most words found with at most
        # err_target errors an hour, a false alarm or a wrong word (both light a wrong LED);
        # the whole curve goes to stdout
        best = None
        for n_avg in (1, 2, 3):
            for m in range(0, 15001, 250):
                c = dict(cfg, N_AVG=n_avg, DET_MARGIN=m * n_avg)
                r = score(detector(ends, sc, c), ev, a.minutes)
                err = r['fa_per_hour'] + r['wrong'] / (a.minutes / 60)
                print(f"N_AVG {n_avg} margin {m * n_avg}: hit {r['hit_rate']:.3f} wrong {r['wrong']} "
                      f"fa/h {r['fa_per_hour']:.1f} errors/h {err:.1f}")
                if err <= a.err_target and (best is None or r['hits'] > best[1]['hits']):
                    best = (c, r)
        cfg = best[0]
        json.dump(cfg, open(a.detector, 'w'), indent=1)
        print('validation stream, chosen', cfg, best[1])
    else:
        r = score(detector(ends, sc, cfg), ev, a.minutes)
        print('test stream', cfg, r)
        print(json.dumps(r))


if __name__ == '__main__':
    main()
