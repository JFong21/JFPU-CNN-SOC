"""Tune the voice by listening: a coordinate search over voice.specs() (the segment table's formants,
durations, levels, bursts and the glottal pulse) that lowers score.score (Whisper tiny.en + Moonshine
tiny cross-entropy of the right words) on the 150 tuning sentences of sentences.py. One parameter at a
time: one step up, else one step down; kept if the sentences that contain that phoneme improve by more
than 0.002 each on average. Writes voice_tuned.json after every kept step (so it can be stopped and
resumed), then `make gen` puts the table into the ROMs.

    python3 tts/model/tune.py [--sweeps 3] [--workers 4]       (~2.5 h a sweep on 4 cores)

The sentences evaluate.py reports on are never used here, and the third recognizer (Parakeet) is
never consulted, so the reported numbers check the tuning rather than repeat it.
"""
import argparse
import copy
import json
import multiprocessing as mp
import os

import numpy as np

os.environ.setdefault("ORT_THREADS", "1")


def _apply(st):
    """the worker's tables <- textbook + st"""
    import gen as G
    import phonemes as P
    import voice as V
    P.PH.clear()
    P.PH.update(copy.deepcopy(P.PH_TEXTBOOK))
    P.SCHWA[:] = copy.deepcopy(P.SCHWA_TEXTBOOK)
    V.apply(P.PH, P.SCHWA, st, V.specs(P.PH_TEXTBOOK))
    tp, tn = st.get("glot.tp", V.GLOT_TP), st.get("glot.tn", V.GLOT_TN)
    return G.glot_table(tp, tn)


def _job(a):
    import fastsynth as F
    import score
    import tts_model as M
    st, s = a
    g = _apply(st)
    x = F.speak(s, glot=g)
    return score.score(x, M.FS, s)


def phones_of(phrases):
    import tables as T
    out = set()
    for p in phrases:
        for c, _, _ in p["ph"]:
            out.add("SCHWA" if c == T.code("AH0") else T.PHONES[c & 63])
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sweeps", type=int, default=3)
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    import phonemes as P
    import sentences
    import tts_model as M
    import voice as V
    out = a.out or V.TUNED
    sp = V.specs(P.PH_TEXTBOOK)
    state = {s["name"]: s["init"] for s in sp}
    if os.path.exists(out):
        state.update(json.load(open(out))["state"])
    items = sentences.tuning()
    _apply(state)
    ph = [phones_of(M.Front().text(s)) for s in items]
    pool = mp.get_context("fork").Pool(a.workers)
    cur = np.array(pool.map(_job, [(state, s) for s in items]))
    print("start %.4f" % cur.mean(), flush=True)
    for sweep in range(a.sweeps):
        changed = 0
        for spec in sp:
            nm = spec["name"]
            sub = [k for k in range(len(items)) if spec["phones"] == ["*"] or set(spec["phones"]) & ph[k]]
            if not sub:
                continue
            best = None
            for d in (+1, -1):
                v = round(state[nm] + d * spec["step"], 4)
                if v < spec["lo"] or v > spec["hi"]:
                    continue
                st2 = dict(state, **{nm: v})
                sc = np.array(pool.map(_job, [(st2, items[k]) for k in sub]))
                gain = cur[sub].sum() - sc.sum()
                if gain > 0.002 * len(sub) and (best is None or gain > best[0]):
                    best = (gain, v, sc)
                if best and d == +1:
                    break
            if best:
                state[nm] = best[1]
                cur[sub] = best[2]
                changed += 1
                print("sweep %d %-14s -> %+.3f  mean %.4f" % (sweep, nm, best[1], cur.mean()), flush=True)
                json.dump(dict(state={k: v for k, v in state.items()}, score=round(float(cur.mean()), 4),
                               objective="Whisper tiny.en + Moonshine tiny cross-entropy, 150 tuning sentences"),
                          open(out, "w"), indent=0, sort_keys=True)
        print("sweep %d done: %d changes, mean %.4f" % (sweep, changed, cur.mean()), flush=True)
        if not changed:
            break


if __name__ == "__main__":
    main()
