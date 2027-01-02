"""A faster render() for tuning: the same frame engine and coefficients as tts_model, with the sample
engine's microprogram compiled by numba (pip install numba). Sample for sample equal to
tts_model.render (tune.py checks this before it starts); without numba it falls back to the model."""
import numpy as np

import gen as G
import tts_model as M

try:
    import numba
except ImportError:                        # pragma: no cover
    numba = None


def _run_py(Ks, incs, prog, glot, spf, seed):
    d = M.Dsp()
    out = []
    for K, inc in zip(Ks, incs):
        for _ in range(spf):
            out.append(d.sample(list(K), int(inc)))
    return np.array(out, np.int64)


def _run(Ks, incs, prog, glot, spf, seed):
    nf = Ks.shape[0]
    out = np.zeros(nf * spf, np.int64)
    R = np.zeros(32, np.int64)
    phase = 0
    s = seed
    n = 0
    for f in range(nf):
        K = Ks[f]
        inc = incs[f]
        for _ in range(spf):
            R[0] = glot[phase >> 16]
            phase = (phase + inc) & 0xFFFFFF
            s ^= (s << 13) & 0xFFFFFFFF
            s ^= s >> 17
            s ^= (s << 5) & 0xFFFFFFFF
            R[1] = (s >> 16) - 65536 if (s >> 31) else (s >> 16)
            acc = 0
            o = 0
            for i in range(prog.shape[0]):
                t = prog[i, 0]
                if t == 0:
                    p = K[prog[i, 1]] * R[prog[i, 2]]
                    acc = p if prog[i, 3] else acc + p
                elif t == 1:
                    sh = prog[i, 2]
                    v = (acc + (1 << (sh - 1))) >> sh
                    R[prog[i, 1]] = -(1 << 23) if v < -(1 << 23) else ((1 << 23) - 1 if v > (1 << 23) - 1 else v)
                elif t == 2:
                    R[prog[i, 1]] = R[prog[i, 2]]
                else:
                    sh = prog[i, 1]
                    v = (acc + (1 << (sh - 1))) >> sh
                    o = -32768 if v < -32768 else (32767 if v > 32767 else v)
            out[n] = o
            n += 1
    return out


if numba is not None:
    _run = numba.njit(cache=True)(_run)
else:                                      # pragma: no cover
    _run = _run_py

PROG = np.array([list(op) + [0] * (4 - len(op)) for op in G.PROGRAM], np.int64)


def render(phrases, spd=8, f0top=125, lead=4, tail=40, glot=None):
    """as tts_model.render(phrases) with the default schedule; glot: another glottal table (tuning)"""
    pr = M.Prosody(spd, f0top)
    Ks, incs = [[0] * G.NK], [0]
    nfr = idle = 0
    while True:
        if nfr == lead:
            for p in phrases:
                pr.push(p)
        fr = pr.step()
        K, inc = M.coefs(fr)
        Ks.append(K)
        incs.append(inc)
        nfr += 1
        if nfr > lead and not pr.busy and not pr.queue:
            idle += 1
            if idle >= tail:
                break
    g = np.array(G.GLOT if glot is None else glot, np.int64)
    return _run(np.array(Ks, np.int64), np.array(incs, np.int64), PROG, g, G.SPF, G.SEED).astype(np.int16)


def speak(text, **kw):
    return render(M.Front().text(text), **kw)
