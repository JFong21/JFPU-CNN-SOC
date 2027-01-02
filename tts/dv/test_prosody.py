"""The frame engine alone (tt_prosody) against tts_model.Prosody, frame for frame: statements,
questions, commas, long phrases, every phoneme, both speed and pitch extremes, an Esc mid-phrase.

    python3 -m pytest -q tts/dv/test_prosody.py
"""
import os

import pytest

import ttdv as V
from ttdv import M

TEXTS = {
    "statement": "The quick brown fox jumps over the lazy dog.",
    "question": "Would you like a cup of tea, or coffee?",
    "allphones": "Ahoy! Thou pure azure edge, judge the church: sing, fish, vision, thin then boy cow. "
                 "Bird, hay, see, bit, bet, bat, father, law, no, put, too, up, a, I.",
    "long": " ".join(["and then the little dog ran away with the spoon"] * 4) + ".",
}


def _run(key, spd=8, f0=125, abort=-1, nfr=None):
    f = M.Front()
    phr = f.text(TEXTS[key])
    d = os.path.join(V.BUILD, "pros_" + key)
    os.makedirs(d, exist_ok=True)
    lines, a = [], 0
    for p in phr:
        lines.append("P %d %d %d" % (a % 512, len(p["ph"]), p["bt"]))
        for c, ws, fw in p["ph"]:
            lines.append("T %d" % ((ws << 9) | (fw << 8) | c))
        a += len(p["ph"])
    open(os.path.join(d, "phr.txt"), "w").write("\n".join(lines) + "\n")
    pr = M.Prosody(spd, f0)
    frames = []
    total = 0
    for k in range(10000):
        if k == abort:
            pr.abort()
        if k == 4:
            for p in phr:
                pr.push(p)
        fr = pr.step()
        frames.append(fr)
        if k > 4 and not pr.busy and not pr.queue:
            total += 1
            if total > 10 and k >= (nfr or 0):
                break
    n = nfr or len(frames)
    exe = V.build("tt_prosody_tb", V.rtl("tt_pkg.sv", "tt_prosody.sv") + [os.path.join(V.TB, "tt_prosody_tb.sv")],
                  tag="pros")
    V.run(exe, "pros_" + key, ["+frames=%d" % n, "+lead=4", "+abort=%d" % abort, "+spd=%d" % spd, "+f0=%d" % f0])
    got = [list(map(int, v)) for v in V.log_lines(d, "F")]
    assert len(got) == n
    for k in range(n):
        want = [frames[k][t] for t in M.TRK] + [frames[k]["pi"]]
        assert got[k] == want, "frame %d: rtl %s model %s" % (k, got[k], want)


@pytest.mark.parametrize("key", sorted(TEXTS))
def test_texts(key):
    _run(key)


def test_speed_pitch():
    _run("question", spd=15, f0=200)
    _run("statement", spd=4, f0=80)


def test_abort():
    _run("long", abort=60, nfr=200)
