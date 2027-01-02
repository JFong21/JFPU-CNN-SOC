"""The front end alone (tt_front) against tts_model.Front: words, the dictionary's binary search, the
letter-to-sound tree, the stress fix, numbers, spelling, punctuation, long words and phrases, and a
full ring (the frame engine slow to take phrases).

    python3 -m pytest -q tts/dv/test_front.py
"""
import os
import random

import pytest

import ttdv as V
from ttdv import M, T

TEXTS = {
    "basic": "Hello, world! This is a talking keyboard. Can you hear me? Yes; I can: loud and clear.",
    "numbers": "In 1999 there were 7 cats, 12 dogs, 40 birds and 2027 fish; call 0042 or 5551234, 100, 1000 "
               "9090 0 10 11 19 20 21 99 101 110 111 3000 3001",
    "words": "antidisestablishmentarianism supercalifragilisticexpialidocious don't 'quoted' rock'n'roll "
             "zyzzyva qwerty xylophone phthisis a i b c x z Q A I I'm it's",
    "mixed": "abc123def 4u r2d2 C3PO A.B.C. e-mail co-op ... ?! ,,, zzz",
    "long": " ".join(["the quick brown fox jumps over the lazy dog and then"] * 8) + ".",
}


def _bytes(s):
    return s.encode("latin-1") + b"\r"


def _model(data):
    f = M.Front()
    for c in data:
        f.feed(c)
    return f.out, f.trace


def _run(tag, data, slow=2):
    d = os.path.join(V.BUILD, "front_" + tag)
    os.makedirs(d, exist_ok=True)
    open(os.path.join(d, "text.bin"), "wb").write(bytes(data))
    exe = V.build("tt_front_tb", V.rtl("tt_front.sv") + [os.path.join(V.TB, "tt_front_tb.sv")], tag="front")
    V.run(exe, "front_" + tag, ["+in=text.bin", "+slow=%d" % slow])
    lines = open(os.path.join(d, "sim.log")).read().splitlines()
    done = [l for l in lines if l.startswith("DONE")]
    assert done, "the front end did not finish"
    words = [int(l.split()[1]) for l in lines if l.startswith("W ")]
    phr, cur = [], None
    for l in lines:
        if l.startswith("P "):
            _, a, n, bt = l.split()
            cur = dict(bt=int(bt), ph=[])
            phr.append(cur)
        elif l.startswith("T "):
            v = int(l.split()[1])
            cur["ph"].append((v & 255, (v >> 9) & 1, (v >> 8) & 1, v >> 10))
    out, trace = _model(data)
    assert words == [1 if s == "D" else 0 for _, s, _ in trace]
    assert len(phr) == len(out)
    for k, (a, b) in enumerate(zip(phr, out)):
        assert a["bt"] == b["bt"], "phrase %d boundary" % k
        assert [t[:3] for t in a["ph"]] == b["ph"], "phrase %d %s" % (k, b["words"])
    return int(done[0].split()[-1])


@pytest.mark.parametrize("key", sorted(TEXTS))
def test_texts(key):
    _run(key, _bytes(TEXTS[key]))


def test_spell():
    """bit 7 set: letter and digit names, one phrase each"""
    _run("spell", [0x80 | ord(c) for c in "HeLLo 42 'x"] + list(b"word\r"))


def test_full_ring():
    """the frame engine takes a phrase only every 40,000 clocks: the ring (512) fills, nothing is lost"""
    assert _run("ring", _bytes(" ".join([TEXTS["long"]] * 4) + " " + TEXTS["basic"]), slow=40000) == 512


def test_random_words():
    """300 random CMUdict words (most go to the tree) and random junk"""
    rng = random.Random(5)
    ws = sorted(T.L.load_cmudict())
    s = " ".join(rng.choice(ws) for _ in range(300))
    junk = "".join(rng.choice("abcxyz'09 .,?;!-") for _ in range(300))
    _run("random", _bytes(s + " " + junk))
