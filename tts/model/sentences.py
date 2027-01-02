"""The sentence sets, all plain sentences of 5..14 words from two books (Alice, Sense and Sensibility)
that took no part in choosing the dictionary, split once with fixed seeds so no set overlaps another:

  first30     the 30 sentences the first version's speed/lengthening choices were made on
  test        the 100 sentences every intelligibility number in results.md is measured on
  tuning      150 sentences model/tune.py listens to while it tunes the voice
  check       50 more that tuning never scores, for checking a tuning run as it goes
"""
import os
import random
import re

import lexicon as L


def _good():
    txt = ""
    for b in ("carroll-alice.txt", "austen-sense.txt"):
        txt += open(os.path.join(L.DATA, "gutenberg", b), encoding="latin-1").read()
    txt = re.sub(r"\s+", " ", txt)
    sents = re.split(r"(?<=[.!?])\s+", txt)
    return [s for s in sents if 5 <= len(s.split()) <= 14 and re.fullmatch(r"[A-Za-z ,.'!?;]+", s)
            and not re.search(r"[A-Z]{2}", s)]


def sets():
    good = _good()
    random.seed(1)
    first30 = random.sample(good, 30)
    rest = sorted(set(good) - set(first30))
    random.seed(2)
    test = random.sample(rest, 100)
    rest2 = sorted(set(rest) - set(test))
    random.seed(7)
    dev = random.sample(rest2, 200)
    return dict(first30=first30, test=test, tuning=dev[:150], check=dev[150:])


def test(n=100):
    return sets()["test"][:n]


def tuning():
    return sets()["tuning"]


def check():
    return sets()["check"]
