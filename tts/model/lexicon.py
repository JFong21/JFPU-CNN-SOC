"""CMUdict and the Project Gutenberg word counts: loading, the phoneme set, the train/test split.

CMUdict (BSD-style licence, tts/LICENSE-cmudict) is fetched by tts/model/fetch_data.sh into tts/data/;
only derived tables (the letter-to-sound tree, the exceptions dictionary) are committed, in tts/mem/.
"""
import os
import re
import zlib
from collections import Counter

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(os.path.dirname(HERE), "data")

# ARPAbet as CMUdict writes it; the vowels carry a stress digit (0 none, 1 primary, 2 secondary)
VOWELS = ["AA", "AE", "AH", "AO", "AW", "AY", "EH", "ER", "EY", "IH", "IY", "OW", "OY", "UH", "UW"]
CONS = ["B", "CH", "D", "DH", "F", "G", "HH", "JH", "K", "L", "M", "N", "NG", "P", "R", "S", "SH",
        "T", "TH", "V", "W", "Y", "Z", "ZH"]
LETTERS = "abcdefghijklmnopqrstuvwxyz'"
WORD_RE = re.compile(r"^[a-z']+$")


def base(p):
    return p.rstrip("012")


def load_cmudict(path=None):
    """word -> list of pronunciations (tuples of phonemes with stress), letters and apostrophe only"""
    path = path or os.path.join(DATA, "cmudict.dict")
    d = {}
    for line in open(path, encoding="latin-1"):
        line = line.split("#")[0].strip()
        if not line:
            continue
        w, *ph = line.split()
        w = re.sub(r"\(\d+\)$", "", w)
        if not WORD_RE.match(w) or not ph or w.strip("'") != w:
            continue
        d.setdefault(w, []).append(tuple(ph))
    return d


def is_test_word(w, pct=10):
    """the held-out split: a fixed hash of the word, so every tool agrees on it"""
    return zlib.crc32(w.encode()) % 100 < pct


TOKEN_RE = re.compile(r"[A-Za-z']+")


def gutenberg_books():
    d = os.path.join(DATA, "gutenberg")
    return sorted(f for f in os.listdir(d) if f.endswith(".txt"))


# books whose words pick the exceptions dictionary; the other books are running-text test material
DICT_BOOKS = ["austen-emma.txt", "austen-persuasion.txt", "bible-kjv.txt", "blake-poems.txt",
              "bryant-stories.txt", "burgess-busterbrown.txt", "chesterton-ball.txt", "chesterton-thursday.txt",
              "edgeworth-parents.txt", "melville-moby_dick.txt", "milton-paradise.txt", "shakespeare-caesar.txt",
              "shakespeare-macbeth.txt", "whitman-leaves.txt"]
TEST_BOOKS = ["austen-sense.txt", "carroll-alice.txt", "chesterton-brown.txt", "shakespeare-hamlet.txt"]


def book_tokens(name):
    txt = open(os.path.join(DATA, "gutenberg", name), encoding="latin-1").read()
    out = []
    for t in TOKEN_RE.findall(txt):
        t = t.lower().strip("'")
        if t:
            out.append(t)
    return out


def word_counts(books):
    c = Counter()
    for b in books:
        c.update(book_tokens(b))
    return c
