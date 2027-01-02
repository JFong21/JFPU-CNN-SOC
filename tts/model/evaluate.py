"""The talking keyboard's measurements, written to tts/results.md:

1. pronunciation of words outside the exceptions dictionary, against CMUdict (the public dictionary the
   rules were learned from): the letter-to-sound tree trained WITHOUT the 10 % held-out split, scored on
   the held-out words that are not in the shipped 2048-word dictionary (word exact with and without
   stress, phoneme error rate). Also the shipped system (dictionary + rules trained on everything) on
   running text from four books that did not pick the dictionary.
2. intelligibility: an independent recognizer (Whisper tiny.en via sherpa-onnx, model/asr.py) listens
   to sentences from those books spoken by this synthesizer (the bit-exact model of the RTL) and by
   eSpeak NG (en-us); word error rate of each. Also isolated held-out words.

    python3 tts/model/evaluate.py [--sentences 100] [--words 100]      (~10 minutes)
"""
import argparse
import os
import random
import re
import subprocess
import tempfile
import time
import wave

import numpy as np

import lexicon as L
import lts
import tables as T
import tts_model as M

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(os.path.dirname(HERE), "results.md")


# ---- 1. pronunciation -------------------------------------------------------------------------------
def pron_heldout(shipped_dict):
    d = L.load_cmudict()
    tree = T.train_tree(True)
    words = sorted(w for w in d if L.is_test_word(w) and w not in shipped_dict)
    ok = ok_ns = 0
    pe = pn = 0
    for w in words:
        p = T.lts_word(tree, w)
        refs = d[w]
        ok += p in refs
        ok_ns += lts.strip_stress(p) in [lts.strip_stress(r) for r in refs]
        best = min(refs, key=lambda r: lts.edit_distance(lts.strip_stress(p), lts.strip_stress(r)))
        pe += lts.edit_distance(lts.strip_stress(p), lts.strip_stress(best))
        pn += len(best)
    return dict(n=len(words), exact=ok / len(words), nostress=ok_ns / len(words), per=pe / pn,
                nodes=tree.count())


def pron_running(tree, dic):
    d = L.load_cmudict()
    tot = ok = ok_tree = indict = scored = 0
    for b in L.TEST_BOOKS:
        for w in L.book_tokens(b):
            tot += 1
            if w not in d:
                continue                          # names, archaic spellings: no reference to score against
            scored += 1
            if w in dic:
                indict += 1
                ok += dic[w][0] in d[w]
            else:
                ok += T.lts_word(tree, w) in d[w]
            ok_tree += T.lts_word(tree, w) in d[w]
    return dict(tokens=tot, scored=scored, acc=ok / scored, tree_only=ok_tree / scored, indict=indict / scored)


# ---- 2. intelligibility -----------------------------------------------------------------------------
def sentences(n, seed=2):
    """n sentences of 5..14 plain words from two held-out books; the 30 used while tuning (seed 1) are
    left out"""
    txt = ""
    for b in ("carroll-alice.txt", "austen-sense.txt"):
        txt += open(os.path.join(L.DATA, "gutenberg", b), encoding="latin-1").read()
    txt = re.sub(r"\s+", " ", txt)
    sents = re.split(r"(?<=[.!?])\s+", txt)
    good = [s for s in sents if 5 <= len(s.split()) <= 14 and re.fullmatch(r"[A-Za-z ,.'!?;]+", s)
            and not re.search(r"[A-Z]{2}", s)]
    random.seed(1)
    tuned = set(random.sample(good, 30))
    rest = sorted(set(good) - tuned)
    random.seed(seed)
    return random.sample(rest, n)


def espeak(text):
    with tempfile.NamedTemporaryFile(suffix=".wav") as f:
        subprocess.run(["espeak-ng", "-v", "en-us", "-w", f.name, text], check=True)
        w = wave.open(f.name)
        return np.frombuffer(w.readframes(w.getnframes()), np.int16), w.getframerate()


def intelligibility(items, isolated=False):
    import asr
    rows, eo, ee, nn = [], 0, 0, 0
    for s in items:
        x = M.speak(s)
        h = asr.recognize(x, M.FS)
        y, fs = espeak(s)
        h2 = asr.recognize(y, fs)
        if isolated:
            e = int(asr.norm(h) != asr.norm(s))
            e2 = int(asr.norm(h2) != asr.norm(s))
            n = 1
        else:
            e, n = asr.wer(s, h)
            e2, _ = asr.wer(s, h2)
        eo += e
        ee += e2
        nn += n
        rows.append((s, h.strip(), h2.strip(), e, e2))
    return dict(n=len(items), words=nn, ours=eo / nn, espeak=ee / nn, rows=rows)


def espeak_version():
    r = subprocess.run(["espeak-ng", "--version"], capture_output=True, text=True)
    return r.stdout.strip().split("  ")[0]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sentences", type=int, default=100)
    ap.add_argument("--words", type=int, default=100)
    a = ap.parse_args()
    t0 = time.time()
    tree, dic = T.shipped()
    ho = pron_heldout(dic)
    run = pron_running(tree, dic)
    sents = sentences(a.sentences)
    si = intelligibility(sents)
    d = L.load_cmudict()
    pool = sorted(w for w in d if L.is_test_word(w) and w not in dic and 4 <= len(w) <= 10 and "'" not in w)
    random.seed(3)
    wi = intelligibility(random.sample(pool, a.words), isolated=True)

    L_ = []
    p = L_.append
    p("# Talking keyboard: measured results")
    p("")
    p("Produced by `python3 tts/model/evaluate.py` (%.0f s). Every synthesized sample comes from "
      "`tts_model.py`, the model the RTL matches sample for sample (tts/dv). Nothing here was run on the "
      "board." % (time.time() - t0))
    p("")
    p("## 1. Pronunciation (words outside the exceptions dictionary vs CMUdict)")
    p("")
    p("Letter-to-sound tree trained on CMUdict without its held-out 10 %% (crc32 split, %d nodes), scored on "
      "the **%d held-out words that are not in the 2048-word exceptions dictionary**. A word counts as right "
      "if it matches any of CMUdict's pronunciations." % (ho["nodes"], ho["n"]))
    p("")
    p("| measure | value |")
    p("|---|---|")
    p("| words exactly right, with stress | %.1f %% |" % (100 * ho["exact"]))
    p("| words exactly right, ignoring stress | %.1f %% |" % (100 * ho["nostress"]))
    p("| phoneme error rate (edit distance / reference phonemes, no stress) | %.1f %% |" % (100 * ho["per"]))
    p("")
    p("Caveat: the letter-phoneme alignment (EM) was estimated on all of CMUdict, held-out words included; "
      "the tree itself never saw them. The tree is pruned to fit 40 block RAMs: with GAIN = 1 it has "
      "3.5x the nodes and gets about 4 points more words right.")
    p("")
    p("Running text, the shipped system (dictionary, then the tree trained on all of CMUdict), on %d tokens "
      "of four books that took no part in choosing the dictionary (%s); %d tokens have a CMUdict entry to "
      "score against:" % (run["tokens"], ", ".join(b[:-4] for b in L.TEST_BOOKS), run["scored"]))
    p("")
    p("| measure | value |")
    p("|---|---|")
    p("| tokens pronounced exactly as CMUdict | %.1f %% |" % (100 * run["acc"]))
    p("| the same with the tree alone (no dictionary) | %.1f %% |" % (100 * run["tree_only"]))
    p("| tokens found in the dictionary | %.1f %% |" % (100 * run["indict"]))
    p("")
    p("This number is flattering: the shipped tree was trained on every CMUdict word, so the running-text "
      "words it handles were in its training data. The held-out table above is the honest one for new words.")
    p("")
    p("## 2. Intelligibility (Whisper tiny.en listening, vs eSpeak NG)")
    p("")
    p("Recognizer: Whisper tiny.en (int8 ONNX, sherpa-onnx), which neither system was tuned against "
      "except for the speed/lengthening choices made on 30 other sentences. eSpeak: `%s`, voice en-us, "
      "default speed, 22,050 Hz. Ours: default switches (speed 8, pitch 125 Hz), 16,276 Hz." % espeak_version())
    p("")
    p("| test | items | ours | eSpeak NG |")
    p("|---|---|---|---|")
    p("| word error rate, %d sentences (%d words) from Alice and Sense and Sensibility | %d | **%.1f %%** | "
      "**%.1f %%** |" % (si["n"], si["words"], si["n"], 100 * si["ours"], 100 * si["espeak"]))
    p("| isolated words of the CMUdict test split, not in the dictionary, word wrong | %d | %.1f %% | %.1f %% |"
      % (wi["n"], 100 * wi["ours"], 100 * wi["espeak"]))
    p("")
    p("The isolated words are spoken by the shipped system, whose tree was trained on all of CMUdict, "
      "test split included: they are not new words to it (section 1's held-out table is). eSpeak may "
      "have them in its own dictionary too. Whisper fails most isolated rare words from either voice.")
    p("")
    gap = si["ours"] - si["espeak"]
    p("**The gap:** on sentences the recognizer gets %.1f %% of our words wrong against %.1f %% of eSpeak's, "
      "%.1f points worse (%.2fx the errors). eSpeak has a hand-written rule set of thousands of rules plus "
      "a large dictionary, and a tuned Klatt-style voice; this design has a 40k-node tree, 2048 "
      "exceptions, one segment table and simple prosody, in 100 %% RTL. A small recognizer is also harsh on "
      "any synthetic voice; both numbers would be lower with a larger model or human listeners, and no "
      "human listening test was done." % (100 * si["ours"], 100 * si["espeak"], 100 * gap,
                                           si["ours"] / max(si["espeak"], 1e-9)))
    p("")
    p("### Sentences (first 25)")
    p("")
    p("| text | heard (ours) | heard (eSpeak) |")
    p("|---|---|---|")
    for s, h, h2, e, e2 in si["rows"][:25]:
        p("| %s | %s | %s |" % (s, h, h2))
    p("")
    open(OUT, "w").write("\n".join(L_) + "\n")
    print("\n".join(L_[:40]))


if __name__ == "__main__":
    main()
