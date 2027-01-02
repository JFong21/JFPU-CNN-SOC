"""The talking keyboard's measurements, written to tts/results.md:

1. pronunciation of words outside the exceptions dictionary, against CMUdict (the public dictionary the
   rules were learned from): the letter-to-sound tree trained WITHOUT the 10 % held-out split, scored on
   the held-out words that are not in the shipped 2048-word dictionary (word exact with and without
   stress, phoneme error rate). Also the shipped system (dictionary + rules trained on everything) on
   running text from four books that did not pick the dictionary.
2. intelligibility: three independent recognizers (Whisper tiny.en, Moonshine tiny, Parakeet TDT
   0.6B via sherpa-onnx, model/asr.py) listen to 100 report sentences spoken by this synthesizer (the
   bit-exact model of the RTL) with the textbook and the tuned voice, and by eSpeak NG (en-us); word
   error rate of each. Then each voice with each phoneme string (ours, CMUdict's, eSpeak's own), which
   separates wrong pronunciation from unclear sound. Also isolated held-out words.

    python3 tts/model/evaluate.py [--sentences 100] [--words 100]      (~8 minutes)
"""
import argparse
import os
import random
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
    """the 100 report sentences (sentences.py): never used while tuning"""
    import sentences as SS
    return SS.test(n)


def espeak(text):
    with tempfile.NamedTemporaryFile(suffix=".wav") as f:
        subprocess.run(["espeak-ng", "-v", "en-us", "-w", f.name, text], check=True)
        w = wave.open(f.name)
        return np.frombuffer(w.readframes(w.getnframes()), np.int16), w.getframerate()


def espeak_phonemes(phrases):
    """our phrases as eSpeak phoneme input ([[...]] per word, ARPAbet mapped to eSpeak's en-us names)"""
    AE = dict(AA="A:", AE="a", AH="V", AO="O:", AW="aU", AY="aI", EH="E", ER="3:", EY="eI", IH="I", IY="i:",
              OW="oU", OY="OI", UH="U", UW="u:", B="b", CH="tS", D="d", DH="D", F="f", G="g", HH="h", JH="dZ",
              K="k", L="l", M="m", N="n", NG="N", P="p", R="r", S="s", SH="S", T="t", TH="T", V="v", W="w",
              Y="j", Z="z", ZH="Z")
    out = []
    for p in phrases:
        words, cur = [], []
        for c, ws, _ in p["ph"]:
            if ws and cur:
                words.append(cur)
                cur = []
            cur.append(T.name(c))
        if cur:
            words.append(cur)
        ws = []
        for w in words:
            m = []
            for q in w:
                b, st = L.base(q), q[-1] if q[-1] in "012" else ""
                if (b, st) == ("AH", "0"):
                    m.append("@")
                elif (b, st) == ("ER", "0"):
                    m.append("3")
                else:
                    m.append({"1": "'", "2": ","}.get(st, "") + AE[b])
            ws.append("[[%s]]" % "".join(m))
        out.append(" ".join(ws) + {0: "", 1: ",", 2: ".", 3: "?"}[p["bt"]])
    return " ".join(out)


class Voices:
    """our synthesizer with the textbook or the tuned table (fastsynth == tts_model.render, checked)"""

    def __init__(self):
        import tune
        import voice as V
        self.tune, self.tuned = tune, V.state()

    def speak(self, text, voice="tuned", front=None):
        import fastsynth as F
        g = self.tune._apply(self.tuned if voice == "tuned" else {})
        f = front or M.Front()
        x = F.render(f.text(text), glot=g)
        self.tune._apply(self.tuned)
        return x, M.FS


def intelligibility(items, conds, isolated=False):
    """conds: {name: text -> (samples, fs)}; every recognizer listens to every condition"""
    import asr
    tot = {(c, r): [0, 0] for c in conds for r in asr.MODELS}
    rows = []
    for s in items:
        row = {"text": s}
        for c, g in conds.items():
            x, fs = g(s)
            for r in asr.MODELS:
                h = asr.recognize(x, fs, r)
                if isolated:
                    e, n = int(asr.norm(h) != asr.norm(s)), 1
                else:
                    e, n = asr.wer(s, h)
                tot[c, r][0] += e
                tot[c, r][1] += n
                row[c, r] = h.strip()
                row["err", c, r] = (e, n)
        rows.append(row)
    return {k: 100 * e / n for k, (e, n) in tot.items()}, rows


def paired_ci(rows, a, b, r, reps=10000):
    """word error rate of condition a minus b (points) with a 95 % paired bootstrap interval over the
    sentences (resampling whole sentences, both conditions together)"""
    e = np.array([[row["err", a, r][0], row["err", b, r][0], row["err", a, r][1]] for row in rows], float)
    rng = np.random.default_rng(0)
    i = rng.integers(0, len(e), (reps, len(e)))
    d = 100 * (e[i, 0].sum(1) - e[i, 1].sum(1)) / e[i, 2].sum(1)
    lo, hi = np.percentile(d, [2.5, 97.5])
    return 100 * (e[:, 0].sum() - e[:, 1].sum()) / e[:, 2].sum(), lo, hi


def espeak_version():
    r = subprocess.run(["espeak-ng", "--version"], capture_output=True, text=True)
    return r.stdout.strip().split("  ")[0]


def main():
    import asr
    ap = argparse.ArgumentParser()
    ap.add_argument("--sentences", type=int, default=100)
    ap.add_argument("--words", type=int, default=100)
    a = ap.parse_args()
    t0 = time.time()
    tree, dic = T.shipped()
    ho = pron_heldout(dic)
    run = pron_running(tree, dic)
    import fastsynth as F
    chk = "What else have you got in your pocket?"
    assert np.array_equal(F.speak(chk), M.speak(chk)), "fastsynth != tts_model"
    vo = Voices()
    cmu = L.load_cmudict()
    odic = dict(dic)
    for w, ps in cmu.items():
        odic.setdefault(w, (ps[0], 0))
    conds = {
        "before": lambda s: vo.speak(s, "textbook"),
        "after": lambda s: vo.speak(s, "tuned"),
        "espeak": espeak,
        "after_cmu": lambda s: vo.speak(s, "tuned", front=M.Front(tree, odic)),
        "espeak_ours": lambda s: espeak(espeak_phonemes(M.Front(tree, dic).text(s))),
        "espeak_cmu": lambda s: espeak(espeak_phonemes(M.Front(tree, odic).text(s))),
    }
    sents = sentences(a.sentences)
    si, srows = intelligibility(sents, conds)
    import sentences as SS
    chk = SS.check()
    ci, crows = intelligibility(chk, {k: conds[k] for k in ("before", "after", "espeak")})
    pool = sorted(w for w in cmu if L.is_test_word(w) and w not in dic and 4 <= len(w) <= 10 and "'" not in w)
    random.seed(3)
    wi, _ = intelligibility(random.sample(pool, a.words),
                            {k: conds[k] for k in ("before", "after", "espeak")}, isolated=True)
    R = list(asr.MODELS)

    L_ = []
    p = L_.append
    p("# Talking keyboard: measured results")
    p("")
    p("Produced by `python3 tts/model/evaluate.py` (%.0f s). Every synthesized sample comes from the model "
      "the RTL matches sample for sample (tts/dv): `fastsynth.py`, checked equal to `tts_model.render` "
      "before the run. Nothing here was run on the board." % (time.time() - t0))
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
    p("## 2. Intelligibility: word error rate of three speech recognizers")
    p("")
    p("%d sentences (%d words) from Alice and Sense and Sensibility (`sentences.test()`), never used in any "
      "tuning. Recognizers (sherpa-onnx, int8): %s. eSpeak: `%s`, voice en-us, default speed, 22,050 Hz. "
      "Ours: default switches (speed 8, pitch 125 Hz), 16,276 Hz. **Before** is the hand-written textbook "
      "table (`TTS_VOICE=textbook`), **after** the table `model/tune.py` tuned by listening with Whisper and "
      "Moonshine to 150 other sentences; Parakeet never took part in the tuning."
      % (len(sents), sum(len(asr.norm(s)) for s in sents), ", ".join(asr.NAMES[r] for r in R), espeak_version()))
    p("")
    p("| recognizer | ours before | ours after | eSpeak NG |")
    p("|---|---|---|---|")
    for r in R:
        p("| %s | %.1f %% | **%.1f %%** | %.1f %% |" % (asr.NAMES[r], si["before", r], si["after", r], si["espeak", r]))
    p("")
    p("How sure: the difference in word error rate, in points, with a 95 %% interval from a paired "
      "bootstrap over the %d sentences (both voices resampled together). An interval that includes 0 is "
      "a difference these sentences can't tell from chance." % len(sents))
    p("")
    p("| recognizer | tuned minus first voice | tuned voice minus eSpeak NG |")
    p("|---|---|---|")
    for r in R:
        p("| %s | %+.1f [%+.1f, %+.1f] | %+.1f [%+.1f, %+.1f] |" % (
            (asr.NAMES[r],) + paired_ci(srows, "after", "before", r) + paired_ci(srows, "after", "espeak", r)))
    p("")
    ahead = [asr.NAMES[r] for r in R if paired_ci(srows, "after", "espeak", r)[2] < 0]
    level = [asr.NAMES[r] for r in R if asr.NAMES[r] not in ahead]
    p("Reading it: an interval wholly below 0 is a real gain. Against eSpeak the tuned voice is clearly ahead "
      "with %s, and level with it within the noise of these sentences with %s. Whisper and Moonshine are the "
      "recognizers the tuning listened to; Parakeet never took part. So the fair summary is that the tuned "
      "voice closed the gap to eSpeak for these recognizers, not that it beats eSpeak."
      % (" and ".join(ahead) or "no recognizer", " and ".join(level) or "none"))
    p("")
    p("The %d check sentences (`sentences.check()`), which the tuning never scored either, same voices:"
      % len(chk))
    p("")
    p("| recognizer | ours before | ours after | eSpeak NG |")
    p("|---|---|---|---|")
    for r in R:
        p("| %s | %.1f %% | %.1f %% | %.1f %% |" % (asr.NAMES[r], ci["before", r], ci["after", r], ci["espeak", r]))
    p("")
    p("### Where the errors come from")
    p("")
    p("Each synthesizer speaking each phoneme string, same sentences. \"Ours\" phonemes are our front end's; "
      "\"CMUdict\" is every word's first CMUdict pronunciation (our front end only for the few words CMUdict "
      "lacks); eSpeak gets them as phoneme input (`[[...]]`).")
    p("")
    p("| recognizer | our voice, our phonemes | our voice, CMUdict phonemes | eSpeak voice, our phonemes | "
      "eSpeak voice, CMUdict phonemes | eSpeak voice, its own phonemes |")
    p("|---|---|---|---|---|---|")
    for r in R:
        p("| %s | %.1f %% | %.1f %% | %.1f %% | %.1f %% | %.1f %% |" % (
            asr.NAMES[r], si["after", r], si["after_cmu", r], si["espeak_ours", r], si["espeak_cmu", r],
            si["espeak", r]))
    p("")
    p("Reading it: in either voice, our phonemes and CMUdict's give error rates within a point or two of each "
      "other, so wrong pronunciations cost little. eSpeak loses a few points whenever it is fed phoneme strings "
      "instead of text (ours or CMUdict's alike): its own text path adds reductions and allophones that plain "
      "ARPAbet doesn't carry. The big differences are between the voices, so the sound, not the front end, is "
      "what made the first design hard to understand. That is why this round tuned the voice and left the "
      "letter-to-sound rules alone.")
    p("")
    p("Isolated words: %d words of the CMUdict test split, not in the dictionary, word wrong (the shipped "
      "tree was trained on all of CMUdict, so these are not new words to it; recognizers fail most isolated "
      "rare words from either voice):" % a.words)
    p("")
    p("| recognizer | ours before | ours after | eSpeak NG |")
    p("|---|---|---|---|")
    for r in R:
        p("| %s | %.1f %% | %.1f %% | %.1f %% |" % (asr.NAMES[r], wi["before", r], wi["after", r], wi["espeak", r]))
    p("")
    p("A small recognizer is harsh on any synthetic voice; no human listening test was done.")
    p("")
    p("### Sentences (first 25, Whisper tiny.en)")
    p("")
    p("| text | heard (ours before) | heard (ours after) | heard (eSpeak) |")
    p("|---|---|---|---|")
    for row in srows[:25]:
        p("| %s | %s | %s | %s |" % (row["text"], row["before", "whisper"], row["after", "whisper"],
                                     row["espeak", "whisper"]))
    p("")
    open(OUT, "w").write("\n".join(L_) + "\n")
    print("\n".join(L_[:60]))


if __name__ == "__main__":
    main()
