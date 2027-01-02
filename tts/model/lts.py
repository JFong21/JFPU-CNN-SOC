"""Letter-to-sound: CMUdict letters aligned to phonemes, then a context tree (IGTree) that maps each
letter, seen with up to 4 letters either side, to 0, 1 or 2 phonemes (vowels with their stress).

  align(words)          hard EM: every letter -> a chunk of 0..2 phonemes, the best split of each word
  instances(...)        one row per letter: focus letter, context letters (0 = outside the word), class
  Tree.train(...)       the tree: levels in information-gain order; a child is kept only when its subtree
                        answers something its parent doesn't, and it holds at least MINCOUNT letters
  Tree.predict(word)    walk as deep as the context matches; the deepest node's class is the answer

The RTL (tts/rtl/tt_lts.sv) walks the same tree from tts/mem/tt_tree.hex; Tree.flat() is that layout.
"""
import math
from collections import Counter, defaultdict

import numpy as np

import lexicon as L

CTX = 4                       # letters of context either side
NF = 2 * CTX + 1
SYM = {c: k + 1 for k, c in enumerate(L.LETTERS)}      # 0 = outside the word
SYM_C = {v: k for k, v in SYM.items()}


def strip_stress(ph):
    return tuple(L.base(p) for p in ph)


# ---- alignment --------------------------------------------------------------------------------------
def _viterbi(word, ph, lp, lp_default):
    n, m = len(word), len(ph)
    NEG = -1e18
    best = np.full((n + 1, m + 1), NEG)
    back = {}
    best[0, 0] = 0.0
    for i in range(n):
        c = word[i]
        for j in range(m + 1):
            b = best[i, j]
            if b <= NEG / 2:
                continue
            for k in (0, 1, 2):
                if j + k > m:
                    break
                ch = ph[j:j + k]
                s = b + lp.get((c, ch), lp_default[k])
                if s > best[i + 1, j + k]:
                    best[i + 1, j + k] = s
                    back[(i + 1, j + k)] = k
    if best[n, m] <= NEG / 2:
        return None, NEG
    out, j = [], m
    for i in range(n, 0, -1):
        k = back[(i, j)]
        out.append(ph[j - k:j])
        j -= k
    return out[::-1], best[n, m]


def align(pairs, iters=6):
    """pairs: [(word, phonemes with stress)] -> [(word, [chunk per letter])]; chunks keep stress"""
    nost = [(w, strip_stress(p), p) for w, p in pairs]
    lp = {}
    lp_default = {0: math.log(0.3), 1: math.log(1.0), 2: math.log(0.02)}
    for it in range(iters):
        cnt = Counter()
        tot = Counter()
        res = []
        for w, p, pfull in nost:
            a, s = _viterbi(w, p, lp, lp_default)
            res.append(a)
            if a is None:
                continue
            for c, ch in zip(w, a):
                cnt[(c, ch)] += 1
                tot[c] += 1
        lp = {}
        for (c, ch), v in cnt.items():
            lp[(c, ch)] = math.log((v + 0.1) / (tot[c] + 1.0))
        lp_default = {0: math.log(1e-4), 1: math.log(1e-5), 2: math.log(1e-7)}
    out = []
    for (w, p, pfull), a in zip(nost, res):
        if a is None:
            continue
        j, chunks = 0, []
        for ch in a:
            chunks.append(tuple(pfull[j:j + len(ch)]))
            j += len(ch)
        out.append((w, chunks))
    return out


# ---- instances --------------------------------------------------------------------------------------
def word_feats(word):
    """rows of [focus, L1, R1, L2, R2, ...] (raw order: focus, L1..L4, R1..R4)"""
    s = [SYM[c] for c in word]
    n = len(s)
    rows = []
    for i in range(n):
        r = [s[i]]
        for d in range(1, CTX + 1):
            r.append(s[i - d] if i - d >= 0 else 0)
        for d in range(1, CTX + 1):
            r.append(s[i + d] if i + d < n else 0)
        rows.append(r)
    return rows


def instances(aligned, classes):
    X, Y = [], []
    for w, chunks in aligned:
        for r, ch in zip(word_feats(w), chunks):
            X.append(r)
            Y.append(classes.setdefault(ch, len(classes)))
    return np.array(X, np.uint8), np.array(Y, np.int32)


def info_gain_order(X, Y):
    def H(y):
        c = np.bincount(y)
        p = c[c > 0] / len(y)
        return -(p * np.log2(p)).sum()
    h0 = H(Y)
    gains = []
    for f in range(1, NF):
        g = h0
        for v in np.unique(X[:, f]):
            m = X[:, f] == v
            g -= m.mean() * H(Y[m])
        # gain ratio, as IGTree uses
        pv = np.bincount(X[:, f]) / len(Y)
        si = -(pv[pv > 0] * np.log2(pv[pv > 0])).sum()
        gains.append((g / si, f))
    return [0] + [f for _, f in sorted(gains, reverse=True)]


# ---- the tree -----------------------------------------------------------------------------------
class Node:
    __slots__ = ("cls", "kids", "n")

    def __init__(self, cls, n):
        self.cls, self.kids, self.n = cls, {}, n


class Tree:
    def __init__(self, order, classes, root):
        self.order, self.classes, self.root = order, classes, root
        self.cls_of = {v: k for k, v in classes.items()}

    @staticmethod
    def train(X, Y, classes, order=None, gain=1, maxdepth=NF):
        """gain: a child stays only when its subtree answers at least this many more training letters
        right than its parent's class alone would"""
        order = order or info_gain_order(X, Y)

        def build(idx, level):
            y = Y[idx]
            bc = np.bincount(y)
            cls = int(bc.argmax())
            node = Node(cls, len(idx))
            node.n = len(idx) - int(bc[cls])          # errors in this subtree (updated below)
            if level >= maxdepth or bc[cls] == len(idx):
                return node
            f = order[level]
            vals = X[idx, f]
            srt = np.argsort(vals, kind="stable")
            vs = vals[srt]
            cuts = np.flatnonzero(np.diff(vs)) + 1
            err = node.n
            for grp in np.split(srt, cuts):
                g_idx = idx[grp]
                base_err = int((Y[g_idx] != cls).sum())
                if base_err < gain:
                    continue
                v = int(vals[grp[0]])
                ch = build(g_idx, level + 1)
                if base_err - ch.n < gain:
                    continue
                node.kids[v] = ch
                err += ch.n - base_err
            node.n = err
            return node

        root = build(np.arange(len(Y)), 0)
        return Tree(order, classes, root)

    def predict_row(self, r):
        node = self.root
        cls = node.cls
        for f in self.order:
            nxt = node.kids.get(int(r[f]))
            if nxt is None:
                break
            node = nxt
            cls = node.cls
        return cls

    def predict(self, word):
        out = []
        for r in word_feats(word):
            out.extend(self.cls_of[self.predict_row(r)])
        return tuple(out)

    def count(self):
        n, st = 0, [self.root]
        while st:
            x = st.pop()
            n += 1
            st.extend(x.kids.values())
        return n


def fix_stress(ph):
    """exactly one primary stress: the first 1 stays, later 1s become 2; with none, the first 2, else the
    first vowel that isn't a schwa (AH0), else the first vowel"""
    ph = list(ph)
    vi = [k for k, p in enumerate(ph) if p[-1] in "012"]
    if not vi:
        return tuple(ph)
    ones = [k for k in vi if ph[k][-1] == "1"]
    if ones:
        for k in ones[1:]:
            ph[k] = ph[k][:-1] + "2"
    else:
        twos = [k for k in vi if ph[k][-1] == "2"]
        cand = twos or [k for k in vi if ph[k] != "AH0"] or vi
        ph[cand[0]] = ph[cand[0]][:-1] + "1"
    return tuple(ph)


def edit_distance(a, b):
    d = list(range(len(b) + 1))
    for i in range(1, len(a) + 1):
        prev, d[0] = d[0], i
        for j in range(1, len(b) + 1):
            cur = d[j]
            d[j] = min(d[j] + 1, d[j - 1] + 1, prev + (a[i - 1] != b[j - 1]))
            prev = cur
    return d[len(b)]
