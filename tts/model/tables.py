"""The shipped letter-to-sound tables: the tree trained on all of CMUdict, the exceptions dictionary,
the phoneme codes. Everything the RTL reads comes from here (gen.py writes it to tts/mem/).

Phoneme code (8 bits): stress << 6 | index; index 0 = pause, 1..39 = PHONES below.
"""
import os
import pickle

import lexicon as L
import lts

PHONES = ["PAU"] + L.VOWELS + L.CONS          # 0 pause, 1..15 vowels, 16..39 consonants
PIDX = {p: k for k, p in enumerate(PHONES)}
GAIN = 2                                      # the tree's pruning (lts.Tree.train)
NDICT = 2048                                  # exceptions dictionary entries, at most

# words that never carry a pitch accent (the prosody leaves them flat); all get a dictionary entry
FUNCTION_WORDS = """a an the and or but nor so if of to in on at by for from with as into onto upon
about than then that this these those there their they them he him his she her hers it its we us our
you your i me my is am are was were be been being do does did have has had will would shall should can
could may might must not no yes up out off over under who whom whose which what when where why how
all any some such own very just also only too""".split()

NUMBER_WORDS = ("zero one two three four five six seven eight nine ten eleven twelve thirteen fourteen "
                "fifteen sixteen seventeen eighteen nineteen twenty thirty forty fifty sixty seventy "
                "eighty ninety hundred thousand").split()

# letter names (spelling mode, single letters): key '#' + letter
LETTER_NAMES = {
    "a": "EY1", "b": "B IY1", "c": "S IY1", "d": "D IY1", "e": "IY1", "f": "EH1 F", "g": "JH IY1",
    "h": "EY1 CH", "i": "AY1", "j": "JH EY1", "k": "K EY1", "l": "EH1 L", "m": "EH1 M", "n": "EH1 N",
    "o": "OW1", "p": "P IY1", "q": "K Y UW1", "r": "AA1 R", "s": "EH1 S", "t": "T IY1", "u": "Y UW1",
    "v": "V IY1", "w": "D AH1 B AH0 L Y UW0", "x": "EH1 K S", "y": "W AY1", "z": "Z IY1",
    "'": "AH0 P AA1 S T R AH0 F IY0",
}


def code(p):
    s = int(p[-1]) if p[-1] in "012" else 0
    return (s << 6) | PIDX[L.base(p)]


def name(c):
    p = PHONES[c & 63]
    return p + str(c >> 6) if p in L.VOWELS else p


CACHE = os.path.join(L.DATA, "cache")


def _cached(fn, make):
    os.makedirs(CACHE, exist_ok=True)
    path = os.path.join(CACHE, fn)
    if os.path.exists(path):
        return pickle.load(open(path, "rb"))
    v = make()
    pickle.dump(v, open(path, "wb"))
    return v


def aligned():
    d = L.load_cmudict()
    return _cached("align.pkl", lambda: lts.align([(w, p) for w, ps in d.items() for p in ps]))


def train_tree(held_out):
    """held_out: leave the 10 % test split out (measurements); False: the shipped tree"""
    def make():
        al = [a for a in aligned() if not (held_out and L.is_test_word(a[0]))]
        classes = {}
        X, Y = lts.instances(al, classes)
        return lts.Tree.train(X, Y, classes, gain=GAIN)
    return _cached("tree_%s_g%d.pkl" % ("ho" if held_out else "all", GAIN), make)


def lts_word(tree, w):
    return lts.fix_stress(tree.predict(w))


def build_dict(tree, n=NDICT):
    """key -> (phonemes, function flag). Forced: function words, number words, letter names; then the most
    frequent words of DICT_BOOKS the tree gets wrong, until n entries."""
    d = L.load_cmudict()
    out = {}
    for w in FUNCTION_WORDS:
        out[w] = (d[w][0], 1)
    for w in NUMBER_WORDS:
        out.setdefault(w, (d[w][0], 0))
    for c, p in LETTER_NAMES.items():
        out["#" + c] = (tuple(p.split()), 0)
    cnt = L.word_counts(L.DICT_BOOKS)
    for w, _ in cnt.most_common():
        if len(out) >= n:
            break
        if w in out or w not in d or len(w) > 16:
            continue
        if lts_word(tree, w) not in d[w]:
            out[w] = (d[w][0], 0)
    return out


def shipped():
    tree = train_tree(False)
    return tree, _cached("dict_%d_g%d.pkl" % (NDICT, GAIN), lambda: build_dict(tree))


# ---- ROM layouts (the RTL's view) -------------------------------------------------------------------
def flat_tree(tree):
    """breadth-first node list: (sym, cls, first child, number of children); a node's children are
    contiguous and sorted by symbol"""
    nodes = [[0, tree.root.cls, 0, 0]]
    q = [(tree.root, 0)]
    while q:
        nq = []
        for node, ix in q:
            kids = sorted(node.kids.items())
            nodes[ix][2] = len(nodes) if kids else 0
            nodes[ix][3] = len(kids)
            for sym, ch in kids:
                nodes.append([sym, ch.cls, 0, 0])
                nq.append((ch, len(nodes) - 1))
        q = nq
    return nodes


def flat_predict(nodes, order, cls_of, word):
    """the RTL's walk: level l searches the children for the letter at feature order[l]"""
    out = []
    for r in lts.word_feats(word):
        ix, cls = 0, nodes[0][1]
        for f in order:
            _, _, first, nk = nodes[ix]
            nxt = None
            for k in range(first, first + nk):
                if nodes[k][0] == r[f]:
                    nxt = k
                    break
                if nodes[k][0] > r[f]:
                    break
            if nxt is None:
                break
            ix, cls = nxt, nodes[nxt][1]
        out.extend(cls_of[cls])
    return lts.fix_stress(tuple(out))


DSYM = dict(lts.SYM)
DSYM["#"] = 28


def dict_key(w):
    return [DSYM[c] for c in w]


def dict_rom(dic):
    """(index: start address of each entry, 2**11 entries padded with a sentinel; data bytes).
    Entry: key symbols, 0, function flag, phoneme codes, 0xFF. Sorted by key (a prefix first)."""
    keys = sorted(dic, key=dict_key)
    data, index = [], []
    for k in keys:
        index.append(len(data))
        ph, fw = dic[k]
        data += dict_key(k) + [0, fw] + [code(p) for p in ph] + [0xFF]
    sent = len(data)
    data += [31, 0, 0, 0xFF]                 # sentinel: sorts after every word
    while len(index) < 2048:
        index.append(sent)
    return keys, index, data
