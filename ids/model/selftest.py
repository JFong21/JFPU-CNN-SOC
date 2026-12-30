"""Self-test of the rule compiler and the model (make -C ids model):
  1. random regexes of the supported subset: every match end the shift-and finds == Python re's
     (brute force over every substring), on random short texts;
  2. random rule sets: every match end in random streams == Hyperscan's (stream mode, all ends);
  3. the demo rules compile and a few hand-written packets raise exactly the expected alerts.
"""
import os
import random
import re
import sys

import ids_rules as R
import ids_model as M

ALPHA = b"abcAB1-\n"


def rand_atom(rng, depth):
    k = rng.random()
    if k < 0.45:
        c = rng.choice("abcAB1-")
        return "\\-" if c == "-" else c
    if k < 0.55:
        return rng.choice(["[ab]", "[^a]", "[a-c1]", "[^\\n]", "[A-Ba]"])
    if k < 0.62:
        return "."
    if k < 0.70:
        return rng.choice(["\\d", "\\w", "\\s", "\\W", "\\x62", "\\n"])
    if depth < 2 and k < 0.80:
        alts = [rand_seq(rng, depth + 1, 3) for _ in range(rng.randint(1, 3))]
        return "(" + "|".join(alts) + ")" + rng.choice(["", "", "?", "{2}"])
    c = rng.choice("abc")
    return c


def rand_quant(rng):
    return rng.choice(["", "", "", "", "?", "*", "+", "{2}", "{1,3}", "{0,2}", "{2,}"])


def rand_seq(rng, depth, n):
    out = ""
    for _ in range(rng.randint(1, n)):
        a = rand_atom(rng, depth)
        out += a if a.endswith(")") or a.endswith("}") or a.endswith("?") and a.startswith("(") else a + rand_quant(rng)
    return out


def rand_regex(rng):
    while True:
        s = ("^" if rng.random() < 0.15 else "") + rand_seq(rng, 0, 5)
        if rng.random() < 0.15:
            s += "|" + ("^" if rng.random() < 0.3 else "") + rand_seq(rng, 1, 3)
        flags = "i" if rng.random() < 0.3 else ""
        try:
            R.Rule(0, 1, 0, 0, s, flags, "")
        except R.RuleError:
            continue
        return s, flags


def shiftand_ends(img, data, anchored_start=True):
    """every (rule idx, end offset) where the image's matcher has a match"""
    m = M.Matcher(img.npos)
    m.load(img.regions())
    D, out = 0, set()
    for k, c in enumerate(data):
        D = m.step(D, c, anchored_start and k == 0)
        hv = D & m.M
        while hv:
            p = (hv & -hv).bit_length() - 1
            hv &= hv - 1
            out.add((m.posmap[p], k))
    return out


def re_ends(rx, flags, data):
    pat = re.compile(rx.encode(), re.S | (re.I if "i" in flags else 0))
    out = set()
    for e in range(len(data)):
        for s in range(e + 1):           # re's ^ only matches at the real start
            if pat.fullmatch(data, s, e + 1):
                out.add(e)
                break
    return out


def test_re(n=1000, seed=1):
    rng = random.Random(seed)
    for t in range(n):
        rx, fl = rand_regex(rng)
        rule = R.Rule(0, 1, 0, 0, rx, fl, "")
        try:
            img = R.Image([rule], 256)
        except R.RuleError:
            continue
        for _ in range(4):
            data = bytes(rng.choice(ALPHA) for _ in range(rng.randint(1, 24)))
            got = {e for _, e in shiftand_ends(img, data)}
            want = re_ends(rx, fl, data)
            assert got == want, "/%s/%s on %r: shift-and %s, re %s" % (rx, fl, data, sorted(got), sorted(want))
    print("re: %d random regexes x 4 texts agree" % n)


def hs_ends(rules, chunks):
    import hyperscan
    db = hyperscan.Database(mode=hyperscan.HS_MODE_STREAM)
    exprs = [r.regex.encode() for r in rules]
    fl = [hyperscan.HS_FLAG_DOTALL | (hyperscan.HS_FLAG_CASELESS if "i" in r.flags else 0) for r in rules]
    db.compile(expressions=exprs, ids=list(range(len(rules))), flags=fl)
    out = set()

    def cb(i, frm, to, flags, ctx):
        out.add((i, to - 1))
    with db.stream(match_event_handler=cb) as st:
        for c in chunks:
            st.scan(c)
    return out


def test_hyperscan(n=150, seed=2):
    try:
        import hyperscan  # noqa: F401
    except ImportError:
        print("hyperscan: not installed (pip install hyperscan), skipped")
        return
    rng = random.Random(seed)
    for t in range(n):
        rules = []
        while len(rules) < rng.randint(5, 40):
            rx, fl = rand_regex(rng)
            rules.append(R.Rule(len(rules), len(rules) + 1, 0, 0, rx, fl, ""))
        try:
            img = R.Image(rules, 1024)
        except R.RuleError:
            continue
        data = bytes(rng.choice(ALPHA) for _ in range(rng.randint(50, 400)))
        cuts = sorted(rng.sample(range(1, len(data)), 3))
        chunks = [data[a:b] for a, b in zip([0] + cuts, cuts + [len(data)])]
        got = shiftand_ends(img, data)
        want = hs_ends(rules, chunks)
        assert got == want, "set %d: only shift-and %s, only hyperscan %s" % (
            t, sorted(got - want)[:10], sorted(want - got)[:10])
    print("hyperscan: %d random rule sets agree on every match end" % n)


def test_demo():
    here = os.path.dirname(os.path.abspath(__file__))
    img = R.compile_file(os.path.join(here, "..", "rules", "demo.rules"))
    print("demo rules: %d rules, %d sub-patterns, %d of %d positions" % (len(img.rules), len(img.where), img.used, img.npos))
    from scapy.all import IP, TCP, UDP, Ether, raw
    ids = M.IDS()
    ids.load_image(img)
    eth = Ether(src="02:00:00:00:00:05", dst="02:00:00:00:00:06")

    def tcp(sp, dp, seq, flags, data=b""):
        ids.frame(raw(eth / IP(src="10.0.0.1", dst="10.0.0.2") / TCP(sport=sp, dport=dp, seq=seq, flags=flags) / data))
    tcp(40001, 80, 1000, "S")
    tcp(40001, 80, 1001, "PA", b"GET /adm")
    tcp(40001, 80, 1009, "PA", b"in42 HTTP/1.1\r\n")
    a = ids.alerts
    assert len(a) == 1 and a[0][2] == 1001 and a[0][7] == 10, a
    print("demo: split /admin probe found at stream offset", a[0][7])


def main():
    test_re()
    test_hyperscan()
    test_demo()
    print("model self-test PASS")


if __name__ == "__main__":
    main()
