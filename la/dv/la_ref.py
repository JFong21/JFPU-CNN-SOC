"""Reference model of one logic analyzer capture (la/rtl/la_core.sv), written from its spec.

Input: the samples the capture state machine saw (la_tb's truth log between two arms) and the
configuration; output: the entries a dump returns and the trigger index.
"""


def hit(s, prev, mask, val, edge):
    if (s ^ val) & mask:
        return False
    if prev is None:
        return edge == 0
    return (~(s ^ prev) & edge) == 0


def capture(recs, cfg, W, TSW, AW):
    """recs: [(v, force, halt, x, sample)]; cfg: dict as Analyzer.cfg. -> (entries, trig|None, done)"""
    depth = 1 << AW
    dmax = (1 << TSW) - 1
    pre = min(cfg["pre"], depth - 1)
    post_need = depth - pre
    (ma, va, ea), (mb, vb, eb) = cfg["a"], cfg["b"]
    comb, rle, ext, count, chg = cfg["comb"], cfg["rle"], cfg["ext"], cfg["count"], cfg["chg"]
    st = "FILL"
    prev = None
    first, dc, occ, seq_a, fpend, nb, npost, tidx = True, 0, 0, False, False, 0, 0, None
    stored = []
    for v, f, h, x, s in recs:
        if h:
            if st == "FILL":
                n = min(len(stored), depth)
                return stored[len(stored) - n:], None, True
            return stored[tidx - nb:tidx + npost], nb, True
        if v:
            ha = hit(s, prev, ma, va, ea)
            hb = hit(s, prev, mb, vb, eb)
            ch = prev is not None and ((s ^ prev) & chg) != 0
            cond = [ha, ha or hb, seq_a and hb, False][comb]
            trig = st == "FILL" and ((cond and occ == count) or fpend or (ext and x))
            cur = dc + 1
            store = (not rle) or first or ch or cur == dmax or trig
            if store:
                stored.append((0 if first else cur, s))
                first, dc = False, 0
            else:
                dc = cur
            if st == "FILL":
                if comb == 2 and ha:
                    seq_a = True
                if cond and occ != count:
                    occ += 1
                if trig:
                    st, tidx, npost = "POST", len(stored) - 1, 1
                    if npost == post_need:
                        return stored[tidx - nb:tidx + 1], nb, True
                elif store and nb != pre:
                    nb += 1
            elif store:
                npost += 1
                if npost == post_need:
                    return stored[tidx - nb:tidx + npost], nb, True
            prev = s
        if f and st == "FILL":
            fpend = True
    return None, None, False


def split_log(path, W):
    """la_tb truth log -> one record list per arm (a generator: the log can be large)."""
    cur = None
    for line in open(path):
        p = line.split()
        if p[0] == "A":
            if cur is not None:
                yield cur
            cur = []
        elif cur is not None:
            cur.append((int(p[1]), int(p[2]), int(p[3]), int(p[4]), int(p[5], 16)))
    if cur is not None:
        yield cur
