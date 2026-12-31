"""dn_core (the engine clock domain) against the model, answer for answer and pixel for pixel.

    python3 -m pytest -q dna/dv/test_core.py             (make -C dna test)

tb/dn_core_tb.sv feeds datagrams as dn_udp delivers them and records every answer and, at the
end, the VGA picture. Checks: every ack, every result field (score, second, ends, strand, flags,
every run), the statistics, the clocks a query takes (against the engine's schedule), and the
screen == dn_model.Board.screen().
"""
import os

import numpy as np

import dndv as V
from dndv import M, TB, build, core_srcs, parse_core, run, write_core_stim

SRCS = core_srcs() + [os.path.join(TB, "dn_core_tb.sv")]


def exe(ref_aw=16):
    return build("dn_core_tb", SRCS, params=dict(REF_AW=ref_aw), tag="core%d" % ref_aw)


def sim(name, items, ref_aw=16, frame=True):
    path = os.path.join(V.BUILD, name + ".stim")
    os.makedirs(V.BUILD, exist_ok=True)
    write_core_stim(path, items)
    d = run(exe(ref_aw), name, ["+in=" + path, "+out=out.txt"] + (["+frame"] if frame else []))
    return parse_core(os.path.join(d, "out.txt"))


def clocks_ok(r, e):
    """the engine's schedule: copy m, then per pass load NPE + columns + ~NPE drain, the window pass,
    the traceback (4 clocks a step), the renderer (~3 clocks a column)"""
    n = e["re"] - e["rs"]
    passes = e["passes"]
    lo = e["m"] + passes * (M.NPE + n) + 152 * 3
    hi = lo + passes * (M.NPE + 16) + (2 * M.NPE + M.WIN + 8 * (M.NPE + M.WIN) if e["aligned"] else 0) + 200
    return lo <= r["clocks"] <= hi, (r["clocks"], lo, hi)


def compare(items, out, model, ref_aw=16):
    """run the model over the items; -> the expected answers matched against out["R"]"""
    exp = []
    for it in items:
        if isinstance(it, str):
            continue
        pl = it[2] if isinstance(it, tuple) else it
        r = model.apply(pl)
        if r is not None:
            exp.append((r, dict(model.cnt), model.reflen))
    # results come in order, and so do acks and statistics; between the two kinds the order depends
    # on how long the searches take
    def kind(pl):
        return "r" if pl[:3] == b"DNr" else "o"
    got = sorted(out["R"], key=lambda x: kind(x[1]))
    exp = sorted(exp, key=lambda x: "o" if isinstance(x[0], (bytes, str)) else "r")
    assert len(got) == len(exp), (len(got), len(exp))
    assert out["N"][0] == out["N"][1] == len(exp) and out["N"][2] == 0, out["N"]
    last = None
    for (port, pl), (e, cnt, rl) in zip(got, exp):
        assert port == 40000
        if isinstance(e, bytes):
            assert pl == e, (pl.hex(), e.hex())
        elif e == "stats":
            st = M.parse_stats(pl)
            for k in ("datagrams", "bad_datagrams", "ref_bytes", "queries", "results", "good_hits", "clipped"):
                assert st[k] == cnt[k], (k, st[k], cnt[k])
            assert st["cells"] == cnt["cells"] and st["ref_length"] == rl and st["rx_wait"] == 0x1234
            assert st["stack_drop_bad"] == 0x00050006 and st["ref_capacity"] == 1 << ref_aw

        else:
            g = M.parse_result(pl)
            d = M.same(g, e)
            assert not d, (e["id"], d)
            ok, why = clocks_ok(g, e)
            assert ok, (e["id"], why)
            last = g["clocks"]
    if out["V"] is not None:
        img = model.screen(cps=out["K"], clocks=last or 0)
        bad = np.argwhere(img != out["V"])
        assert len(bad) == 0, (len(bad), bad[:5].tolist())
    return last


def rand_query(rng, ref, k, mmax=M.NPE):
    m = int(rng.integers(1, mmax + 1))
    if k % 3 == 0:
        s = "".join(M.LET[c] for c in rng.integers(0, 5, m))          # random, N included
    else:
        s, _ = V.read_from(rng, ref, m, sub=0.05, indel=0.03, rev=bool(k % 2), n_rate=0.02)
    p = dict(M.DEF) if k % 2 else dict(ma=int(rng.integers(0, 16)), mi=int(rng.integers(0, 32)),
                                        go=int(rng.integers(0, 32)), ge=int(rng.integers(0, 32)),
                                        mn=int(rng.integers(0, 32)))
    rs, rl = 0, 0
    if k % 5 == 3:
        rs = int(rng.integers(0, len(ref)))
        rl = int(rng.integers(0, len(ref)))
    return dict(qs=s, p=p, id=k, fwd=bool(k % 4 != 1), rev=bool(k % 4 != 0), align=k % 6 != 5, rs=rs, rlen=rl)


def test_core_random():
    """40 random queries (lengths 1..128, random scoring, regions, strands, N) on 12,000 bases, a
    statistics request between them, the screen at the end"""
    rng = np.random.default_rng(21)
    ref = V.random_ref(rng, 12000)
    items = V.ref_datagrams(ref) + [M.dg_length(len(ref))]
    for k in range(40):
        items.append(M.dg_query(rand_query(rng, ref, k)))
        if k == 20:
            items += ["Q", b"DNS"]
    items += ["Q", b"DNS"]
    out = sim("core_random", items)
    compare(items, out, M.Board(16))


def test_core_edges():
    """one base; a zero match score (no hit); an empty region; a region at the very end; a perfect
    128-base read; no reference at all; the window clip; a new length (the plot restarts); a write
    into the reference while queries wait (it waits for them); the input at the Ethernet's pace,
    queries back to back"""
    rng = np.random.default_rng(22)
    ref = V.random_ref(rng, 4000)
    p = dict(M.DEF)
    items = [M.dg_query(dict(qs="ACGT", p=p, id=1)), M.dg_length(0), M.dg_query(dict(qs="ACGT", p=p, id=2))]
    items += V.ref_datagrams(ref) + [M.dg_length(len(ref))]
    perfect = "".join(M.LET[c] for c in ref[3872:4000])
    items += [M.dg_query(dict(qs="G", p=p, id=3)),
              M.dg_query(dict(qs="ACGTACGT", p=dict(p, ma=0), id=4)),
              M.dg_query(dict(qs="ACGTACGT", p=p, id=5, rs=4000)),
              M.dg_query(dict(qs="ACGTACGT", p=p, id=6, rs=3990, rlen=100)),
              M.dg_query(dict(qs=perfect, p=p, id=7, fwd=True, rev=True)),
              M.dg_query(dict(qs="".join(M.LET[c] for c in M.revcomp(ref[3872:4000])), p=p, id=8, rev=True, fwd=False))]
    q = "".join(M.LET[c] for c in np.concatenate([ref[100:164], ref[164 + 900:164 + 900 + 64]]))
    items.append(M.dg_query(dict(qs=q, p=dict(ma=2, mi=4, go=6, ge=0, mn=0), id=9)))       # clipped
    items += ["Q", b"DNS"]
    # paced like the cable (a byte every 8 engine clocks): queries pile up behind the busy engine
    for k in range(6):
        items.append(("pace", 8, M.dg_query(rand_query(rng, ref, 100 + k))))
    items.append(("pace", 8, M.dg_write(0, bytes([0x1B] * 50))))         # rewrite while queries run
    items.append(("pace", 8, M.dg_query(dict(qs="ACGTACGTACGT", p=p, id=200))))
    items += [M.dg_length(3000), M.dg_query(dict(qs=perfect[:40], p=p, id=201)), "Q", b"DNS"]
    out = sim("core_edges", items)
    model = M.Board(16)
    compare(items, out, model)
    assert model.cnt["clipped"] == 1


def test_core_bad():
    """bad datagrams of every kind between good ones: counted, unanswered, nothing else changes"""
    rng = np.random.default_rng(23)
    ref = V.random_ref(rng, 2000)
    q = M.dg_query(dict(qs="ACGTTGCA", p=dict(M.DEF), id=1))
    bads = [b"D", b"DN", b"DNW", b"DNx", b"XNS", b"DNQ" + q[3:-1], q + b"T", q[:6] + b"\x10" + q[7:],
            q[:7] + b"\x20" + q[8:], q[:10] + b"\x40" + q[11:], q[:11] + b"\x00" + q[12:],
            q[:11] + b"\x81" + q[12:] + b"A" * 121, b"DNL\x00" + M.be(65537, 4), b"DNL\x00" + M.be(5, 4) + b"\x00",
            b"DNW\x00" + M.be(6, 4) + b"\x01", M.dg_write(65532, b"\x01\x02"), b"DNW\x00" + M.be(1 << 30, 4) + b"\x01",
            M.dg_write(0, bytes(1400)) + b"\x00"]
    items = V.ref_datagrams(ref) + [M.dg_length(len(ref))]
    for k, b in enumerate(bads):
        items += [b, q] if k % 3 == 0 else [b, "Q", b"DNS"]
    items += ["Q", b"DNS"]
    out = sim("core_bad", items, frame=False)
    model = M.Board(16)
    compare(items, out, model)
    assert model.cnt["bad_datagrams"] == len(bads)


def test_core_full_size():
    """the board's own size: 2^20 bases (REF_AW = 20), a read near the very end, both strands"""
    rng = np.random.default_rng(24)
    ref = V.random_ref(rng, 1 << 20)
    items = V.ref_datagrams(ref) + [M.dg_length(len(ref))]
    s = "".join(M.LET[c] for c in M.revcomp(ref[(1 << 20) - 128:]))
    items.append(M.dg_query(dict(qs=s, p=dict(M.DEF), id=1, fwd=True, rev=True)))
    s2, _ = V.read_from(rng, ref, 100, sub=0.03, indel=0.01)
    items += [M.dg_query(dict(qs=s2, p=dict(M.DEF), id=2, fwd=True, rev=False)), "Q", b"DNS"]
    out = sim("core_full", items, ref_aw=20, frame=False)
    model = M.Board(20)
    compare(items, out, model, ref_aw=20)
    assert model.last["found"]
