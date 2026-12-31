"""ld_core (loader, decoder, output engine, pictures, screen) against the model, with ld_udp's
side driven as the stack would (ldpc/dv/tb/ld_core_tb.sv).

    python3 -m pytest -q ldpc/dv/test_core.py        (make -C ldpc test)
Checks: every codeword's iterations and stop, the counters (codewords, iterations, not
converged, bits corrected, the test-payload error counts), each second's codewords and average
iterations, both pictures bit for bit, and a whole VGA frame off the pins == ld_model.screen().
"""
import os

import numpy as np
import pytest

import lddv as V
from lddv import C, M, RTL, TB

SRCS = V.core_srcs() + [os.path.join(TB, "ld_core_tb.sv")]


def run(name, items, extra=()):
    exe = V.build("ld_core_tb", SRCS)
    d = os.path.join(V.BUILD, name)
    os.makedirs(d, exist_ok=True)
    V.write_core_stim(os.path.join(d, "stim.txt"), items)
    V.run(exe, name, ["+in=stim.txt", "+out=out.txt"] + list(extra))
    return V.parse_core(os.path.join(d, "out.txt"))


def model(items):
    b = M.Board()
    res = [b.apply(it["q"], it["rate"], it["cw"], it.get("seq", 0), it.get("maxit", M.MAXIT_DEF),
                   it.get("test", False)) for it in items]
    return b, res


def check_counts(out, b, res):
    bad = []
    if len(out["D"]) != len(res):
        bad.append("%d codewords decoded, %d sent" % (len(out["D"]), len(res)))
    for i, ((it, cv, _), r) in enumerate(zip(out["D"], res)):
        if it != r["iters"][0] or cv != int(r["conv"][0]):
            bad.append("codeword %d: iters %d/%d conv %d/%d" % (i, it, r["iters"][0], cv, r["conv"][0]))
    c = b.cnt
    want = [c["cw"], c["unconv"], c["iters"], c["fixed"], c["tcw"], c["tbits"], c["raw_err"], c["dec_err"], c["cw_err"]]
    if out["S"] != want:
        bad.append("counters %s, model %s" % (out["S"], want))
    # each second: codewords and iterations per codeword (tenths) over the second
    prev = (0, 0)
    for c0, i0, cws, avg in out["A"]:
        dc, di = c0 - prev[0], i0 - prev[1]
        if cws != dc or avg != (10 * di // dc if dc else 0):
            bad.append("second ending at %d codewords: %d/s avg %d, want %d, %d" % (c0, cws, avg, dc,
                                                                                    10 * di // dc if dc else 0))
        prev = (c0, i0)
    return bad


def test_mixed():
    """test-payload codewords: every rate, noise from hopeless to clean, iteration limits 1..64,
    byte paces 1, 2, 4 clocks, back to back and with gaps (the decoder slower than a byte a
    clock: the loader waits for a free bank)"""
    rng = np.random.default_rng(21)
    items = []
    base = {"1/2": 1.25, "2/3": 2.0, "3/4": 2.5, "5/6": 3.25}
    for i in range(48):
        rate = C.RATES[i % 4]
        eb = base[rate] + rng.choice([-1.5, -0.5, 0.0, 0.5, 2.0])
        maxit = int(rng.choice([1, 3, 12, 20, 64]))
        cw, seq = int(rng.integers(0, 65536)), int(rng.integers(0, 65536))
        info = M.prbs_bits(M.prbs_seed(seq, cw), C.k(rate))[None, :]
        _, llr = M.channel_llr(rng, C.encode(info, rate), eb, rate)
        items.append(dict(q=M.quantize(llr)[0], rate=rate, maxit=maxit, test=True, cw=cw, seq=seq,
                          pace=["fast", "mid", "slow"][i % 3], gap=int(rng.choice([0, 0, 500, 120_000]))))
    out = run("core_mixed", items)
    b, res = model(items)
    bad = check_counts(out, b, res)
    assert not bad, "\n".join(bad[:10])
    assert b.cnt["raw_err"] > 0 and b.cnt["unconv"] > 0 and b.cnt["dec_err"] > 0, "the mix should have hard cases"
    assert len(out["A"]) >= 2


@pytest.mark.parametrize("rate,eb", [("3/4", 3.0), ("1/2", 1.0)])
def test_picture(rate, eb):
    """a whole picture through the channel at the waterfall: both pictures in the frame buffers bit
    for bit (rate 3/4: codewords end mid pixel), then the VGA pins == the model's screen"""
    rng = np.random.default_rng(5)
    pic = V.test_picture()
    infos = M.picture_info(pic, rate)
    _, llr = M.channel_llr(rng, C.encode(infos, rate), eb, rate)
    q = M.quantize(llr)
    items = [dict(q=q[i], rate=rate, maxit=20, cw=i, seq=7, pace="fast") for i in range(len(q))]
    # codeword numbers past the picture must draw nothing, including those whose first half pixel
    # (cw x k/6) wraps an 18-bit address back into the picture, and the largest number
    h6 = C.k(rate) // 6
    junk = C.encode(rng.integers(0, 2, (3, C.k(rate))).astype(np.uint8), rate)
    jq = M.quantize(M.channel_llr(rng, junk, eb + 3, rate)[1])
    for j, cw in enumerate([-(-(1 << 18) // h6), -(-(1 << 18) // h6) + 7, 65535]):
        items.append(dict(q=jq[j], rate=rate, maxit=20, cw=cw, seq=7, pace="fast"))
    out = run("core_pic_" + rate.replace("/", ""), items, ["+pics", "+vga"])
    b, res = model(items)
    bad = check_counts(out, b, res)
    raw, dec = b.pictures()
    hr, hd = out["P"]
    if (hr != raw).any() or (hd != dec).any():
        bad.append("pictures: %d raw and %d decoded pixels differ" % ((hr != raw).sum(), (hd != dec).sum()))
    assert (raw != pic).any(), "the channel should damage the picture"
    c = b.cnt
    a = out["A"][-1]
    vals = dict(cw=c["cw"], cws=a[2], avg=a[3], maxit=20, unconv=c["unconv"], fixed=c["fixed"], tbits=c["tbits"],
                raw_err=c["raw_err"], dec_err=c["dec_err"], cw_err=c["cw_err"], bad=3)
    want = M.screen(raw, dec, rate, vals)
    if out["V"] is None:
        bad.append("no VGA frame")
    elif (out["V"] != want).any():
        y, x = np.argwhere(out["V"] != want)[0]
        bad.append("VGA: %d pixels differ, first (%d, %d) %03x vs %03x" % ((out["V"] != want).sum(), y, x,
                                                                          out["V"][y, x], want[y, x]))
    assert not bad, "\n".join(bad[:10])
