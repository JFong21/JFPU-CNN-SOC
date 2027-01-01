"""ab_trk alone against ab_model.Tracker: slot reuse after an aircraft is gone, the scrub, and the
table time wrapping after 7.95 h (adsb/dv/tb/ab_trk_tb.sv), which the core tests can't reach.

    python3 -m pytest -q adsb/dv/test_trk.py
"""
import os

import abdv as V
from abdv import M, TB


def model_lines():
    trk = M.Tracker()
    out = []

    def df11(icao, u):
        bits = M.bytes_to_bits(bytes([(11 << 3) | 5]) + icao.to_bytes(3, "big") + bytes(3), 56)
        trk.apply(dict(tick=5 * (u << M.TSH), bits=bits, corrected=0, h=0))

    def settle(u):
        trk.scrub(u)
        out.append("V %016x" % sum(a["valid"] << i for i, a in enumerate(trk.ac)))

    def dump(s, u):
        a = trk.ac[s]
        out.append("D %d %d %06x" % (s, int(bool(trk.live(a, u))), a["icao"]))

    df11(0xC0FFEE, 0)
    df11(0xABCDEF, 1)
    settle(1)
    df11(0xABCDEF, M.EXP_T + 10)
    settle(M.EXP_T + 10)
    dump(0, M.EXP_T + 10)
    dump(1, M.EXP_T + 10)
    settle(M.EXP_T + 10 + M.GONE_T - 1)
    settle(M.EXP_T + 10 + M.GONE_T)
    dump(0, M.EXP_T + 10)                  # 2^24 ticks later, mod 2^24
    return out


def test_slot_reuse_scrub_wrap():
    srcs = [os.path.join(V.RTL, f) for f in ("ab_pkg.sv", "ab_trk.sv")] + [os.path.join(TB, "ab_trk_tb.sv")]
    exe = V.build("ab_trk_tb", srcs)
    d = V.run(exe, "trk", ["+out=out.txt"])
    got = [l.strip() for l in open(os.path.join(d, "out.txt")) if l.strip()]
    want = model_lines()
    assert got == want, "\n".join(["rtl:"] + got + ["model:"] + want)
    # what the lines mean: ABCDEF moved to slot 0, slot 1 freed; scrubbed at GONE_T; no ghost
    assert want[2] == "D 0 1 abcdef" and want[1].endswith("0000000000000001")
    assert want[-2].endswith("0000000000000000") and want[-1].startswith("D 0 0")
