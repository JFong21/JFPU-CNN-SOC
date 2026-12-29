"""The receiver core (wf_rx: front end, engine, decoder) against the model: every report
(start, CFO, status, rate, length, SIGNAL bits, PSDU bytes) the same, and the PSDUs right."""
import os

import numpy as np
import pytest

from wfdv import BUILD, HERE, M, build, rtl, run, stream, write_samples

SRCS = rtl("wf_pkg.sv", "wf_cordic.sv", "wf_fft.sv", "wf_front.sv", "wf_engine.sv", "wf_dec.sv", "wf_rx.sv") + \
    [os.path.join(HERE, "tb", "wf_rx_tb.sv")]


def run_rx(name, iq, gap=0, slow=0, seed=1):
    exe = build("wf_rx_tb", SRCS)
    d = os.path.join(BUILD, name)
    os.makedirs(d, exist_ok=True)
    write_samples(os.path.join(d, "in.txt"), iq)
    run(exe, name, ["+in=in.txt", "+out=out.txt", "+gap=%d" % gap, "+slow=%d" % slow, "+verilator+seed+%d" % seed])
    reps, cnt = [], None
    for line in open(os.path.join(d, "out.txt")):
        w = line.split()
        if w[0] == "REP":
            reps.append(dict(status=int(w[1]), rate=int(w[2]), length=int(w[3]), start=int(w[4]), cfo=int(w[5]),
                             signal=int(w[6], 16), psdu=bytes.fromhex(w[7]) if w[7] != "-" else b""))
        elif w[0] == "CNT":
            cnt = [int(v) for v in w[1:]]
    return reps, cnt


def compare(name, iq, **kw):
    R = M.Receiver(iq)
    want = R.run()
    got, cnt = run_rx(name, iq, **kw)
    assert len(got) == len(want), (len(got), len(want), got, want)
    for g, w in zip(got, want):
        wd = dict(status=w.status, rate=w.rate, length=w.length, start=w.start, cfo=M.wrap(w.cfo, 24),
                  signal=w.signal, psdu=w.psdu)
        assert g == wd, (g, wd)
    assert cnt[1] == R.stats["det"] and cnt[2] == R.stats["false"]
    return want, R.stats, cnt


@pytest.mark.parametrize("rate", [6, 9, 12, 18, 24, 36, 48, 54])
def test_rx_each_rate(rate):
    rng = np.random.default_rng(rate)
    specs = [dict(rate=rate, length=int(rng.integers(30, 300)), snr=30, cfo=float(rng.uniform(-200e3, 200e3)),
                  delay=50e-9) for _ in range(3)]
    iq, psdus = stream(rng, specs)
    want, st, cnt = compare("rx_rate%d" % rate, iq, gap=rate % 3)
    assert [w.psdu for w in want if w.status == 0] == psdus
