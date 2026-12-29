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


def test_rx_low_snr_mixed():
    """weak packets: SIGNAL errors, FCS errors and missed packets must match the model exactly;
    input gaps and a slow reader"""
    rng = np.random.default_rng(11)
    specs = [dict(rate=int(rng.choice([6, 12, 24, 36, 54])), length=int(rng.integers(20, 200)),
                  snr=float(rng.uniform(1, 14)), cfo=float(rng.uniform(-230e3, 230e3)),
                  delay=float(rng.choice([0, 50e-9, 150e-9]))) for _ in range(24)]
    iq, _ = stream(rng, specs)
    want, st, cnt = compare("rx_low_snr", iq, gap=2, slow=3000)
    print(st)
    assert st["sig_bad"] > 0 and st["fcs_bad"] > 0 and st["ok"] > 0


def test_rx_lengths_and_back_to_back():
    """the shortest PSDUs (1..5 octets), long ones (1500 at 6 Mbit/s, 4095 at 54) and packets
    50 samples apart, samples on every clock"""
    rng = np.random.default_rng(12)
    specs = [dict(rate=r, length=n, snr=35, cfo=float(rng.uniform(-100e3, 100e3)))
             for r, n in ((6, 1), (54, 2), (12, 4), (24, 5), (6, 1500), (54, 4095), (36, 3), (9, 64))]
    iq, psdus = stream(rng, specs, gap=(50, 60))
    want, st, cnt = compare("rx_lengths", iq, gap=0, slow=200)
    assert len(want) == len(specs)
    assert [w.length for w in want] == [len(p) for p in psdus]
    assert [w.psdu for w in want if w.length >= 4] == [p for p in psdus if len(p) >= 4]


def test_rx_throughput():
    """samples on every clock, 54 Mbit/s 1500-octet frames back to back: clocks per sample the
    core needs (the front end stalls when the decoder falls behind)"""
    rng = np.random.default_rng(13)
    specs = [dict(rate=54, length=1500, snr=35) for _ in range(3)]
    iq, psdus = stream(rng, specs, gap=(320, 321), tail=400)
    want, st, cnt = compare("rx_throughput", iq, gap=0)
    cps = cnt[3] / cnt[0]
    print("\n%d samples in %d clocks: %.2f clocks/sample = %.1f Msample/s at 50 MHz" % (cnt[0], cnt[3], cps, 50 / cps))
    assert [w.psdu for w in want] == psdus
    assert cps < 6
