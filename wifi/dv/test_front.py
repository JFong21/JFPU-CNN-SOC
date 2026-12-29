"""wf_front (detection, timing, CFO) against the model: every packet found at the same sample
with the same CFO, the same false alarm count, with random input gaps and engine delays."""
import os

import numpy as np
import pytest

from wfdv import BUILD, M, build, rtl, run, stream, write_samples, HERE

SRCS = rtl("wf_pkg.sv", "wf_cordic.sv", "wf_front.sv") + [os.path.join(HERE, "tb", "wf_front_tb.sv")]


def check(name, iq, seed=1, gap=3):
    R = M.Receiver(iq)
    reps = R.run()
    exe = build("wf_front_tb", SRCS)
    d = os.path.join(BUILD, name)
    os.makedirs(d, exist_ok=True)
    write_samples(os.path.join(d, "in.txt"), iq)
    with open(os.path.join(d, "ends.txt"), "w") as f:
        for r in reps:
            f.write("%d\n" % r.dbg["end"])
    run(exe, name, ["+in=in.txt", "+ends=ends.txt", "+out=out.txt", "+seed=%d" % seed, "+gap=%d" % gap,
                    "+verilator+seed+%d" % seed])
    pk, cnt = [], None
    for line in open(os.path.join(d, "out.txt")):
        w = line.split()
        if w[0] == "PKT":
            pk.append((int(w[1]), int(w[2])))
        elif w[0] == "CNT":
            cnt = [int(v) for v in w[1:]]
    want = [(r.start, M.wrap(r.cfo, 24)) for r in reps]
    assert pk == want, (pk, want)
    assert cnt[0] == R.stats["det"] and cnt[1] == R.stats["false"], (cnt, R.stats)
    return reps, R.stats


@pytest.mark.parametrize("seed", [1, 2])
def test_front_packets(seed):
    rng = np.random.default_rng(seed)
    specs = [dict(rate=int(rng.choice([6, 12, 24, 54])), length=int(rng.integers(20, 120)),
                  snr=float(rng.uniform(5, 30)), cfo=float(rng.uniform(-220e3, 220e3)),
                  delay=float(rng.choice([0, 50e-9, 100e-9]))) for _ in range(8)]
    reps, st = check("front_%d" % seed, stream(rng, specs)[0], seed=seed, gap=seed)
    print(len(reps), st)
    assert len(reps) >= 6
