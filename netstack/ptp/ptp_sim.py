#!/usr/bin/env python3
"""Long simulated runs of the board's PTP slave against a modelled master and network.

Everything here is SIMULATED. The servo and the board clock are bit-exact copies of the RTL
(ptp_model.py, checked against the RTL by dv/test_ptp.py); the master, the oscillators and the
network are models with the numbers below, not measurements. Real hardware adds things that
are not modelled: the PHYs' real latencies and their asymmetry (a constant error of half the
asymmetry), the PC's own timestamping, and anything a switch does.

What is modelled:
  * the board's time base is its 50 MHz clock: every RMII event happens on one of its edges.
    A frame arriving at the board's PHY lands on the next edge (the PHY's receive FIFO
    re-times it to REF_CLK), so receive stamps are late by 0..20 ns, uniformly;
  * the master's clock runs at a frequency offset y(t) against the board's crystal: a start
    offset, a slow temperature swing (sine), and a random walk;
  * the master's NIC stamps with a granularity (8 ns: a common PC NIC);
  * each frame's path delay: a fixed part, plus jitter each way (PHY FIFOs, or a switch's
    queues), drawn independently, so it averages out but doesn't cancel per packet;
  * the RTL's processing time: the servo's new rate and steps take effect a few microseconds
    after the message that caused them.

    python3 netstack/ptp/ptp_sim.py                  # the scenarios table (docs/learn/11-ptp.md)
    python3 netstack/ptp/ptp_sim.py --hours 2 --scenario switch --plot out.png
"""
import argparse
import math
import random

from ptp_model import BILLION, NS_PER_CLK, Phc, Servo, from_ns, gains

SCENARIOS = {
    # name: description, model knobs
    "direct": ("PC with a hardware-timestamping NIC, direct cable",
               dict(ppm=40.0, temp_ppm=1.0, temp_period_s=600.0, walk_ppb=0.5,
                    delay_ns=600.0, jitter_ns=40.0, jitter_kind="uniform", master_g_ns=8)),
    "switch": ("same, through a lightly loaded switch (queueing jitter, exponential)",
               dict(ppm=40.0, temp_ppm=1.0, temp_period_s=600.0, walk_ppb=0.5,
                    delay_ns=2_000.0, jitter_ns=500.0, jitter_kind="exp", master_g_ns=8)),
    "sw_ts": ("PC with software timestamps (ptp4l -S): tens of us of jitter",
              dict(ppm=40.0, temp_ppm=1.0, temp_period_s=600.0, walk_ppb=0.5,
                   delay_ns=20_000.0, jitter_ns=10_000.0, jitter_kind="exp", master_g_ns=1000)),
    "hot": ("direct cable, board warming fast: 5 ppm swing every 2 minutes",
            dict(ppm=-60.0, temp_ppm=5.0, temp_period_s=120.0, walk_ppb=2.0,
                 delay_ns=600.0, jitter_ns=40.0, jitter_kind="uniform", master_g_ns=8)),
}


class Master:
    """the master's clock M(t) against board time t (ns): M(t) = M0 + t + integral of y"""

    def __init__(self, rng, ppm, temp_ppm, temp_period_s, walk_ppb, start_ns, g_ns):
        self.rng, self.ppm, self.temp, self.per = rng, ppm, temp_ppm, temp_period_s
        self.walk_ppb, self.m0, self.g = walk_ppb, start_ns, g_ns
        self.sec = 0                   # piecewise per second: y fixed within each second
        self.f = [0.0]                 # integral of (1 + y) at whole seconds, ns, minus t
        self.ys = []
        self.walk = 0.0

    def _y(self, k):
        while len(self.ys) <= k:
            j = len(self.ys)
            self.walk += self.rng.gauss(0.0, self.walk_ppb) * 1e-9
            self.ys.append(self.ppm * 1e-6 + self.temp * 1e-6 * math.sin(2 * math.pi * j / self.per)
                           + self.walk)
            self.f.append(self.f[-1] + 1e9 * self.ys[-1])
        return self.ys[k]

    def time(self, t):
        """M(t) in ns as an exact integer part (m0) + a float (small) -> int ns"""
        k = int(t // 1e9)
        y = self._y(k)
        extra = self.f[k] + (t - k * 1e9) * y
        return self.m0 + int(math.floor(t + extra))

    def stamp(self, t):
        m = self.time(t)
        return from_ns(m - m % self.g)


def run(scenario="direct", hours=1.0, interval_s=1.0, seed=1, sample_s=0.25, fest=1):
    desc, kn = SCENARIOS[scenario]
    rng = random.Random(seed)
    m = Master(rng, kn["ppm"], kn["temp_ppm"], kn["temp_period_s"], kn["walk_ppb"],
               start_ns=1_766_000_000 * BILLION + 123_456_789, g_ns=kn["master_g_ns"])
    servo = Servo(**gains(interval_s, fest))
    phc = Phc(0)
    proc_clk = 20                       # the RTL's work after a message: well under 1 us

    def jit():
        j = kn["jitter_ns"]
        return rng.uniform(0, j) if kn["jitter_kind"] == "uniform" else rng.expovariate(1 / j)

    def edge_after(t):
        return int(math.ceil(t / NS_PER_CLK))

    def apply(n, res):
        if res is not None:
            phc.step(n + 1, *res)
        if servo.rate != phc.rate:
            phc.set_rate(n + 1, servo.rate)

    end = hours * 3600e9
    t = 1e6 * rng.random()             # first Sync
    next_sample = sample_s * 1e9
    errs = []                          # (t_s, true error ns, servo state, reported offset)
    lock_t = None
    seq = 0                            # the Syncs' sequenceId
    while t < end:
        # sample the true error up to this Sync (the clock's history is final up to here)
        while next_sample < t:
            n = int(next_sample // NS_PER_CLK)
            err = (phc.at(n) >> 32) - m.time(n * NS_PER_CLK)
            errs.append((next_sample / 1e9, err, servo.servo, servo.offset))
            if lock_t is None and servo.servo == 3 and abs(err) < 1000:
                lock_t = next_sample / 1e9
            next_sample += sample_s * 1e9
        # Sync: leaves the master at t (t1), reaches the board's RMII at the next edge
        t1 = m.stamp(t)
        n2 = edge_after(t + kn["delay_ns"] + jit())
        t2 = phc.ts(n2)
        # Follow_Up arrives ~30 us later; the servo works on it then
        n_fu = n2 + 1500
        seq = (seq + 1) & 0xFFFF
        res = servo.sync(t1, t2, seq=seq)
        apply(n_fu + proc_clk, res)
        if res is None:
            # Delay_Req goes out right after (unless the clock just jumped)
            n3 = n_fu + proc_clk + 200
            t3 = phc.ts(n3)
            t4 = m.stamp(n3 * NS_PER_CLK + kn["delay_ns"] + jit())
            servo.delay_resp(t3, t4)  # Delay_Resp arrives ~100 us later
            apply(n3 + 5000, None)
        t += interval_s * 1e9
    return desc, errs, lock_t, servo


def stats(errs, after_s):
    e = [x[1] for x in errs if x[0] >= after_s]
    if not e:
        return None
    mean = sum(e) / len(e)
    rms = math.sqrt(sum(v * v for v in e) / len(e))
    e_sorted = sorted(abs(v) for v in e)
    return dict(n=len(e), mean=mean, rms=rms, p99=e_sorted[int(0.99 * (len(e) - 1))],
                worst=e_sorted[-1])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scenario", choices=list(SCENARIOS) + ["all"], default="all")
    ap.add_argument("--hours", type=float, default=1.0)
    ap.add_argument("--interval", type=float, default=1.0, help="sync interval, s")
    ap.add_argument("--fest", type=int, default=1, help="Syncs between the frequency samples")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--settle", type=float, default=120.0, help="seconds left out of the stats")
    ap.add_argument("--plot", help="PNG of the true error over time (needs matplotlib)")
    a = ap.parse_args()
    names = list(SCENARIOS) if a.scenario == "all" else [a.scenario]
    print(f"SIMULATED (models, not measurements): {a.hours} h per scenario, "
          f"sync every {a.interval} s (FEST {a.fest}), stats after the first {a.settle:.0f} s")
    print(f"{'scenario':8} {'locked<1us':>10} {'mean':>9} {'rms':>9} {'p99 |e|':>9} {'worst':>9}  (ns)")
    runs = {}
    for name in names:
        desc, errs, lock_t, servo = run(name, a.hours, a.interval, a.seed, fest=a.fest)
        s = stats(errs, a.settle)
        runs[name] = errs
        lk = f"{lock_t:.1f} s" if lock_t is not None else "never"
        print(f"{name:8} {lk:>10} {s['mean']:9.1f} {s['rms']:9.1f} {s['p99']:9.0f} {s['worst']:9.0f}"
              f"  {desc}; steps {servo.n_step}")
    if a.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(len(runs), 1, figsize=(9, 2.4 * len(runs)), squeeze=False)
        for axi, (name, errs) in zip(ax[:, 0], runs.items()):
            xs = [x[0] for x in errs if x[0] >= 10]
            ys = [x[1] for x in errs if x[0] >= 10]
            axi.plot(xs, ys, lw=0.6)
            axi.set_ylabel("board - master, ns")
            axi.set_title(f"{name} (simulated)", fontsize=9)
        ax[-1, 0].set_xlabel("s")
        fig.tight_layout()
        fig.savefig(a.plot, dpi=110)


if __name__ == "__main__":
    main()
