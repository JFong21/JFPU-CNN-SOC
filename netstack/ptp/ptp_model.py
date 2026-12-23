"""Bit-exact Python twin of rtl/ptp_slave.sv's arithmetic and rtl/ptp_clock.sv, plus the gains.

    gains(interval_s)        linuxptp's PI gains for a sync interval, as the RTL's Q16 numbers
    Servo                    the slave's state machine on timestamps: sync(), delay_resp()
    Phc                      ptp_clock: the board's time, edge by edge, in exact integers

Timestamps are (seconds, nanoseconds) pairs, as PTP sends them and the RTL keeps them.
dv/test_ptp.py checks the RTL against Servo message by message; ptp_sim.py runs Servo and
Phc for hours of simulated time against a modelled master clock and network.
"""
from dataclasses import dataclass, field

NS_PER_CLK = 20                       # 50 MHz
PPB_UNITS = NS_PER_CLK * 1e-9 * 2**32  # rate units (2^-32 ns per clock) per ppb: 85.9
BILLION = 1_000_000_000
HALF_S = 500_000_000


def gains(interval_s, fest=1, kp_scale=0.7, ki_scale=0.3, kp_exp=-0.3, ki_exp=0.4,
          kp_norm_max=0.7, ki_norm_max=0.3):
    """linuxptp pi.c's kp and ki for a sync interval (ppb per ns of offset), turned into the
    RTL's KP_Q16, KI_Q16, plus KF_Q16 for the two-sample frequency estimate taken fest Syncs
    apart (1/(fest T) ppb per ns of offset change). Returns the RTL's four parameters."""
    kp = min(kp_scale * interval_s ** kp_exp, kp_norm_max / interval_s)
    ki = min(ki_scale * interval_s ** ki_exp, ki_norm_max / interval_s)
    kf = 1.0 / (interval_s * fest)
    q = lambda g: int(round(g * PPB_UNITS * 65536))
    return {"KP_Q16": q(kp), "KI_Q16": q(ki), "KF_Q16": q(kf), "FEST": fest}


def to_ns(ts):
    return ts[0] * BILLION + ts[1]


def from_ns(n):
    return divmod(n, BILLION)


def tdiff(a, b):
    """the RTL's tdiff: (far, a - b in ns); far when the seconds differ by more than one"""
    sd = (a[0] - b[0]) & (2**48 - 1)
    nd = a[1] - b[1]
    if sd == 1:
        return False, nd + BILLION
    if sd == 2**48 - 1:
        return False, nd - BILLION
    return sd != 0, nd


def corr_ns(c):
    """correctionField (signed 64-bit ns * 2^16) -> ns, rounded down like >>> 16"""
    c &= 2**64 - 1
    if c >= 2**63:
        c -= 2**64
    return c >> 16


def s64(v):
    v &= 2**64 - 1
    return v - 2**64 if v >= 2**63 else v


def s32(v):
    v &= 2**32 - 1
    return v - 2**32 if v >= 2**31 else v


def sat34(v):
    return max(-(2**33), min(2**33 - 1, v))


@dataclass
class Servo:
    KP_Q16: int = 3_940_650
    KI_Q16: int = 1_688_850
    KF_Q16: int = 5_629_500
    FEST: int = 1
    FIRST_STEP_NS: int = 100
    RELOCK_NS: int = 1_000_000
    MAX_RATE: int = 42_949_673
    MPD_SH: int = 3
    PHY_RX_NS: int = 0
    PHY_TX_NS: int = 0
    servo: int = 0                    # 0 UNLOCKED, 1 WAIT1, 2 WAIT2, 3 LOCKED
    rate: int = 0
    integ: int = 0
    o1: int = 0
    o1_seq: int = 0
    auto_seq: int = 0
    ms: int = 0
    ms_v: bool = False
    mpd: int = 0
    mpd_v: bool = False
    offset: int = 0
    n_sync: int = 0
    n_dresp: int = 0
    n_step: int = 0
    steps: list = field(default_factory=list)   # (step_sec, step_ns) in order

    def clamp(self, v):
        return max(-self.MAX_RATE, min(self.MAX_RATE, v))

    def _step(self, sec, ns):
        self.steps.append((sec & (2**48 - 1), ns))
        self.ms_v = False
        self.n_step = (self.n_step + 1) & 0xFFFF
        return (sec, ns)

    def sync(self, t1, t2, corr=0, seq=None):
        """a Sync with its t1 (from the Follow_Up, or the Sync itself) and corr, the sum of
        the correction fields in ns (corr_ns of each), and its sequenceId (None: one more
        than the last, i.e. no Sync was lost). Returns the step done, or None. The caller
        must forget an outstanding Delay_Req when a step is returned (the RTL does)."""
        if seq is None:
            seq = (self.auto_seq + 1) & 0xFFFF
        self.auto_seq = seq
        self.n_sync = (self.n_sync + 1) & 0xFFFF
        far, d = tdiff(t2, t1)
        v = s64(d - corr - self.PHY_RX_NS)
        if self.servo == 0 or far or abs(v) >= HALF_S:
            sd = (t1[0] - t2[0]) & (2**48 - 1)
            nd = t1[1] - t2[1]
            if nd > HALF_S:
                nd -= BILLION
                sd = (sd + 1) & (2**48 - 1)
            elif nd < -HALF_S:
                nd += BILLION
                sd = (sd - 1) & (2**48 - 1)
            self.servo = 1
            return self._step(sd, nd)
        self.ms, self.ms_v = v, True
        if not self.mpd_v:
            return None
        o = s64(self.ms - self.mpd)
        self.offset = s32(o)
        if abs(o) >= HALF_S:
            self.servo = 0
            return None
        if self.servo == 1:
            self.o1, self.o1_seq, self.servo = o, seq, 2
            return None
        if self.servo == 2:
            gap = (seq - self.o1_seq) & 0xFFFF
            if gap > self.FEST:                 # a Sync went missing: start the baseline again
                self.o1, self.o1_seq = o, seq
            if gap != self.FEST:
                return None
            prod = sat34(o - self.o1) * self.KF_Q16
            self.rate = self.integ = self.clamp(self.rate - (prod >> 16))
            self.servo = 3
            if abs(o) > self.FIRST_STEP_NS:
                return self._step(0, -o)
            return None
        if abs(o) > self.RELOCK_NS:
            self.servo = 1
            return None
        self.integ = self.clamp(self.integ - ((sat34(o) * self.KI_Q16) >> 16))
        self.rate = self.clamp(self.integ - ((sat34(o) * self.KP_Q16) >> 16))
        return None

    def delay_resp(self, t3, t4, corr=0):
        """a Delay_Resp's t4 for the Delay_Req sent at t3 (corr: its correction in ns)"""
        self.n_dresp = (self.n_dresp + 1) & 0xFFFF
        far, d = tdiff(t4, t3)
        if far or not self.ms_v:
            return
        sample = s64(d - corr - self.PHY_TX_NS + self.ms) >> 1
        if self.mpd_v:
            self.mpd = s32(self.mpd + (s64(sample - self.mpd) >> self.MPD_SH))
        else:
            self.mpd = s32(sample)
        self.mpd_v = True


class Phc:
    """ptp_clock as one exact number: F = time in 2^-32 ns. Edge n's value (the time held
    during [n, n+1)) is F0 + (n - n0) * (20 * 2^32 + rate). The RTL folds ns into seconds,
    which changes nothing about F."""

    def __init__(self, start_ns=0):
        self.n0, self.f0, self.rate = 0, start_ns << 32, 0

    def at(self, n):
        return self.f0 + (n - self.n0) * ((NS_PER_CLK << 32) + self.rate)

    def ts(self, n):
        """(seconds, ns) at edge n, as the RTL shows it"""
        return from_ns(self.at(n) >> 32)

    def set_rate(self, n, rate):
        """the new rate counts from the increment made at edge n + 1"""
        self.f0, self.n0, self.rate = self.at(n), n, rate

    def step(self, n, sec, ns):
        """a step taken at edge n (added on top of that edge's increment)"""
        if sec >= 2**47:
            sec -= 2**48
        self.f0, self.n0 = self.at(n) + ((sec * BILLION + ns) << 32), n
