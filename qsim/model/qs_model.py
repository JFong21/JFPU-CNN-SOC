"""The quantum computer simulator's specification: every number the RTL computes, as integers of the
RTL's widths. qsim/rtl must give the same amplitudes, probabilities, measurement outcomes, shots,
display bytes and VGA pixels bit for bit. Guide: docs/learn/88-quantum-simulator.md.

The state: 2^NQ complex amplitudes (NQ = 16 qubits; a run may use nq = 1..16 of them), each two
W = 18-bit signed numbers (re, im) in block floating point: the true amplitude is
    a_i = (re_i + j im_i) 2^-(15 + E) / norm
with one exponent E for the whole state. The engine keeps the biggest component between 2^15 and
2^16 (one spare bit for a gate's growth: a 2x2 unitary can at most double a component), so the
biggest amplitude always has 16-17 significant bits however spread out the state is: 16 qubits in
equal superposition are 2^-8 each, stored as 2^15 with E = 8.

A gate is a 2x2 complex matrix U on target qubit t, with controls: for every pair of amplitudes
(i0, i1 = i0 | 2^t) whose index has bit t clear and (i0 & cmask) == cval (cmask without bit t):
    (a_i0, a_i1) <- U (a_i0, a_i1)
Pairs that fail the controls get the identity matrix instead (they still pass through, because
every pass also applies the block-floating-point shift). U's entries are CW = 25-bit signed numbers
with FB = 23 fraction bits (so -2 <= u < 2). One output component:
    acc = u.r a.r - u.i a.i + ...         (four 18 x 25 products, exact, 45 bits)
    out = sat18((acc + 2^(sh - 1)) >> sh) with sh = FB - s
where s is the shift the last pass asked for (block floating point: s = 15 - the position of the
leading one of the biggest |component| that pass wrote; -2 .. 15). E += s.

Each writing pass also works out, from what it writes:
    p_i  = re_i^2 + im_i^2                (36 bits)
    T    = sum p_i, M_q = sum of p_i over i with bit q set (52 bits): P(qubit q = 1) = M_q / T
    the display byte of every amplitude: hue (its phase in 16ths of a turn) and level (its size in
    half octaves below full scale, 0..15) -> {hue, level}
Measuring qubit q: r = (rand32 * T) >> 32; outcome 1 when r >= T - M_q; then the projection
diag(1, 0) or diag(0, 1) on q (a pass), then an identity pass (so the shift catches up at once).
Resetting qubit q is the same draw, then [[1, 0], [0, 0]] or [[0, 1], [0, 0]] (|1> moved to |0>).
A shot (a sample of the whole register without collapsing it): r = (rand32 * T) >> 32, the result
is the smallest index i with p_0 + ... + p_i > r (a pass that only reads).
rand32: xorshift32 (x ^= x << 13; x ^= x >> 17; x ^= x << 5), advanced before each draw. A seed s
sets x = fmix32(s ^ SEED_DEF) (1 if that is 0): MurmurHash3's finaliser, a bijection that changes
about half the bits for any change of the seed. xorshift is linear, so stepping it (the first
version stepped 32 times) never hides a small seed difference: seeds 0..3 gave first draws within
3 % of each other, and runs with neighbouring seeds measured the same outcomes.
"""
import math
import struct

import numpy as np

NQ = 16                    # qubits in the hardware
N = 1 << NQ                # amplitudes
LB = 4                     # lane bits: 16 lanes = 8 pair units, 16 memory banks
LANES = 1 << LB
W = 18                     # amplitude component bits
CW = 25                    # gate coefficient bits
FB = 23                    # their fraction bits
ONE = 1 << 15              # |0...0> after a reset (the normalised biggest component)
SMIN, SMAX = -2, 15        # the block-floating-point shift's range
PMAX = 512                 # program memory (instructions)
SHOTMAX = 4096             # shot buffer
PORT = 28950
SEED_DEF = 0x2545F491

OP_NOP, OP_GATE, OP_MEAS, OP_RESETQ, OP_RESET = 0, 1, 2, 3, 4
OP_NAMES = {OP_NOP: "nop", OP_GATE: "gate", OP_MEAS: "measure", OP_RESETQ: "resetq", OP_RESET: "reset"}

# the screen (qs_vga): the heat map of every amplitude, the qubit bars, the phase legend, the cbits
SW, SH = 640, 480
HX, HY, HS = 16, 16, 448   # heat map: left, top, size (pixels)
BX, BW = 480, 144          # bars: left, width; qubit q's bar is rows BY + BH_STEP q .. + BH
BY, BH_STEP, BH = 24, 26, 18
LGY, LGH, LGW = 448, 12, 9     # hue legend: top, height, swatch width (16 swatches from BX)
CBY, CBH, CBW = 464, 10, 9     # cbits: top, height, square pitch (16 squares from BX, 8 wide)
GRID_MIN_CB = 5            # grid lines between cells while 2^cb <= 32 (cells >= 14 pixels)
COL_GRID, COL_BAR, COL_BARBG, COL_CB0, COL_CB1 = 0x222, 0xFA0, 0x333, 0x222, 0x0F0


def s(v, w):
    """v as a w-bit two's complement number"""
    m = 1 << w
    v = v & (m - 1)
    return v - m if v >= m >> 1 else v


def sat(v, w=W):
    lo, hi = -(1 << (w - 1)), (1 << (w - 1)) - 1
    return np.clip(v, lo, hi) if isinstance(v, np.ndarray) else max(lo, min(hi, v))


def xorshift(x):
    x ^= (x << 13) & 0xFFFFFFFF
    x ^= x >> 17
    x ^= (x << 5) & 0xFFFFFFFF
    return x & 0xFFFFFFFF


FMIX_C1, FMIX_C2 = 0x85EBCA6B, 0xC2B2AE35


def fmix32(h):
    """MurmurHash3's 32-bit finaliser (qs_core does the two multiplies a bit a clock)"""
    h &= 0xFFFFFFFF
    h ^= h >> 16
    h = (h * FMIX_C1) & 0xFFFFFFFF
    h ^= h >> 13
    h = (h * FMIX_C2) & 0xFFFFFFFF
    return h ^ (h >> 16)


def seed_state(s):
    return fmix32(s ^ SEED_DEF) or 1


def bitlen(v):
    return int(v).bit_length()


# ---- gates: float matrices -> the engine's coefficients ----------------------------------------
CMAX = (1 << (CW - 1)) - 1


def quant(u):
    """a 2x2 complex matrix (floats) -> 8 coefficients u00r u00i u01r u01i u10r u10i u11r u11i"""
    u = np.asarray(u, complex).reshape(2, 2)
    out = []
    for z in (u[0, 0], u[0, 1], u[1, 0], u[1, 1]):
        for v in (z.real, z.imag):
            out.append(int(max(-CMAX, min(CMAX, round(v * (1 << FB))))))
    return tuple(out)


IDENT = quant(np.eye(2))
PROJ = [quant([[1, 0], [0, 0]]), quant([[0, 0], [0, 1]])]
RESETM = [quant([[1, 0], [0, 0]]), quant([[0, 1], [0, 0]])]


class Ins:
    """one instruction (wire record: ins_bytes)"""

    def __init__(self, op, t=0, u=IDENT, cmask=0, cval=0, ccmask=0, ccval=0, cbit=0, uf=None):
        self.op, self.t, self.u = op, t, tuple(u)
        self.cmask, self.cval, self.ccmask, self.ccval, self.cbit = cmask, cval, ccmask, ccval, cbit
        self.uf = uf               # the float matrix (the reference model's), if known

    def __repr__(self):
        return "Ins(%s t=%d cm=%x cv=%x cc=%x/%x cb=%d)" % (OP_NAMES.get(self.op, self.op), self.t, self.cmask,
                                                           self.cval, self.ccmask, self.ccval, self.cbit)


def gate(uf, t, controls=(), cvals=None, cond=None):
    """a gate from a float matrix; controls: qubits; cvals: their values (default all 1);
    cond: (ccmask, ccval) on the classical bits"""
    cm = 0
    cv = 0
    for k, q in enumerate(controls):
        cm |= 1 << q
        if cvals is None or cvals[k]:
            cv |= 1 << q
    cc = cond or (0, 0)
    return Ins(OP_GATE, t, quant(uf), cm, cv, cc[0], cc[1], uf=np.asarray(uf, complex).reshape(2, 2))


# the wire record of an instruction (44 bytes)
INS_BYTES = 44


def ins_bytes(i):
    return struct.pack(">BBBBHHHH8i", i.op, i.t, i.cbit, 0, i.cmask, i.cval, i.ccmask, i.ccval, *i.u)


def ins_from(b):
    """a wire record as qs_udp loads it: an op above 4, a qubit or a cbit above 15 makes it a nop;
    coefficients are clamped to +-CMAX (25 bits, and -2^24 is left out so that negating one, as the
    pair unit does for the imaginary parts, can't overflow)"""
    v = struct.unpack(">BBBBHHHH8i", b)
    u = tuple(max(-CMAX, min(CMAX, x)) for x in v[8:])
    if v[0] > OP_RESET or v[1] >= NQ or v[2] >= 16:
        return Ins(OP_NOP, 0, u, v[4], v[5], v[6], v[7], 0)
    return Ins(v[0], v[1], u, v[4], v[5], v[6], v[7], v[2])


# ---- the engine ----------------------------------------------------------------------------
def rnd_shift(acc, sh):
    return (acc + (1 << (sh - 1))) >> sh


def hue_level(re, im):
    """display byte {hue[3:0], level[3:0]} of amplitudes (numpy int arrays)"""
    re = np.asarray(re, np.int64)
    im = np.asarray(im, np.int64)
    q = np.where(re >= 0, np.where(im >= 0, 0, 3), np.where(im >= 0, 1, 2))
    x = np.select([q == 0, q == 1, q == 2], [re, im, -re], -im)
    y = np.select([q == 0, q == 1, q == 2], [im, -re, -im], re)
    hi = np.maximum(x, y)
    lo = np.minimum(x, y)

    def sub(lo, hi):
        return ((lo << 8) > hi * 51).astype(np.int64) + ((lo << 8) > hi * 171).astype(np.int64)
    idx = np.where(y <= x, sub(y, x), 4 - sub(x, y))
    hue = (4 * q + idx) & 15
    m = hi + (lo >> 2) + (lo >> 3)
    L = np.zeros_like(m)
    for b in range(1, 20):
        L = np.where(m >= (1 << b), b, L)
    f = np.where(L >= 1, (m >> np.maximum(L - 1, 0)) & 1, 0)
    lev = np.clip(2 * L + f - 15, 0, 15)
    lev = np.where(m == 0, 0, lev)
    return (hue << 4) | lev


def chosen_bits(t, nq):
    """the four index bits a pass sweeps across the 16 lanes in one clock: t and the three of 0..3
    whose (bit mod 4) differs from t's (so the 16 lanes' banks, index bits folded mod 4, all differ)"""
    return [t] + [b for b in range(LB) if b != t % LB]


def fold(i):
    i = int(i)
    return (i ^ (i >> 4) ^ (i >> 8) ^ (i >> 12)) & 15


class QSim:
    """the engine and its controller (qs_core): state, display, program, counters"""

    def __init__(self, nq=NQ):
        self.re = np.zeros(N, np.int64)
        self.im = np.zeros(N, np.int64)
        self.disp = np.zeros(N, np.int64)
        self.prog = [Ins(OP_NOP) for _ in range(PMAX)]
        self.shotbuf = [0] * SHOTMAX
        self.rng = SEED_DEF
        self.nq = nq
        self.E = 0
        self.s_pend = 0
        self.creg = 0
        self.T = 0
        self.M = [0] * NQ
        self.n_ins = 0
        self.n_pass = 0
        self.n_sat = 0
        self.n_shots = 0
        self.outcomes = []         # (instruction index in the run, qubit, outcome) of each measurement
        self.reset()

    # -- passes --
    def _after_write(self, lo, hi):
        """marginals, display, the next shift, from what a pass wrote over [lo, hi)"""
        re, im = self.re[lo:hi], self.im[lo:hi]
        p = re * re + im * im
        self.T = int(p.sum())
        idx = np.arange(lo, hi)
        self.M = [int(p[(idx >> q) & 1 == 1].sum()) for q in range(NQ)]
        self.disp[lo:hi] = hue_level(re, im)
        mx = int(np.bitwise_or.reduce(np.concatenate([np.abs(re), np.abs(im)]))) if hi > lo else 0
        self.s_pend = 0 if mx == 0 else max(SMIN, min(SMAX, 15 - (bitlen(mx) - 1)))
        self.n_pass += 1

    def span(self):
        return 1 << max(self.nq, LB)

    def reset(self):
        """the reset pass: every amplitude 0 but |0...0> = ONE (over all 2^16), E = 0"""
        self.re[:] = 0
        self.im[:] = 0
        self.re[0] = ONE
        self.E = 0
        self._after_write(0, N)

    def apply(self, t, u, cmask=0, cval=0):
        """one writing pass: gate u (8 coefficients) on target t with controls"""
        n = self.span()
        s_ = self.s_pend
        sh = FB - s_
        cm = cmask & ~(1 << t) & 0xFFFF
        cv = cval & cm
        i0 = np.arange(n)
        i0 = i0[(i0 >> t) & 1 == 0]
        i1 = i0 | (1 << t)
        en = (i0 & cm) == cv
        U = np.array(u, np.int64)
        I = np.array(IDENT, np.int64)
        c = np.where(en[:, None], U[None, :], I[None, :])
        a0r, a0i, a1r, a1i = self.re[i0], self.im[i0], self.re[i1], self.im[i1]

        def comp(ar, ai, br, bi, kr, ki, lr, li):
            # (kr + j ki)(ar + j ai) + (lr + j li)(br + j bi)
            re_ = kr * ar - ki * ai + lr * br - li * bi
            im_ = kr * ai + ki * ar + lr * bi + li * br
            return re_, im_
        o0r, o0i = comp(a0r, a0i, a1r, a1i, c[:, 0], c[:, 1], c[:, 2], c[:, 3])
        o1r, o1i = comp(a0r, a0i, a1r, a1i, c[:, 4], c[:, 5], c[:, 6], c[:, 7])
        outs = []
        for v in (o0r, o0i, o1r, o1i):
            r = rnd_shift(v, sh)
            self.n_sat += int(((r > (1 << (W - 1)) - 1) | (r < -(1 << (W - 1)))).sum())
            outs.append(sat(r))
        self.re[i0], self.im[i0], self.re[i1], self.im[i1] = outs
        self.E += s_
        self._after_write(0, n)

    def draw(self):
        self.rng = xorshift(self.rng)
        return (self.rng * self.T) >> 32

    def sample(self, thr=None):
        """one shot: a read-only pass in index order (thr: the threshold, else a draw)"""
        r = self.draw() if thr is None else thr
        n = self.span()
        p = self.re[:n] * self.re[:n] + self.im[:n] * self.im[:n]
        c = np.cumsum(p)
        hits = np.nonzero(c > r)[0]
        self.n_pass += 1
        return int(hits[0]) if len(hits) else n - 1

    def measure_draw(self, q):
        r = self.draw()
        return 1 if r >= self.T - self.M[q] else 0

    # -- instructions --
    def execute(self, ins):
        """one instruction; returns the measurement outcome (or None)"""
        if (self.creg & ins.ccmask) != ins.ccval:
            self.n_ins += 1
            return None
        out = None
        if ins.op in (OP_GATE, OP_MEAS, OP_RESETQ) and ins.t >= self.nq:
            pass                   # a qubit the run doesn't have: skipped (as qs_core does)
        elif ins.op == OP_GATE:
            self.apply(ins.t, ins.u, ins.cmask, ins.cval)
        elif ins.op in (OP_MEAS, OP_RESETQ):
            out = self.measure_draw(ins.t)
            self.apply(ins.t, (PROJ if ins.op == OP_MEAS else RESETM)[out])
            self.apply(0, IDENT)
            if ins.op == OP_MEAS:
                self.creg = (self.creg & ~(1 << ins.cbit)) | (out << ins.cbit)
        elif ins.op == OP_RESET:
            self.reset()
        self.n_ins += 1
        return out

    def load(self, a, inss):
        for k, i in enumerate(inss):
            self.prog[a + k] = i

    def run(self, a, n):
        self.outcomes = []
        for k in range(n):
            o = self.execute(self.prog[a + k])
            if o is not None:
                self.outcomes.append((k, self.prog[a + k].t, o))

    def shots(self, n):
        for k in range(n):
            self.shotbuf[k] = self.sample()
        self.n_shots = n

    def set_nq(self, nq):
        self.nq = nq
        self.creg = 0
        self.reset()

    def zero(self):
        self.creg = 0
        self.reset()

    # -- views --
    def amps(self):
        """the state as complex floats, normalised"""
        n = 1 << self.nq
        a = (self.re[:n] + 1j * self.im[:n]).astype(complex)
        nrm = np.linalg.norm(a)
        return a / nrm if nrm else a

    def probs1(self):
        return [self.M[q] / self.T if self.T else 0.0 for q in range(NQ)]

    def bars(self):
        return [(self.M[q] * BW) // self.T if (self.T and q < self.nq) else 0 for q in range(NQ)]


# ---- the float reference (complex128, exact matrices) ----------------------------------------
class Ref:
    def __init__(self, nq):
        self.nq = nq
        self.a = np.zeros(1 << nq, complex)
        self.a[0] = 1
        self.creg = 0

    def apply(self, uf, t, cmask=0, cval=0):
        n = 1 << self.nq
        cm = cmask & ~(1 << t)
        cv = cval & cm
        i0 = np.arange(n)
        i0 = i0[((i0 >> t) & 1 == 0) & ((i0 & cm) == cv)]
        i1 = i0 | (1 << t)
        a0, a1 = self.a[i0].copy(), self.a[i1].copy()
        self.a[i0] = uf[0, 0] * a0 + uf[0, 1] * a1
        self.a[i1] = uf[1, 0] * a0 + uf[1, 1] * a1

    def execute(self, ins, outcome=None):
        """the instruction with the same measurement outcome as the hardware's"""
        if (self.creg & ins.ccmask) != ins.ccval:
            return
        if ins.op in (OP_GATE, OP_MEAS, OP_RESETQ) and ins.t >= self.nq:
            return
        if ins.op == OP_GATE:
            uf = ins.uf if ins.uf is not None else np.array(
                [[complex(ins.u[0], ins.u[1]), complex(ins.u[2], ins.u[3])],
                 [complex(ins.u[4], ins.u[5]), complex(ins.u[6], ins.u[7])]]) / (1 << FB)
            self.apply(uf, ins.t, ins.cmask, ins.cval)
        elif ins.op in (OP_MEAS, OP_RESETQ):
            m = [np.array([[1, 0], [0, 0]], complex), np.array([[0, 0], [0, 1]], complex)]
            if ins.op == OP_RESETQ:
                m = [m[0], np.array([[0, 1], [0, 0]], complex)]
            self.apply(m[outcome], ins.t)
            self.a /= np.linalg.norm(self.a)
            if ins.op == OP_MEAS:
                self.creg = (self.creg & ~(1 << ins.cbit)) | (outcome << ins.cbit)
        elif ins.op == OP_RESET:
            self.a[:] = 0
            self.a[0] = 1

    def probs(self):
        return np.abs(self.a) ** 2


def fidelity(a, b):
    return abs(np.vdot(a, b)) ** 2 / (np.vdot(a, a).real * np.vdot(b, b).real)


# ---- the screen ------------------------------------------------------------------------------
def palette():
    """display byte {hue, level} -> RGB444: the hue's colour (HSV, full saturation) times the
    level's brightness (level 0 black, 15 full)"""
    pal = []
    for b in range(256):
        h, lev = b >> 4, b & 15
        if lev == 0:
            pal.append(0)
            continue
        v = (lev / 15.0) ** 0.8
        hh = h / 16.0 * 6.0
        k = int(hh)
        f = hh - k
        rgb = [(1, f, 0), (1 - f, 1, 0), (0, 1, f), (0, 1 - f, 1), (f, 0, 1), (1, 0, 1 - f)][k % 6]
        r, g, bb = (min(15, int(round(c * v * 15))) for c in rgb)
        pal.append((r << 8) | (g << 4) | bb)
    return pal


PAL = palette()


def grid_dims(nq):
    """heat-map layout: index = (row << cb) | col"""
    cb = (nq + 1) // 2
    return cb, nq - cb


def screen(sim):
    """the VGA picture (480 x 640 RGB444) for the simulator's display memory, nq, bars and cbits"""
    img = np.zeros((SH, SW), np.int64)
    cb, rb = grid_dims(sim.nq)
    xs = np.arange(HS)
    col = (xs << cb) // HS
    row = (xs << rb) // HS
    idx = (row[:, None] << cb) | col[None, :]
    pix = np.array(PAL, np.int64)[sim.disp[idx]]
    if cb <= GRID_MIN_CB:
        gx_ = np.concatenate([[False], col[1:] != col[:-1]])
        pix[:, gx_] = COL_GRID
    if rb <= GRID_MIN_CB:
        gy_ = np.concatenate([[False], row[1:] != row[:-1]])
        pix[gy_, :] = COL_GRID
    img[HY:HY + HS, HX:HX + HS] = pix
    bars = sim.bars()
    for q in range(sim.nq):
        y0 = BY + BH_STEP * q
        img[y0:y0 + BH, BX:BX + BW] = COL_BARBG
        img[y0:y0 + BH, BX:BX + bars[q]] = COL_BAR
    for h in range(16):
        img[LGY:LGY + LGH, BX + LGW * h:BX + LGW * (h + 1)] = PAL[(h << 4) | 15]
    for k in range(16):
        img[CBY:CBY + CBH, BX + CBW * k:BX + CBW * k + 8] = COL_CB1 if (sim.creg >> k) & 1 else COL_CB0
    return img


# ---- timing ------------------------------------------------------------------------------------
def groups(nq, full=False):
    """clocks of groups one pass issues"""
    return (1 << NQ) // LANES if full else max(1, (1 << nq) // LANES)


# ---- the protocol (rtl/qs_udp.sv; README "Protocol") --------------------------------------------
LMAX = 32                  # instructions in one 'L'
AMAX = 180                 # amplitudes in one 'A' reply
BMAX = 255                 # shots in one 'B' reply
STATS = ["n_ins", "n_pass", "pass_clk", "flags", "creg", "E", "s_pend", "dgrams", "bad", "replies",
         "shots", "frames", "run_clk", "sat", "loaded", "rng"]
SIGNED = ("E", "s_pend")


def load_dgram(i, inss):
    return b"L\0" + struct.pack(">HBB", i, len(inss), 0) + b"".join(ins_bytes(x) for x in inss)


def n_dgram(n):
    return b"N\0" + struct.pack(">H", n)


def run_dgram(i, n, fpg=0):
    return b"R\0" + struct.pack(">HHB", i, n, fpg)


def shots_dgram(n):
    return b"H\0" + struct.pack(">H", n)


def seed_dgram(s):
    return b"E\0" + struct.pack(">I", s)


def amp_dgram(i, cnt):
    return b"A\0" + struct.pack(">HB", i, cnt)


def shotrd_dgram(i, cnt):
    return b"B\0" + struct.pack(">HB", i, cnt)


def parse_stats(pl):
    assert pl[:2] == b"QS" and len(pl) == 2 + 4 * len(STATS), (pl[:2], len(pl))
    vals = struct.unpack(">%dI" % len(STATS), pl[2:])
    d = dict(zip(STATS, vals))
    for k in SIGNED:
        d[k] = s(d[k], 32)
    f = d["flags"]
    d.update(busy=f & 1, running=(f >> 1) & 1, shooting=(f >> 2) & 1, nq=(f >> 8) & 31, pc=(f >> 16) & 511)
    return d


def parse_amps(pl):
    assert pl[:2] == b"QA", pl[:2]
    cnt, i, e = struct.unpack(">BHi", pl[2:9])
    v = struct.unpack(">%di" % (2 * cnt), pl[9:9 + 8 * cnt])
    assert len(pl) == 9 + 8 * cnt
    return i, e, [(v[2 * k], v[2 * k + 1]) for k in range(cnt)]


def parse_shots(pl):
    assert pl[:2] == b"QB", pl[:2]
    cnt, i = struct.unpack(">BH", pl[2:5])
    assert len(pl) == 5 + 2 * cnt
    return i, list(struct.unpack(">%dH" % cnt, pl[5:]))


def parse_marg(pl):
    assert pl[:2] == b"QM" and len(pl) == 2 + 8 * 17, (pl[:2], len(pl))
    v = struct.unpack(">17Q", pl[2:])
    return v[0], list(v[1:])


def pass_clocks(nq, full=False):
    """clocks of one writing pass, go to done (qs_engine: the groups, then 25 to drain)"""
    return groups(nq, full) + 25
