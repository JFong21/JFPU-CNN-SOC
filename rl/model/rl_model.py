"""The learner the chip runs: DQN (Q-learning with a neural network, replay memory and a target
network) on the paddle game, in two arithmetics on the same random streams.

  Agent(cfg, seed, fixed=True)   the chip, bit for bit: integers, rounding and saturation exactly
                                 as rl/rtl does them (rl_core.sv). This is the spec.
  Agent(cfg, seed, fixed=False)  the same algorithm in float64: the software reference. Same first
                                 weights (the chip's integers / 2^20), same epsilon schedule, same
                                 replay sampling; only the arithmetic differs.

One *decision* = look at the game, pick an action (epsilon-greedy), hold it for SKIP game steps
(stopping early at a hit or a miss), store the transition, then train on one minibatch of B
transitions drawn from the replay memory (once WARMUP transitions are stored).

Numbers (fixed): inputs x Q.12 (rl_game.features). Weights: 24-bit masters Q.20 (range +-8); the
network multiplies with w >> 8 (Q.12, 16 bits). Hidden h = sat16(relu(round(sum w x >> 12))), Q.12.
Q values sat16(round(... >> 12)), Q.12. Gradients add up over the minibatch in Q.24; the update is
W -= round(G >> (9 + LR)), i.e. learning rate 2^-LR on the minibatch mean, saturated to 24 bits.
"""
import numpy as np
import rl_game as G

NI, NA = 6, 3
M32 = 0xFFFFFFFF


class Cfg:
    H = 64                 # hidden units (the chip's lanes)
    B = 32                 # minibatch
    LR = 4                 # learning rate 2^-LR (on the minibatch mean)
    GSH = 5                # gamma = 1 - 2^-GSH
    REPLAY = 16384         # replay memory entries (a power of two)
    TARGET = 1024          # decisions between target network copies
    WARMUP = 1024          # transitions stored before training starts
    EPS_MIN = 2048         # epsilon floor, /65536; epsilon = max(EPS_MIN, 65535 - t) / 65536
    SKIP = 4               # game steps an action is held
    LR_STEP = 17           # the learning rate halves every 2^LR_STEP decisions (0: never) ...
    LR_END = 7             # ... down to 2^-LR_END
    EXAM_EVERY = 2048      # decisions between exams (a point on the learning curve)
    EXAM_LEN = 1024        # decisions of greedy play an exam takes
    EXAM_SEED = 0x5EED     # the exam game's seed (the same game every exam)

    def __init__(self, **kw):
        for k, v in kw.items():
            if not hasattr(Cfg, k):
                raise KeyError(k)
            setattr(self, k, v)


def rshift_round(v, s):
    """Arithmetic shift right by s with round-half-up: the RTL's (v + 2^(s-1)) >>> s."""
    return (v + (1 << (s - 1))) >> s


def sat(v, bits):
    lo, hi = -(1 << (bits - 1)), (1 << (bits - 1)) - 1
    return np.clip(v, lo, hi)


class Rng:
    """xorshift32 stream (rl_game.xorshift32)."""

    def __init__(self, seed):
        self.s = seed & M32 or 1

    def next(self):
        self.s = G.xorshift32(self.s)
        return self.s


def seeds(seed):
    """The four xorshift32 seeds (init, act, replay, game) the chip derives from a 16-bit seed."""
    s = seed & 0xFFFF
    return [((s << 16) | (0x1D2B + 0x3C6F * k)) & M32 or 1 for k in range(4)]


def pack(st):
    """A game state as the chip stores it: bx 8 | by 7 | vx 4 (signed) | vy 1 (1 = down) | cx 8."""
    bx, by, vx, vy, cx = st
    return bx | by << 8 | (vx & 15) << 15 | (vy > 0) << 19 | cx << 20


def unpack(p):
    vx = (p >> 15) & 15
    return (p & 255, (p >> 8) & 127, vx - 16 if vx & 8 else vx, G.VY if (p >> 19) & 1 else -G.VY,
            (p >> 20) & 255)


FEAT_LUT = None


def feats(packed):
    """Features of packed states (array) -> int64 [n, 6]."""
    p = np.asarray(packed, dtype=np.int64)
    bx, by = p & 255, (p >> 8) & 127
    vx = (p >> 15) & 15
    vx = np.where(vx & 8, vx - 16, vx)
    vy = np.where((p >> 19) & 1, G.VY, -G.VY)
    cx = (p >> 20) & 255
    return np.stack([(bx - 80) << 5, (by - 56) << 6, vx << 9, vy << 9, (cx - 80) << 5, (bx - cx) << 5], -1)


def act(g, a, skip):
    """Hold action a for up to skip game steps; stops early at a hit or a miss."""
    for _ in range(skip):
        r, d = g.step(a)
        if r:
            return r, d
    return 0, False


class Agent:
    TRACK = False          # keep the largest magnitudes the fixed-point path reaches (dv/test_model.py)

    def __init__(self, cfg, seed, fixed=True):
        self.c, self.fixed = cfg, fixed
        self.peak = dict(z=0, tree=0, dh=0, g=0, w=0)
        si, sa, sr, sg = seeds(seed)
        self.r_act, self.r_rep = Rng(sa), Rng(sr)
        self.game = G.Game(sg)
        ri = Rng(si)
        H = cfg.H
        # first weights: int16 from the init stream << 3 (Q.20, +-0.25); biases 0. Order: lane j
        # takes W1[j, 0..5] then W2[0..2, j], lanes in order (the RTL's init walk).
        W1 = np.zeros((H, NI), np.int64)
        W2 = np.zeros((NA, H), np.int64)
        for j in range(H):
            for i in range(NI):
                W1[j, i] = (((ri.next() >> 16) ^ 0x8000) - 0x8000) << 3
            for a in range(NA):
                W2[a, j] = (((ri.next() >> 16) ^ 0x8000) - 0x8000) << 3
        self.W1, self.b1 = W1, np.zeros(H, np.int64)
        self.W2, self.b2 = W2, np.zeros(NA, np.int64)
        if not fixed:
            self.W1, self.b1, self.W2, self.b2 = (v / 2.0 ** 20 for v in (W1, self.b1, W2, self.b2))
        self.sync()
        self.mem = np.zeros(cfg.REPLAY, np.int64)      # 64-bit entries, see store()
        self.n = 0          # transitions stored (saturates at 2^31 in the RTL: not reached here)
        self.t = 0          # decisions
        self.hits = self.miss = 0   # training game, since the last curve point
        self.points = []            # (exam %, training %) every EXAM_EVERY decisions

    # ---- network ----------------------------------------------------------------------------
    def params(self):
        return self.W1, self.b1, self.W2, self.b2

    def sync(self):
        if self.fixed:
            self.T = tuple(v >> 8 for v in self.params())
        else:
            self.T = tuple(v.copy() for v in self.params())

    def quant(self):
        """Weights as the network multiplies with them."""
        return tuple(v >> 8 for v in self.params()) if self.fixed else self.params()

    def fwd(self, P, x):
        """x [n, 6] -> (h [n, H], q [n, 3]). x is Q.12 ints; float divides by 4096."""
        W1, b1, W2, b2 = P
        if self.fixed:
            z = x @ W1.T + (b1 << 12)
            h = sat(np.maximum(0, rshift_round(z, 12)), 16)
            tr = h @ W2.T
            if self.TRACK:
                self._peak("z", z)
                self._peak("tree", tr)
            q = sat(rshift_round(tr + (b2 << 12), 12), 16)
            return h, q
        h = np.maximum(0, (x / 4096.0) @ W1.T + b1)
        return h, h @ W2.T + b2

    def _peak(self, k, v):
        self.peak[k] = max(self.peak[k], int(np.abs(v).max()))

    def greedy(self, packed):
        q = self.fwd(self.quant(), feats([packed]))[1][0]
        return int(np.argmax(q))          # first of equal maxima (the RTL's strict > scan)

    # ---- one decision -----------------------------------------------------------------------
    def epsilon(self):
        return max(self.c.EPS_MIN, 65535 - self.t)

    def lr_shift(self):
        c = self.c
        return min(c.LR_END, c.LR + (self.t >> c.LR_STEP)) if c.LR_STEP else c.LR

    def choose(self, packed):
        r = self.r_act.next()
        if (r & 0xFFFF) < self.epsilon():
            return ((r >> 16) * 3) >> 16
        return self.greedy(packed)

    def store(self, s, a, r, d, s2):
        """Entry: s 28 | a 2 | reward+1 2 | done 1 | s' 28 (bits 0..27, 28..29, 30..31, 32, 33..60)."""
        self.mem[self.n % self.c.REPLAY] = s | a << 28 | (r + 1) << 30 | int(d) << 32 | s2 << 33
        self.n += 1

    def decide(self):
        s = pack(self.game.state())
        a = self.choose(s)
        r, d = act(self.game, a, self.c.SKIP)
        self.hits += r > 0
        self.miss += r < 0
        self.store(s, a, r, d, pack(self.game.state()))
        if self.n >= self.c.WARMUP:
            self.train()
        self.t += 1
        if self.t % self.c.TARGET == 0:
            self.sync()
        if self.t % self.c.EXAM_EVERY == 0:
            h, m = evaluate(self, self.c.EXAM_LEN, self.c.EXAM_SEED)
            self.points.append((pct(h, m), pct(self.hits, self.miss)))
            self.hits = self.miss = 0
        return a, r, d

    def batch(self):
        c = self.c
        valid = min(self.n, c.REPLAY)
        idx = np.array([((self.r_rep.next() >> 16) * valid) >> 16 for _ in range(c.B)])
        e = self.mem[idx]
        s, a = e & ((1 << 28) - 1), (e >> 28) & 3
        r, d, s2 = ((e >> 30) & 3) - 1, (e >> 32) & 1, (e >> 33) & ((1 << 28) - 1)
        return idx, s, a, r, d, s2

    def train(self):
        c = self.c
        _, s, a, r, d, s2 = self.batch()
        x, x2 = feats(s), feats(s2)
        P = self.quant()
        h, q = self.fwd(P, x)
        qn = self.fwd(self.T, x2)[1].max(1)
        ar = np.arange(c.B)
        if self.fixed:
            y = (r << 12) + np.where(d == 1, 0, qn - (qn >> c.GSH))
            e = np.clip(q[ar, a] - y, -4096, 4096)
            W2q = P[2]
            dh = np.where(h > 0, rshift_round(e[:, None] * W2q[a], 12), 0)      # [B, H]
            g1 = dh.T @ x                                                     # Q.24 sums
            gb1 = dh.sum(0) << 12
            g2 = np.zeros((NA, c.H), np.int64)
            gb2 = np.zeros(NA, np.int64)
            for k in range(NA):
                m = a == k
                g2[k] = (e[m, None] * h[m]).sum(0)
                gb2[k] = e[m].sum() << 12
            sh = 9 + self.lr_shift()
            if self.TRACK:
                for k, v in (("dh", dh), ("g", g1), ("g", gb1), ("g", g2), ("g", gb2)):
                    self._peak(k, v)
            for p, g in ((self.W1, g1), (self.b1, gb1), (self.W2, g2), (self.b2, gb2)):
                p[...] = sat(p - rshift_round(g, sh), 24)
        else:
            y = r + np.where(d == 1, 0, qn * (1 - 2.0 ** -c.GSH))
            e = np.clip(q[ar, a] - y, -1, 1)
            dh = (e[:, None] * self.W2[a]) * (h > 0)
            xf = x / 4096.0
            lr = 2.0 ** -self.lr_shift() / c.B
            g2 = np.zeros((NA, c.H))
            gb2 = np.zeros(NA)
            np.add.at(g2, a, e[:, None] * h)
            np.add.at(gb2, a, e)
            self.W1 -= lr * (dh.T @ xf)
            self.b1 -= lr * dh.sum(0)
            self.W2 -= lr * g2
            self.b2 -= lr * gb2


def pct(h, m):
    """Hit rate in whole percent, as the chip's divider gives it."""
    return 100 * h // (h + m) if h + m else 0


def evaluate(agent, decisions=5000, seed=0x5EED):
    """Greedy play (no exploration) on a separate game: (hits, misses)."""
    g = G.Game(seed)
    hits = miss = 0
    for _ in range(decisions):
        r, _ = act(g, agent.greedy(pack(g.state())), agent.c.SKIP)
        hits += r > 0
        miss += r < 0
    return hits, miss


def run(cfg, seed, decisions, fixed=True, verbose=False):
    """decisions of learning; returns the agent (its .points is the chip's learning curve)."""
    ag = Agent(cfg, seed, fixed)
    for t in range(decisions):
        ag.decide()
        if verbose and (t + 1) % cfg.EXAM_EVERY == 0 and len(ag.points) % 8 == 0:
            print("%7d exam %3d%%  training %3d%%" % ((t + 1,) + ag.points[-1]), flush=True)
    return ag


if __name__ == "__main__":
    import sys
    fx = "float" not in sys.argv
    run(Cfg(), int(sys.argv[1]) if len(sys.argv) > 1 else 1, 200_000, fixed=fx, verbose=True)
