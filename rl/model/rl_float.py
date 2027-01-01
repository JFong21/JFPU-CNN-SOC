"""Floating-point DQN on the paddle game: the software reference the chip is compared against.

Same algorithm and hyperparameters as the chip's (rl_fixed.py), float64 arithmetic. The game is
the chip's own integer game (rl_game.py).
"""
import numpy as np
import rl_game as G

NI, NA = 6, 3


class Cfg:
    H = 32            # hidden units
    gamma = 1 - 1 / 32
    lr = 2 ** -8
    replay = 4096
    target_every = 1024
    eps_steps = 32768  # epsilon 1 -> eps_min over these many steps
    eps_min = 1 / 32
    warmup = 1024
    train_per_step = 1
    steps = 200_000
    adam = False
    double = False
    skip = 4           # game steps a decision (the action is held)

    def __init__(self, **kw):
        for k, v in kw.items():
            setattr(self, k, v)


class FloatAgent:
    def __init__(self, cfg, seed):
        self.c = cfg
        self.rs = np.random.RandomState(seed)
        H = cfg.H
        self.W1 = self.rs.uniform(-1, 1, (H, NI)) * np.sqrt(6 / (NI + H))
        self.b1 = np.zeros(H)
        self.W2 = self.rs.uniform(-1, 1, (NA, H)) * np.sqrt(6 / (H + NA))
        self.b2 = np.zeros(NA)
        self.sync()
        if cfg.adam:
            self.m = [np.zeros_like(p) for p in self.params()]
            self.v = [np.zeros_like(p) for p in self.params()]
            self.t = 0

    def params(self):
        return [self.W1, self.b1, self.W2, self.b2]

    def sync(self):
        self.T = [p.copy() for p in self.params()]

    @staticmethod
    def fwd(P, x):
        W1, b1, W2, b2 = P
        h = np.maximum(0, W1 @ x + b1)
        return h, W2 @ h + b2

    def q(self, x):
        return self.fwd(self.params(), x)[1]

    def train(self, x, a, r, d, x2):
        c = self.c
        y = r
        if not d:
            qt = self.fwd(self.T, x2)[1]
            y += c.gamma * (qt[int(np.argmax(self.q(x2)))] if c.double else qt.max())
        h, q = self.fwd(self.params(), x)
        e = np.clip(q[a] - y, -1, 1)
        dh = e * self.W2[a] * (h > 0)
        g2 = np.zeros_like(self.W2); g2[a] = e * h
        gb2 = np.zeros(NA); gb2[a] = e
        grads = [np.outer(dh, x), dh, g2, gb2]
        if c.adam:
            self.t += 1
            for p, g, m, v in zip(self.params(), grads, self.m, self.v):
                m *= 0.9; m += 0.1 * g; v *= 0.999; v += 0.001 * g * g
                p -= 1e-3 * (m / (1 - 0.9 ** self.t)) / (np.sqrt(v / (1 - 0.999 ** self.t)) + 1e-8)
        else:
            for p, g in zip(self.params(), grads):
                p -= c.lr * g


def feat(st):
    return np.array(G.features(st), dtype=float) / 4096


def act(g, a, skip):
    """Hold action a for up to skip game steps; stops early at a hit or a miss."""
    for _ in range(skip):
        r, d = g.step(a)
        if r:
            return r, d
    return 0, False


def evaluate(policy, skip, decisions=5000, seed=0x5EED):
    g = G.Game(seed)
    hits = miss = 0
    for _ in range(decisions):
        r, _ = act(g, policy(g.state()), skip)
        hits += r > 0
        miss += r < 0
    return hits, miss


def run(cfg, seed, log_every=10_000, verbose=False):
    rs = np.random.RandomState(seed + 1000)
    ag = FloatAgent(cfg, seed)
    g = G.Game(seed * 7919 + 1)
    buf = [None] * cfg.replay
    n = 0
    curve = []
    hits = miss = 0
    for t in range(cfg.steps):
        st = g.state()
        x = feat(st)
        eps = max(cfg.eps_min, 1 - t * (1 - cfg.eps_min) / cfg.eps_steps)
        a = rs.randint(3) if rs.rand() < eps else int(np.argmax(ag.q(x)))
        r, d = act(g, a, cfg.skip)
        hits += r > 0; miss += r < 0
        buf[n % cfg.replay] = (x, a, r, d, feat(g.state()))
        n += 1
        if n >= cfg.warmup:
            for _ in range(cfg.train_per_step):
                ag.train(*buf[rs.randint(min(n, cfg.replay))])
        if (t + 1) % cfg.target_every == 0:
            ag.sync()
        if (t + 1) % log_every == 0:
            ev = evaluate(lambda s: int(np.argmax(ag.q(feat(s)))), cfg.skip)
            curve.append((t + 1, 100 * hits / max(1, hits + miss), 100 * ev[0] / max(1, sum(ev))))
            if verbose:
                print(curve[-1], flush=True)
            hits = miss = 0
    return ag, curve


if __name__ == "__main__":
    import sys
    run(Cfg(), int(sys.argv[1]) if len(sys.argv) > 1 else 1, verbose=True)
