"""The paddle game the chip plays, as integers: this module is the spec the RTL (rl_game.sv) matches.

Field 160 x 120 pixels. A paddle 16 wide on row PY = 112 moves 2 pixels a step left, not at all,
or right (actions 0, 1, 2). The ball moves (vx, vy) a step, vx in +-1..6, vy = +-4, bounces off the
side walls and the top. When it comes down to the paddle row it is either hit (reward +1; it goes
back up, with vx set by where on the paddle it landed) or missed (reward -1, the step is terminal,
and a new ball is served from the top at a random x and vx). Nothing here is a copy of a real game.
"""
W, H, PY, PW, PS, VY = 160, 120, 112, 16, 2, 4
HALF = PW // 2
CX_MIN, CX_MAX = HALF, W - HALF            # paddle centre range 8..152
VXS = (-6, -5, -4, -3, -2, -1, 1, 2, 3, 4, 5, 6)
MAG = (1, 1, 2, 2, 3, 4, 4, 5, 5, 6)     # |vx| after a hit, by |ball x - paddle centre| 0..9

M32 = 0xFFFFFFFF


def xorshift32(s):
    """One step of Marsaglia's xorshift32 (13, 17, 5): the RTL's random number generators."""
    s ^= (s << 13) & M32
    s ^= s >> 17
    s ^= (s << 5) & M32
    return s & M32


class Game:
    """Game state: bx, by (ball), vx, vy, cx (paddle centre). rng: xorshift32 state (never 0)."""

    def __init__(self, seed):
        self.rng = seed & M32 or 1
        self.cx = W // 2
        self.serve()

    def rand(self):
        self.rng = xorshift32(self.rng)
        return self.rng

    def serve(self):
        r = self.rand()
        self.bx = 8 + ((r & 0xFFFF) * 144 >> 16)          # 8..151
        self.vx = VXS[((r >> 16) & 0xFFFF) * 12 >> 16]
        self.by, self.vy = 0, VY

    def state(self):
        return (self.bx, self.by, self.vx, self.vy, self.cx)

    def set_state(self, st):
        self.bx, self.by, self.vx, self.vy, self.cx = st

    def step(self, a):
        """Returns (reward, done). done: a miss (the new ball is already served)."""
        self.cx = min(CX_MAX, max(CX_MIN, self.cx + (a - 1) * PS))
        x, y = self.bx + self.vx, self.by + self.vy
        if x < 0:
            x, self.vx = -x, -self.vx
        elif x > W - 1:
            x, self.vx = 2 * (W - 1) - x, -self.vx
        if y <= 0:
            y, self.vy = -y, VY
        self.bx, self.by = x, y
        if y >= PY:                                         # vy is +4 here: y steps 0, 4, .., 112
            off = x - self.cx
            if -HALF - 1 <= off <= HALF + 1:
                mag = MAG[abs(off)]
                if off != 0:
                    self.vx = mag if off > 0 else -mag
                self.by, self.vy = 2 * PY - y, -VY
                return 1, False
            self.serve()
            return -1, True
        return 0, False


def features(st):
    """The network's six inputs, Q.12 fixed point, all by shifts (so the RTL needs no multiplier)."""
    bx, by, vx, vy, cx = st
    return [(bx - 80) << 5, (by - 56) << 6, vx << 9, vy << 9, (cx - 80) << 5, (bx - cx) << 5]


# ---- hand-written players -------------------------------------------------------------------
def follow(st):
    """Move the paddle toward the ball's x now."""
    bx, _, _, _, cx = st
    return 2 if bx > cx + 1 else 0 if bx < cx - 1 else 1


def landing_x(st):
    """Where the ball will be when it next reaches the paddle row (walls folded in)."""
    bx, by, vx, vy, _ = st
    steps = (PY - by) // VY if vy > 0 else (by + PY) // VY
    x = bx + vx * steps
    period = 2 * (W - 1)
    x %= period
    return period - x if x > W - 1 else x


def predict(st):
    """Move toward where the ball will land: the best a player can do with the rules known."""
    t, cx = landing_x(st), st[4]
    return 2 if t > cx + 1 else 0 if t < cx - 1 else 1


def evaluate(policy, steps=50_000, seed=0x5EED):
    """Hits and misses of policy(state) over a fixed number of steps of a game with its own seed."""
    g = Game(seed)
    hits = miss = 0
    for _ in range(steps):
        r, _ = g.step(policy(g.state()))
        hits += r > 0
        miss += r < 0
    return hits, miss


if __name__ == "__main__":
    import random
    rnd = random.Random(1)
    for name, p in (("random", lambda s: rnd.randrange(3)), ("follow", follow), ("predict", predict)):
        h, m = evaluate(p)
        print(f"{name:8s} hits {h:6d} misses {m:6d} hit rate {100 * h / max(1, h + m):5.1f}%")
