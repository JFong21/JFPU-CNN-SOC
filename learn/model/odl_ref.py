#!/usr/bin/env python3
"""The on-device learning engine's arithmetic, exactly (guide 50). This is the spec of truth.

The engine (learn/rtl/odl.sv) and the firmware-only trainer (fw/odl_sw.h) must match this bit
for bit: the same scores, the same probabilities, the same weights after every training step.

The layer it trains is the digit network's last one: fc, 400 int8 features -> 10 scores.

Numbers
  x      int8 features, pool2's output (0..127 after ReLU), 400 of them
  W      int16 master weights, W = w8 << 7 at the start, so the original int8 weights are W >> 7
         and there is one bit of headroom above the int8 range
  B      int32 master biases, B = b << 7 at the start (the same scale as x * W)
  acc    B + sum(x * W), exact (needs 33 bits; the engine's accumulator has 36)
  score  acc >> 7, saturated to int32: with the starting weights, exactly the accelerator's
         fc scores

One training step on (x, label y)
  1. forward: acc[k] for the 10 classes, amax = the largest
  2. softmax in base 2, in fixed point:
       d[k] = min(amax - acc[k], 2^24 - 1)            how far below the winner, in acc units
       u[k] = (d[k] * KM) >> KS                       the same in log2 units, Q8 (8 fraction bits)
       e[k] = EXP2[u[k] & 255] >> (u[k] >> 8)          2^-u, Q15 (0 once u >= 16.0)
       S    = sum e[k]                                 >= 32768: the winner's e is 1.0
       R    = 2^34 // S                                one division per step
       p[k] = (e[k] * R + 2^18) >> 19                  the probabilities, Q15
     KM / 2^KS = (score scale) * log2(e) * 2^8, so u is the logit gap in log2 units
  3. gradient of the cross-entropy loss: g[k] = p[k] - (32768 if k == y else 0)
  4. update, with the learning rate as a multiplier and a shift:
       gs[k] = (g[k] * LRM + 2^(LRS-1)) >> LRS         saturated to 18 bits (a DSP48 port)
       W[k][i] -= (gs[k] * x[i] + 64) >> 7             saturated to int16
       B[k]    -= (g[k] * BLRM + 2^(BLRS-1)) >> BLRS   saturated to int32
All shifts are arithmetic (round half up after the added half).
"""

import numpy as np

N_IN, N_OUT = 400, 10
WSHIFT = 7
# 2^(-f/256) in Q15, f = 0..255
EXP2 = [int(np.floor(32768 * 2.0 ** (-f / 256) + 0.5)) for f in range(256)]
D_MAX = (1 << 24) - 1


def sat(v, bits):
    lo, hi = -(1 << (bits - 1)), (1 << (bits - 1)) - 1
    return np.clip(v, lo, hi)


def rshift_round(v, s):
    """(v + 2^(s-1)) >> s, arithmetic; s = 0 leaves v alone."""
    v = np.asarray(v, dtype=np.int64)
    return (v + (1 << (s - 1))) >> s if s > 0 else v


class Hyper:
    """The engine's rate registers, from a float learning rate and the layer's scales."""

    def __init__(self, KM, KS, LRM, LRS, BLRM, BLRS):
        self.KM, self.KS, self.LRM, self.LRS, self.BLRM, self.BLRS = KM, KS, LRM, LRS, BLRM, BLRS
        for m in (KM, LRM, BLRM):
            assert 0 <= m < (1 << 16)
        for s in (KS, LRS, BLRS):
            assert 0 <= s < 32

    @classmethod
    def from_lr(cls, lr, s_in, s_w, blr=None, KS=26, LRS=16, BLRS=16):
        """lr: plain SGD learning rate on the float layer (logits = s_in*s_w*(x.w8 + b))."""
        blr = lr if blr is None else blr
        KM = int(round(s_in * s_w / (1 << WSHIFT) * np.log2(np.e) * 256 * (1 << KS)))
        LRM = int(round(lr * s_in / (2 * s_w) * (1 << LRS)))
        BLRM = int(round(blr * (1 << WSHIFT) / (s_in * s_w * 32768) * (1 << BLRS)))
        return cls(KM, KS, LRM, LRS, BLRM, BLRS)

    def regs(self):
        return dict(KM=self.KM, KS=self.KS, LRM=self.LRM, LRS=self.LRS, BLRM=self.BLRM, BLRS=self.BLRS)


def init_from_int8(w8, b):
    """The accelerator's fc weights [10][400] int8 and biases [10] -> master W (int16), B (int32)."""
    W = (np.asarray(w8, dtype=np.int64).reshape(N_OUT, N_IN) << WSHIFT)
    B = (np.asarray(b, dtype=np.int64) << WSHIFT)
    return W, B


def forward(W, B, x):
    """acc[10] (int64, exact) and the scores the engine reports (int32)."""
    acc = B + W @ np.asarray(x, dtype=np.int64)
    return acc, sat(acc >> WSHIFT, 32)


def softmax_q15(acc, h):
    acc = np.asarray(acc, dtype=np.int64)
    d = np.minimum(acc.max() - acc, D_MAX)
    u = (d * h.KM) >> h.KS
    e = np.array([EXP2[int(v) & 255] >> int(v >> 8) if v < (16 << 8) else 0 for v in u], dtype=np.int64)
    S = int(e.sum())
    R = (1 << 34) // S
    p = (e * R + (1 << 18)) >> 19
    return p, dict(u=u, e=e, S=S, R=R)


def train_step(W, B, x, y, h):
    """One SGD step in place. Returns (prediction before the update, p, g)."""
    acc, _ = forward(W, B, x)
    pred = int(np.argmax(acc))
    p, _ = softmax_q15(acc, h)
    g = p.copy()
    g[y] -= 32768
    gs = sat(rshift_round(g * h.LRM, h.LRS), 18)
    dW = rshift_round(np.outer(gs, np.asarray(x, dtype=np.int64)), 7)
    W[:] = sat(W - dW, 16)
    B[:] = sat(B - rshift_round(g * h.BLRM, h.BLRS), 32)
    return pred, p, g


def train(W, B, X, Y, h, epochs):
    """epochs passes over the samples in the given order (the engine's EPOCH command).
    Returns the number of samples predicted right before their update, per epoch."""
    right = []
    for _ in range(epochs):
        n = 0
        for x, y in zip(X, Y):
            n += train_step(W, B, x, int(y), h)[0] == int(y)
        right.append(n)
    return right


def predict(W, B, X):
    acc = B[None, :] + np.asarray(X, dtype=np.int64) @ W.T
    return acc.argmax(axis=1)

