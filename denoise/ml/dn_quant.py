#!/usr/bin/env python3
"""Float checkpoint -> the integer network the RTL runs (mem/dn_params.npz).

Weights: int8 with one power-of-two scale per layer (w = q * 2**-s, s as large as fits 127),
the GRU's input and hidden weights sharing one scale so their products add in one accumulator.
Biases: int32 in the accumulator's scale. PyTorch's GRU has two biases per gate; r and z add
theirs into one, n keeps b_hn apart because it sits inside r * (W_hn h + b_hn).

  python3 dn_quant.py --ckpt dn.pt [--out ../mem/dn_params.npz]
"""
import argparse
import math
import os
import sys

import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "model"))
import dnmodel as M            # noqa: E402


def po2(w):
    return int(math.floor(math.log2(127.0 / np.abs(w).max())))


def q8(w, s):
    q = np.round(w * 2.0 ** s)
    assert np.abs(q).max() <= 127
    return q.astype(np.int64)


def quantize(state):
    w1 = state["fc1.weight"].numpy().astype(np.float64)
    b1 = state["fc1.bias"].numpy().astype(np.float64)
    wih = state["gru.weight_ih_l0"].numpy().astype(np.float64)
    whh = state["gru.weight_hh_l0"].numpy().astype(np.float64)
    bih = state["gru.bias_ih_l0"].numpy().astype(np.float64)
    bhh = state["gru.bias_hh_l0"].numpy().astype(np.float64)
    w2 = state["fc2.weight"].numpy().astype(np.float64)
    b2 = state["fc2.bias"].numpy().astype(np.float64)
    H = whh.shape[1]
    s1 = po2(w1)
    sg = min(po2(wih), po2(whh))
    s2 = po2(w2)
    # accumulator scales: fc1 input is (L - L_OFS) / 64 -> 2**(s1 + 6); GRU/fc2 inputs Q14
    bg = np.stack([bih[:H] + bhh[:H], bih[H:2 * H] + bhh[H:2 * H], bih[2 * H:], bhh[2 * H:]])
    P = dict(w1=q8(w1, s1), b1=np.round(b1 * 2.0 ** (s1 + 6)).astype(np.int64),
             wih=q8(wih, sg), whh=q8(whh, sg),
             bg=np.round(bg * 2.0 ** (sg + M.ACT_FRAC)).astype(np.int64),
             w2=q8(w2, s2), b2=np.round(b2 * 2.0 ** (s2 + M.ACT_FRAC)).astype(np.int64),
             s1=np.int64(s1), sg=np.int64(sg), s2=np.int64(s2))
    for k in ("b1", "bg", "b2"):
        assert np.abs(P[k]).max() < 2 ** 31
    assert s1 + 6 - M.PRE_FRAC >= 0 and sg + M.ACT_FRAC - M.PRE_FRAC >= 1
    return P


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ckpt", required=True)
    ap.add_argument("--out", default=M.PARAMS)
    a = ap.parse_args()
    ck = torch.load(a.ckpt, weights_only=False)
    assert ck["d"] == M.D_IN and ck["h"] == M.D_H
    P = quantize(ck["state"])
    small = {k: (v.astype(np.int8) if k.startswith("w") else v.astype(np.int32)) for k, v in P.items()}
    np.savez_compressed(a.out, **small)
    print("scales s1 %d sg %d s2 %d" % (P["s1"], P["sg"], P["s2"]),
          "weights", sum(P[k].size for k in ("w1", "wih", "whh", "w2")))


if __name__ == "__main__":
    main()
