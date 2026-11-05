#!/usr/bin/env python3
"""Post-training quantization: per-tensor int8 weights, int32 biases, M/S per layer.

Scales:
  s_in(conv1) = 1/128 (the input is pixel >> 1, and the float model trains on that / 128)
  s_w         = max|w| / 127 per tensor, symmetric
  bias        = round(b / (s_in * s_w)), in accumulator scale
  s_out       = activation range from a calibration set / 127; ReLU layers, so it is
                the high percentile of the post-ReLU activation
  M, S        = M / 2^S ~= s_in * s_w / s_out, M < 2^16, S as large as fits (<= 31)
  s_in(next)  = s_out (max-pool keeps the scale)

The activation range is calibrated on the integer pipeline itself, layer by layer,
so each layer's calibration sees the rounding of the layers before it.
"""

import argparse
import numpy as np
import torch
import torchvision

from model import make_model
from netdef import layout
import intmodel as im


def choose_MS(r):
    """Largest S <= 31 with round(r * 2^S) < 2^16."""
    for S in range(31, -1, -1):
        M = int(round(r * (1 << S)))
        if M < (1 << 16):
            return M, S
    raise ValueError(f'multiplier {r} too large for 16-bit M')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--model', default='build/float_model.pt')
    ap.add_argument('--data', default='data')
    ap.add_argument('--out', default='build/qparams.npz')
    ap.add_argument('--calib', type=int, default=2000, help='training images used for calibration')
    ap.add_argument('--pct', type=float, default=99.99)
    a = ap.parse_args()

    model = make_model()
    model.load_state_dict(torch.load(a.model))
    convs = [model[0], model[3], model[7]]

    ds = torchvision.datasets.MNIST(a.data, train=True, download=True)
    rng = np.random.default_rng(0)
    idx = rng.choice(len(ds.data), a.calib, replace=False)
    xs = [im.quantize_input(ds.data[i].numpy())[None] for i in idx]

    s_in = 1.0 / 128
    out = {}
    for L, mod in zip(layout(), convs):
        n = L['name']
        w = mod.weight.detach().numpy().astype(np.float64)
        b = mod.bias.detach().numpy().astype(np.float64)
        w = w.reshape(L['Cout'], L['C'], L['KH'], L['KW'])       # fc: (10, 400) -> (10, 16, 5, 5)
        s_w = np.abs(w).max() / 127
        w_q = np.clip(np.round(w / s_w), -127, 127).astype(np.int8)
        b_q = np.clip(np.round(b / (s_in * s_w)), im.INT32_MIN, im.INT32_MAX).astype(np.int64)
        out[n + '_w'], out[n + '_b'] = w_q, b_q
        out[n + '_s_in'], out[n + '_s_w'] = s_in, s_w
        print(f'{n}: s_in {s_in:.6g} s_w {s_w:.6g} bias range [{b_q.min()}, {b_q.max()}]')
        if L['raw']:
            break
        accs = [im.conv_acc(x, w_q, b_q) for x in xs]
        real = np.concatenate([np.maximum(acc, 0).ravel() for acc in accs]) * (s_in * s_w)
        s_out = np.percentile(real[real > 0], a.pct) / 127
        M, S = choose_MS(s_in * s_w / s_out)
        out[n + '_M'], out[n + '_S'], out[n + '_s_out'] = M, S, s_out
        print(f'      s_out {s_out:.6g}  M {M} S {S}  (M/2^S = {M / 2**S:.6g}, want {s_in * s_w / s_out:.6g})')
        xs = [im.maxpool2(im.requant(acc, M, S, L['relu'])) for acc in accs]
        s_in = s_out

    np.savez(a.out, **out)
    print('saved', a.out)


if __name__ == '__main__':
    main()
