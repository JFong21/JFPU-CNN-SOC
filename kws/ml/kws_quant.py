#!/usr/bin/env python3
"""Fold batch norm into the convs, then post-training quantization exactly like ml/quantize.py:
per-tensor int8 weights, int32 biases in accumulator scale, M/2^S per layer from activation
ranges calibrated on the integer pipeline itself, layer by layer.

  s_in(conv1) = 1/32: the firmware's int8 (feature - window mean), the float model trains on /32
"""
import argparse
import os
import sys

import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "ml"))
sys.path.insert(0, os.path.join(HERE, "..", "model"))
import intmodel as im                     # noqa: E402
import kwsmodel as K                      # noqa: E402
from kws_netdef import layout             # noqa: E402
from kws_train import make_model, S_IN    # noqa: E402
import kws_intmodel as km                 # noqa: E402


def choose_MS(r):
    """Largest S <= 31 with round(r * 2^S) < 2^16 (ml/quantize.py's, which needs torchvision)."""
    for S in range(31, -1, -1):
        M = int(round(r * (1 << S)))
        if M < (1 << 16):
            return M, S
    raise ValueError(f'multiplier {r} too large for 16-bit M')


def folded(model):
    """[(w, b)] float64 per layer, batch norm folded into the conv before it."""
    mods = list(model)
    out = []
    for i, m in enumerate(mods):
        if isinstance(m, torch.nn.Conv2d):
            bn = mods[i + 1]
            g = (bn.weight / torch.sqrt(bn.running_var + bn.eps)).detach().double()
            w = m.weight.detach().double() * g[:, None, None, None]
            b = (m.bias.detach().double() - bn.running_mean.double()) * g + bn.bias.detach().double()
            out.append((w.numpy(), b.numpy()))
        elif isinstance(m, torch.nn.Linear):
            out.append((m.weight.detach().double().numpy(), m.bias.detach().double().numpy()))
    return out


def quantize(model, x_cal, pct=99.99):
    out, s_in, xs = {}, S_IN, x_cal
    for L, (w, b) in zip(layout(), folded(model)):
        n = L['name']
        w = w.reshape(L['Cout'], L['C'], L['KH'], L['KW'])   # fc: (12, 96) -> (12, 24, 4, 1)
        s_w = np.abs(w).max() / 127
        w_q = np.clip(np.round(w / s_w), -127, 127).astype(np.int8)
        b_q = np.clip(np.round(b / (s_in * s_w)), im.INT32_MIN, im.INT32_MAX).astype(np.int64)
        out[n + '_w'], out[n + '_b'], out[n + '_s_in'], out[n + '_s_w'] = w_q, b_q, s_in, s_w
        print(f'{n}: s_in {s_in:.6g} s_w {s_w:.6g} bias [{b_q.min()}, {b_q.max()}]')
        if L['raw']:
            break
        acc = km.conv_acc_batch(xs, w_q, b_q)
        real = np.maximum(acc, 0).ravel() * (s_in * s_w)
        s_out = np.percentile(real[real > 0], pct) / 127
        M, S = choose_MS(s_in * s_w / s_out)
        out[n + '_M'], out[n + '_S'], out[n + '_s_out'] = M, S, s_out
        print(f'      s_out {s_out:.6g}  M {M} S {S}')
        xs = km.maxpool2_batch(im.requant(acc, M, S, L['relu']))
        s_in = s_out
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--model', default=os.path.join(HERE, 'build', 'kws_float.pt'))
    ap.add_argument('--data', default=os.path.join(HERE, 'build', 'kws_data.npz'))
    ap.add_argument('--out', default=os.path.join(HERE, 'build', 'kws_qparams.npz'))
    ap.add_argument('--calib', type=int, default=3000)
    ap.add_argument('--pct', type=float, default=99.99)
    a = ap.parse_args()
    model = make_model()
    model.load_state_dict(torch.load(a.model))
    model.eval()
    d = np.load(a.data)
    rng = np.random.default_rng(0)
    idx = rng.choice(len(d['x_train']), a.calib, replace=False)
    x_cal = K.net_input_batch(d['x_train'][np.sort(idx)])
    q = quantize(model, x_cal, a.pct)
    np.savez(a.out, **q)
    print('saved', a.out)
    params = km.load_params(a.out)
    for split in ('val', 'test'):
        x = K.net_input_batch(d['x_' + split])
        sc = km.scores_batch(params, x)
        print(f'integer model, {split}: {(sc.argmax(1) == d["y_" + split]).mean():.4f}')


if __name__ == '__main__':
    main()
