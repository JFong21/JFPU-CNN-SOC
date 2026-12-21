#!/usr/bin/env python3
"""Fold batch norm, quantize, and measure AP50 on the exact integer pipeline.

  python ml/det_quant.py                 # ml/build/det_qparams.npz + the integer AP50
  python ml/det_quant.py --set aerial --model J:/cnn_soc/aerial_float.pt --cache J:/cnn_soc/aerial_cache
                                         # the drone's weights -> ml/build/det_aerial_qparams.npz

Same scheme as quantize.py: per-tensor symmetric int8 weights, int32 biases, M/S per layer,
activation scales calibrated on the integer pipeline. The input is pixel >> 1 at scale 1/128.
The integer inference here runs on the GPU in int64, and main() cross-checks it against
intmodel.py so the AP50 printed is what the hardware produces.
"""
import argparse
import os

import numpy as np
import torch
import torch.nn.functional as F

import det_netdef as nd
import det_train as dt
import intmodel as im
from quantize import choose_MS


def fold(model):
    """-> [(w, b)] per layer as float64 numpy, with batch norm folded into the conv."""
    mods, out, i = [m for m in model if not isinstance(m, torch.nn.ReLU)], [], 0
    while i < len(mods):
        conv = mods[i]
        w = conv.weight.detach().cpu().double()
        b = conv.bias.detach().cpu().double() if conv.bias is not None else torch.zeros(w.shape[0]).double()
        if i + 1 < len(mods) and isinstance(mods[i + 1], torch.nn.BatchNorm2d):
            bn = mods[i + 1]
            k = bn.weight.detach().cpu().double() / (bn.running_var.cpu().double() + bn.eps).sqrt()
            w = w * k[:, None, None, None]
            b = b * k - bn.running_mean.cpu().double() * k + bn.bias.detach().cpu().double()
            i += 2
        else:
            i += 1
        out.append((w.numpy(), b.numpy()))
    return out


def int_layer(x, L, wq, bq, M, S):
    """x: int64 tensor [N,C,H,W] on the GPU -> (accumulators, requantized)."""
    acc = F.conv2d(x.double(), wq.double(), bq.double(), L['stride'], 1).round().to(torch.int64)
    if S > 0:
        y = (acc * M + (1 << (S - 1))) >> S
    else:
        y = acc * M
    return acc, y.clamp(0 if L['relu'] else -128, 127)


def int_head(u8, q):
    x = (u8 >> 1).to(torch.int64)
    for L, p in zip(nd.layout(), q):
        _, x = int_layer(x, L, p['wt'], p['bt'], p['M'], p['S'])
    return x


def equalize(layers, rounds=8):
    """Cross-layer equalization (Nagel et al. 2019): ReLU(s x) = s ReLU(x) for s > 0, so output
    channel c of one conv can be divided by s_c and input channel c of the next multiplied by it
    without changing the float network. Picking s_c = sqrt(r1_c / r2_c), where r1_c and r2_c are the
    channel's largest weights on each side, evens out the channel ranges, which is what one int8
    scale per tensor needs. [(w, b)] -> [(w, b)], the same function."""
    layers = [(w.copy(), b.copy()) for w, b in layers]
    for _ in range(rounds):
        for i in range(len(layers) - 1):
            (w1, b1), (w2, b2) = layers[i], layers[i + 1]
            r1 = np.abs(w1).max(axis=(1, 2, 3))
            r2 = np.abs(w2).max(axis=(0, 2, 3))
            s = np.where((r1 > 0) & (r2 > 0), np.sqrt(r1 / np.maximum(r2, 1e-12)), 1.0)
            layers[i] = (w1 / s[:, None, None, None], b1 / s)
            layers[i + 1] = (w2 * s[None, :, None, None], b2)
    return layers


def calibrate_and_quantize(model, d, n_cal, pct=99.9, cle=False):
    q = []
    s_in = 1.0 / 128
    xs = []
    for _, u in dt.val_batches(d, n=n_cal):
        xs.append((u >> 1).to(torch.int64))
    layers = equalize(fold(model)) if cle else fold(model)
    for L, (w, b) in zip(nd.layout(), layers):
        s_w = np.abs(w).max() / 127
        wq = np.clip(np.round(w / s_w), -127, 127).astype(np.int8)
        bq = np.clip(np.round(b / (s_in * s_w)), im.INT32_MIN, im.INT32_MAX).astype(np.int64)
        wt, bt = torch.from_numpy(wq.astype(np.int64)).to(dt.DEV), torch.from_numpy(bq).to(dt.DEV)
        real = []
        for x in xs:
            acc = F.conv2d(x.double(), wt.double(), bt.double(), L['stride'], 1).round()
            v = (acc.clamp(min=0) if L['relu'] else acc.abs()) * (s_in * s_w)
            real.append(v[v > 0][::97].cpu())
        s_out = np.percentile(torch.cat(real).numpy(), pct) / 127
        M, S = choose_MS(s_in * s_w / s_out)
        p = dict(L=L, w=wq, b=bq, M=M, S=S, s_w=s_w, s_in=s_in, s_out=s_out, wt=wt, bt=bt)
        q.append(p)
        print(f"{L['name']}: s_in {s_in:.5g} s_w {s_w:.5g} s_out {s_out:.5g} M {M} S {S} bias [{bq.min()}, {bq.max()}]", flush=True)
        xs = [int_layer(x, L, wt, bt, M, S)[1] for x in xs]
        s_in = s_out
    return q


@torch.no_grad()
def int_ap(q, d, n=None):
    s = q[-1]['s_out']
    dets = []
    for _, u in dt.val_batches(d, n=n):
        y = int_head(u, q).double() * s
        dets += dt.dets_from_head(y.float())
    return nd.ap50(dets, dt.val_gts(d, n))


def save(q, path):
    out = {}
    for p in q:
        n = p['L']['name']
        out.update({n + '_w': p['w'], n + '_b': p['b'], n + '_M': p['M'], n + '_S': p['S'], n + '_s_out': p['s_out']})
    np.savez(path, **out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--model', default='J:/cnn_soc/det_float.pt')
    ap.add_argument('--cache', default='J:/cnn_soc/det_cache')
    ap.add_argument('--out', default=None, help='default ml/build/det[_SET]_qparams.npz')
    ap.add_argument('--n', type=int, default=None, help='validation images for AP50, default all')
    ap.add_argument('--pct', type=float, default=None, help='activation calibration percentile; '
                    'default 99.9, 99.99 for --set aerial (the best of 99.5-100 on aerial val)')
    ap.add_argument('--set', default='', help="'aerial': an aerial_train.py model (with or without batch norm), "
                    'calibrated on every 10th aerial val window (the aerial cache has no train windows), '
                    'with cross-layer equalization (equalize())')
    a = ap.parse_args()
    a.out = a.out or os.path.join(os.path.dirname(os.path.abspath(__file__)), 'build',
                                  f'det_{a.set}_qparams.npz' if a.set else 'det_qparams.npz')
    va = dt.Data(a.cache, 'val')
    sd = torch.load(a.model, map_location='cpu')
    if a.set == 'aerial':
        import aerial_train
        model = dt.make_model() if any('running_mean' in k for k in sd) else aerial_train.make_plain()
        tr = dt.Data.__new__(dt.Data)
        tr.x, tr.offs, tr.boxes = va.x[::10], None, None
    else:
        tr = dt.Data(a.cache, 'train')
        model = dt.make_model()
    model.load_state_dict(sd)
    model = model.to(dt.DEV).eval()
    print(f'float AP50 {dt.evaluate(model, va, a.n):.4f}', flush=True)
    pct = a.pct if a.pct is not None else (99.99 if a.set == 'aerial' else 99.9)
    q = calibrate_and_quantize(model, tr, 1000, pct, cle=a.set == 'aerial')
    # the GPU integer pipeline must equal intmodel.py exactly, on real pixels
    _, u = next(dt.val_batches(va, bs=4))
    with torch.no_grad():
        hw = int_head(u, q).cpu().numpy()
    for i in range(4):
        x = (u[i].cpu().numpy() >> 1).astype(np.int8)
        for L, p in zip(nd.layout(), q):
            x = im.requant(im.conv_acc(x, p['w'], p['b'], L['stride'], 1), p['M'], p['S'], L['relu'])
        assert (x == hw[i]).all(), f'GPU integer pipeline differs from intmodel.py on image {i}'
    print('GPU integer pipeline == intmodel.py on 4 images', flush=True)
    print(f'integer AP50 {int_ap(q, va, a.n):.4f}', flush=True)
    save(q, a.out)
    print('saved', a.out)


if __name__ == '__main__':
    main()
