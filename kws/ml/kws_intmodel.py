#!/usr/bin/env python3
"""The keyword spotter's integer model: what the accelerator and fw/kws.c compute, exactly.

The per-layer arithmetic is ml/intmodel.py's (the MNIST network's spec of truth): int8 x int8 into
an int32 accumulator, requant M/2^S with round half up and clamp, 2x2 max pool (floor). Here it is
batched over many windows at once for the accuracy runs; run() does one window and returns every
intermediate tensor, for the golden dumps.
"""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "ml"))
sys.path.insert(0, os.path.join(HERE, "..", "model"))
import intmodel as im                     # noqa: E402
import kwsmodel as K                      # noqa: E402
from kws_netdef import layout             # noqa: E402


def conv_acc_batch(x, w, b):
    """x int8 [B][C][H][W], w int8 [Cout][C][KH][KW], b int32 -> wrapped int32 [B][Cout][Ho][Wo]."""
    x = x.astype(np.int64)
    B, C, H, W = x.shape
    cout, _, KH, KW = w.shape
    Ho, Wo = H - KH + 1, W - KW + 1
    acc = np.zeros((B, cout, Ho, Wo), dtype=np.int64) + b.astype(np.int64)[None, :, None, None]
    for r in range(KH):
        for s in range(KW):
            acc += np.einsum('bchw,oc->bohw', x[:, :, r:r + Ho, s:s + Wo], w[:, :, r, s].astype(np.int64))
    return im.wrap32(acc)


def maxpool2_batch(x):
    B, C, H, W = x.shape
    Ho, Wo = H // 2, W // 2
    return x[:, :, :Ho * 2, :Wo * 2].reshape(B, C, Ho, 2, Wo, 2).max(axis=(3, 5))


def scores_batch(params, x_int8, chunk=512):
    """x_int8 [B][1][48][24] -> int32 scores [B][12]."""
    out = []
    for i in range(0, len(x_int8), chunk):
        x = x_int8[i:i + chunk]
        for L, p in zip(layout(), params['layers']):
            acc = conv_acc_batch(x, p['w'], p['b'])
            if L['raw']:
                out.append(acc.reshape(len(x), -1))
                break
            x = maxpool2_batch(im.requant(acc, p['M'], p['S'], L['relu']))
    return np.concatenate(out)


def run(params, x_int8):
    """One window [1][48][24] -> (prediction, scores, every intermediate tensor)."""
    t = {'input': x_int8}
    x = x_int8
    for L, p in zip(layout(), params['layers']):
        acc = im.conv_acc(x, p['w'], p['b'])
        t[L['name'] + '_acc'] = acc
        if L['raw']:
            scores = acc.reshape(-1)
            t['scores'] = scores
            break
        y = im.requant(acc, p['M'], p['S'], L['relu'])
        t[L['name']] = y
        x = im.maxpool2(y)
        t[L['name'] + '_pool'] = x
    return im.argmax_first(scores), scores, t


def load_params(path):
    d = np.load(path)
    layers = []
    for L in layout():
        n = L['name']
        layers.append(dict(w=d[n + '_w'], b=d[n + '_b'],
                           M=int(d[n + '_M']) if n + '_M' in d else 0,
                           S=int(d[n + '_S']) if n + '_S' in d else 0))
    return dict(layers=layers)


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument('--params', default=os.path.join(HERE, 'build', 'kws_qparams.npz'))
    ap.add_argument('--data', default=os.path.join(HERE, 'build', 'kws_data.npz'))
    a = ap.parse_args()
    params = load_params(a.params)
    d = np.load(a.data)
    for split in ('val', 'test'):
        x = K.net_input_batch(d['x_' + split])
        sc = scores_batch(params, x)
        acc = (sc.argmax(1) == d['y_' + split]).mean()
        print(f'integer model, {split}: {acc:.4f} of {len(x)}')


if __name__ == '__main__':
    main()
