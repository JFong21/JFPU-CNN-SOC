#!/usr/bin/env python3
"""The integer model: spec 3 + 4.1, exactly. This is the spec of truth.

The RTL, the firmware and the board all have to match this, image by image and
byte by byte. Every intermediate tensor is returned so per-layer golden dumps can
come out of the same code.
"""

import numpy as np

from netdef import layout

INT32_MIN, INT32_MAX = -(1 << 31), (1 << 31) - 1


def wrap32(x):
    """Two's-complement int32 wraparound, the way a 32-bit accumulator behaves."""
    x = np.asarray(x, dtype=np.int64)
    return ((x + (1 << 31)) & 0xFFFFFFFF) - (1 << 31)


def conv_acc(x, w, b, stride=1, pad=0):
    """x: int8 [C][H][W], w: int8 [Cout][C][KH][KW], b: int32 [Cout] -> int32 [Cout][Ho][Wo].

    acc = bias + sum over (c, r, s) of x * w, in a 32-bit accumulator. pad adds zeros on
    every side; Ho = (H + 2*pad - KH) // stride + 1, the same for Wo.
    """
    x = np.pad(x.astype(np.int64), ((0, 0), (pad, pad), (pad, pad)))
    C, H, W = x.shape
    cout, _, KH, KW = w.shape
    Ho, Wo = (H - KH) // stride + 1, (W - KW) // stride + 1
    acc = np.zeros((cout, Ho, Wo), dtype=np.int64) + b.astype(np.int64)[:, None, None]
    for r in range(KH):
        for s in range(KW):
            patch = x[:, r:r + (Ho - 1) * stride + 1:stride, s:s + (Wo - 1) * stride + 1:stride]    # [C][Ho][Wo]
            acc += np.einsum('chw,oc->ohw', patch, w[:, :, r, s].astype(np.int64))
    return wrap32(acc)


def requant(acc, M, S, relu):
    """prod = acc * M (signed 48-bit), round half up, arithmetic shift, clamp."""
    assert 0 <= M < (1 << 16) and 0 <= S <= 31
    prod = np.asarray(acc, dtype=np.int64) * int(M)        # |prod| < 2^47, exact in int64
    if S > 0:
        prod = (prod + (1 << (S - 1))) >> S                # numpy >> on int64 is arithmetic
    lo = 0 if relu else -128
    return np.clip(prod, lo, 127).astype(np.int8)


def maxpool2(x):
    """2x2 max pool, stride 2, floor: an odd last row/column is dropped."""
    C, H, W = x.shape
    Ho, Wo = H // 2, W // 2
    x = x[:, :Ho * 2, :Wo * 2].reshape(C, Ho, 2, Wo, 2)
    return x.max(axis=(2, 4))


def argmax_first(scores):
    """First maximum wins on ties (np.argmax already does that)."""
    return int(np.argmax(scores))


def quantize_input(pixels_u8):
    return (np.asarray(pixels_u8, dtype=np.uint8) >> 1).astype(np.int8)


def run(params, x_int8):
    """One image through the network. x_int8: [1][28][28] int8.

    Returns (prediction, scores, dict of every intermediate tensor).
    """
    t = {'input': x_int8}
    x = x_int8
    for L, p in zip(layout(), params['layers']):
        acc = conv_acc(x, p['w'], p['b'])
        t[L['name'] + '_acc'] = acc
        if L['raw']:
            scores = acc.reshape(-1)
            t['scores'] = scores
            break
        y = requant(acc, p['M'], p['S'], L['relu'])
        t[L['name']] = y
        x = maxpool2(y)
        t[L['name'] + '_pool'] = x
    return argmax_first(scores), scores, t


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
    import torchvision
    ap = argparse.ArgumentParser()
    ap.add_argument('--params', default='build/qparams.npz')
    ap.add_argument('--data', default='data')
    ap.add_argument('-n', type=int, default=10000)
    a = ap.parse_args()
    params = load_params(a.params)
    ds = torchvision.datasets.MNIST(a.data, train=False, download=True)
    imgs, labels = ds.data.numpy(), ds.targets.numpy()
    n = min(a.n, len(imgs))
    ok = sum(run(params, quantize_input(imgs[i])[None])[0] == labels[i] for i in range(n))
    print(f'intmodel accuracy on {n} test images: {ok / n:.4f}')


if __name__ == '__main__':
    main()
