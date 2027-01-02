#!/usr/bin/env python3
"""int8 quantization, worked through on the real digit model's conv1.

  python3 docs/learn/examples/quant_demo.py

Uses ml/build/qparams.npz (the shipped quantized model) and golden/golden.npz (the
integer model's dump for ROM image 0). Shows, for one output pixel of one channel:
the float math, the integer math the accelerator does, and how M and S stand in for
the float rescale. Only numpy is needed.
"""
import os
import sys

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
sys.path.insert(0, os.path.join(ROOT, 'ml'))
import intmodel as im          # noqa: E402


def main():
    q = np.load(os.path.join(ROOT, 'ml', 'build', 'qparams.npz'))
    g = np.load(os.path.join(ROOT, 'golden', 'golden.npz'))
    x = g['img0_input']                       # int8 [1][28][28], pixel >> 1
    w, b = q['conv1_w'], q['conv1_b']
    s_in, s_w, s_out = float(q['conv1_s_in']), float(q['conv1_s_w']), float(q['conv1_s_out'])
    M, S = int(q['conv1_M']), int(q['conv1_S'])

    print('conv1 scales (real value = integer * scale)')
    print(f'  input   s_in  = {s_in:.6f}  (= 1/128: the int8 input is pixel >> 1, read as /128)')
    print(f'  weights s_w   = {s_w:.6f}  (= max|w| / 127)')
    print(f'  output  s_out = {s_out:.6f}  (99.99th percentile of the real activations / 127)')
    r = s_in * s_w / s_out
    print(f'  rescale s_in*s_w/s_out = {r:.9f} ~= M / 2^S = {M} / 2^{S} = {M / 2**S:.9f}')
    print(f'  REQ_M = {M} = 0x{M:04x}, REQ_CFG = S | RELU<<8 = 0x{S | 1 << 8:03x}   (fw/model_params.h CONV1_DESC)')

    # an interesting output: a 3x3 patch on the digit's stroke, in a channel whose
    # result lands inside 1..126 (not zeroed by ReLU, not saturated)
    acc = im.conv_acc(x, w, b)
    y8 = im.requant(acc, M, S, True)
    cand = [(int(x[0, i:i + 3, j:j + 3].astype(int).sum()), c, i, j)
            for c in range(8) for i in range(26) for j in range(26) if 0 < y8[c, i, j] < 127]
    _, ch, yy, xx = max(cand)
    patch = x[0, yy:yy + 3, xx:xx + 3].astype(np.int64)
    k = w[ch, 0].astype(np.int64)
    a = int(b[ch] + (patch * k).sum())
    assert a == acc[ch, yy, xx]
    print(f'\nchannel {ch}, output ({yy}, {xx})')
    print('  input patch (int8):\n' + '\n'.join('    ' + ' '.join(f'{v:4d}' for v in row) for row in patch))
    print('  kernel (int8):\n' + '\n'.join('    ' + ' '.join(f'{v:4d}' for v in row) for row in k))
    print(f'  acc = bias + sum(patch * kernel) = {int(b[ch])} + {int((patch * k).sum())} = {a}   (int32, in the PE)')
    y_int = int(im.requant(np.array([a]), M, S, True)[0])
    prod = a * M
    print(f'  requant: ({a} * {M} + 2^{S - 1}) >> {S} = {(prod + (1 << (S - 1))) >> S}, '
          f'clamp to [0, 127] -> {y_int}   (requant.sv)')
    real = a * s_in * s_w
    print(f'  float view: acc * s_in * s_w = {real:.5f}; / s_out = {real / s_out:.3f}; '
          f'the int8 {y_int} stands for {y_int * s_out:.5f}')
    assert y_int == int(g['img0_conv1'][ch, yy, xx])
    print('  ...and it equals golden/golden.npz img0_conv1, the dump the hardware is checked against')


if __name__ == '__main__':
    main()
