#!/usr/bin/env python3
"""How an 8x8 output-stationary array computes a 3x3 (or any) convolution.

  python3 docs/learn/examples/dataflow_demo.py

Three models of the same layer, from most abstract to closest to the RTL, all checked
against ml/intmodel.py conv_acc, the spec of truth:

  1. im2col: build the patch matrix explicitly, then one matrix multiply
  2. tiles:  what accel_engine.sv does, one 8x8 tile at a time, one (c, r, s) step per
             "cycle", reading 8 activation bytes and one 64-bit weight word
  3. skew:   a cycle-by-cycle model of pe_array.sv, with the triangular input skew and
             activations moving right / weights moving down one PE per cycle

Only numpy is needed.
"""
import os
import sys

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
sys.path.insert(0, os.path.join(ROOT, 'ml'))
import intmodel as im          # noqa: E402

N = 8                          # the array is N x N


def im2col_conv(x, w, b, stride=1, pad=0):
    """1. lower the conv to one matrix multiply: [Ho*Wo, K] @ [K, Cout]"""
    x = np.pad(x.astype(np.int64), ((0, 0), (pad, pad), (pad, pad)))
    C, H, W = x.shape
    Cout, _, KH, KW = w.shape
    Ho, Wo = (H - KH) // stride + 1, (W - KW) // stride + 1
    rows = []
    for y in range(Ho):
        for xo in range(Wo):
            # k = c*KH*KW + r*KW + s, the same order as netdef.flatten_kernel and the AGU
            patch = x[:, y * stride:y * stride + KH, xo * stride:xo * stride + KW]
            rows.append(patch.reshape(-1))
    A = np.array(rows)                              # [Ho*Wo, K]  the "im2col" matrix
    B = w.reshape(Cout, -1).T.astype(np.int64)      # [K, Cout]   flattened kernels
    out = A @ B + b[None, :]                        # [Ho*Wo, Cout]
    return im.wrap32(out.T.reshape(Cout, Ho, Wo)), A.shape


def tiled_conv(x, w, b, stride=1, pad=0):
    """2. the accelerator's loop nest (accel_engine.sv), without the pipeline delays.

    One tile = 8 neighbouring output pixels of one output row (array rows i) times
    8 output channels (array columns j). Each FEED step k delivers one activation
    byte per row and one weight byte per column, and every PE does one MAC.
    """
    xp = np.pad(x.astype(np.int64), ((0, 0), (pad, pad), (pad, pad)))
    C, H, W = xp.shape
    Cout, _, KH, KW = w.shape
    Ho, Wo = (H - KH) // stride + 1, (W - KW) // stride + 1
    out = np.zeros((Cout, Ho, Wo), dtype=np.int64)
    n_nt = (Cout + N - 1) // N
    wpad = np.zeros((n_nt * N, C, KH, KW), dtype=np.int64)
    wpad[:Cout] = w
    feeds = 0
    for nt in range(n_nt):                          # column tile: 8 kernels
        for y in range(Ho):                         # one output row at a time
            for x0 in range(0, Wo, N):              # 8 output columns at a time
                acc = np.tile(np.concatenate([b, np.zeros(n_nt * N - Cout, np.int64)])[nt * N:(nt + 1) * N], (N, 1))
                for c in range(C):                  # the (c, r, s) loops = K steps
                    for r in range(KH):
                        for s in range(KW):
                            # "act word": 8 bytes, one per output pixel x0+i
                            act = np.array([xp[c, y * stride + r, (x0 + i) * stride + s]
                                            if x0 + i < Wo else 0 for i in range(N)])
                            # "weight word": 8 bytes, one per kernel nt*8+j
                            wt = wpad[nt * N:(nt + 1) * N, c, r, s]
                            acc += np.outer(act, wt)    # all 64 PEs, one cycle
                            feeds += 1
                for i in range(N):
                    for j in range(N):
                        if x0 + i < Wo and nt * N + j < Cout:
                            out[nt * N + j, y, x0 + i] = acc[i, j]
    return im.wrap32(out), feeds


def systolic_tile(act_seq, wt_seq):
    """3. pe_array.sv, cycle by cycle, for one tile.

    act_seq[k][i], wt_seq[k][j]: what the engine presents on the array's edge at step k.
    Row i's input is delayed i cycles, column j's j cycles (the triangular skew). Inside,
    a moves one PE right per cycle and b one PE down. Each PE registers a product and then
    adds it (two pipeline registers), like pe.sv. Returns acc[i][j] and the cycle count.
    """
    K = len(act_seq)
    a_pipe = [[0] * N for _ in range(N)]     # a_out register of PE(i,j)
    b_pipe = [[0] * N for _ in range(N)]
    prod = [[0] * N for _ in range(N)]
    acc = [[0] * N for _ in range(N)]
    a_sr = [[0] * i for i in range(N)]       # skew shift registers, lane i has i stages
    b_sr = [[0] * j for j in range(N)]
    latency = 2 * (N - 1) + 2                # pe_array LATENCY
    for t in range(K + latency):
        a_edge = [act_seq[t][i] if t < K else 0 for i in range(N)]
        b_edge = [wt_seq[t][j] if t < K else 0 for j in range(N)]
        # skew outputs (values from earlier cycles)
        a_in0 = [a_edge[0]] + [a_sr[i][-1] for i in range(1, N)]
        b_in0 = [b_edge[0]] + [b_sr[j][-1] for j in range(1, N)]
        # every register updates on the same edge, so compute next state from current
        new_a = [[0] * N for _ in range(N)]
        new_b = [[0] * N for _ in range(N)]
        new_p = [[0] * N for _ in range(N)]
        new_acc = [[0] * N for _ in range(N)]
        for i in range(N):
            for j in range(N):
                a_in = a_in0[i] if j == 0 else a_pipe[i][j - 1]
                b_in = b_in0[j] if i == 0 else b_pipe[i - 1][j]
                new_a[i][j], new_b[i][j] = a_in, b_in
                new_p[i][j] = a_in * b_in
                new_acc[i][j] = acc[i][j] + prod[i][j]
        a_pipe, b_pipe, prod, acc = new_a, new_b, new_p, new_acc
        for i in range(1, N):
            a_sr[i] = [a_edge[i]] + a_sr[i][:-1]
        for j in range(1, N):
            b_sr[j] = [b_edge[j]] + b_sr[j][:-1]
    return np.array(acc), K + latency


def main():
    rng = np.random.default_rng(1)
    # a small conv2-like layer: 8 input channels, 3x3 kernels, 16 output channels
    C, H, W, Cout, KH, KW = 8, 13, 13, 16, 3, 3
    x = rng.integers(0, 128, (C, H, W)).astype(np.int8)
    w = rng.integers(-127, 128, (Cout, C, KH, KW)).astype(np.int8)
    b = rng.integers(-5000, 5000, Cout).astype(np.int64)

    want = im.conv_acc(x, w, b)
    got1, shape = im2col_conv(x, w, b)
    got2, feeds = tiled_conv(x, w, b)
    assert (got1 == want).all() and (got2 == want).all()
    K = C * KH * KW
    print(f'layer {C}x{H}x{W} -> {Cout}x{H - 2}x{W - 2}, 3x3 kernels, K = C*KH*KW = {K}')
    print(f'  1. im2col matrix is {shape[0]} x {shape[1]}: matches intmodel.conv_acc')
    print(f'  2. tiled loop: {feeds} feed steps of 64 MACs: matches intmodel.conv_acc')

    # the same with stride 2 and padding 1, the detector's BIG modes
    want_s2 = im.conv_acc(x, w, b, stride=2, pad=1)
    got_s2, _ = tiled_conv(x, w, b, stride=2, pad=1)
    assert (got_s2 == want_s2).all()
    print(f'     stride 2 + pad 1 -> {want_s2.shape}: matches too')

    # one tile through the cycle-level array: output row 0, columns 0..7, kernels 0..7
    act_seq, wt_seq = [], []
    for c in range(C):
        for r in range(KH):
            for s in range(KW):
                act_seq.append([int(x[c, r, i + s]) for i in range(N)])
                wt_seq.append([int(w[j, c, r, s]) for j in range(N)])
    acc, cycles = systolic_tile(act_seq, wt_seq)
    acc += b[None, :N]                        # pe.sv loads the bias first; added here at the end
    assert (acc == want[:N, 0, :N].T).all()
    print(f'  3. cycle-level 8x8 systolic array, one tile: {K} feeds + {cycles - K} cycles of '
          f'wavefront = {cycles} cycles, matches')
    print('The array never sees "3x3". It sees K pairs of 8-byte vectors; the AGU decides which bytes.')


if __name__ == '__main__':
    main()
