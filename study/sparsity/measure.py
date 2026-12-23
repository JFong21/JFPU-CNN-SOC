#!/usr/bin/env python3
"""How many of the detector accelerator's feed cycles could be skipped because of zeros.

The BIG engine (rtl/accel/accel_engine.sv) is output-stationary: 8 array rows are 8
neighbouring output columns, COLS=16 array columns are 16 kernels. Every feed cycle is one
k = (c, r, s): 8 activation bytes (one per row) and 16 weight bytes (one per column). A
cycle can only be dropped when every product in it is zero, so this counts, per layer:

  W   k rows of a column tile whose 16 weights are all zero (static, known offline)
  A   k cycles of an output tile whose 8 activation bytes are all zero (padding included,
      lanes past the row end count as zero), i.e. dynamic, after ReLU
  W|A either
  CH  whole input channels (9 k) whose 3x3 window over the 8 lanes is all zero
  el  products with a zero operand (the upper bound for a design that skips single MACs)

and turns them into PIPE=1 cycles: per tile max(K_eff, P_MIN=16), the rest of the run as
measured on main (RUN_CYCLES 501,296). Bit-exact: skipping a zero product changes nothing.
Two estimates of the row reader that was built (one act read per (c, r): all three s at stride
1, two reads at stride 2), RSa (a slot costs max(1, non-zero cycles)) and RSb (zero slots
dropped before the FIFO, cycles = max(reads, non-zero cycles) per tile), and the real thing:
  ZS  RUN_CYCLES of the RTL as built (accel_engine ZSKIP, MODE[5] on), from the cycle-exact
      model dv/tb/zs_model.py that make -C dv accel_big checks the RTL against

  python3 study/sparsity/measure.py --images DIR [--n 128] [--params ml/build/det_qparams.npz]
"""
import argparse
import glob
import json
import os
import sys

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'ml'))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'dv', 'tb'))
import det_netdef as nd          # noqa: E402
import intmodel as im            # noqa: E402
import zs_model                  # noqa: E402

N_ROWS, P_MIN = 8, 16


def frame_of(path):
    """Like det_prep.py + det_train.val_batches: letterbox to 200x150, resize to 160x120,
    then the hardware's input byte pixel >> 1, as int8 [3][120][160]."""
    img = Image.open(path).convert('RGB')
    sw, sh = img.size
    k = min(200 / sw, 150 / sh)
    w, h = max(1, round(sw * k)), max(1, round(sh * k))
    canvas = Image.new('RGB', (200, 150))
    canvas.paste(img.resize((w, h), Image.BILINEAR), ((200 - w) // 2, (150 - h) // 2))
    u8 = np.asarray(canvas.resize((nd.IMG_W, nd.IMG_H), Image.BILINEAR), dtype=np.uint8)
    return (u8.transpose(2, 0, 1) >> 1).astype(np.int8)


def run_net(q, frame):
    """-> [layer input int8 [C][H][W]] per layer, and the head output."""
    x, ins = frame, []
    for L in nd.layout():
        n = L['name']
        ins.append(x)
        acc = im.conv_acc(x, q[n + '_w'], q[n + '_b'], L['stride'], 1)
        x = im.requant(acc, int(q[n + '_M']), int(q[n + '_S']), L['relu'])
    return ins, x


def weight_zero_rows(w, cols=nd.COLS):
    """w int8 [Cout][C][3][3] -> bool [n_nt][K], k = c*9 + r*3 + s (the engine's order)."""
    cout = w.shape[0]
    n_nt = (cout + cols - 1) // cols
    wp = np.zeros((n_nt * cols,) + w.shape[1:], dtype=np.int8)
    wp[:cout] = w
    rows = wp.reshape(n_nt, cols, -1)            # [nt][col][K]
    return (rows == 0).all(axis=1)


def act_zero_groups(x, L):
    """x int8 [C][H][W] -> bool [tiles][K]: all 8 lanes of that feed cycle read zero."""
    st = L['stride']
    Ho, Wo = L['H_out'], L['W_out']
    ntx = (Wo + N_ROWS - 1) // N_ROWS
    Wl = ntx * N_ROWS                            # lanes, padded to whole tiles
    C = x.shape[0]
    # padded input, big enough for every lane: rows y*st+r, cols xo*st+s (pad 1 in front)
    Hp, Wp = (Ho - 1) * st + 3, (Wl - 1) * st + 3
    z = np.ones((C, Hp, Wp), dtype=bool)
    z[:, 1:1 + x.shape[1], 1:1 + x.shape[2]] = x == 0
    # lanes past the row end hold garbage in hardware: they are masked, so count them as zero
    out = np.empty((Ho, ntx, C, 3, 3), dtype=bool)
    for r in range(3):
        for s in range(3):
            g = z[:, r:r + (Ho - 1) * st + 1:st, s:s + (Wl - 1) * st + 1:st]    # [C][Ho][Wl]
            g = g.copy()
            g[:, :, Wo:] = True
            out[:, :, :, r, s] = g.reshape(C, Ho, ntx, N_ROWS).all(axis=3).transpose(1, 2, 0)
    return out.reshape(Ho * ntx, C * 9)


def tile_cycles(keff):
    return np.maximum(keff, P_MIN).sum()


def zs_layer(L, x):
    """exact RUN_CYCLES of the layer with zero skipping off and on (block RAM weights)"""
    Lz = dict(H=L['H'], W=L['W'], C=L['C'], KH=3, KW=3, Cout=L['Cout'], st2=int(L['stride'] == 2), pad=1)
    return zs_model.pipe_cycles(Lz, nd.COLS), zs_model.zs_run_cycles(x, Lz, nd.COLS, True)


def layer_stats(L, wz, az, x, w):
    n_nt, K = wz.shape
    tiles = az.shape[0]
    base = n_nt * tile_cycles(np.full(tiles, K))
    w_only = sum(tile_cycles(np.full(tiles, K - wz[nt].sum())) for nt in range(n_nt))
    a_only = n_nt * tile_cycles(K - az.sum(axis=1))
    both = sum(tile_cycles(K - (az | wz[nt][None, :]).sum(axis=1)) for nt in range(n_nt))
    ch = az.reshape(tiles, -1, 9).all(axis=2)    # [tiles][C]
    ch_cyc = n_nt * tile_cycles(K - 9 * ch.sum(axis=1))
    # row reader: one act read per (c, r) gives all three s for stride 1 (16 banks hold
    # 10 bytes), s = 0,1 for stride 2 (s = 2 needs byte 16: a second read)
    nz = ~az.reshape(tiles, -1, 3, 3)            # [tiles][C][r][s]
    if L['stride'] == 1:
        slots = [nz.sum(axis=3)]
    else:
        slots = [nz[..., :2].sum(axis=3), nz[..., 2]]
    reads = len(slots) * nz.shape[1] * 3
    nnz = nz.reshape(tiles, -1).sum(axis=1)
    rs_a = n_nt * tile_cycles(sum(np.maximum(sl, 1).reshape(tiles, -1).sum(axis=1) for sl in slots))
    rs_b = n_nt * tile_cycles(np.maximum(nnz, reads))
    # element level: products with a zero operand, over valid outputs only
    xz = (x == 0).mean()
    wzel = (w == 0).mean()
    run_off, run_on = zs_layer(L, x)
    return dict(run_off=run_off, run_on=run_on, feed_base=int(base), feed_W=int(w_only), feed_A=int(a_only), feed_WA=int(both),
                feed_CH=int(ch_cyc), feed_RSa=int(rs_a), feed_RSb=int(rs_b), act_zero=float(xz), wt_zero=float(wzel),
                wrow_zero=float(wz.mean()), agrp_zero=float(az.mean()))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--images', required=True, help='folder of photos (searched recursively)')
    ap.add_argument('--n', type=int, default=128)
    ap.add_argument('--params', default=os.path.join(HERE, '..', '..', 'ml', 'build', 'det_qparams.npz'))
    ap.add_argument('--run-cycles', type=int, default=501296, help='RUN_CYCLES of one frame on main')
    ap.add_argument('--out', default=None, help='write the per-layer numbers here as JSON')
    a = ap.parse_args()
    q = np.load(a.params)
    paths = sorted(glob.glob(os.path.join(a.images, '**', '*.jpg'), recursive=True))[:a.n]
    lay = nd.layout()
    wzs = [weight_zero_rows(q[L['name'] + '_w']) for L in lay]
    acc = None
    per_image = []
    dead = [np.ones(L['C'], dtype=bool) for L in lay]
    for p in paths:
        ins, _ = run_net(q, frame_of(p))
        st = []
        for i, (L, x) in enumerate(zip(lay, ins)):
            dead[i] &= (x == 0).reshape(x.shape[0], -1).all(axis=1)
            st.append(layer_stats(L, wzs[i], act_zero_groups(x, L), x, q[L['name'] + '_w']))
        per_image.append(st)
        acc = st if acc is None else [{k: a_[k] + b_[k] for k in a_} for a_, b_ in zip(acc, st)]
    n = len(paths)
    res = [{k: v / n for k, v in s.items()} for s in acc]
    tot = {k: sum(r[k] for r in res) for k in res[0] if k.startswith('feed_')}
    overhead = a.run_cycles - tot['feed_base']
    print(f'{n} images, params {os.path.relpath(a.params)}')
    print(f"{'layer':5} {'K':>4} {'act0%':>6} {'wt0%':>5} {'Wrow%':>6} {'Agrp%':>6} "
          f"{'feed':>8} {'-W%':>6} {'-A%':>6} {'-W|A%':>6} {'-CH%':>6} {'-RSa%':>6} {'-RSb%':>6} {'-ZS%':>6} dead_in_ch")
    for L, r, d in zip(lay, res, dead):
        b = r['feed_base']
        print(f"{L['name']:5} {L['K']:4} {100*r['act_zero']:6.1f} {100*r['wt_zero']:5.1f} "
              f"{100*r['wrow_zero']:6.1f} {100*r['agrp_zero']:6.1f} {b:8.0f} "
              f"{100*(1-r['feed_W']/b):6.1f} {100*(1-r['feed_A']/b):6.1f} "
              f"{100*(1-r['feed_WA']/b):6.1f} {100*(1-r['feed_CH']/b):6.1f} {100*(1-r['feed_RSa']/b):6.1f} "
              f"{100*(1-r['feed_RSb']/b):6.1f} {100*(1-r['run_on']/r['run_off']):6.1f} {int(d.sum())}")
    print(f'feed cycles {tot["feed_base"]:.0f} of RUN_CYCLES {a.run_cycles} (rest {overhead:.0f}: bias, '
          f'drain tail, flush, CSR gaps)')
    for k in ('feed_W', 'feed_A', 'feed_WA', 'feed_CH', 'feed_RSa', 'feed_RSb'):
        run = tot[k] + overhead
        print(f'  skip {k[5:]:3}: RUN_CYCLES {run:9.0f}  ({100*(1-run/a.run_cycles):5.1f}% fewer)')
    off, on = sum(r['run_off'] for r in res), sum(r['run_on'] for r in res)
    per_img = [sum(s['run_on'] for s in st_) for st_ in per_image]
    print(f'  built (ZS, exact): RUN_CYCLES {off:.0f} -> {on:.0f} ({100*(1-on/off):5.1f}% fewer); '
          f'per image {min(per_img)} .. {max(per_img)}')
    if a.out:
        with open(a.out, 'w') as f:
            json.dump(dict(n=n, layers=[dict(name=L['name'], K=L['K'], dead_in=int(d.sum()), **r)
                                        for L, r, d in zip(lay, res, dead)],
                           total=tot, run_cycles=a.run_cycles, zs_run_off=off, zs_run_on=on,
                           zs_run_on_per_image=per_img), f, indent=1)


if __name__ == '__main__':
    main()
