#!/usr/bin/env python3
"""The honest scorecard: how much better than bicubic the network is on pictures it never saw.

Test sets (never used to choose anything; the network and its training length were picked on
validation pictures taken out of the training set): Set5, Set14, BSD100, Urban100, x2, with the
low-resolution inputs MATLAB made (the papers' standard). Scores are on luma (Y), with 2 pixels
cut from each border, PSNR and SSIM as in the SRCNN/VDSR papers.

Rows:
  bicubic          MATLAB imresize x2 (the usual baseline)
  bicubic (hw)     the hardware's integer bicubic (what the comparison side of the screen shows)
  float net        the float network the int8 one was made from (if --float given)
  int8 net (hw)    the network as the hardware computes it: sr/mem/sr_params.npz through the
                   bit-exact model, the numbers the board would show
Then for the int8 network: on how many pictures it beats bicubic, its worst picture, and the same
scores on 320x240 centre crops (the board's output size), shrunk by MATLAB-style imresize.

  python3 evaluate.py [--float build/h_c16s2.pt ...] [--md results.md]
"""
import argparse
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "model"))
import sr_model as M  # noqa: E402
import srdata as D  # noqa: E402


def score(fn, pairs):
    p, s = [], []
    for _, lr, hr in pairs:
        out = fn(lr)
        p.append(D.psnr(out, hr))
        s.append(D.ssim(out, hr))
    return np.array(p), np.array(s)


def crops(pairs):
    """320 x 240 centre crops of the HR pictures (those at least that big), their LR made here"""
    out = []
    for n, _, hr in pairs:
        h, w = hr.shape
        if h >= M.HH and w >= M.HW:
            y0, x0 = (h - M.HH) // 2 & ~1, (w - M.HW) // 2 & ~1
            c = hr[y0:y0 + M.HH, x0:x0 + M.HW]
            out.append((n, D.to_u8(D.imresize(c.astype(np.float64), 0.5)), c))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--float", nargs="*", default=[], help="float checkpoints to score too")
    ap.add_argument("--md", default=os.path.join(HERE, "results.md"))
    ap.add_argument("--sets", nargs="*", default=list(D.TEST_SETS))
    a = ap.parse_args()
    params = M.load_params()
    nets = []
    if a.float:
        import torch
        from srnet import SRNet, run_float
        torch.set_num_threads(2)
        for f in a.float:
            ck = torch.load(f)
            net = SRNet(ck["c"], ck["layers"], ck["skip"])
            net.load_state_dict(ck["state"])
            net.eval()
            nets.append(("float net c%d (%s)" % (ck["c"], os.path.basename(f)),
                         lambda lr, net=net: D.to_u8(run_float(net, lr))))
    rows = [("bicubic", D.bicubic_up2),
            ("bicubic (hw)", lambda lr: M.bicubic(lr).astype(np.uint8))] + nets + \
           [("int8 net (hw)", lambda lr: M.upscale(lr, params).astype(np.uint8))]
    lines = ["| | " + " | ".join(a.sets) + " |", "|---|" + "---|" * len(a.sets)]
    res = {}
    for name, fn in rows:
        cells = []
        for s in a.sets:
            p, q = score(fn, D.test_set(s))
            res[(name, s)] = (p, q)
            cells.append("%.2f / %.4f" % (p.mean(), q.mean()))
        lines.append("| %s | %s |" % (name, " | ".join(cells)))
        print(lines[-1], flush=True)
    lines += ["", "PSNR dB / SSIM, luma, 2-pixel border cut.", "",
              "| int8 net vs bicubic | " + " | ".join(a.sets) + " |", "|---|" + "---|" * len(a.sets)]
    gain, win, worst = [], [], []
    for s in a.sets:
        names = [n for n, _, _ in D.test_set(s)]
        d = res[("int8 net (hw)", s)][0] - res[("bicubic", s)][0]
        gain.append("%+.2f dB" % d.mean())
        win.append("%d / %d" % ((d > 0).sum(), len(d)))
        i = int(np.argmin(d))
        worst.append("%+.2f dB (%s)" % (d[i], names[i]))
    lines += ["| mean PSNR gain | " + " | ".join(gain) + " |",
              "| pictures better | " + " | ".join(win) + " |",
              "| worst picture | " + " | ".join(worst) + " |"]
    lines += ["", "Board size: 320 x 240 centre crops, input 160 x 120 made by imresize", "",
              "| | " + " | ".join(a.sets) + " |", "|---|" + "---|" * len(a.sets)]
    for name, fn in [rows[0], rows[-1]]:
        cells = []
        for s in a.sets:
            c = crops(D.test_set(s))
            if not c:
                cells.append("-")
                continue
            p, q = score(fn, c)
            cells.append("%.2f / %.4f (%d)" % (p.mean(), q.mean(), len(c)))
        lines.append("| %s | %s |" % (name, " | ".join(cells)))
    txt = "\n".join(lines) + "\n"
    print(txt)
    open(a.md, "w").write(txt)


if __name__ == "__main__":
    main()
