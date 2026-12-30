"""Trains the float super-resolution network on T91 + BSD200 (x2, luma).

    python3 train.py --c 16 --layers 4 --iters 30000 --out build/float_c16l4.pt

Patches: 36x36 LR (72x72 HR) cut from every training picture at 4 sizes (1, 0.85, 0.7, 0.55 of
the original, as FSRCNN does, for more data), flipped and turned at random; the loss leaves out
the 8 HR pixels at the patch's edge, where zero padding would differ from the whole picture.
"""
import argparse
import os
import time

import numpy as np
import torch

import srdata as D
from srnet import SRNet, macs_per_lr_pixel

HERE = os.path.dirname(os.path.abspath(__file__))
BUILD = os.path.join(HERE, "build")
P = 36            # LR patch
EDGE = 8          # HR pixels left out of the loss


def is_val(name):
    """every 10th training picture (by name) is held out for validation: choosing the network
    (size, seed, when to stop) looks only at these, never at the test sets"""
    return sorted_names().index(name) % 10 == 9


_NAMES = []


def sorted_names():
    if not _NAMES:
        _NAMES.extend(n for n, _ in D.train_pictures())
    return _NAMES


def val_set():
    """[(name, lr uint8, hr uint8)] of the validation pictures (whole, size 1)"""
    out = []
    for name, y in D.train_pictures():
        if is_val(name):
            hr = D.to_u8(D.mod_crop(y))
            out.append((name, D.to_u8(D.imresize(hr.astype(np.float64), 0.5)), hr))
    return out


def make_pool(seed=1):
    """(lr, hr, bic) of whole training pictures (the validation ones left out): LR uint8, bicubic
    x2 of it (uint8, as the hardware)"""
    cache = os.path.join(BUILD, "train_pool_v.npz")
    if os.path.exists(cache):
        z = np.load(cache, allow_pickle=True)
        return list(z["lr"]), list(z["hr"]), list(z["bic"])
    lrs, hrs, bics = [], [], []
    for name, y in D.train_pictures():
        if is_val(name):
            continue
        for s in (1.0, 0.85, 0.7, 0.55):
            h = D.imresize(y, s) if s != 1.0 else y
            h = D.mod_crop(h)
            if min(h.shape) < 2 * P:
                continue
            hr = D.to_u8(h)
            lr = D.to_u8(D.imresize(hr.astype(np.float64), 0.5))
            lrs.append(lr)
            hrs.append(hr)
            bics.append(D.bicubic_up2(lr))
    os.makedirs(BUILD, exist_ok=True)
    np.savez(cache, lr=np.array(lrs, dtype=object), hr=np.array(hrs, dtype=object),
             bic=np.array(bics, dtype=object))
    return lrs, hrs, bics


def batches(lrs, hrs, bics, n, rng):
    areas = np.array([l.size for l in lrs], dtype=np.float64)
    pr = areas / areas.sum()
    while True:
        idx = rng.choice(len(lrs), n, p=pr)
        xl, xh, xb = [], [], []
        for i in idx:
            l, h, b = lrs[i], hrs[i], bics[i]
            y0 = rng.integers(0, l.shape[0] - P + 1)
            x0 = rng.integers(0, l.shape[1] - P + 1)
            pl = l[y0:y0 + P, x0:x0 + P]
            ph = h[2 * y0:2 * y0 + 2 * P, 2 * x0:2 * x0 + 2 * P]
            pb = b[2 * y0:2 * y0 + 2 * P, 2 * x0:2 * x0 + 2 * P]
            k = rng.integers(0, 8)
            for f in (lambda a: np.rot90(a, k % 4), lambda a: a[:, ::-1] if k >= 4 else a):
                pl, ph, pb = f(pl), f(ph), f(pb)
            xl.append(pl.copy()); xh.append(ph.copy()); xb.append(pb.copy())
        t = lambda a: torch.from_numpy(np.stack(a).astype(np.float32))[:, None]  # noqa: E731
        yield t(xl), t(xh), t(xb)


_VAL = []


def evaluate(net):
    """mean PSNR on the validation pictures, and bicubic's there"""
    from srnet import run_float
    if not _VAL:
        _VAL.extend(val_set())
    net.eval()
    p = float(np.mean([D.psnr(D.to_u8(run_float(net, lr)), hr) for _, lr, hr in _VAL]))
    b = float(np.mean([D.psnr(D.bicubic_up2(lr), hr) for _, lr, hr in _VAL]))
    net.train()
    return "val %.3f dB (bicubic %.3f)" % (p, b)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--c", type=int, default=16)
    ap.add_argument("--layers", type=int, default=4)
    ap.add_argument("--skip", default="bicubic")
    ap.add_argument("--iters", type=int, default=40000)
    ap.add_argument("--batch", type=int, default=32)
    ap.add_argument("--lr", type=float, default=1e-3)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--mse_frac", type=float, default=0.0, help="last part of the run on MSE instead of Charbonnier")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    torch.manual_seed(a.seed)
    rng = np.random.default_rng(a.seed)
    lrs, hrs, bics = make_pool()
    net = SRNet(a.c, a.layers, a.skip)
    print("C=%d layers=%d skip=%s: %d MACs per LR pixel, %d weights" % (
        a.c, a.layers, a.skip, macs_per_lr_pixel(a.c, a.layers), sum(p.numel() for p in net.parameters())))
    opt = torch.optim.Adam(net.parameters(), lr=a.lr)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, a.iters)
    gen = batches(lrs, hrs, bics, a.batch, rng)
    t0 = time.time()
    run = 0.0
    for it in range(1, a.iters + 1):
        xl, xh, xb = next(gen)
        y = net(xl, xb)
        d = (y - xh)[:, :, EDGE:-EDGE, EDGE:-EDGE]
        loss = torch.sqrt(d * d + 1e-2).mean() if it <= a.iters * (1 - a.mse_frac) else (d * d).mean()
        opt.zero_grad()
        loss.backward()
        opt.step()
        sched.step()
        run = 0.99 * run + 0.01 * loss.item()
        if it % 5000 == 0 or it == a.iters:
            torch.save({"state": net.state_dict(), "c": a.c, "layers": a.layers, "skip": a.skip}, a.out)
            print("it %6d  loss %.3f  %s  %.0f s" % (it, run, evaluate(net), time.time() - t0), flush=True)
    torch.save({"state": net.state_dict(), "c": a.c, "layers": a.layers, "skip": a.skip}, a.out)


if __name__ == "__main__":
    main()
