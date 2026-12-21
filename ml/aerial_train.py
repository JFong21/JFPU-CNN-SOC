#!/usr/bin/env python3
"""Fine-tune the person detector for drone views, on the aerial_prep.py cache. Runs on a CPU.

  python ml/aerial_train.py --cache J:/cnn_soc/aerial_cache --out J:/cnn_soc/aerial_float.pt

The defaults are the run that made mem/det_aerial/: batch norm, 80 epochs of 500 batches of 64,
peak learning rate 2e-3, about 2.5 hours on 4 CPU cores. Best val AP50 (people >= 6 px) 0.188.

Same network, same layer shapes, same weight-buffer layout as the ground detector, so nothing in
the RTL or the firmware's layer table changes: only the weights, biases and requant constants.

Start: the ground detector itself, rebuilt from ml/build/det_qparams.npz (its batch norm is already
folded in, so this model is plain conv + bias + ReLU and has no batch norm). Every weight starts at
its int8 value times its scale, so epoch 0 is the ground detector.

Each training frame is a random 160x120 window of a train photo at a random ground scale (1.4 to 4
native pixels per detector pixel), flipped, sometimes turned upside down (from above, up and down
mean nothing), with the same photometric jitter as det_train.py. Two thirds of the windows are
placed on a random person, so most frames have someone in them. People under MIN_H pixels tall are
not targets: their cells are left out of the objectness loss (det_train.loss_fn's ignore).
"""
import argparse
import math
import os

import cv2
import numpy as np
import torch
import torch.nn as nn

import det_netdef as nd
import det_train as dt

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
TRAIN_D = 2                # aerial_prep.py's train photos are already shrunk by this
D_MIN, D_MAX = 1.4, 4.0    # native pixels per detector pixel, drawn log-uniform
MIN_H = 4                  # people shorter than this many detector pixels are ignored, not targets
GREY = 114


def make_plain():
    """The detector without batch norm: conv + bias (+ ReLU), what fold() produces."""
    mods, cin = [], nd.IMG_C
    for L in nd.layout():
        mods.append(nn.Conv2d(cin, L['Cout'], 3, L['stride'], 1, bias=True))
        if L['relu']:
            mods.append(nn.ReLU(inplace=True))
        cin = L['Cout']
    return nn.Sequential(*mods)


def from_qparams(path):
    """A make_plain() model whose float weights are a quantized model's int8 weights times their
    scales: s_w = M / 2^S * s_out / s_in, bias = b * s_in * s_w."""
    d = np.load(path)
    m = make_plain()
    convs = [c for c in m if isinstance(c, nn.Conv2d)]
    s_in = 1.0 / 128
    with torch.no_grad():
        for L, c in zip(nd.layout(), convs):
            n = L['name']
            s_out = float(d[n + '_s_out'])
            s_w = int(d[n + '_M']) / 2 ** int(d[n + '_S']) * s_out / s_in
            c.weight.copy_(torch.from_numpy(d[n + '_w'].astype(np.float64) * s_w))
            c.bias.copy_(torch.from_numpy(d[n + '_b'].astype(np.float64) * s_in * s_w))
            s_in = s_out
    return m


def bn_from_plain(plain, x):
    """det_train.make_model() (conv, batch norm, ReLU) that computes what plain does on the batch
    x: each conv keeps plain's weights without bias, and its batch norm starts with that batch's
    per-channel mean and std, scale = std and shift = mean + plain's bias. Batch norm then lets the
    fine-tune move much faster than the plain network trains."""
    m = dt.make_model()
    pc = [c for c in plain if isinstance(c, nn.Conv2d)]
    mods = list(m)
    k = 0
    with torch.no_grad():
        for i, mod in enumerate(mods):
            if not isinstance(mod, nn.Conv2d):
                continue
            mod.weight.copy_(pc[k].weight)
            if mod.bias is not None:             # the head: no batch norm
                mod.bias.copy_(pc[k].bias)
                x = mod(x)
            else:
                y = mod(x)
                mu, var = y.mean((0, 2, 3)), y.var((0, 2, 3), unbiased=False)
                bn = mods[i + 1]
                bn.running_mean.copy_(mu)
                bn.running_var.copy_(var)
                bn.weight.copy_((var + bn.eps).sqrt())
                bn.bias.copy_(mu + pc[k].bias)
                x = torch.relu(bn.weight[None, :, None, None] * (y - mu[None, :, None, None]) /
                               (var[None, :, None, None] + bn.eps).sqrt() + bn.bias[None, :, None, None])
            k += 1
    return m


class Photos:
    """aerial_prep.py's train cache: shrunk photos and their people, in shrunk-photo pixels."""

    def __init__(self, cache):
        self.pix = np.load(os.path.join(cache, 'train_pix.npy'), mmap_mode='r')
        m = np.load(os.path.join(cache, 'train_meta.npz'))
        self.shapes, self.starts, self.boffs, self.boxes = m['shapes'], m['starts'], m['boffs'], m['boxes']

    def __len__(self):
        return len(self.shapes)

    def photo(self, i):
        h, w = self.shapes[i]
        return np.asarray(self.pix[self.starts[i]:self.starts[i + 1]]).reshape(h, w, 3), self.boxes[self.boffs[i]:self.boffs[i + 1]]


def sample(ph, rng):
    """-> uint8 [120,160,3] window, target boxes and ignored boxes, both in frame units"""
    i = int(rng.integers(len(ph)))
    im, b = ph.photo(i)
    H, W = im.shape[:2]
    d = math.exp(rng.uniform(math.log(D_MIN), math.log(D_MAX))) / TRAIN_D     # cache px per frame px
    tall = rng.random() < 0.25          # a 120x160 window turned on its side: covers both aspect ratios
    fw, fh = (nd.IMG_H, nd.IMG_W) if tall else (nd.IMG_W, nd.IMG_H)
    cw, ch = fw * d, fh * d
    if len(b) and rng.random() < 2 / 3:
        p = b[rng.integers(len(b))]
        x0 = (p[0] + p[2]) / 2 - cw * rng.uniform(0.1, 0.9)
        y0 = (p[1] + p[3]) / 2 - ch * rng.uniform(0.1, 0.9)
    else:
        x0, y0 = rng.uniform(min(0, W - cw), max(0, W - cw)), rng.uniform(min(0, H - ch), max(0, H - ch))
    # affine: frame px -> photo px; warpAffine fills outside the photo with grey
    A = np.array([[d, 0, x0], [0, d, y0]], np.float64)
    interp = cv2.INTER_AREA if d > 1 else cv2.INTER_LINEAR
    if d > 1:       # INTER_AREA only applies to resize: crop, then resize
        xi0, yi0 = int(math.floor(x0)), int(math.floor(y0))
        xi1, yi1 = int(math.ceil(x0 + cw)), int(math.ceil(y0 + ch))
        pad = np.full((yi1 - yi0, xi1 - xi0, 3), GREY, np.uint8)
        sx0, sy0, sx1, sy1 = max(xi0, 0), max(yi0, 0), min(xi1, W), min(yi1, H)
        if sx1 > sx0 and sy1 > sy0:
            pad[sy0 - yi0:sy1 - yi0, sx0 - xi0:sx1 - xi0] = im[sy0:sy1, sx0:sx1]
        f = cv2.resize(pad, (round((xi1 - xi0) / d), round((yi1 - yi0) / d)), interpolation=interp)
        ox, oy = round((x0 - xi0) / d), round((y0 - yi0) / d)
        f = f[oy:oy + fh, ox:ox + fw]
        if f.shape[:2] != (fh, fw):
            f = cv2.resize(f, (fw, fh), interpolation=cv2.INTER_LINEAR)
    else:
        f = cv2.warpAffine(np.ascontiguousarray(im), A, (fw, fh), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP,
                           borderMode=cv2.BORDER_CONSTANT, borderValue=(GREY, GREY, GREY))
    bb = (b - np.array([x0, y0, x0, y0], np.float32)) / d          # frame px
    if tall:                                                         # turn the frame a quarter
        f = np.ascontiguousarray(np.rot90(f, -1))                     # (x, y) -> (fh - 1 - y, x)
        bb = np.stack((fh - bb[:, 3], bb[:, 0], fh - bb[:, 1], bb[:, 2]), 1) if len(bb) else bb
    if rng.random() < 0.5:
        f = f[:, ::-1]
        bb = np.stack((nd.IMG_W - bb[:, 2], bb[:, 1], nd.IMG_W - bb[:, 0], bb[:, 3]), 1) if len(bb) else bb
    if rng.random() < 0.5:
        f = f[::-1]
        bb = np.stack((bb[:, 0], nd.IMG_H - bb[:, 3], bb[:, 2], nd.IMG_H - bb[:, 1]), 1) if len(bb) else bb
    bb = bb.reshape(-1, 4)
    cen = (bb[:, :2] + bb[:, 2:]) / 2
    inside = (cen[:, 0] >= 0) & (cen[:, 0] < nd.IMG_W) & (cen[:, 1] >= 0) & (cen[:, 1] < nd.IMG_H)
    bb = bb[inside].clip(0, [nd.IMG_W, nd.IMG_H, nd.IMG_W, nd.IMG_H])
    big = (bb[:, 3] - bb[:, 1] >= MIN_H) & (bb[:, 2] - bb[:, 0] >= 2)
    scale = np.array([nd.IMG_W, nd.IMG_H, nd.IMG_W, nd.IMG_H], np.float32)
    return np.ascontiguousarray(f), (bb[big] / scale).astype(np.float32), (bb[~big] / scale).astype(np.float32)


def jitter(x, g):
    """det_train.augment's photometric jitter, on a float [N,3,H,W] batch"""
    n = len(x)
    u = lambda *s, lo, hi: torch.empty(*s).uniform_(lo, hi, generator=g)
    x = x * u(n, 1, 1, 1, lo=0.6, hi=1.3)
    x = x * u(n, 3, 1, 1, lo=0.85, hi=1.15)
    m = x.mean((1, 2, 3), keepdim=True)
    x = (x - m) * u(n, 1, 1, 1, lo=0.7, hi=1.3) + m
    gray = (torch.rand(n, 1, 1, 1, generator=g) < 0.1).float()
    x = x * (1 - gray) + x.mean(1, keepdim=True) * gray
    return x.clamp(0, 255).to(torch.uint8)


def batch(ph, rng, g, bs):
    fs, tb, ib = [], [], []
    for _ in range(bs):
        f, t, i = sample(ph, rng)
        fs.append(f); tb.append(t); ib.append(i)
    x = torch.from_numpy(np.stack(fs)).permute(0, 3, 1, 2).float()
    return jitter(x, g), tb, ib


@torch.no_grad()
def val(model, vs, gts):
    """float AP50 on the val windows: all people, and people >= 6 px tall (the selection metric)"""
    import det_eval
    model.eval()
    dets = []
    for _, x in dt.val_batches(vs):
        dets += dt.dets_from_head(model(dt.to_input(x)))
    return {'all': round(nd.ap50(dets, gts), 4), '>=6px': round(det_eval.scored(dets, gts, 6 / nd.IMG_H), 4)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cache', default='J:/cnn_soc/aerial_cache')
    ap.add_argument('--init', default=os.path.join(ROOT, 'ml', 'build', 'det_qparams.npz'))
    ap.add_argument('--epochs', type=int, default=80)
    ap.add_argument('--steps', type=int, default=500, help='batches per epoch')
    ap.add_argument('--bs', type=int, default=64)
    ap.add_argument('--lr', type=float, default=2e-3)
    ap.add_argument('--out', default='J:/cnn_soc/aerial_float.pt')
    ap.add_argument('--threads', type=int, default=0)
    ap.add_argument('--no-bn', dest='bn', action='store_false',
                    help='fine-tune the plain network; the default puts batch norm back (bn_from_plain), det_quant.py folds it')
    ap.add_argument('--val-every', type=int, default=3, help='evaluate on every Nth val frame')
    a = ap.parse_args()
    if a.threads:
        torch.set_num_threads(a.threads)
    torch.manual_seed(0)
    rng, g = np.random.default_rng(0), torch.Generator().manual_seed(0)
    ph, va = Photos(a.cache), dt.Data(a.cache, 'val')
    idx = np.arange(0, len(va), a.val_every)
    vs = dt.Data.__new__(dt.Data)
    vs.x = va.x[idx]
    vgts = [[tuple(b.tolist()) for b in va.boxes_of(i)] for i in idx]
    model = from_qparams(a.init)
    print(f'{len(ph)} train photos, {len(vs)} val frames; start (ground detector) {val(model, vs, vgts)}', flush=True)
    if a.bn:
        model = bn_from_plain(model, dt.to_input(batch(ph, rng, g, 256)[0]))
        print(f'with batch norm: {val(model, vs, vgts)}', flush=True)
    opt = torch.optim.AdamW(model.parameters(), lr=a.lr, weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, a.lr, total_steps=a.steps * a.epochs, pct_start=0.1)
    best = -1.0
    for ep in range(a.epochs):
        model.train()
        run = [0.0, 0.0]
        for s in range(a.steps):
            u8, tb, ib = batch(ph, rng, g, a.bs)
            loss, lo, lb = dt.loss_fn(model(dt.to_input(u8)), tb, ib)
            opt.zero_grad(set_to_none=True)
            loss.backward()
            nn.utils.clip_grad_norm_(model.parameters(), 10.0)
            opt.step()
            sched.step()
            run[0] += lo; run[1] += lb
        r = val(model, vs, vgts)
        res = r['>=6px']
        print(f'epoch {ep}: lobj {run[0] / a.steps:.4f} lbox {run[1] / a.steps:.4f} val {r}', flush=True)
        if res >= best:
            best = res
            torch.save(model.state_dict(), a.out)
    print(f'best val AP50 (people >= 6 px) {best:.4f}, saved {a.out}', flush=True)


if __name__ == '__main__':
    main()
