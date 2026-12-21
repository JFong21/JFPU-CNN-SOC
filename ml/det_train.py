#!/usr/bin/env python3
"""Train the float person detector on the det_prep.py cache, on the GPU.

  python ml/det_train.py --epochs 120

The model trains on exactly what the hardware sees: (pixel >> 1) / 128. Batch norm is folded
into the convs by fold() before quantization.
"""
import argparse
import os

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F

import det_netdef as nd

DEV = 'cuda' if torch.cuda.is_available() else 'cpu'
MIN_W, MIN_H = 5, 10       # smaller people, in input pixels, aren't detection targets


def make_model():
    mods, cin = [], nd.IMG_C
    for L in nd.layout():
        conv = nn.Conv2d(cin, L['Cout'], 3, L['stride'], 1, bias=not L['relu'])
        if L['relu']:
            mods += [conv, nn.BatchNorm2d(L['Cout']), nn.ReLU(inplace=True)]
        else:
            mods += [conv]
        cin = L['Cout']
    m = nn.Sequential(*mods)
    with torch.no_grad():                       # start with few cells claiming an object
        m[-1].bias[0] = -4.0
    return m


def to_input(u8):
    """u8 RGB [N,3,H,W] -> the float the hardware's int8 stands for."""
    return (u8 >> 1).float() / 128.0


def decode_t(p):
    """head output -> objectness logit and cx, cy, w, h in units of the image."""
    yy, xx = torch.meshgrid(torch.arange(nd.GRID_H, device=p.device), torch.arange(nd.GRID_W, device=p.device), indexing='ij')
    cx = (xx + 2 * p[:, 1].sigmoid() - 0.5) / nd.GRID_W
    cy = (yy + 2 * p[:, 2].sigmoid() - 0.5) / nd.GRID_H
    return p[:, 0], cx, cy, p[:, 3].sigmoid() ** 2, p[:, 4].sigmoid() ** 2


class Data:
    def __init__(self, cache, split):
        self.x = torch.from_numpy(np.load(os.path.join(cache, f'{split}_imgs.npy')))  # N,H,W,3, in RAM
        b = np.load(os.path.join(cache, f'{split}_boxes.npz'))
        self.offs, self.boxes = b['offs'], torch.from_numpy(b['boxes'])

    def __len__(self):
        return len(self.x)

    def boxes_of(self, i):
        return self.boxes[self.offs[i]:self.offs[i + 1]]


def augment(d, idx):
    """Random 4:3 crop + flip + photometric jitter, on the GPU. -> u8 batch, boxes per image"""
    n = len(idx)
    x = d.x[idx].to(DEV, non_blocking=True).permute(0, 3, 1, 2).float()
    frac = torch.empty(n, device=DEV).uniform_(0.55, 1.0)
    cx0 = torch.rand(n, device=DEV) * (1 - frac)
    cy0 = torch.rand(n, device=DEV) * (1 - frac)
    flip = torch.rand(n, device=DEV) < 0.5
    tx = torch.linspace(0, 1, nd.IMG_W + 1, device=DEV)[:-1] + 0.5 / nd.IMG_W
    ty = torch.linspace(0, 1, nd.IMG_H + 1, device=DEV)[:-1] + 0.5 / nd.IMG_H
    gx = cx0[:, None] + frac[:, None] * tx[None]
    gy = cy0[:, None] + frac[:, None] * ty[None]
    gx = torch.where(flip[:, None], cx0[:, None] + frac[:, None] * (1 - tx[None]), gx)
    grid = torch.stack((gx[:, None, :].expand(n, nd.IMG_H, nd.IMG_W), gy[:, :, None].expand(n, nd.IMG_H, nd.IMG_W)), -1)
    x = F.grid_sample(x, grid * 2 - 1, mode='bilinear', align_corners=False)
    # brightness, contrast, per-channel gain (a webcam's white balance), sometimes gray
    x = x * torch.empty(n, 1, 1, 1, device=DEV).uniform_(0.6, 1.3)
    x = x * torch.empty(n, 3, 1, 1, device=DEV).uniform_(0.85, 1.15)
    m = x.mean((1, 2, 3), keepdim=True)
    x = (x - m) * torch.empty(n, 1, 1, 1, device=DEV).uniform_(0.7, 1.3) + m
    gray = (torch.rand(n, 1, 1, 1, device=DEV) < 0.1).float()
    x = x * (1 - gray) + x.mean(1, keepdim=True) * gray
    u8 = x.clamp(0, 255).to(torch.uint8)
    out = []
    fr, x0, y0, fl = frac.cpu().numpy(), cx0.cpu().numpy(), cy0.cpu().numpy(), flip.cpu().numpy()
    for k, i in enumerate(idx.tolist()):
        b = d.boxes[d.offs[i]:d.offs[i + 1]].numpy()
        if not len(b):
            out.append(b)
            continue
        c = (b - np.array([x0[k], y0[k], x0[k], y0[k]], dtype=np.float32)) / fr[k]
        if fl[k]:
            c = np.stack((1 - c[:, 2], c[:, 1], 1 - c[:, 0], c[:, 3]), 1)
        cen = (c[:, :2] + c[:, 2:]) / 2
        c = c.clip(0, 1)
        keep = (cen >= 0).all(1) & (cen < 1).all(1) & (c[:, 2] - c[:, 0] > MIN_W / nd.IMG_W) & (c[:, 3] - c[:, 1] > MIN_H / nd.IMG_H)
        out.append(c[keep])
    return u8, out


def giou(cx, cy, w, h, t):
    x0, y0, x1, y1 = cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2
    ix = (torch.min(x1, t[:, 2]) - torch.max(x0, t[:, 0])).clamp(0)
    iy = (torch.min(y1, t[:, 3]) - torch.max(y0, t[:, 1])).clamp(0)
    inter = ix * iy
    union = w * h + (t[:, 2] - t[:, 0]) * (t[:, 3] - t[:, 1]) - inter + 1e-7
    ex = (torch.max(x1, t[:, 2]) - torch.min(x0, t[:, 0])).clamp(0)
    ey = (torch.max(y1, t[:, 3]) - torch.min(y0, t[:, 1])).clamp(0)
    enc = ex * ey + 1e-7
    return inter / union - (enc - union) / enc, (inter / union).detach()


def cells_of(t):
    """the cells a box [x0, y0, x1, y1] is assigned to: its centre's and the nearest neighbour on each axis"""
    gx, gy = (t[0] + t[2]) / 2 * nd.GRID_W, (t[1] + t[3]) / 2 * nd.GRID_H
    i, j = int(gx), int(gy)
    for r, c in ((j, i), (j, i - 1 if gx - i < 0.5 else i + 1), (j - 1 if gy - j < 0.5 else j + 1, i)):
        if 0 <= r < nd.GRID_H and 0 <= c < nd.GRID_W:
            yield r, c


def loss_fn(p, boxes, ignore=None):
    """A box is assigned to its centre's cell and the nearest neighbouring cell on each axis.
    A cell two boxes claim goes to the smaller one. ignore[k], if given, holds image k's boxes
    that are neither targets nor background (too small to detect): their cells don't train
    objectness unless a target claims them."""
    obj, cx, cy, w, h = decode_t(p)
    tobj = torch.zeros_like(obj)
    rows, cols, ims, ts = [], [], [], []
    for k, b in enumerate(boxes):
        if not len(b):
            continue
        order = np.argsort(-(b[:, 2] - b[:, 0]) * (b[:, 3] - b[:, 1]))
        seen = {}
        for t in b[order].tolist():
            for r, c in cells_of(t):
                seen[(r, c)] = t
        for (r, c), t in seen.items():
            rows.append(r); cols.append(c); ims.append(k); ts.append(t)
    lobj_w = torch.ones_like(obj)
    for k, b in enumerate(ignore or []):
        for t in b.tolist():
            for r, c in cells_of(t):
                lobj_w[k, r, c] = 0
    lbox = obj.sum() * 0
    if ts:
        ims_t, rows_t, cols_t = (torch.tensor(v, device=p.device) for v in (ims, rows, cols))
        t = torch.tensor(ts, device=p.device, dtype=torch.float32)
        lobj_w[ims_t, rows_t, cols_t] = 2
        g, iou = giou(cx[ims_t, rows_t, cols_t], cy[ims_t, rows_t, cols_t], w[ims_t, rows_t, cols_t], h[ims_t, rows_t, cols_t], t)
        lbox = (1 - g).mean()
        tobj[ims_t, rows_t, cols_t] = iou     # objectness learns how good the box is, which ranks detections better
    lobj = F.binary_cross_entropy_with_logits(obj, tobj, weight=lobj_w)
    return lobj + 2.0 * lbox, lobj.item(), float(lbox)


def dets_from_head(p, conf=0.01):
    obj, cx, cy, w, h = decode_t(p)
    s = obj.sigmoid()
    out = []
    for k in range(len(p)):
        m = s[k] >= conf
        v = torch.stack((s[k][m], cx[k][m] - w[k][m] / 2, cy[k][m] - h[k][m] / 2, cx[k][m] + w[k][m] / 2, cy[k][m] + h[k][m] / 2), 1)
        out.append(nd.nms([tuple(r) for r in v.tolist()]))
    return out


def val_batches(d, bs=256, n=None):
    """Validation frames, plain resize of the whole letterboxed frame."""
    n = len(d) if n is None else min(n, len(d))
    for i in range(0, n, bs):
        x = d.x[i:i + bs].to(DEV).permute(0, 3, 1, 2).float()
        x = F.interpolate(x, (nd.IMG_H, nd.IMG_W), mode='bilinear', align_corners=False, antialias=True)
        yield i, x.round().clamp(0, 255).to(torch.uint8)


def val_gts(d, n=None):
    n = len(d) if n is None else min(n, len(d))
    return [[tuple(b.tolist()) for b in d.boxes_of(i)] for i in range(n)]


@torch.no_grad()
def evaluate(model, d, n=None):
    model.eval()
    dets = []
    for _, x in val_batches(d, n=n):
        dets += dets_from_head(model(to_input(x)))
    return nd.ap50(dets, val_gts(d, n))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cache', default='J:/cnn_soc/det_cache')
    ap.add_argument('--epochs', type=int, default=200)
    ap.add_argument('--bs', type=int, default=128)
    ap.add_argument('--lr', type=float, default=2e-3)
    ap.add_argument('--out', default='J:/cnn_soc/det_float.pt')
    ap.add_argument('--smoke', action='store_true', help='few batches, to check the code runs')
    a = ap.parse_args()
    torch.manual_seed(0)
    tr, va = Data(a.cache, 'train'), Data(a.cache, 'val')
    print(f'{len(tr)} train, {len(va)} val, device {DEV}, {nd.macs() / 1e6:.1f}M MACs', flush=True)
    model = make_model().to(DEV)
    print('params', sum(p.numel() for p in model.parameters()), flush=True)
    steps = len(tr) // a.bs
    if a.smoke:
        steps, a.epochs = 20, 1
    opt = torch.optim.AdamW(model.parameters(), lr=a.lr, weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, a.lr, total_steps=steps * a.epochs, pct_start=max(0.05, 5 / (steps * a.epochs)))
    best = 0.0
    for ep in range(a.epochs):
        model.train()
        perm = torch.randperm(len(tr))
        run = [0.0, 0.0]
        for s in range(steps):
            u8, b = augment(tr, perm[s * a.bs:(s + 1) * a.bs])
            loss, lo, lb = loss_fn(model(to_input(u8)), b)
            opt.zero_grad(set_to_none=True)
            loss.backward()
            opt.step()
            sched.step()
            run[0] += lo; run[1] += lb
        do_eval = ep % 5 == 4 or ep == a.epochs - 1
        res = evaluate(model, va, n=2000 if a.smoke else None) if do_eval else None
        print(f'epoch {ep}: lobj {run[0] / steps:.4f} lbox {run[1] / steps:.4f}' + (f' val AP50 {res:.4f}' if do_eval else ''), flush=True)
        if do_eval and res >= best:
            best = res
            torch.save(model.state_dict(), a.out)
    print(f'best val AP50 {best:.4f}, saved {a.out}', flush=True)


if __name__ == '__main__':
    main()
