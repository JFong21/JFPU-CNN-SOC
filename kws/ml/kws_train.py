#!/usr/bin/env python3
"""Train the float keyword-spotting CNN on the board's own features (kws_prep.py).

The network is kws_netdef.LAYERS with batch norm after each conv (folded into the conv by
kws_quant.py, so the accelerator never sees it). Input: the firmware's int8 (feature minus the
window's mean) / 32. SpecAugment-style masks (a few frames, a few bands) while training.
"""
import argparse
import os
import sys

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "model"))
import kwsmodel as K                  # noqa: E402
from kws_netdef import LAYERS, N_CLASSES, CLASSES   # noqa: E402

S_IN = 1.0 / 32                       # float input = int8 input * S_IN


def make_model():
    c1, c2, c3, fc = LAYERS
    return nn.Sequential(
        nn.Conv2d(1, c1['Cout'], 3), nn.BatchNorm2d(c1['Cout']), nn.ReLU(), nn.MaxPool2d(2),
        nn.Conv2d(c1['Cout'], c2['Cout'], 3), nn.BatchNorm2d(c2['Cout']), nn.ReLU(), nn.MaxPool2d(2),
        nn.Conv2d(c2['Cout'], c3['Cout'], 3), nn.BatchNorm2d(c3['Cout']), nn.ReLU(), nn.MaxPool2d(2),
        nn.Flatten(), nn.Dropout(0.1), nn.Linear(fc['C'] * fc['H'] * fc['W'], N_CLASSES))


def to_input(feat_u8):
    """(B, 48, 24) feature bytes -> float (B, 1, 48, 24), via the firmware's exact int8."""
    return torch.from_numpy(K.net_input_batch(feat_u8).astype(np.float32) * S_IN)


def evaluate(model, x, y, bs=2000):
    model.eval()
    with torch.no_grad():
        pred = torch.cat([model(x[i:i + bs]).argmax(1) for i in range(0, len(x), bs)])
    return (pred == y).float().mean().item()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--data', default=os.path.join(HERE, 'build', 'kws_data.npz'))
    ap.add_argument('--epochs', type=int, default=30)
    ap.add_argument('--out', default=os.path.join(HERE, 'build', 'kws_float.pt'))
    a = ap.parse_args()

    torch.manual_seed(0)
    torch.set_num_threads(4)
    d = np.load(a.data)
    xtr, ytr = to_input(d['x_train']), torch.from_numpy(d['y_train']).long()
    xva, yva = to_input(d['x_val']), torch.from_numpy(d['y_val']).long()
    xte, yte = to_input(d['x_test']), torch.from_numpy(d['y_test']).long()
    print('train', tuple(xtr.shape), 'val', tuple(xva.shape), 'test', tuple(xte.shape))

    model = make_model()
    opt = torch.optim.AdamW(model.parameters(), lr=3e-3, weight_decay=1e-3)
    steps = a.epochs * ((len(xtr) + 127) // 128)
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, max_lr=3e-3, total_steps=steps)
    g = torch.Generator().manual_seed(0)
    best, best_state = -1, None
    for ep in range(a.epochs):
        model.train()
        perm = torch.randperm(len(xtr), generator=g)
        for i in range(0, len(xtr), 128):
            idx = perm[i:i + 128]
            xb = xtr[idx].clone()
            # masks: up to 6 frames and up to 3 bands set to 0 (= the window's mean)
            B = len(idx)
            t0 = torch.randint(0, 48, (B,), generator=g)
            tw = torch.randint(0, 7, (B,), generator=g)
            f0 = torch.randint(0, 24, (B,), generator=g)
            fw = torch.randint(0, 4, (B,), generator=g)
            tt = torch.arange(48)[None, :]
            ff = torch.arange(24)[None, :]
            tm = (tt >= t0[:, None]) & (tt < (t0 + tw)[:, None])
            fm = (ff >= f0[:, None]) & (ff < (f0 + fw)[:, None])
            xb[tm[:, None, :, None].expand_as(xb)] = 0
            xb[fm[:, None, None, :].expand_as(xb)] = 0
            loss = F.cross_entropy(model(xb), ytr[idx], label_smoothing=0.05)
            opt.zero_grad()
            loss.backward()
            opt.step()
            sched.step()
        va = evaluate(model, xva, yva)
        if va > best:
            best, best_state = va, {k: v.clone() for k, v in model.state_dict().items()}
        print(f'epoch {ep}: loss {loss.item():.3f}  val {va:.4f}  test {evaluate(model, xte, yte):.4f}',
              flush=True)
    model.load_state_dict(best_state)
    print(f'best val {best:.4f}  test {evaluate(model, xte, yte):.4f}')
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    torch.save(model.state_dict(), a.out)
    print('saved', a.out)


if __name__ == '__main__':
    main()
