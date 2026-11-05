#!/usr/bin/env python3
"""Train the float MNIST model. Fixed seed, a few epochs on CPU."""

import argparse
import torch
import torch.nn.functional as F
import torchvision

from model import make_model, to_input


def load(train, root):
    ds = torchvision.datasets.MNIST(root, train=train, download=True)
    return ds.data.unsqueeze(1), ds.targets          # uint8 [N,1,28,28], int64 [N]


def evaluate(model, x, y):
    model.eval()
    with torch.no_grad():
        pred = torch.cat([model(to_input(x[i:i + 2000])).argmax(1) for i in range(0, len(x), 2000)])
    return (pred == y).float().mean().item()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--epochs', type=int, default=4)
    ap.add_argument('--data', default='data')
    ap.add_argument('--out', default='build/float_model.pt')
    a = ap.parse_args()

    torch.manual_seed(0)
    torch.use_deterministic_algorithms(True)
    torch.set_num_threads(4)
    xtr, ytr = load(True, a.data)
    xte, yte = load(False, a.data)

    model = make_model()
    opt = torch.optim.Adam(model.parameters(), lr=2e-3)
    sched = torch.optim.lr_scheduler.StepLR(opt, step_size=1, gamma=0.5)
    g = torch.Generator().manual_seed(0)
    for ep in range(a.epochs):
        model.train()
        perm = torch.randperm(len(xtr), generator=g)
        for i in range(0, len(xtr), 64):
            idx = perm[i:i + 64]
            loss = F.cross_entropy(model(to_input(xtr[idx])), ytr[idx])
            opt.zero_grad()
            loss.backward()
            opt.step()
        sched.step()
        print(f'epoch {ep}: loss {loss.item():.4f}  test acc {evaluate(model, xte, yte):.4f}')

    import os
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    torch.save(model.state_dict(), a.out)
    print('saved', a.out)


if __name__ == '__main__':
    main()
