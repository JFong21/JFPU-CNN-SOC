"""Quantization-aware fine-tuning of the float network, then export of the integer parameters
the hardware uses (sr/mem/sr_params.npz + the $readmemh files).

    python3 quantize.py --float build/f_c16l4bicubic.pt --iters 12000

The fake-quantized forward pass is the integer pipeline of sr/model/sr_model.py: integer
activations (0..255), int8 weights per output channel, integer biases, the hardware's own
bicubic (rounded, clamped) as the skip; rounding steps pass gradients straight through. Activation
scales are fixed from the float net's 99.99th percentile on training patches.
"""
import argparse
import os
import sys

import numpy as np
import torch
import torch.nn.functional as F

import srdata as D
import train as T
from srnet import SRNet

HERE = os.path.dirname(os.path.abspath(__file__))
SR = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(SR, "model"))
import sr_model as M  # noqa: E402

S0 = 1.0 / 64.0          # the input's scale in the float net (x / 64)


def ste_round(x):
    return x + (torch.round(x) - x).detach()


class QNet(torch.nn.Module):
    def __init__(self, fnet, scales):
        super().__init__()
        self.w = torch.nn.ParameterList([torch.nn.Parameter(c.weight.detach().clone()) for c in fnet.convs])
        self.b = torch.nn.ParameterList([torch.nn.Parameter(c.bias.detach().clone()) for c in fnet.convs])
        self.scales = scales          # activation scales after layers 0..L-2

    def wq(self, l):
        w = self.w[l]
        sw = w.detach().abs().amax(dim=(1, 2, 3)).clamp(min=1e-8) / 127.0
        return torch.clamp(ste_round(w / sw[:, None, None, None]), -127, 127), sw

    def forward(self, x_int, bic_int):
        h = x_int
        s_in = S0
        L = len(self.w)
        for l in range(L):
            wq, sw = self.wq(l)
            bq = ste_round(self.b[l] / (s_in * sw))
            acc = F.conv2d(h, wq, bq, padding=1)
            if l < L - 1:
                s_out = self.scales[l]
                h = torch.clamp(ste_round(acc * (s_in * sw / s_out)[None, :, None, None]), 0, 255)
                s_in = s_out
            else:
                r = torch.clamp(ste_round(acc * (16.0 * s_in * sw)[None, :, None, None]), -256, 255)
        return bic_int + F.pixel_shuffle(r, 2)

    def export(self):
        """integer parameters: w int8, b int, m (16 bits), sh, as sr_model.load_params gives them"""
        out = []
        s_in = S0
        L = len(self.w)
        with torch.no_grad():
            for l in range(L):
                wq, sw = self.wq(l)
                bq = torch.round(self.b[l] / (s_in * sw))
                if l < L - 1:
                    real = (s_in * sw / self.scales[l]).double().numpy()
                    s_in = self.scales[l]
                else:
                    real = (16.0 * s_in * sw).double().numpy()
                sh = 0
                while real.max() * 2 ** (sh + 1) < 2 ** M.M_BITS - 1 and sh < 40:
                    sh += 1
                m = np.round(real * 2 ** sh).astype(np.int64)
                assert m.max() < 2 ** M.M_BITS and m.min() > 0
                out.append(dict(w=wq.numpy().astype(np.int64), b=bq.numpy().astype(np.int64), m=m, sh=sh))
        return out


def calibrate(fnet, lrs, hrs, bics, rng):
    gen = T.batches(lrs, hrs, bics, 64, rng)
    acts = [[] for _ in range(len(fnet.convs) - 1)]
    with torch.no_grad():
        for _ in range(8):
            xl, _, _ = next(gen)
            h = xl / 64.0
            for i, cv in enumerate(fnet.convs[:-1]):
                h = F.relu(cv(h))
                acts[i].append(h.flatten())
    return [float(torch.quantile(torch.cat(a)[::7], 0.9999)) / 255.0 for a in acts]


def save(params, path):
    z = {}
    for l, p in enumerate(params):
        z["w%d" % l], z["b%d" % l], z["m%d" % l], z["sh%d" % l] = p["w"], p["b"], p["m"], np.int64(p["sh"])
    np.savez(path, **z)


_VAL = None


def int_psnr(params):
    """mean PSNR of the integer model on the validation pictures (the test sets are never used to
    choose anything)"""
    global _VAL
    if _VAL is None:
        _VAL = T.val_set()
    return float(np.mean([D.psnr(M.upscale(lr, params), hr) for _, lr, hr in _VAL]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--float", required=True)
    ap.add_argument("--iters", type=int, default=4000)
    ap.add_argument("--lr", type=float, default=5e-5)
    ap.add_argument("--out", default=M.PARAMS)
    a = ap.parse_args()
    ck = torch.load(a.float)
    fnet = SRNet(ck["c"], ck["layers"], ck["skip"])
    fnet.load_state_dict(ck["state"])
    rng = np.random.default_rng(7)
    torch.manual_seed(7)
    lrs, hrs, _ = T.make_pool()
    # the skip is the hardware's bicubic (integer, == MATLAB's to within ties)
    bics = [M.bicubic(l).astype(np.uint8) for l in lrs]
    scales = calibrate(fnet, lrs, hrs, bics, rng)
    print("activation scales", ["%.4f" % s for s in scales])
    q = QNet(fnet, scales)
    best = q.export()
    best_v = int_psnr(best)
    print("before fine-tuning: val %.3f dB" % best_v, flush=True)
    opt = torch.optim.Adam(q.parameters(), lr=a.lr)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, a.iters)
    gen = T.batches(lrs, hrs, bics, 32, rng)
    run = 0.0
    for it in range(1, a.iters + 1):
        xl, xh, xb = next(gen)
        d = (q(xl, xb) - xh)[:, :, T.EDGE:-T.EDGE, T.EDGE:-T.EDGE]
        loss = torch.sqrt(d * d + 1e-2).mean()      # Charbonnier, as in training (MSE lost 0.05 dB)
        opt.zero_grad()
        loss.backward()
        opt.step()
        sched.step()
        run = 0.99 * run + 0.01 * loss.item()
        if it % 2000 == 0 or it == a.iters:
            p = q.export()
            v = int_psnr(p)
            if v > best_v:
                best, best_v = p, v
            print("it %d  loss %.3f  val %.3f dB" % (it, run, v), flush=True)
    params = best
    print("kept val %.3f dB" % best_v)
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    save(params, a.out)
    M.write_hex(M.load_params(a.out), os.path.dirname(a.out))
    print("wrote", a.out, "shifts", [p["sh"] for p in params])


if __name__ == "__main__":
    main()
