#!/usr/bin/env python3
"""Train the denoiser on noisy mixtures made on the fly.

Each example: a 2.5 s piece of a speech "sentence" (dn_prep.py) at a random level, plus a random
noise clip at a random SNR, plus the mic's own hiss. Sometimes there is no noise (the network must
pass clean speech untouched) or no speech (it must turn the noise down, not up).

Loss, on bins 0..84 of the 512-point STFT, per example normalised by the clean level:
  |g X|^0.3 vs |S|^0.3 (compressed magnitude) + 0.3 * the same with X's / S's phase (complex),
which scores what comes out rather than how close g is to some "ideal" mask.

  python3 dn_train.py --data /path/work --out dn_float.pt --steps 12000
"""
import argparse
import math
import os
import sys
import time

import numpy as np
import torch
from scipy.signal import resample_poly

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import dn_net as D             # noqa: E402

SEG = int(2.5 * D.FS) // D.HOP * D.HOP + D.N - D.HOP


def load(data, split):
    sp = np.load(os.path.join(data, f"{split}_speech.npy"), allow_pickle=True)
    nz = np.load(os.path.join(data, f"{split}_noise.npy"), allow_pickle=True)
    return list(sp), list(nz)


def colored(rng, n, kind):
    w = rng.standard_normal(n)
    if kind == "white":
        return w
    f = np.fft.rfftfreq(n, 1 / D.FS)
    f[0] = f[1]
    W = np.fft.rfft(w)
    if kind == "pink":
        W /= np.sqrt(f)
    elif kind == "brown":
        W /= f
    else:                                       # mains hum: 50 or 60 Hz and harmonics
        t = np.arange(n) / D.FS
        f0 = rng.choice([50.0, 60.0])
        return sum(rng.uniform(0.1, 1) / k * np.sin(2 * math.pi * f0 * k * t + rng.uniform(0, 6.3))
                   for k in range(1, 12)) + 0.02 * w
    return np.fft.irfft(W, n)


def rms(x):
    return math.sqrt(float((x ** 2).mean()) + 1e-12)


def example(rng, speech, noise, seg=SEG):
    """(noisy, clean) float64 arrays in int16 units."""
    s = speech[rng.integers(len(speech))].astype(np.float64)        # 16 kHz
    s16 = seg * 1024 // 3125 + 64
    if len(s) < s16:
        s = np.concatenate([s, np.zeros(s16 - len(s))])
    o = rng.integers(0, len(s) - s16 + 1)
    s = resample_poly(s[o:o + s16], 3125, 1024)[:seg]               # -> FS
    lvl = 32768 * 10 ** (rng.uniform(-42, -14) / 20)
    s = s / (rms(s) + 1e-9) * lvl
    r = rng.random()
    if r < 0.05:
        s = s * 0
    n = np.zeros(seg)
    if r >= 0.05 and r < 0.13:
        pass                                    # clean speech
    else:
        parts, tot = [], 0
        while tot < seg:
            c = noise[rng.integers(len(noise))].astype(np.float64)
            parts.append(c)
            tot += len(c)
        nn_ = np.concatenate(parts)
        o = rng.integers(0, len(nn_) - seg + 1)
        nn_ = nn_[o:o + seg]
        snr = rng.uniform(-5, 20)
        nl = lvl * 10 ** (-snr / 20)
        n += nn_ / (rms(nn_) + 1e-9) * nl
        if rng.random() < 0.4:                  # a second, steady noise under it
            st = colored(rng, seg, rng.choice(["white", "pink", "brown", "hum"]))
            n += st / rms(st) * nl * 10 ** (rng.uniform(-15, 0) / 20)
    hiss = 32768 * 10 ** (rng.uniform(-80, -60) / 20)
    n += rng.standard_normal(seg) * hiss
    x = np.clip(s + n, -32768, 32767)
    return x, s, lvl


def batch(rng, speech, noise, b):
    xs, ss, ls = zip(*(example(rng, speech, noise) for _ in range(b)))
    return (torch.tensor(np.stack(xs), dtype=torch.float32), torch.tensor(np.stack(ss), dtype=torch.float32),
            torch.tensor(ls, dtype=torch.float32))


_W = {}


def _winit(data, seed):
    _W["sp"], _W["nz"] = load(data, "train")
    _W["rng"] = np.random.default_rng(seed + os.getpid())


def _worker(q, data, seed, b):
    _winit(data, seed)
    while True:
        x, s, l = batch(_W["rng"], _W["sp"], _W["nz"], b)
        q.put((x.numpy(), s.numpy(), l.numpy()))


def loss_fn(X, S, g, lvl):
    Xb, Sb = X[..., :D.NB], S[..., :D.NB]
    Y = Xb * g
    c = 0.3
    sc = (lvl[:, None, None] * 16) ** c      # |S| of a frame at the level ~ lvl * 256/2
    ay = (Y.abs() + 1e-8) ** c
    as_ = (Sb.abs() + 1e-8) ** c
    mag = ((ay - as_) / sc) ** 2
    cy = ay * Y / (Y.abs() + 1e-8)
    cs = as_ * Sb / (Sb.abs() + 1e-8)
    cpx = ((cy - cs).abs() / sc) ** 2
    return (mag + 0.3 * cpx).mean()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--steps", type=int, default=12000)
    ap.add_argument("--batch", type=int, default=32)
    ap.add_argument("--d", type=int, default=64)
    ap.add_argument("--h", type=int, default=128)
    ap.add_argument("--lr", type=float, default=2e-3)
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args()
    torch.manual_seed(a.seed)
    torch.set_num_threads(3)
    import multiprocessing as mp
    ctx = mp.get_context("fork")
    q = ctx.Queue(maxsize=6)                     # bounded: a batch is ~30 MB
    for w in range(2):
        ctx.Process(target=_worker, args=(q, a.data, a.seed + 17 * w, a.batch), daemon=True).start()
    vsp, vnz = load(a.data, "val")
    vrng = np.random.default_rng(1234)
    vb = [batch(vrng, vsp, vnz, a.batch) for _ in range(4)]
    net = D.Denoiser(a.d, a.h)
    st = D.Stft()
    opt = torch.optim.AdamW(net.parameters(), lr=a.lr, weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, max_lr=a.lr, total_steps=a.steps, pct_start=0.05)
    best = 1e9
    t0 = time.time()
    for step in range(1, a.steps + 1):
        x, s, lvl = (torch.from_numpy(v) for v in q.get())
        X, S = st(x), st(s)
        g, _ = net(D.features(X))
        loss = loss_fn(X, S, g, lvl)
        opt.zero_grad()
        loss.backward()
        torch.nn.utils.clip_grad_norm_(net.parameters(), 1.0)
        opt.step()
        sched.step()
        if step % 250 == 0 or step == a.steps:
            net.eval()
            with torch.no_grad():
                vl = sum(loss_fn(st(x), st(s), net(D.features(st(x)))[0], l).item() for x, s, l in vb) / len(vb)
            net.train()
            print(f"step {step} train {loss.item():.4f} val {vl:.4f} {time.time() - t0:.0f}s", flush=True)
            if vl < best:
                best = vl
                torch.save({"state": net.state_dict(), "d": a.d, "h": a.h, "val": vl, "step": step}, a.out)
    print("best val", best)


if __name__ == "__main__":
    main()
