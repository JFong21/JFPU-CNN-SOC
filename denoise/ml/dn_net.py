"""The denoiser's network and the float STFT around it (training and float evaluation).

Frame t covers samples [t*HOP, t*HOP + N) at FS = 48828.125 Hz; analysis and synthesis windows
are both sqrt-Hann (periodic), so with 50% overlap the two windows multiply to Hann and the
overlapping Hanns add to exactly 1: no processing in between gives back the input, delayed.

  log power of bins 0..NB-1 (0 .. 8.0 kHz)          features, log2 with 3 fraction bits as the RTL
  Dense NB -> D, tanh
  GRU D -> H                                          (PyTorch gate order r, z, n)
  Dense H -> NB, sigmoid                              one gain per bin, 0..1
  bins NB .. N/2 get gain 0: the output is band limited to 8 kHz like the training speech
"""
import math

import numpy as np
import torch
import torch.nn as nn

FS = 100e6 / 2048
N = 512
HOP = 256
NB = 85                    # bins 0..84 = 0 .. 8011 Hz
L_OFS = 192                # network input = (log2q - L_OFS) / L_DIV
L_DIV = 64.0


def sqrt_hann():
    i = np.arange(N)
    return np.sin(math.pi * i / N)


def log2q_t(p):
    """torch version of the RTL's log2q of an integer power: 8*floor(log2 p) + 3 bits after the
    leading one (linear mantissa). p is a float tensor holding (near) integers; p < 1 -> 0."""
    p = torch.floor(p).clamp(min=0)
    m = torch.floor(torch.log2(p.clamp(min=1)))
    frac = torch.floor((p / torch.exp2(m) - 1) * 8).clamp(0, 7)
    return torch.where(p >= 1, 8 * m + frac, torch.zeros_like(p))


class Denoiser(nn.Module):
    def __init__(self, d=64, h=128):
        super().__init__()
        self.fc1 = nn.Linear(NB, d)
        self.gru = nn.GRU(d, h, batch_first=True)
        self.fc2 = nn.Linear(h, NB)

    def forward(self, feat, h0=None):
        """feat: [B, T, NB] = (log2q - L_OFS) / L_DIV -> gains [B, T, NB]."""
        a = torch.tanh(self.fc1(feat))
        y, h = self.gru(a, h0)
        return torch.sigmoid(self.fc2(y)), h


class Stft:
    def __init__(self):
        self.win = torch.tensor(sqrt_hann(), dtype=torch.float32)

    def __call__(self, x):
        """x [B, S] (int16 units) -> complex [B, T, N/2+1], frames as the RTL (no centring)."""
        fr = x.unfold(-1, N, HOP) * self.win
        return torch.fft.rfft(fr, dim=-1)

    def istft(self, X, length):
        fr = torch.fft.irfft(X, n=N, dim=-1) * self.win
        B, T, _ = fr.shape
        out = torch.zeros(B, (T - 1) * HOP + N)
        for t in range(T):                        # overlap-add
            out[:, t * HOP:t * HOP + N] += fr[:, t]
        return out[:, :length]


def features(X):
    p = X.real ** 2 + X.imag ** 2
    return (log2q_t(p[..., :NB]) - L_OFS) / L_DIV


def apply_gain(X, g):
    full = torch.zeros(X.shape, dtype=torch.float32)
    full[..., :NB] = g
    return X * full
