"""The tiny language model (guide 46): a character-level, decoder-only transformer.

Four pre-norm blocks of causal self-attention (4 heads of 32) and a ReLU feed-forward layer
(128 -> 512 -> 128); dropout only while training, learned position embeddings, RMSNorm with a gain and no bias anywhere,
so every weight matrix is a plain matrix-vector product per token: the matrix engine's job.
"""
import math
import torch
import torch.nn as nn
import torch.nn.functional as F

CFG = dict(dim=128, layers=4, heads=4, hidden=512, ctx=128)


class RMSNorm(nn.Module):
    def __init__(self, d, eps=1e-5):
        super().__init__()
        self.g = nn.Parameter(torch.ones(d))
        self.eps = eps

    def forward(self, x):
        return x * torch.rsqrt(x.pow(2).mean(-1, keepdim=True) + self.eps) * self.g


class Block(nn.Module):
    def __init__(self, d, heads, hidden, drop=0.0):
        super().__init__()
        self.heads = heads
        self.drop = nn.Dropout(drop)
        self.n1 = RMSNorm(d)
        self.wq = nn.Linear(d, d, bias=False)
        self.wk = nn.Linear(d, d, bias=False)
        self.wv = nn.Linear(d, d, bias=False)
        self.wo = nn.Linear(d, d, bias=False)
        self.n2 = RMSNorm(d)
        self.w1 = nn.Linear(d, hidden, bias=False)
        self.w2 = nn.Linear(hidden, d, bias=False)

    def forward(self, x):
        B, T, D = x.shape
        H = self.heads
        h = self.n1(x)
        q = self.wq(h).view(B, T, H, D // H).transpose(1, 2)
        k = self.wk(h).view(B, T, H, D // H).transpose(1, 2)
        v = self.wv(h).view(B, T, H, D // H).transpose(1, 2)
        a = F.scaled_dot_product_attention(q, k, v, is_causal=True)
        x = x + self.drop(self.wo(a.transpose(1, 2).reshape(B, T, D)))
        return x + self.drop(self.w2(F.relu(self.w1(self.n2(x)))))


class TinyLM(nn.Module):
    def __init__(self, vocab, dim=128, layers=4, heads=4, hidden=512, ctx=128, drop=0.0):
        super().__init__()
        self.ctx = ctx
        self.drop = nn.Dropout(drop)
        self.tok = nn.Embedding(vocab, dim)
        self.pos = nn.Embedding(ctx, dim)
        self.blocks = nn.ModuleList(Block(dim, heads, hidden, drop) for _ in range(layers))
        self.nf = RMSNorm(dim)
        self.head = nn.Linear(dim, vocab, bias=False)
        for n, p in self.named_parameters():
            if p.dim() == 2:
                nn.init.normal_(p, std=0.02)
            if n.endswith("wo.weight") or n.endswith("w2.weight"):
                nn.init.normal_(p, std=0.02 / math.sqrt(2 * layers))

    def forward(self, idx):
        B, T = idx.shape
        x = self.drop(self.tok(idx) + self.pos(torch.arange(T, device=idx.device)))
        for b in self.blocks:
            x = b(x)
        return self.head(self.nf(x))
