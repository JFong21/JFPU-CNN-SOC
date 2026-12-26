"""The language model's integer arithmetic in Python (guide 46): fw/llm_model.h line for line,
in numpy, from the same exported numbers (llm/ml/export.py). Two uses:

  python3 llm/model/llmint.py gen [n]       the demo's text; must equal llm_ref's and the SoC's
  python3 llm/model/llmint.py eval [windows] bits per character on held-out text: the float
                                            model, int8 weights alone, and the whole integer
                                            model the SoC runs (what quantization costs)
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ML = os.path.join(os.path.dirname(HERE), "ml")
sys.path.insert(0, ML)
import export  # noqa: E402

EPS_Q32, LOG2E, ATT_C = 42950, 94548, 47074
EXP2 = [round(65536 * 2 ** (-k / 256)) for k in range(257)]


def s32(v):
    """wrap to int32 (numpy arrays or ints)"""
    if isinstance(v, np.ndarray):
        return ((v.astype(np.int64) + (1 << 31)) & 0xFFFFFFFF) - (1 << 31)
    v &= 0xFFFFFFFF
    return v - (1 << 32) if v >> 31 else v


def mulh(a, b):
    return (s32(a) * s32(b)) >> 32 if not isinstance(a, np.ndarray) and not isinstance(b, np.ndarray) \
        else (s32(np.asarray(a, np.int64)) * s32(np.asarray(b, np.int64))) >> 32


def bits(v):
    return int(v).bit_length()


def rsr(x, s):
    return (x + (1 << (s - 1))) >> s if s > 0 else x << -s


def lexp(d):
    """e^d x 2^16, d <= 0 Q16 (llm_exp); numpy array"""
    d = np.asarray(d, np.int64)
    out = np.zeros_like(d)
    ok = d > -(32 << 16)
    t = mulh(s32((-d) << 10), LOG2E << 6) & 0xFFFFFFFF
    n, f = t >> 16, t & 0xFFFF
    ok &= n <= 16
    i, fr = f >> 8, f & 0xFF
    e2 = np.array(EXP2, np.int64)
    v = e2[i] - (((e2[i] - e2[np.minimum(i + 1, 256)]) * fr + 128) >> 8)
    v = np.where(n > 0, (v + (np.int64(1) << np.maximum(n - 1, 0))) >> n, v)
    out[ok] = v[ok]
    return out


def isqrt(x):
    return math.isqrt(int(x))


def quant_a(v, a):
    v = np.asarray(v, np.int64)
    if a == 0:
        return np.zeros(len(v), np.int64)
    s = max(0, bits(a) - 16)
    inv = (127 << 16) // (a >> s)
    return np.clip(((v >> s) * inv + 32768) >> 16, -127, 127)


def maxabs(v):
    return int(np.abs(np.asarray(v, np.int64)).max()) if len(v) else 0


def requant(y, am, m, k):
    return (mulh(s32(np.asarray(y, np.int64) << 7), s32((am * np.asarray(m, np.int64)) << 1)) + (1 << (k - 1))) >> k


def rq_make(a, sh):
    e = max(0, bits(a) - 15)
    am = (a + ((1 << e) >> 1)) >> e
    k = min(31, max(1, sh - e - 24))
    return am, k


class IntModel:
    def __init__(self, ck, sd):
        blob, off, q, ip, sh = export.build(ck, sd)
        self.sh, self.q, self.ip = sh, q, ip
        self.chars = ck["chars"]
        self.D, self.L, self.F, self.CTX, self.H, self.V = (sh[k] for k in ("D", "L", "F", "CTX", "H", "V"))
        self.HD = self.D // self.H
        self.W = {k: v[0].astype(np.int64) for k, v in q.items()}

    def reset(self):
        L, CTX, H, D = self.L, self.CTX, self.H, self.D
        self.K = np.zeros((L, CTX, D), np.int64)
        self.VT = np.zeros((L, D, CTX), np.int64)
        self.ks = np.zeros((L, CTX, H), np.int64)
        self.vs = np.zeros((L, CTX, H), np.int64)

    def mv(self, w, x, a, name, relu=False):
        y = w @ x
        am, k = rq_make(a, self.ip["sh"][name])
        y = requant(y, am, self.ip["m"][name].astype(np.int64), k)
        if relu:
            y = np.maximum(y, 0)
        return y

    def norm_in(self, h, g):
        v = h >> 8
        ss = int(((v * v) & 0xFFFFFFFF).sum())
        x = mulh(s32(h << 8), s32(np.asarray(g, np.int64) << 14))
        rms = isqrt((ss << 16) // self.D + EPS_Q32)
        r = 0xFFFFFFFF // rms
        a = maxabs(x)
        return quant_a(x, a), (a * r) >> 20

    def forward(self, tok, pos):
        D, HD, H = self.D, self.HD, self.H
        ip = self.ip
        h = ip["tok"][tok].astype(np.int64) + ip["pos"][pos].astype(np.int64)
        for l in range(self.L):
            xq, a = self.norm_in(h, ip["g1"][l])
            qkv = self.mv(self.W["wqkv", l], xq, a, ("wqkv", l))
            kq = np.zeros(D, np.int64)
            vq = np.zeros(D, np.int64)
            for hh in range(H):
                sl = slice(hh * HD, (hh + 1) * HD)
                k = qkv[D:2 * D][sl]
                v = qkv[2 * D:][sl]
                self.ks[l, pos, hh] = maxabs(k)
                kq[sl] = quant_a(k, self.ks[l, pos, hh])
                self.vs[l, pos, hh] = maxabs(v)
                vq[sl] = quant_a(v, self.vs[l, pos, hh])
            self.K[l, pos] = kq
            self.VT[l, :, pos] = vq
            n = pos + 1
            att = np.zeros(D, np.int64)
            for hh in range(H):
                sl = slice(hh * HD, (hh + 1) * HD)
                qh = qkv[:D][sl]
                aq = maxabs(qh)
                qq = quant_a(qh, aq)
                y = self.K[l, :n, sl] @ qq
                cq = (aq * ATT_C) >> 16
                sc = s32(rsr(rsr(y * self.ks[l, :n, hh], 16) * cq, 16))
                m = int(sc.max())
                e = lexp(sc - m)
                tot = int(e.sum()) & 0xFFFFFFFF
                u = mulh(s32(e << 14), s32(self.vs[l, :n, hh] << 2))
                au = maxabs(u)
                uq = quant_a(u, au)
                yv = self.VT[l, sl, :n] @ uq
                ca = (au << 32) // (16129 * tot)
                att[sl] = rsr(yv * ca, 16)
            aa = maxabs(att)
            h = h + self.mv(self.W["wo", l], quant_a(att, aa), aa, ("wo", l))
            xq, a = self.norm_in(h, ip["g2"][l])
            z = self.mv(self.W["w1", l], xq, a, ("w1", l), relu=True)
            az = maxabs(z)
            h = h + self.mv(self.W["w2", l], quant_a(z, az), az, ("w2", l))
            h = s32(h)
        xq, a = self.norm_in(h, ip["gf"])
        return self.mv(self.W["head"], xq, a, "head")

    def sample(self, logits, rng, greedy=False):
        best = int(np.argmax(logits))
        if greedy:
            return best, rng
        e = lexp(((logits - logits[best]) * 5) >> 2)
        tot = int(e.sum()) & 0xFFFFFFFF
        rng ^= (rng << 13) & 0xFFFFFFFF
        rng ^= rng >> 17
        rng ^= (rng << 5) & 0xFFFFFFFF
        u = ((rng >> 8) * tot) >> 24
        c = np.cumsum(e)
        idx = np.nonzero(c > u)[0]
        return (int(idx[0]) if len(idx) else self.V - 1), rng

    def generate(self, prompt, n, greedy=False, seed=20261226):
        self.reset()
        rng = seed or 1
        idx = {c: i for i, c in enumerate(self.chars)}
        pos, tok, out = 0, idx[prompt[0]], ""
        for ch in prompt[1:]:
            self.forward(tok, pos)
            pos += 1
            tok = idx[ch]
        for _ in range(n):
            if pos >= self.CTX:
                break
            logits = self.forward(tok, pos)
            pos += 1
            tok, rng = self.sample(logits, rng, greedy)
            out += self.chars[tok]
        return out


def evaluate(ck, sd, windows=40, seed=0):
    """bits per character on windows of held-out text: float, int8 weights only, integer model"""
    import torch
    import torch.nn.functional as F
    from model import TinyLM
    chars = ck["chars"]
    text = open(os.path.join(ML, "build", "input.txt"), encoding="utf-8").read()
    val = text[int(0.9 * len(text)):]
    stoi = {c: i for i, c in enumerate(chars)}
    ctx = ck["cfg"]["ctx"]
    g = np.random.default_rng(seed)
    starts = g.integers(0, len(val) - ctx - 1, windows)
    model = TinyLM(len(chars), **ck["cfg"])
    model.load_state_dict(ck["state"])
    model.eval()
    # int8 weights alone: the float model with each matrix replaced by its int8 rows x scale
    wq = TinyLM(len(chars), **ck["cfg"])
    st = {k: v.clone() for k, v in ck["state"].items()}
    for k, v in st.items():
        if k.endswith(".weight") and v.dim() == 2 and not k.startswith(("tok", "pos")):
            qq, s = export.qrows(v.numpy())
            st[k] = torch.from_numpy(qq.astype(np.float32) * s[:, None])
    wq.load_state_dict(st)
    wq.eval()
    im = IntModel(ck, sd)
    nll = {"float": 0.0, "int8 weights": 0.0, "integer (SoC)": 0.0}
    agree = 0
    n = 0
    for s0 in starts:
        ids = [stoi[c] for c in val[s0:s0 + ctx + 1]]
        x = torch.tensor([ids[:-1]])
        y = torch.tensor(ids[1:])
        with torch.no_grad():
            lf = model(x)[0]
            lw = wq(x)[0]
        nll["float"] += F.cross_entropy(lf, y, reduction="sum").item()
        nll["int8 weights"] += F.cross_entropy(lw, y, reduction="sum").item()
        im.reset()
        for p in range(ctx):
            lg = im.forward(ids[p], p).astype(np.float64) / 65536
            lg -= lg.max()
            nll["integer (SoC)"] -= lg[ids[p + 1]] - math.log(np.exp(lg).sum())
            agree += int(np.argmax(lg) == int(lf[p].argmax()))
        n += ctx
    res = {k: v / n / math.log(2) for k, v in nll.items()}
    return res, agree / n, n


def main():
    ck, sd = export.load()
    cmd = sys.argv[1] if len(sys.argv) > 1 else "gen"
    if cmd == "gen":
        n = int(sys.argv[2]) if len(sys.argv) > 2 else 128
        greedy = len(sys.argv) > 3 and sys.argv[3] == "1"
        print("JULIET:\n" + IntModel(ck, sd).generate("JULIET:\n", n or 128, greedy))
    else:
        w = int(sys.argv[2]) if len(sys.argv) > 2 else 40
        res, agree, n = evaluate(ck, sd, w)
        for k, v in res.items():
            print("%-14s %.5f bits/char" % (k, v))
        print("same top character as the float model: %.1f%% of %d positions" % (100 * agree, n))


if __name__ == "__main__":
    main()
