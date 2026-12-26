"""The language model's integer arithmetic in Python (guide 46): fw/llm_model.h line for line,
in numpy, from the same exported numbers (llm/ml/export.py). Three uses:

  python3 llm/model/llmint.py gen [n]       the demo's text; must equal llm_ref's and the SoC's.
                                            Reads the committed image (mem/llm/model.hex +
                                            fw/llm_params.h), so it needs neither torch nor the
                                            checkpoint (make llm-test runs it on a fresh clone)
  python3 llm/model/llmint.py evalint [windows]  bits per character of the integer model alone on
                                            held-out text (the image + llm/ml/get_data.sh's text;
                                            no torch), with the largest intermediate values seen
                                            against their 32-bit limits
  python3 llm/model/llmint.py eval [windows] bits per character on held-out text: the float
                                            model, int8 weights alone, and the whole integer
                                            model the SoC runs (what quantization costs); needs
                                            torch and llm/ml/build/model.pt (train.py)
"""
import math
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ML = os.path.join(os.path.dirname(HERE), "ml")
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ML)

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


def load_image(hexf=None, params=None):
    """the exported model as the SoC sees it: (W, ip, shapes, chars) from mem/llm/model.hex and
    fw/llm_params.h, in IntModel's form (W[name] int8 rows, ip as export.build makes it)"""
    hexf = hexf or os.path.join(REPO, "mem", "llm", "model.hex")
    params = params or os.path.join(REPO, "fw", "llm_params.h")
    img = bytearray()
    for line in open(hexf):
        line = line.strip()
        if len(line) >= 32:
            img += bytes.fromhex(line[:32])[::-1]          # the line's last two digits are byte 0
    txt = open(params).read()
    dfn = {m[0]: int(m[1], 0) for m in re.findall(r"#define\s+(\w+)\s+(0x[0-9a-fA-F]+|\d+)", txt)}

    def arr(name):
        body = re.search(r"\b%s\[[^=]*=\s*\{(.*?)\};" % name, txt, re.S).group(1)
        return [int(v, 0) for v in re.findall(r"-?(?:0x[0-9a-fA-F]+|\d+)", body)]
    chars = re.search(r'LLM_CHARS\[[^=]*=\s*"((?:[^"\\]|\\.)*)"', txt).group(1)
    chars = chars.encode().decode("unicode_escape")
    D, L, F, CTX, H, V = (dfn["LLM_" + k] for k in ("D", "L", "F", "CTX", "H", "V"))
    assert len(chars) == V
    mall = np.array(arr("LLM_MALL"), np.int64)

    def mat(off, rows, cols):
        return np.frombuffer(bytes(img[off:off + rows * cols]), np.int8).reshape(rows, cols).astype(np.int64)

    def i32(off, rows, cols):
        return np.frombuffer(bytes(img[off:off + 4 * rows * cols]), "<i4").reshape(rows, cols).astype(np.int64)
    W, ip = {}, {"m": {}, "sh": {}}
    shape = {"wqkv": (3 * D, D), "wo": (D, D), "w1": (F, D), "w2": (D, F)}
    tag = {"wqkv": "QKV", "wo": "O", "w1": "1", "w2": "2"}
    for name in shape:
        offs, shs, mos = arr("LLM_" + name.upper()), arr("LLM_SH" + tag[name]), arr("LLM_MO_" + tag[name])
        for l in range(L):
            W[name, l] = mat(offs[l], *shape[name])
            ip["sh"][name, l] = shs[l]
            ip["m"][name, l] = mall[mos[l]:mos[l] + shape[name][0]]
    W["head"] = mat(dfn["LLM_HEAD"], V, D)
    ip["sh"]["head"] = dfn["LLM_SHHEAD"]
    ip["m"]["head"] = mall[dfn["LLM_MO_HEAD"]:dfn["LLM_MO_HEAD"] + V]
    ip["g1"] = np.array(arr("LLM_G1"), np.int64).reshape(L, D)
    ip["g2"] = np.array(arr("LLM_G2"), np.int64).reshape(L, D)
    ip["gf"] = np.array(arr("LLM_GF"), np.int64)
    ip["tok"] = i32(dfn["LLM_TOK"], V, D)
    ip["pos"] = i32(dfn["LLM_POS"], CTX, D)
    return W, ip, dict(D=D, L=L, F=F, CTX=CTX, H=H, V=V), chars


class IntModel:
    def __init__(self, ck=None, sd=None):
        if ck is None:          # the committed image (what the SoC runs)
            self.W, ip, sh, self.chars = load_image()
        else:                   # straight from the checkpoint (export.py's numbers)
            import export
            blob, off, q, ip, sh = export.build(ck, sd)
            self.chars = ck["chars"]
            self.W = {k: v[0].astype(np.int64) for k, v in q.items()}
        self.sh, self.ip = sh, ip
        self.D, self.L, self.F, self.CTX, self.H, self.V = (sh[k] for k in ("D", "L", "F", "CTX", "H", "V"))
        self.HD = self.D // self.H

    def reset(self):
        L, CTX, H, D = self.L, self.CTX, self.H, self.D
        self.K = np.zeros((L, CTX, D), np.int64)
        self.VT = np.zeros((L, D, CTX), np.int64)
        self.ks = np.zeros((L, CTX, H), np.int64)
        self.vs = np.zeros((L, CTX, H), np.int64)

    def pk(self, name, v):
        """the largest |value| seen at a point (evalint's headroom report)"""
        if self.peak is not None:
            self.peak[name] = max(self.peak.get(name, 0), int(np.abs(np.asarray(v, np.int64)).max()))

    peak = None

    def mv(self, w, x, a, name, relu=False):
        y = w @ x
        self.pk("matvec sum (requant needs < 2^24)", y)
        am, k = rq_make(a, self.ip["sh"][name])
        y = requant(y, am, self.ip["m"][name].astype(np.int64), k)
        if relu:
            y = np.maximum(y, 0)
        return y

    def norm_in(self, h, g):
        self.pk("residual h (32-bit norm path < 2^22)", h)
        v = h >> 8
        ss = int((v * v).sum())
        x = (h * np.asarray(g, np.int64)) >> 10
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
                sc = rsr(rsr(y * self.ks[l, :n, hh], 16) * cq, 16)
                self.pk("attention score (int32: < 2^31)", sc)
                sc = s32(sc)
                m = int(sc.max())
                e = lexp(sc - m)
                tot = int(e.sum()) & 0xFFFFFFFF
                self.pk("value scale vs (vs << 2: < 2^31)", self.vs[l, :n, hh] << 2)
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


def evaluate_int(windows=40, seed=0):
    """bits per character of the integer model alone (the committed image) on the same held-out
    windows as evaluate(), and the largest intermediate values against their 32-bit limits"""
    path = os.path.join(ML, "build", "input.txt")
    if not os.path.exists(path):
        sys.exit("run llm/ml/get_data.sh first (the training text)")
    text = open(path, encoding="utf-8").read()
    val = text[int(0.9 * len(text)):]
    im = IntModel()
    im.peak = {}
    stoi = {c: i for i, c in enumerate(im.chars)}
    ctx = im.CTX
    starts = np.random.default_rng(seed).integers(0, len(val) - ctx - 1, windows)
    nll, n = 0.0, 0
    for s0 in starts:
        ids = [stoi[c] for c in val[s0:s0 + ctx + 1]]
        im.reset()
        for p in range(ctx):
            lg = im.forward(ids[p], p).astype(np.float64) / 65536
            lg -= lg.max()
            nll -= lg[ids[p + 1]] - math.log(np.exp(lg).sum())
            n += 1
    print("integer (SoC)  %.5f bits/char on %d held-out positions (float model: %.3f in llm_params.h)"
          % (nll / n / math.log(2), n, _val_bpc()))
    for k, v in im.peak.items():
        print("  peak %-36s %12d  (2^%.1f)" % (k, v, math.log2(max(v, 1))))


def _val_bpc():
    m = re.search(r"LLM_VAL_BPC_X1000\s+(\d+)", open(os.path.join(REPO, "fw", "llm_params.h")).read())
    return int(m.group(1)) / 1000


def evaluate(ck, sd, windows=40, seed=0):
    """bits per character on windows of held-out text: float, int8 weights only, integer model"""
    import torch
    import torch.nn.functional as F
    import export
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
    cmd = sys.argv[1] if len(sys.argv) > 1 else "gen"
    if cmd == "gen":
        n = int(sys.argv[2]) if len(sys.argv) > 2 else 128
        greedy = len(sys.argv) > 3 and sys.argv[3] == "1"
        print("JULIET:\n" + IntModel().generate("JULIET:\n", n or 128, greedy))
    elif cmd == "evalint":
        w = int(sys.argv[2]) if len(sys.argv) > 2 else 40
        evaluate_int(w)
    else:
        import export
        ck, sd = export.load()
        w = int(sys.argv[2]) if len(sys.argv) > 2 else 40
        res, agree, n = evaluate(ck, sd, w)
        for k, v in res.items():
            print("%-14s %.5f bits/char" % (k, v))
        print("same top character as the float model: %.1f%% of %d positions" % (100 * agree, n))


if __name__ == "__main__":
    main()
