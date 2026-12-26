"""Train the tiny language model on Tiny Shakespeare (guide 46).

    python3 llm/ml/train.py [--steps 5000]     # ~1 h on 4 CPU cores, no GPU needed

The text (Shakespeare, public domain; the file from github.com/karpathy/char-rnn) is fetched by
llm/ml/get_data.sh into llm/ml/build/input.txt. First 90% trains, last 10% validates.
Writes llm/ml/build/model.pt (weights + vocabulary) and prints the validation loss in bits per
character.
"""
import argparse, math, os, time
import numpy as np
import torch
import torch.nn.functional as F
from model import TinyLM, CFG

HERE = os.path.dirname(os.path.abspath(__file__))
BUILD = os.path.join(HERE, "build")


def load_text():
    text = open(os.path.join(BUILD, "input.txt"), encoding="utf-8").read()
    chars = sorted(set(text))
    stoi = {c: i for i, c in enumerate(chars)}
    data = np.array([stoi[c] for c in text], dtype=np.int64)
    n = int(0.9 * len(data))
    return chars, data[:n], data[n:]


@torch.no_grad()
def val_bpc(model, val, ctx, n_batches=40, bs=32, seed=0):
    model.eval()
    g = np.random.default_rng(seed)
    tot = 0.0
    for _ in range(n_batches):
        ix = g.integers(0, len(val) - ctx - 1, bs)
        x = torch.from_numpy(np.stack([val[i:i + ctx] for i in ix]))
        y = torch.from_numpy(np.stack([val[i + 1:i + ctx + 1] for i in ix]))
        tot += F.cross_entropy(model(x).flatten(0, 1), y.flatten()).item()
    model.train()
    return tot / n_batches / math.log(2)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", type=int, default=5000)
    ap.add_argument("--bs", type=int, default=48)
    ap.add_argument("--lr", type=float, default=2e-3)
    ap.add_argument("--seed", type=int, default=1337)
    ap.add_argument("--threads", type=int, default=4)
    ap.add_argument("--dropout", type=float, default=0.15)
    a = ap.parse_args()
    torch.manual_seed(a.seed)
    torch.set_num_threads(a.threads)
    chars, train, val = load_text()
    ctx = CFG["ctx"]
    model = TinyLM(len(chars), drop=a.dropout, **CFG)
    print(f"vocab {len(chars)}, params {sum(p.numel() for p in model.parameters()):,}")
    decay = [p for p in model.parameters() if p.dim() == 2]
    other = [p for p in model.parameters() if p.dim() < 2]
    opt = torch.optim.AdamW([{"params": decay, "weight_decay": 0.1},
                             {"params": other, "weight_decay": 0.0}], lr=a.lr, betas=(0.9, 0.95))
    g = np.random.default_rng(a.seed)
    warm = 200
    t0 = time.time()
    for step in range(a.steps + 1):
        lr = a.lr * min(1.0, (step + 1) / warm) * (0.1 + 0.9 * 0.5 * (1 + math.cos(math.pi * step / a.steps)))
        for pg in opt.param_groups:
            pg["lr"] = lr
        ix = g.integers(0, len(train) - ctx - 1, a.bs)
        x = torch.from_numpy(np.stack([train[i:i + ctx] for i in ix]))
        y = torch.from_numpy(np.stack([train[i + 1:i + ctx + 1] for i in ix]))
        loss = F.cross_entropy(model(x).flatten(0, 1), y.flatten())
        opt.zero_grad(set_to_none=True)
        loss.backward()
        torch.nn.utils.clip_grad_norm_(model.parameters(), 1.0)
        opt.step()
        if step % 250 == 0:
            print(f"step {step:5d}  train {loss.item() / math.log(2):.3f} bpc  "
                  f"val {val_bpc(model, val, ctx, 10):.3f} bpc  lr {lr:.2e}  {time.time() - t0:.0f} s", flush=True)
    bpc = val_bpc(model, val, ctx)
    print(f"final val {bpc:.4f} bits/char")
    torch.save({"state": model.state_dict(), "chars": chars, "cfg": CFG, "val_bpc": bpc,
                "steps": a.steps, "seed": a.seed, "dropout": a.dropout}, os.path.join(BUILD, "model.pt"))


if __name__ == "__main__":
    main()
