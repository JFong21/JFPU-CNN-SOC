"""Datasets and the frozen part of the digit network, for the learning build (guide 50).

feats(images) runs conv1 -> pool -> conv2 -> pool exactly as the accelerator does (ml/intmodel.py's
arithmetic, many images at a time) and returns the 400 int8 features the engine trains on.
"""
import gzip
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
DATA = os.path.join(HERE, "data")
import sys  # noqa: E402
sys.path.append(os.path.join(REPO, "ml"))
import intmodel as im  # noqa: E402


def idx(name):
    path = os.path.join(DATA, name)
    if not os.path.exists(path):
        raise SystemExit("%s missing: run learn/ml/get_data.sh" % path)
    b = gzip.open(path).read()
    nd = b[3]
    dims = [int.from_bytes(b[4 + 4 * i:8 + 4 * i], "big") for i in range(nd)]
    dt = np.uint8 if b[2] == 8 else np.dtype(">i4")
    return np.frombuffer(b, dt, offset=4 + 4 * nd).reshape(dims)


def mnist(split):
    """split 'train' or 't10k' -> (images uint8 [N][28][28], labels)."""
    return idx("%s-images-idx3-ubyte.gz" % split), idx("%s-labels-idx1-ubyte.gz" % split).astype(int)


def qmnist_writers():
    """QMNIST's 50,000 extra test digits: images, labels, writer ids (NIST series * 10000 + writer)."""
    img = idx("qmnist-test-images-idx3-ubyte.gz")[10000:]
    meta = idx("qmnist-test-labels-idx2-int.gz")[10000:]
    return img, meta[:, 0].astype(int), (meta[:, 1] * 10000 + meta[:, 2]).astype(int)


def params():
    return im.load_params(os.path.join(REPO, "ml", "build", "qparams.npz"))["layers"]


def _conv(x, w, b):
    N, C, H, W = x.shape
    co, _, KH, KW = w.shape
    Ho, Wo = H - KH + 1, W - KW + 1
    acc = np.zeros((N, co, Ho, Wo), np.int64) + np.asarray(b, np.int64)[None, :, None, None]
    for r in range(KH):
        for s in range(KW):
            acc += np.einsum("nchw,oc->nohw", x[:, :, r:r + Ho, s:s + Wo], w[:, :, r, s].astype(np.int64))
    return acc


def _pool(y):
    N, C, H, W = y.shape
    Ho, Wo = H // 2, W // 2
    return y[:, :, :Ho * 2, :Wo * 2].reshape(N, C, Ho, 2, Wo, 2).max(axis=(3, 5))


def feats(images, batch=2000):
    """uint8 images [N][28][28] -> int8 features [N][400], pool2's output in the act buffer's order."""
    p = params()
    out = []
    for i in range(0, len(images), batch):
        x = (np.asarray(images[i:i + batch], np.uint8) >> 1).astype(np.int64)[:, None]
        for L in p[:2]:
            y = im.requant(_conv(x, L["w"], L["b"]), L["M"], L["S"], True).astype(np.int64)
            x = _pool(y)
        out.append(x.reshape(len(x), -1).astype(np.int8))
    return np.concatenate(out) if out else np.zeros((0, 400), np.int8)
