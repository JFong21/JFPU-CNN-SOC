"""One definition of the network shape and the memory layouts.

Everything that has to agree between the hardware, the firmware and the integer
model is derived from here: layer shapes, the (c, r, s) reduction order, the
weight-buffer packing (spec 6.1) and the per-layer descriptors.
"""

import numpy as np

# name, H_in, W_in, C_in, KH, KW, C_out, relu, raw
LAYERS = [
    dict(name='conv1', H=28, W=28, C=1,  KH=3, KW=3, Cout=8,  relu=True,  raw=False),
    dict(name='conv2', H=13, W=13, C=8,  KH=3, KW=3, Cout=16, relu=True,  raw=False),
    dict(name='fc',    H=5,  W=5,  C=16, KH=5, KW=5, Cout=10, relu=False, raw=True),
]

WBUF_WORDS = 1024     # 64-bit words in the weight buffer
BIAS_WORDS = 64       # int32 entries in the bias RAM
ACT_BYTES  = 8192     # per activation buffer
N_IMAGES   = 100      # images in the ROM
IMG_BYTES  = 784


def derived(L):
    """K, N_pad, H_out, W_out for one layer."""
    K = L['C'] * L['KH'] * L['KW']
    n_pad = (L['Cout'] + 7) // 8 * 8
    return dict(K=K, N_pad=n_pad, H_out=L['H'] - L['KH'] + 1, W_out=L['W'] - L['KW'] + 1)


def layout():
    """Assign W_BASE / B_BASE to each layer, back to back."""
    out, wb, bb = [], 0, 0
    for L in LAYERS:
        d = derived(L)
        out.append(dict(L, **d, W_BASE=wb, B_BASE=bb))
        wb += d['N_pad'] // 8 * d['K']
        bb += d['N_pad']
    assert wb <= WBUF_WORDS and bb <= BIAS_WORDS
    return out


def flatten_kernel(w):
    """[Cout][Cin][KH][KW] -> [Cout][K] with k = c*KH*KW + r*KW + s.

    This is the AGU's (c, r, s) loop order. C-order reshape is exactly that.
    """
    return w.reshape(w.shape[0], -1)


def pack_weights(w_int8, n_pad, cols=8):
    """One layer's int8 kernels -> list of words of `cols` bytes, spec 6.1.

    word nt*K + k, byte lane f = kernel nt*cols + f at reduction index k.
    """
    wf = flatten_kernel(w_int8).astype(np.int64)
    cout, K = wf.shape
    padded = np.zeros((n_pad, K), dtype=np.int64)
    padded[:cout] = wf
    words = []
    for nt in range(n_pad // cols):
        for k in range(K):
            v = 0
            for f in range(cols):
                v |= (int(padded[nt * cols + f, k]) & 0xFF) << (8 * f)
            words.append(v)
    return words
