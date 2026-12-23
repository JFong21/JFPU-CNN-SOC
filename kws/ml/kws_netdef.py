"""The keyword spotter's network: shapes and memory layout, shared by training, quantization,
export and the integer model. It runs on the MNIST build's accelerator unchanged (8x8 array,
no stride or padding): every activation fits an 8 KB buffer, the weights 1024 words, the biases 64.

  input  [1][48][24]   48 feature frames (time, 1.007 s) x 24 bands, int8
  conv1  3x3, 8   -> [8][46][22]   (8,096 bytes)  ReLU, 2x2 max pool (firmware) -> [8][23][11]
  conv2  3x3, 16  -> [16][21][9]                  ReLU, pool -> [16][10][4]
  conv3  3x3, 24  -> [24][8][2]                   ReLU, pool -> [24][4][1]
  fc     4x1, 12  -> 12 raw int32 scores (a "convolution" over the whole map, like MNIST's fc)
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "ml"))
from netdef import pack_weights, derived      # noqa: E402,F401  (the same packing as MNIST)

WORDS = ["yes", "no", "up", "down", "left", "right", "on", "off", "stop", "go"]
CLASSES = ["_silence_", "_unknown_"] + WORDS
N_CLASSES = len(CLASSES)
T, NMEL = 48, 24

LAYERS = [
    dict(name='conv1', H=48, W=24, C=1,  KH=3, KW=3, Cout=8,  relu=True,  raw=False),
    dict(name='conv2', H=23, W=11, C=8,  KH=3, KW=3, Cout=16, relu=True,  raw=False),
    dict(name='conv3', H=10, W=4,  C=16, KH=3, KW=3, Cout=24, relu=True,  raw=False),
    dict(name='fc',    H=4,  W=1,  C=24, KH=4, KW=1, Cout=N_CLASSES, relu=False, raw=True),
]

WBUF_WORDS = 1024
BIAS_WORDS = 64
ACT_BYTES = 8192


def layout():
    out, wb, bb = [], 0, 0
    for L in LAYERS:
        d = derived(L)
        out.append(dict(L, **d, W_BASE=wb, B_BASE=bb))
        assert L['H'] * L['W'] * L['C'] <= ACT_BYTES, L['name']
        assert d['H_out'] * d['W_out'] * L['Cout'] <= ACT_BYTES, L['name']
        wb += d['N_pad'] // 8 * d['K']
        bb += d['N_pad']
    assert wb <= WBUF_WORDS and bb <= BIAS_WORDS, (wb, bb)
    return out


def macs():
    return sum(L['H_out'] * L['W_out'] * L['Cout'] * L['K'] for L in layout())


if __name__ == '__main__':
    for L in layout():
        print(L)
    print('MACs', macs())
