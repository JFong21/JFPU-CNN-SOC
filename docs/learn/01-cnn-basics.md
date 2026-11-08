# 1. CNN basics

A beginner's guide to convolutional neural networks (CNNs), using the two networks
this repo runs as the examples: the MNIST digit classifier and the person detector.

You don't need any machine learning background. If you can follow a nested `for`
loop, you can follow this.

---

## 1.1 What a neural network computes

A neural network is a fixed chain of simple math steps called **layers**. Each layer
takes a block of numbers in and gives a block of numbers out. The numbers inside the
layers that were learned during training are the **weights**. Everything else, like
the shapes and the order of the layers, is fixed by whoever designed the network.

At inference time (what the FPGA does), nothing is learned. The weights are constants
loaded into memory, and the hardware just does the arithmetic.

```
  image ──► layer 1 ──► layer 2 ──► ... ──► layer N ──► answer
  (pixels)   (weights)   (weights)           (weights)   ("it's a 7" / "person here")
```

Almost all of the arithmetic is one operation repeated millions of times:

```
  acc = acc + activation * weight          # a "multiply-accumulate", or MAC
```

That's why accelerators are built out of MAC units. The digit network does about
192k MACs per image, and the person detector does 49 million per frame
(`python3 ml/det_netdef.py` prints the exact count: 49,386,240).

## 1.2 Tensors: how the data is shaped

Images and the data between layers are 3-D arrays called **tensors** or
**feature maps**, with shape `[C][H][W]`:

- `C`, the **channels**. A grayscale image has 1 and a colour image has 3 (R, G, B).
  Deeper layers have more, like 8, 16, 48 or 96. Each channel is one "feature
  detector's" output.
- `H` and `W`, the height and width in pixels.

In this repo, tensors are always stored **channel-planar** (`[C][H][W]` in C order):
all of channel 0, then all of channel 1, and so on. Byte address
`c*H*W + y*W + x` holds pixel `(x, y)` of channel `c`. That one formula shows up
everywhere: in the firmware, the accelerator's address generator
(`rtl/accel/accel_engine.sv`), and the Python models.

## 1.3 Convolution

A **convolution layer** ("conv") slides a small window of weights, the **kernel**,
over the input. At every position it multiplies the kernel by the patch underneath
and sums the result into one output number.

One output channel, one input channel, a 3x3 kernel:

```
 input (5x5)              kernel (3x3)        output (3x3)
 ┌──┬──┬──┬──┬──┐
 │ 1│ 0│ 2│ 1│ 0│         ┌──┬──┬──┐         ┌──┬──┬──┐
 ├──┼──┼──┼──┼──┤         │ 1│ 0│-1│         │ ?│  │  │   ? = 1*1 + 0*0 + 2*-1
 │ 0│ 1│ 3│ 0│ 1│    *    ├──┼──┼──┤    =    ├──┼──┼──┤     + 0*1 + 1*0 + 3*-1
 ├──┼──┼──┼──┼──┤         │ 1│ 0│-1│         │  │  │  │     + 2*1 + 1*0 + 0*-1
 │ 2│ 1│ 0│ 2│ 1│         ├──┼──┼──┤         ├──┼──┼──┤   = 1 - 2 - 3 + 2 = -2
 ├──┼──┼──┼──┼──┤         │ 1│ 0│-1│         │  │  │  │
 │ 1│ 2│ 1│ 0│ 0│         └──┴──┴──┘         └──┴──┴──┘
 ├──┼──┼──┼──┼──┤
 │ 0│ 1│ 0│ 1│ 2│         slide the window one step right, compute the next output, ...
 └──┴──┴──┴──┴──┘
```

That kernel responds to vertical edges. During training, the network learns kernels
that pick out whatever is useful, like strokes, corners, textures, and later whole
parts of a person.

With more channels, each output channel has **one kernel per input channel**, and
they are all summed together. So a full conv layer is:

```python
# the exact loop ml/intmodel.py conv_acc implements (written out longhand)
for co in range(C_out):                 # each output channel (each "kernel")
    for y in range(H_out):
        for x in range(W_out):
            acc = bias[co]
            for c in range(C_in):       # every input channel
                for r in range(KH):     # kernel row
                    for s in range(KW): # kernel column
                        acc += inp[c][y*stride + r][x*stride + s] * w[co][c][r][s]
            out[co][y][x] = acc
```

The innermost three loops, over `c, r, s`, are the **reduction**. Their length is

```
K = C_in * KH * KW
```

So every output number costs K MACs. Keep `K` in mind, because the accelerator is
built around it (see [3. Convolution on a MAC array](03-conv-on-a-mac-array.md)).

### Output size, stride and padding

- **No padding, stride 1**: the window must fit, so `H_out = H - KH + 1`. A 28x28
  input with a 3x3 kernel gives 26x26. This is what the digit network uses.
- **Stride 2**: the window jumps 2 pixels at a time, so the output is half the size.
  This is a cheap way to shrink the image as it gets deeper.
- **Padding 1**: pretend there is a 1-pixel border of zeros around the input, so a 3x3
  window centred on an edge pixel still fits. The output keeps the input's size (at
  stride 1).

The general formula, used in `ml/intmodel.py` and in the engine's `CFG` states, is

```
H_out = (H + 2*pad - KH) // stride + 1
```

The person detector uses 3x3 kernels, padding 1, and stride 1 or 2. That's why the
BIG accelerator build adds `MODE[3]` (stride 2) and `MODE[4]` (pad 1).

### Bias

Each output channel adds one constant, its **bias**, to every output. In hardware,
the bias is simply the accumulator's starting value (`pe.sv`: `acc <= load ? bias : ...`).

## 1.4 ReLU: the non-linearity

After a conv, most layers apply **ReLU**: `y = max(0, x)`. Without a non-linear step
like this, a stack of convs would collapse into one big linear operation and couldn't
learn anything interesting.

In this design, ReLU costs nothing. It's just a different lower clamp bound in the
requantizer (`rtl/accel/requant.sv`: clamp to `[0, 127]` instead of `[-128, 127]`).

## 1.5 Pooling

**Max pooling** shrinks a feature map by keeping the largest value in each 2x2 block:

```
 ┌──┬──┬──┬──┐
 │ 1│ 5│ 2│ 0│        ┌──┬──┐
 ├──┼──┼──┼──┤  ───►  │ 5│ 3│
 │ 3│ 2│ 3│ 1│        ├──┼──┤
 ├──┼──┼──┼──┤        │ 4│ 9│
 │ 0│ 4│ 9│ 2│        └──┴──┘
 ├──┼──┼──┼──┤
 │ 1│ 0│ 1│ 1│
 └──┴──┴──┴──┘
```

The digit network pools twice. In this SoC, **the CPU does the pooling in firmware**
(`maxpool_2x2` in `fw/infer.c`), not the accelerator. On the accelerated path, that
pooling is about 64k of the roughly 74k cycles per image, which is why the README
lists hardware pooling as the next speed-up.

The person detector doesn't pool at all. It shrinks with stride-2 convs instead,
so the accelerator can do the whole network without the CPU touching the data.

## 1.6 Fully connected (FC) layers

A **fully connected** layer connects every input number to every output, so each
output is a dot product of the whole input with its own weight vector. The digit
network ends with FC 400 → 10, giving ten scores, one per digit.

Here's a useful trick: an FC layer over a `C x H x W` input **is** a conv whose
kernel is exactly `H x W`, giving a 1x1 output. The digit network's FC runs as a
5x5x16 conv with 10 output channels (`ml/netdef.py`, layer `fc`: `H=5, W=5, C=16,
KH=5, KW=5`). So the accelerator needs no separate FC mode. It just uses "raw" mode
(`MODE[2]`), which leaves the 32-bit sums un-requantized in the `SCORE` registers.

## 1.7 Classification vs detection

**Classification** answers "what is in this image?" The digit network ends with 10
scores, and the biggest one wins (`argmax` in `fw/infer.c`).

**Detection** answers "where are the objects, and what are they?" The person detector
ends with an **8x10 grid**. Each grid cell covers 16x16 input pixels and predicts five
numbers:

| channel | meaning |
|---|---|
| 0 | objectness: how sure the cell is that a person's centre is inside it |
| 1, 2 | where in the cell the box centre is (x, y) |
| 3, 4 | box width and height, relative to the whole image |

The PC turns those into boxes and removes duplicates (**non-max suppression**,
`nms()` in `ml/det_netdef.py`). [9. The person detector](09-person-detector.md)
covers all of that.

## 1.8 The two networks in this repo

### Digit classifier (MNIST, `ml/netdef.py`)

```
 1x28x28 ─conv 3x3, 8 kernels, ReLU─► 8x26x26 ─maxpool─► 8x13x13
         ─conv 3x3, 16 kernels, ReLU─► 16x11x11 ─maxpool─► 16x5x5
         ─FC 400→10 (as a 5x5 conv)─► 10 scores ─argmax─► digit
```

| layer | input | K = C*KH*KW | output | MACs |
|---|---|---:|---|---:|
| conv1 | 1x28x28 | 9 | 8x26x26 | 48,672 |
| conv2 | 8x13x13 | 72 | 16x11x11 | 139,392 |
| fc | 16x5x5 | 400 | 10 | 4,000 |

The accuracy is 98.41% in float and 98.38% after int8 quantization, on the 10,000 MNIST
test images.

### Person detector (`ml/det_netdef.py`)

Eight 3x3 convs, all with padding 1. Four of them have stride 2.

| layer | input | stride | output | K | MACs |
|---|---|:-:|---|---:|---:|
| c1 | 3x120x160 | 2 | 12x60x80 | 27 | 1.56 M |
| c2 | 12x60x80 | 2 | 24x30x40 | 108 | 3.11 M |
| c3 | 24x30x40 | 1 | 48x30x40 | 216 | 12.44 M |
| c4 | 48x30x40 | 2 | 48x15x20 | 432 | 6.22 M |
| c5 | 48x15x20 | 1 | 96x15x20 | 432 | 12.44 M |
| c6 | 96x15x20 | 2 | 96x8x10 | 864 | 6.64 M |
| c7 | 96x8x10 | 1 | 96x8x10 | 864 | 6.64 M |
| head | 96x8x10 | 1 | 5x8x10 (the grid) | 864 | 0.35 M |
| **total** | | | | | **49.4 M** |

Note the usual CNN pattern: the image gets smaller (160x120 → 10x8) while the
channels grow (3 → 96). Early layers see small local details, and late layers each
"see" a big region of the image (their **receptive field**), so they can recognise
whole people.

## 1.9 Training vs inference

- **Training** (on your PC's GPU, in PyTorch): show the network many labelled examples
  and nudge every weight to reduce the error. The scripts are `ml/train.py` (digits) and
  `ml/det_train.py` (people).
- **Inference** (on the FPGA): run the fixed network forward on new inputs. That's all
  the hardware does.

Between the two sits **quantization**, which converts the trained float weights into
the 8-bit integers the hardware uses. That's the next guide:
[2. int8 quantization](02-int8-quantization.md).

## Check yourself

1. A conv layer has `C_in = 48`, a 3x3 kernel and `C_out = 96`. What's K, and how many
   MACs does one output pixel of one channel cost?
2. Why can the digit network's FC layer run on hardware that only knows convolution?
3. A 30x40 input goes through a 3x3 conv with stride 2 and padding 1. What's the output size?

<details><summary>Answers</summary>

1. K = 48*3*3 = 432 MACs per output number (layers c4 and c5).
2. FC over a 16x5x5 input is a 5x5 conv with a 1x1 output; `ml/netdef.py` describes it that way.
3. `(30 + 2 - 3)//2 + 1 = 15` and `(40 + 2 - 3)//2 + 1 = 20`, so 15x20 (layer c4).

</details>
