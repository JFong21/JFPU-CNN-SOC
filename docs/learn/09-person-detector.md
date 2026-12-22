# 9. The person detector

This guide explains how the detector turns a 160x120 colour frame into boxes around
people, what its output grid means, how boxes are decoded, and how its accuracy is
measured (AP50). Training is the next guide,
[10. Training and data](10-training-and-data.md).

---

## 9.1 The idea: one box per grid cell

The detector is a "single-shot", grid-based design, the same family as the original
YOLO. Four stride-2 layers shrink 160x120 by 16x, to a **10x8 grid**. Each cell covers
16x16 input pixels, and each cell answers: "is there a person whose **centre** falls in
me? If so, where exactly is the box?"

```
 160 px
 ┌────┬────┬────┬────┬────┬────┬────┬────┬────┬────┐
 │    │    │    │    │    │    │    │    │    │    │   each cell: 16x16 px
 ├────┼────┼────┼────┼────┼────┼────┼────┼────┼────┤   8 rows x 10 cols = 80 cells
 │    │    │  ┌─┼────┼─┐  │    │    │    │    │    │   the cell holding the person's
 ├────┼────┼──┼─┼────┼─┼──┼────┼────┼────┼────┼────┤   centre (●) predicts their box,
 │    │    │  │ │ ●  │ │  │    │    │    │    │    │   even though the box spans
 ├────┼────┼──┼─┼────┼─┼──┼────┼────┼────┼────┼────┤   many cells
 │    │    │  └─┼────┼─┘  │    │    │    │    │    │
 ...                                                     120 px
```

Each cell outputs **5 numbers** (the head layer has `C_out = 5`):

| channel | raw value t | decoded |
|---|---|---|
| 0 | objectness logit | `p = sigmoid(t0)`, the probability that a person's centre is in this cell |
| 1 | x offset | `cx = (col + 2·sigmoid(t1) − 0.5) / 10` |
| 2 | y offset | `cy = (row + 2·sigmoid(t2) − 0.5) / 8` |
| 3 | width | `w = sigmoid(t3)²`, a fraction of the image width |
| 4 | height | `h = sigmoid(t4)²` |

That's `decode()` in `ml/det_netdef.py`. Some notes on the formulas:

- **`2·sigmoid − 0.5`** lets the centre land anywhere from −0.5 to +1.5 cells around the
  cell, so a person right on a cell border can be predicted by either neighbour. Training
  assigns each person to 3 cells (see guide 10), which uses this.
- **`sigmoid²`** keeps width and height between 0 and 1, and gives more resolution to
  small boxes.
- **Sigmoid** (`1 / (1 + e^-x)`) squashes any number into 0..1. It's computed on the PC, in
  float, after the board sends the int8 grid. The board never does float math.

The firmware does use one shortcut on the board. `sigmoid(t) ≥ 0.5` exactly when `t ≥ 0`,
which is exactly when the int8 is non-negative. So `show()` in `fw/detect.c` lights the
LEDs for "cells that see a person" with a sign-bit test.

## 9.2 From cells to boxes: thresholds and NMS

1. **Confidence threshold.** Keep cells with `p ≥ conf`. `detect_cam.py` uses 0.4 by default
   (`--conf`).
2. **Non-max suppression (NMS).** Neighbouring cells often detect the same person. Sort the
   boxes by score, then keep a box only if it doesn't overlap an already-kept box by
   IoU ≥ 0.45 (`nms()`).

**IoU** (intersection over union) measures how much two boxes overlap:

```
          ┌───────────┐
          │  A    ┌───┼──────┐
          │       │ ∩ │      │        IoU = area(A ∩ B) / area(A ∪ B)
          └───────┼───┘  B   │        1 = identical, 0 = no overlap
                  └──────────┘
```

## 9.3 Measuring accuracy: precision, recall, AP50

For one confidence threshold:

- a detection is a **true positive** if it overlaps a not-yet-matched real person
  (ground truth) with IoU ≥ 0.5, and a **false positive** otherwise
- **precision** = TP / (all detections): "when it draws a box, how often is it right?"
- **recall** = TP / (all real people): "how many of the people did it find?"

Lowering the threshold finds more people (recall up) but draws more wrong boxes
(precision down). **AP (average precision)** sums up the whole trade-off. Sweep the threshold
from high to low, plot precision against recall, and take the area under the curve. **AP50**
is AP with the IoU ≥ 0.5 match rule. It's 1.0 for a perfect detector. `ap50()` in
`ml/det_netdef.py` implements it, and has a self-test at the bottom of the file.

### The numbers (integer model, COCO val 2017, 5000 images; `ml/det_eval.py`)

| people counted | AP50 |
|---|---|
| every person | 0.31 |
| at least 1/8 of the frame tall | 0.51 |
| at least 1/4 | 0.65 |
| at least 1/2 | 0.76 |

At confidence 0.4, it finds about 60% of people a quarter of the frame tall or more, and
most of its boxes are right. At 0.5, precision is 0.83 and recall 0.51. Quantization costs
only 0.008 AP50.

**Why is "every person" so low?** COCO is full of tiny, distant people. At 160x120, a person
20 metres away is 3 pixels tall, and no network can find them at this resolution. So
`det_eval.py` also reports AP for bigger people. For a webcam pointed at a room, the
"≥ 1/4 of the frame" number is the relevant one.

**Known limits** that come from the design:

- **One box per cell.** Two people whose centres share a 16x16 cell become one box, so crowds
  merge.
- **Low resolution.** Small people are missed.
- **No anchor boxes, no multi-scale heads.** Those are what bigger detectors add, at the cost
  of compute and memory this FPGA doesn't have.

## 9.4 The network, layer by layer

All layers are 3x3 convs with padding 1 and ReLU, except the head (no ReLU). Batch norm is
folded into the weights.

| layer | in → out | stride | weights | weight words | accel cycles |
|---|---|:-:|---:|---:|---:|
| c1 | 3x120x160 → 12x60x80 | 2 | 324 | 54 | 66,028 |
| c2 | 12x60x80 → 24x30x40 | 2 | 2,592 | 324 | 61,237 |
| c3 | 24x30x40 → 48x30x40 | 1 | 10,368 | 1,296 | 219,664 |
| c4 | 48x30x40 → 48x15x20 | 2 | 20,736 | 2,592 | 124,264 |
| c5 | 48x15x20 → 96x15x20 | 1 | 41,472 | 5,184 | 248,518 |
| c6 | 96x15x20 → 96x8x10 | 2 | 82,944 | 10,368 | 171,382 |
| c7 | 96x8x10 → 96x8x10 | 1 | 82,944 | 10,368 | 171,382 |
| head | 96x8x10 → 5x8x10 | 1 | 4,320 | 864 | 14,291 |
| **total** | | | **245,700** | **31,050 of 32,768** | **1,076,766 = 10.8 ms** |

(Weight words are 64-bit, 8 kernels' worth at one k. The head's 5 kernels are padded to 8,
so they take as much memory as 8.)

How it fits the hardware:

- **Weights:** 31,050 of 32,768 words in the 256 KB weight buffer. This is what caps the
  model size. A bigger model needs more weight memory or weight streaming.
- **Activations:** the largest tensor is the 57,600-byte input (and c3's output, 48x30x40 =
  57,600), inside the 64 KB per buffer. `det_netdef.layout()` asserts both limits.
- **Biases:** 432 of 512 entries.

`python3 ml/det_netdef.py` prints the layout and checks it.

## 9.5 The end-to-end timeline of one frame (UART)

```
PC: grab → crop/resize/>>1 ─┐
                            ├─ 144 ms   57,602 bytes at 4 Mbaud
board: receive into frame RAM ┘
board: copy frame RAM → act buf 0           ~0.1 M cycles (one wait state per read)
board: c1 … head on the accelerator         1.08 M cycles = 10.8 ms
board: send 'R' + 400 bytes + cycles        ~1 ms at 4 Mbaud
PC: decode + NMS + draw                     a few ms
                                     total ≈ 160 ms → 6 fps
```

With Ethernet, the 144 ms becomes about 5 ms, and the accelerator becomes the bottleneck at
about 50 fps.

## 9.6 Golden self-test on power-up

`mem/det/images.hex` preloads the frame RAM with one COCO validation frame, the "golden
frame". At power-up, `detect.c` runs it through all 8 layers and compares each layer's
checksum with the one `det_export.py` computed from `intmodel.py`. LED15 means every layer
matched, and LED14 means something didn't. It's a hardware self-check that runs before any
PC is connected.

## Check yourself

1. A person's box centre is at pixel (85, 40). Which grid cell is responsible?
2. Why does the detector need no float math on the board?
3. Why can't this detector separate two people standing one behind the other?

<details><summary>Answers</summary>

1. Column 85 // 16 = 5, row 40 // 16 = 2. (Training also assigns the two nearest neighbouring cells.)
2. The board outputs the int8 grid. Dequantizing, sigmoids, box decoding and NMS all run on the
   PC, and the one on-board decision (the LEDs) is a sign test.
3. Their centres fall in the same cell, and each cell predicts only one box.

</details>

Next: [10. Training and data](10-training-and-data.md).
