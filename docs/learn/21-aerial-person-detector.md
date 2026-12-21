# 21. Teaching the detector to look down

The person detector of guides 9 and 10 learned from COCO: photos taken by people standing on
the ground, of people standing in front of them. Under a drone ([guide 20](20-search-and-rescue-drone.md))
everything it learned is wrong. People are seen from above or at a steep angle, they are a few
pixels tall instead of half the frame, and the background is roofs, roads and treetops. This
guide is about giving the drone its own weights: where the data came from, how the
"test from the air" was built so it means something, how to fine-tune on a laptop CPU, and
what it bought.

Nothing in the hardware changes. The drone's network has exactly the same eight layers, the
same weight-buffer layout and the same 16 KB firmware budget as the ground detector; only the
numbers in `mem/det_aerial/` differ. The bitstream for the drone loads them instead of
`mem/det/`, and `fw/sar.c` reads their layer table and box tables:

```
 ml/aerial_prep.py   VisDrone photos  -> train photos + 160x120 test windows   (the cache)
 ml/aerial_train.py  ground weights   -> fine-tuned float model                (CPU, ~2.5 h)
 ml/det_quant.py --set aerial         -> ml/build/det_aerial_qparams.npz       (+ equalization)
 ml/det_export.py --set aerial        -> mem/det_aerial/*.hex, fw/det_aerial_params.h, golden
                                         (confidence 0.15, det_netdef.AERIAL_BOX_CONF)
 ml/det_fw_tables.py --set aerial     -> fw/det_aerial_boxes.h                 (own confidence)
 ml/aerial_eval.py                    -> ground vs aerial weights on the aerial test sets
```

---

## 21.1 Why one detector can't do both

A small network has a fixed budget of "what to look for". The ground detector spends it on
heads, shoulders and legs a few dozen pixels tall. From the air a person is a dark blob with a
lighter head, 4 to 15 pixels tall, often with a shadow longer than the person. Training one
network on both halves its budget for each; giving each camera its own weights costs nothing on
the chip, because weights are loaded into BRAM when the bitstream is built and the drone build
is a separate bitstream anyway (its firmware differs).

So the ground detector (`mem/det/`, `fw/det_params.h`, `fw/det_boxes.h`) is untouched, and the
drone gets `mem/det_aerial/`, `fw/det_aerial_params.h` and `fw/det_aerial_boxes.h`. Two
`#define`s at the top of `fw/sar.c` pick them:

```c
#define MODEL_PARAMS_H "det_aerial_params.h"
#define BOX_TABLES_H   "det_aerial_boxes.h"
```

## 21.2 Data: VisDrone 2019

**VisDrone** (github.com/VisDrone/VisDrone-Dataset) is the standard public drone dataset: 10,209
photos from drones over 14 Chinese cities, 960x540 to 2000x1500, with hand-drawn boxes for ten
classes. Two classes are people: *pedestrian* (standing or walking) and *people* (sitting,
lying, crouching), which is the one a search cares most about. Both count as a person here.
Class 0 marks *ignored regions*, crowds nobody labelled one by one; `aerial_prep.py` paints them
grey so the network is never told that a crowd is background.

| split | photos | people | median height |
|---|---|---|---|
| train | 6,471 | 106,396 | 24 px |
| val | 548 | 13,969 | 25 px |
| test-dev | 1,610 | 27,382 | 16 px |

What VisDrone is not: wilderness. It is cities and parks, mostly at an oblique angle, in
daylight. Datasets of people in forests and mountains taken by SAR teams exist (HERIDAL, SARD);
they weren't used here.

**License.** VisDrone is CC BY-NC-SA 3.0 (attribution, non-commercial, share-alike; copyright
the AISKYEYE team, Tianjin University). The drone's weights and its golden frame
(`mem/det_aerial/`, `golden/det_aerial_golden.npz`) are made from it, so treat them as
non-commercial too. The ground detector's weights (COCO) are not affected. The
results below are for "people seen from a drone", not "a hiker under trees"; the thermal
camera is what covers the trees.

## 21.3 A test that means something: ground scale

Shrink a whole 1360x765 VisDrone photo to 160x120 and the median person is 3 pixels tall. No
detector at this resolution finds that, so a test made that way measures nothing. Instead the
test is built at a fixed **ground scale**: `D` native pixels per detector pixel, as if the drone
flew lower or had a longer lens. `aerial_prep.py` shrinks each test-dev photo by `D` and tiles
it into 160x120 windows:

| test set | D | windows | with people | people | median height |
|---|---|---|---|---|---|
| `test_d2` | 2 | 34,901 | 8,016 | 38,228 | ~8 px |
| `test_d3` | 3 | 14,806 | 5,442 | 36,656 | ~5 px |

Windows cover each photo edge to edge with as few windows as fit, so neighbours overlap a little
(30 px of 160 on a 680 px row), spread evenly. A person belongs to every window that holds their
centre, which is why `test_d2` counts 38,228 people for test-dev's 27,382; someone cut off at a
window's edge, centre outside, is not a target in that window. The training never sees test-dev; `val` (548 photos at `D = 2`)
picks the best epoch.

**What D means for the real camera.** At 40 m the OV7670 at 160x120 sees a strip about 37 m wide
(guide 20, `sar/plan.py`), 23 cm per pixel. A standing person seen at an angle is then about 7
pixels tall, and from straight above about 2. `test_d2` and `test_d3`'s people are 5-8 px:
roughly what the drone sees at 25-40 m with the camera tilted forward. Straight down from 40 m is
below what any 160x120 picture of the whole view can show; that is the thermal camera's job, or
the zoom scan (§21.8).

## 21.4 Two scores: boxes and finds

**AP50** (guide 9) needs a box whose overlap with the person is at least 50%. For a person 6
pixels tall that means every edge within about a pixel. A search drone doesn't need that:
`fw/sarcore.h` geotags the **centre** of a box. So `aerial_eval.py` reports two things:

- **AP50** for people at least 6 and 10 pixels tall (smaller ones are left out of the score, as
  in `det_eval.py`), the standard detector score.
- **Finds**: a detection finds a person when its centre lands within 2 pixels of their box, one
  person per detection (the nearest one not found yet). A detection near people who are all
  found already is a duplicate, neither a find nor a false alarm (`sarcore.h` merges them); one
  near nobody is a false alarm. Finds use the firmware's own decode (`decode_int`: integer
  tables, at most 8 boxes) at a given confidence.

## 21.5 Fine-tuning on a CPU (`ml/aerial_train.py`)

The ground detector was trained on a GPU for hours. The drone's is **fine-tuned** from it on 4
CPU cores: start from the ground weights and keep training on aerial pictures.

**Getting the float model back.** Only the int8 weights are in the repo
(`ml/build/det_qparams.npz`), not the float checkpoint. But every int8 weight is a float times a
scale, and the scales can be recovered from what was saved:

```
M / 2^S = s_in · s_w / s_out      so   s_w = M / 2^S · s_out / s_in
float weight = w_int8 · s_w        float bias = b_int32 · s_in · s_w
```

`from_qparams()` builds a plain conv + bias + ReLU network from that, which computes what the
board computes, give or take rounding.

**Putting batch norm back.** The plain network learned very slowly: in 4 epochs val AP50 went
from 0.077 to at best 0.086. Batch norm (guide 2) is what makes deep networks easy to train, and
it was folded away. `bn_from_plain()` puts it back without changing what the network computes:
run a batch of aerial frames through, measure each channel's mean μ and standard deviation σ
after the conv, and start that channel's batch norm with scale σ and shift μ + bias. On that
batch, `σ · (y − μ) / σ + μ + b = y + b`: the same network, now with batch norm to train with.
`det_quant.py` folds it away again at the end.

**Each training picture** is made on the fly from a train photo:

- a random 160x120 window at a random ground scale, D from 1.4 to 4 (log-uniform);
- two thirds of the windows are placed on a random person, so most pictures have someone;
- a quarter are cut as 120x160 and turned a quarter turn, flipped left-right half the time and
  upside down half the time: from above, "up" means nothing;
- the ground detector's brightness, contrast, white-balance and grey jitter.

People under 4 pixels tall are not targets. They are not background either: their cells are left
out of the objectness loss (`det_train.loss_fn(..., ignore)`), so the network is never punished
for seeing someone real but tiny.

Batch 64, AdamW, one-cycle learning rate peaking at 2e-3, 80 epochs of 500 batches: 2.6 million
pictures, about 2.5 hours on 4 cores. Val AP50 (people at least 6 px) went from 0.091
(the ground weights) to 0.188 at epoch 76, and was flat (0.186) by the end; the best epoch is
kept. These are `aerial_train.py`'s defaults, so running it with no options repeats this run.

## 21.6 Quantizing it: cross-layer equalization

One int8 scale per tensor (guide 2) has a weakness: if one output channel's weights are 50x
larger than another's, the small channel gets only a few int8 levels. Fine-tuning with batch
norm made this worse (the first trial lost 18% of its AP50 to quantization).

**Cross-layer equalization** (Nagel et al., "Data-Free Quantization", 2019) fixes it for free.
ReLU has the property `ReLU(s·x) = s·ReLU(x)` for any `s > 0`. So channel `c` of one layer can be
divided by `s_c` and the matching input channel of the next layer multiplied by `s_c`, and the
float network computes exactly the same thing. Choosing `s_c = sqrt(r1_c / r2_c)` (the channel's
largest weight on each side) evens the ranges out. `det_quant.equalize()` does that for every
pair of layers, 8 rounds. On the trial model it cut the quantization loss by about a third
(float 0.102, int8 0.084 without, 0.090 with). Only the drone's weights use it, so the ground
detector's weights stay bit-for-bit what they were.

## 21.7 Results

Both weight sets, int8, exactly as the board runs them (`python3 ml/aerial_eval.py`), on
test-dev windows the training never saw. Finds use the firmware's decode; each set is scored at
both confidences, 0.4 (the ground firmware's) and 0.15 (the drone firmware's,
`det_netdef.AERIAL_BOX_CONF`, the best F1 of finds on val).

| | ground weights | drone weights |
|---|---|---|
| `test_d2` AP50, people ≥ 6 px | 0.047 | **0.109** |
| `test_d2` AP50, people ≥ 10 px | 0.086 | **0.161** |
| `test_d2` finds at 0.15: recall / precision | 18% / 22% | **34% / 36%** |
| `test_d2` finds at 0.4: recall / precision | 7% / 47% | **14% / 71%** |
| `test_d3` AP50, people ≥ 6 px | 0.030 | **0.094** |
| `test_d3` AP50, people ≥ 10 px | 0.068 | **0.157** |
| `test_d3` finds at 0.15: recall / precision | 14% / 23% | **28% / 41%** |
| `test_d3` finds at 0.4: recall / precision | 5% / 46% | **11% / 77%** |

At the same threshold the drone's weights find about twice as many people with fewer false
alarms. As shipped (ground firmware at 0.4, drone firmware at 0.15) that is 7% → 34% of people
found on `test_d2`.

Read these honestly:

- **2-3x better is still not good.** One in three people at 5-8 px, per frame. AP50 stays low because a
  box for a 6-pixel person is rarely within a pixel on every edge; finds are the number that
  matters for a search.
- **Precision is per frame.** 27,000 of the 35,000 `test_d2` windows have nobody in them (roads,
  roofs, cars), and every false alarm in them counts. On the drone, `fw/sarcore.h` only alerts
  after 3 sightings of the same place, which drops most one-frame mistakes; a pile of clothes
  that looks like a person every time is what gets through, and the thermal camera is there to
  vote on those.
- **int8 costs 4%**: float val AP50 0.167, int8 0.160, after equalization and a 99.99th
  percentile activation calibration (99.9 lost 7%).
- **Large people got worse.** test-dev also has low shots where people are 50+ px; the drone
  weights sometimes box a head or a leg instead. A drone searching from 20-40 m doesn't see
  that, and the ground weights are still there for the ground cameras.

## 21.8 Zoom scan: more pixels per person from 40 m

The weights can only do so much with 4 pixels. At 40 m the OV7670's whole view is 37 m wide,
23 cm per pixel, and a person is 3-6 pixels tall. But the sensor has 640x480 pixels; the
QVGA mode the smart camera uses shrinks them 2x, and `cam_dvp.sv` keeps every other one of
those. `fw/zoom.h` instead reads a **window** of the full-resolution sensor:

| zoom | sensor mode | window | FPGA | ground per pixel at 40 m | windows per sweep |
|---|---|---|---|---|---|
| 1 | QVGA (shrunk) | 640x480 | DECIM | 23 cm | 1 |
| 2 | VGA | 320x240 | DECIM | 12 cm | 4 |
| 4 | VGA | 160x120 | keep all | 6 cm | 16 |

No RTL change: `cam_dvp.sv` already keeps the first 160x120 pixels it receives when DECIM is off,
and with DECIM on every other pixel of a 320x240 window. The window is set with six sensor
registers (HSTART/HSTOP/VSTART/VSTOP, whose low bits live in HREF and VREF). The firmware visits
the windows row by row, every other row backwards, so the window always steps to a neighbour:

```
 zoom 2:  0 → 1        zoom 4:   0 →  1 →  2 →  3
               ↓                                ↓
          3 ← 2                   7 ←  6 ←  5 ←  4
                                  ↓
                                  8 → ...
```

Each frame's boxes are in the window's pixels. Before geotagging, `sar_unzoom2()` turns them
back into the whole view's: `u = ox + x / z`. So a find is in the same place whatever the zoom,
and the thermal fusion still lines up. The camera block starts a capture at a frame boundary,
and the firmware asks for the next one only after it has copied the last frame out and moved
the window, by which time the next boundary has gone: so a window takes two VGA frames, about
0.26 s. (The capture always starts after the move, so no frame is half old window, half new.
If the real sensor needs a frame to settle, `ZOOM_SKIP` drops one more.)

Two guards for the real sensor, whose window edges are only nominal: each window is opened 8
pixels and 4 lines past its tile (`cam_dvp.sv` keeps the top-left 160x120 and ignores the rest,
but a frame even one pixel short never completes), and if no frame comes for 2 s the firmware
says `SAR cam: no frames, zoom 1` and falls back to the whole view.

**Recall at 40 m** (`python3 ml/zoom_eval.py`): VisDrone test-dev photos scaled so their median
person is 1.0 m tall on the ground (--person changes it), then seen the way each zoom's camera
chain sees them: the sensor's pixels average the scene, DECIM (zoom 1 and 2) keeps every other
pixel of a picture with twice the detail, everything goes through RGB565, and the photo is cut
into 160x120 tiles that don't overlap (grey past the photo's edge), through the int8 weights and
the firmware's decode. "On their own" means nobody else within 3 m, a lost hiker rather than a
crowd (crowds are capped by one box per 16x15 cell and 8 per frame, at any zoom). 524 photos,
11,851 people, 1,684 of them on their own:

| | zoom 1 | zoom 2 | zoom 4 |
|---|---|---|---|
| person height | 4.3 px | 8.6 px | 16.6 px |
| people on their own found, drone weights | 15% | **44%** | **63%** |
| all people found, drone weights | 5% | 19% | 41% |
| detections that are people | 50% | 51% | 39% |
| people on their own found, ground weights | 0.7% | 6% | 22% |

(Precision is rough: zoom 1's frames are partly grey past the photo's edge, so less clutter,
and a zoomed box on a person whose centre is in the next tile counts as a false alarm.)
With people 0.7 m on the ground instead (seen straight down): 7% / 28% / 55%.
Zoom 4 has more false alarms per sweep because it looks at 16 frames of clutter;
the 3-sightings rule weeds most of them out.

**The cost is time.** A ground point must stay in view for 3 sweeps to be confirmed.
`python3 -m sar.plan ... --zoom 2` checks this: at 40 m the view is 28 m long, so

| zoom | sweep | fastest for 3 sightings |
|---|---|---|
| 1 | 0.13 s | no limit |
| 2 | 1.0 s | 9.2 m/s |
| 4 | 4.1 s | 2.3 m/s |

Zoom 2 is the default: it fits a normal 5 m/s search and triples the people found. Zoom 4 is for
a slow, careful pass over a likely spot: `MAV_CMD_USER_3` (31012) param4 = 4.

**How it's tested.** `python3 fw/test_sar.py` checks on the PC that the windows tile the sensor
exactly, that the sweep only steps to neighbours, and that 600 random people seen through a zoom
are geotagged about as well as at zoom 1 or better (mean error 0.09 m at zoom 1, 0.05-0.06 m
zoomed). `make -C dv sar_soc` runs `test_zoom_camera`: a model OV7670
(`dv/tb/ov7670_model.sv`: SCCB registers, a window cut from a 640x480 world picture) is driven by
the real firmware on the SoC; the people in one window come out as a find exactly where
`sarcore.h` on the PC puts them, then zoom 4 by command gives sixteen 160x120 windows (plus the margin), and zoom 3
is refused. What it can't check: the real sensor's window offsets (taken from the Linux driver)
and how long it takes to settle after a move. Both need the camera on a board.

## 21.9 What else would help

- **Wilderness data.** HERIDAL and SARD are photos of people in forests and mountains taken for
  exactly this; adding them would close the gap between "street from above" and "hiker".
- **A finer output grid.** One box per 16x15-pixel cell means two people in one cell are one
  find. From above that happens in crowds, not in searches, so it matters less here.
- **Quantization-aware training**, if the int8 gap grows with more training.

## Check yourself

1. Why does the drone get its own weights instead of one network trained on both kinds of
   picture? What does it cost on the chip?
2. A person is 5x9 pixels and the detector's box is shifted 1.5 pixels right and down. Work out
   the IoU. Why does `aerial_eval.py` also count finds?
3. Show that `bn_from_plain()`'s starting values make the network compute the same thing on the
   batch they were measured on. Why not on other batches?
4. Cross-layer equalization divides channel `c` of layer 1 by `s_c`. Why must layer 1's bias for
   that channel be divided too, and why does this only work across a ReLU (not, say, a sigmoid)?
5. At what altitude does a standing person seen at 45° become 8 pixels tall for the OV7670 at
   160x120 (37 m wide strip at 40 m)? And with zoom 4?
6. Why does each zoom window take two camera frames, not one, and what does that cost? Work out
   the fastest speed at 60 m with zoom 2.
