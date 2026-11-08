# 10. Training and data

This guide covers how both networks were trained, what data was used, and how a trained
float model becomes the hex files the FPGA loads. It answers "how did you do training,
and what footage did you use?"

**Short answer:** no video footage was used at all. The digit model was trained on
**MNIST**, and the person detector on still photos from **COCO 2017**, keeping only the
"person" class. The webcam is only for the live demo.

```
                    ┌──────────────┐   ┌──────────────┐   ┌──────────────┐   ┌───────────────┐
 dataset ─ prep ──► │ train (float)│──►│ fold BN +    │──►│ export       │──►│ mem/*.hex     │
                    │ PyTorch, GPU │   │ quantize int8│   │ pack, golden │   │ fw/*_params.h │
                    └──────────────┘   └──────────────┘   └──────────────┘   │ golden/*.npz  │
                     train.py           quantize.py        export.py          └───────────────┘
                     det_train.py       det_quant.py       det_export.py        → Vivado, firmware,
                                                                                  testbenches
```

---

## 10.1 Training in one paragraph

Training starts with random weights and repeats: take a **batch** of examples, run the
network forward, measure how wrong it is with a **loss** function, compute how each weight
affects the loss (**backpropagation**, which PyTorch does automatically with
`loss.backward()`), and nudge every weight a little in the direction that lowers the loss
(the **optimizer**, `opt.step()`). One pass over the whole dataset is an **epoch**. A
separate **validation** set, which is never trained on, tells you whether the model is
really learning or just memorising.

## 10.2 The digit model (`ml/train.py`)

- **Data:** MNIST, 60,000 training and 10,000 test images of handwritten digits, 28x28 grayscale.
  `torchvision.datasets.MNIST(download=True)` fetches it.
- **Input:** `(pixel >> 1) / 128`, the exact value the hardware's int8 stands for
  (`to_input` in `ml/model.py`).
- **Loss:** cross-entropy over the 10 classes.
- **Optimizer:** Adam, learning rate 2e-3, halved every epoch, 4 epochs, batch 64, on the CPU.
  It's fully deterministic (`torch.manual_seed(0)`, `use_deterministic_algorithms`), so a
  rerun reproduces the same weights.
- **Result:** 98.41% float, 98.38% after quantization.

```sh
make ml        # = cd ml && train.py && quantize.py && intmodel.py && export.py
```

## 10.3 The person detector

### Data: COCO 2017 (`ml/det_prep.py`)

**COCO** ("Common Objects in Context") is a standard public dataset of everyday photos with
hand-drawn boxes around 80 kinds of objects. Only the boxes labelled *person* are used here.
`iscrowd` boxes are skipped, since they mark a whole crowd and not one person.

`det_prep.py` reads the downloaded zips directly (`train2017.zip`, `val2017.zip`,
`annotations_trainval2017.zip`, in `J:/cnn_soc/coco` on your PC) without extracting
anything. Then it:

1. keeps **every image that contains a person**, plus a random **40% of the images without
   people**. Those negatives teach the network what "no person" looks like.
2. **letterboxes** each image to 200x150: scale to fit, keep the aspect ratio, pad the rest
   with black. A slightly larger size than the network's 160x120 leaves room for random
   crops.
3. rescales each person box into those 200x150 coordinates, as fractions 0..1.
4. writes one big `train_imgs.npy` / `val_imgs.npy` (uint8 N×150×200×3) and
   `*_boxes.npz`, the cache in `J:/cnn_soc/det_cache`.

Caching matters because decoding 100k JPEGs every epoch would make the GPU wait on the CPU.

### Model (`make_model` in `ml/det_train.py`)

The layer list comes from `ml/det_netdef.py`, the same file the hardware layout uses, so
training and hardware can't disagree on shapes. Each layer is
`Conv2d(3x3, padding 1) → BatchNorm → ReLU`, and the head is a plain conv. The head's
objectness bias starts at −4, so at the start almost no cell claims a person. Without
that, the early loss would be swamped by false alarms.

### Augmentation (`augment`)

Every batch is randomly changed on the GPU, so the network never sees exactly the same
picture twice and learns to ignore things that don't matter:

| augmentation | why |
|---|---|
| random 4:3 crop, 55-100% of the frame, resized to 160x120 | people at different sizes and positions |
| horizontal flip (50%) | a person flipped is still a person |
| brightness ×0.6-1.3, contrast ×0.7-1.3 | lighting |
| per-channel gain ×0.85-1.15 | a webcam's white balance |
| 10% grayscale | colour shouldn't be required |

Boxes are cropped, scaled and flipped along with the image. A box whose centre leaves the
crop is dropped, and so is one smaller than **5x10 pixels**. Those people are too small to
be targets at this resolution, and asking the network to find them only teaches it to
hallucinate.

### Targets and loss (`loss_fn`)

For each real person, the cell holding the box centre, **plus the nearest neighbouring cell
on each axis**, is told "there's a person here, and this is the box." That gives 3 positive
cells per person and more training signal per person. It's what the `2·sigmoid − 0.5`
centre decoding allows. If two people claim one cell, the smaller one gets it. (Big people
have other cells.)

The loss has two parts:

- **Box loss: GIoU.** For every positive cell, compare the predicted box with the real one
  using **generalized IoU**, which is IoU plus a penalty when the boxes don't even overlap,
  so the gradient still points the right way. The loss is `1 − GIoU`, weighted ×2.
- **Objectness loss: binary cross-entropy** over all 80 cells. The target is not just 1 at
  positive cells: it's **the IoU the predicted box actually achieves** (commit 0bd31ab,
  "objectness learns box quality"). So a confident score means "and my box is good", which
  ranks detections better and raises AP. Positive cells have weight 2.

### Optimizer and schedule

AdamW (Adam with weight decay 1e-4), batch 128, peak learning rate 2e-3 with a **one-cycle**
schedule: the learning rate warms up, then anneals down to near zero. 200 epochs on your
RTX 3070 take about an hour. Every 5 epochs, AP50 is measured on the COCO val set, and the
best checkpoint is saved to `J:/cnn_soc/det_float.pt`.

```sh
python ml/det_prep.py  --coco J:/cnn_soc/coco --out J:/cnn_soc/det_cache    # once
python ml/det_train.py --epochs 200                                         # ~1 h on the GPU
python ml/det_train.py --smoke                                              # 20 batches: does it run?
```

## 10.4 Quantize (`ml/det_quant.py`)

1. **Fold batch norm** into each conv's weights and bias (`fold()`, guide 2).
2. **Calibrate** on 1,000 frames, layer by layer, on the integer pipeline: per-tensor
   `s_w`, int32 bias, `s_out` from the 99.9th percentile, then `M` and `S`.
3. **Cross-check** that the GPU integer pipeline equals `intmodel.py` exactly on 4 real
   frames. If not, it stops.
4. **Measure the integer AP50.** The number it prints is what the hardware produces.
5. Save `ml/build/det_qparams.npz` (committed).

## 10.5 Export (`ml/det_export.py`, `ml/export.py`)

The export turns the quantized parameters into every file the hardware, firmware and tests need:

| file | contents | used by |
|---|---|---|
| `mem/det/weights.hex` | 32,768 × 64-bit words, packed by `pack_weights` (8 kernels per word) | `$readmemh` into the weight buffer |
| `mem/det/bias.hex` | 512 × int32 | the bias RAM |
| `mem/det/images.hex` | the golden frame (first val image with a person) | the frame RAM at power-up |
| `mem/det/meta.json` | the head's `s_out`, for decoding on the PC | `detect_cam.py` |
| `fw/det_params.h` | 8 layer descriptors (shapes, MODE, W_BASE, B_BASE, M, S) + golden checksums | `fw/detect.c` |
| `golden/det_golden.npz` | every layer's output for the golden frame | testbenches |

The digit export (`export.py`) does the same for `mem/`, `fw/model_params.h`,
`fw/golden_scores.h` and `golden/golden.npz`, including per-image scores for all 100 ROM
images so the board can check itself.

**The one-definition rule.** Shapes, weight packing, descriptors and golden values all come
from `netdef.py` / `det_netdef.py` plus `intmodel.py`. Nothing about the network is typed in
twice, so the RTL testbenches, the firmware and the PC tools can't drift apart.

## 10.6 Evaluate (`ml/det_eval.py`)

`det_eval.py` reports integer-model AP50 by person size (the table in guide 9) and
precision/recall at a few thresholds. It can also write a contact sheet of real detections
(`--sheet out.jpg`). `build/detections_v2.jpg` on your PC is one.

## 10.7 Retraining after a change

1. Change the layers in `ml/det_netdef.py` (`_NET`). `layout()` asserts the model still fits
   the memories.
2. `det_train.py`, then `det_quant.py`, then `det_export.py`.
3. `make -C fw` (if `det_params.h` changed size) and `make run PROG=detect` in simulation:
   the golden frame must pass every layer.
4. Rebuild the bitstream, then `detect_cam.py check -n 100` on the board.

## Check yourself

1. Why are 40% of the person-free COCO images kept?
2. Why does the objectness target equal the box's IoU rather than 1?
3. If you trained on `pixel / 255` instead of `(pixel >> 1) / 128`, what would go wrong?

<details><summary>Answers</summary>

1. So the network learns to output "no person". Without negatives, it would see people everywhere.
2. The score then means "a person, *and* my box fits well", which ranks detections by quality and improves AP.
3. The hardware feeds `pixel >> 1` at scale 1/128, so the input would be about 2x larger than
   anything seen in training, and every scale downstream would be off.

</details>

Next: [11. Vivado and timing closure](11-vivado-and-timing.md).
