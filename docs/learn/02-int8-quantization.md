# 2. int8 quantization

Training produces 32-bit floating-point weights. The FPGA doesn't do floating
point. It multiplies 8-bit integers in DSP blocks and adds them into 32-bit
accumulators. **Quantization** is how a float network becomes an integer network
that gives (almost) the same answers.

This guide explains the scheme this repo uses, step by step, with the real numbers
from the shipped digit model. To see every number below computed live, run:

```sh
python3 docs/learn/examples/quant_demo.py
```

---

## 2.1 Why bother

| | float32 | int8 |
|---|---|---|
| bytes per weight | 4 | 1 |
| multiplier | a big floating-point unit | one DSP48 slice (or a few LUTs) |
| memory for the detector's 247k weights | ~1 MB, more than the whole FPGA's block RAM | 247 KB, fits in the 256 KB weight buffer |

Int8 is 4x smaller and far cheaper per MAC, and for CNNs it costs very little
accuracy: 98.41% → 98.38% for digits, and 0.008 AP50 for the person detector.

## 2.2 The one idea: a number = integer × scale

Every tensor gets one float **scale** `s`. The integer `q` stands for the real value

```
real = q * s
```

For example, if the scale is 0.02, then int8 `50` means 1.0 and `-127` means -2.54.
The int8 range is -128..127, so with scale `s` you can represent about ±127·s.
Choosing `s` is the trade-off:

- too big, and small values all round to 0 (you lose precision)
- too small, and big values clip at ±127 (you lose range)

This repo uses **symmetric** quantization with a zero point of 0, so integer 0 is
exactly real 0. That matters in two places. Padding is just "feed zero bytes"
(`accel_engine.sv`, the `ok_q` lane masks), and ReLU is just "clamp at 0".

## 2.3 The scales, one tensor at a time

`ml/quantize.py` (digits) and `ml/det_quant.py` (detector) choose these:

**Input, `s_in = 1/128`.** The image's int8 is `pixel >> 1`, so 0..255 becomes 0..127.
The float model is *trained* on exactly `(pixel >> 1) / 128` (`to_input` in `ml/model.py`
and `ml/det_train.py`). The network never sees anything the hardware can't represent,
so input quantization loses nothing.

**Weights, `s_w = max|w| / 127`,** one scale per layer ("per-tensor"). So
`w_int8 = round(w / s_w)`, clipped to ±127. The digit model's conv1 has `s_w = 0.007512`.

**Bias, int32 at the accumulator's scale.** The accumulator holds sums of
`x_int * w_int`, and each of those means `x*w / (s_in*s_w)` in real units. So the bias
has to be in the same units: `b_int32 = round(b / (s_in * s_w))`.

**Output, `s_out`.** This is chosen by **calibration**. Run real images through the
layer, look at the real-valued outputs, take a high percentile (99.99% for digits,
99.9% for the detector), and divide by 127. Using a percentile instead of the max
ignores rare outliers that would waste range.

A detail that matters: calibration runs on the **integer** pipeline itself, layer by
layer. Each layer's calibration sees the rounding of the layers before it, so the
scales fit what the hardware will really produce.

**The next layer's input scale is this layer's output scale**, `s_in(next) = s_out`.
Max pooling doesn't change scale, because the max of scaled numbers is the scaled max.

## 2.4 What the hardware computes

For one output number, the PE accumulates in int32:

```
acc = b_int32 + Σ x_int8 * w_int8          (K terms; pe.sv, pe_array.sv)
```

In real units that's `acc * s_in * s_w`. We want the int8 that stands for it at the
output scale:

```
y = acc * (s_in * s_w / s_out)             a float multiply. We can't do that...
```

So that float ratio is approximated by a fixed-point number, **M / 2^S**:

```
y = clamp( (acc * M + 2^(S-1)) >> S , lo, 127 )      lo = 0 with ReLU, else -128
```

- `M` is a 16-bit unsigned multiplier (`REQ_M`)
- `S` is a right shift, 0..31 (`REQ_CFG[4:0]`)
- `+ 2^(S-1)` rounds to nearest (half up) instead of truncating
- `>>` is an *arithmetic* shift, so negative numbers stay negative
- the clamp both saturates and applies ReLU (`REQ_CFG[8]`)

`choose_MS()` in `ml/quantize.py` picks the largest S that keeps `M < 2^16`. A larger S
means more fractional bits, so the ratio is more accurate.

That formula is `requant()` in `ml/intmodel.py`, and it is exactly what
`rtl/accel/requant.sv` does in four pipeline stages:

```
stage 1  register acc and M (DSP input registers)
stage 2  prod = acc * M          48-bit signed; |acc*M| < 2^47, so this is exact
stage 3  (prod + 2^(S-1)) >>> S
stage 4  clamp to [lo, 127]
```

## 2.5 Worked example: the real conv1

From `ml/build/qparams.npz` (what `quant_demo.py` prints):

```
s_in  = 0.0078125   (1/128)
s_w   = 0.007512
s_out = 0.022696
ratio = s_in*s_w/s_out = 0.002585873
M / 2^S = 43384 / 2^24 = 0.002585888        error: 6 parts per million
```

Those are the numbers in `fw/model_params.h`:

```c
#define CONV1_DESC { \
    0x00011c1cu, 0x00000833u, \
    0x2u, 0u, 0u, 43384u, 0x118u, \     // REQ_M = 43384, REQ_CFG = 0x118 = S 24 | RELU
```

One output pixel, channel 7 at (23, 11) of ROM image 0:

```
input patch          kernel
  66 127 127           47  55  21
 121 127 127           50  57  61
 127 127 109           81   0   4

acc = 51 (bias) + 44513 = 44564                               int32, in the PE
y   = (44564 * 43384 + 2^23) >> 24 = 115, inside [0, 127]     int8, out of requant
real value: 115 * s_out = 2.610   (before rounding, acc * s_in * s_w = 2.615)
```

That 115 is byte-for-byte what `golden/golden.npz` holds for that position, and what
the board computes.

## 2.6 Why "bit-exact" is possible, and why it matters

Floats round differently depending on operation order, so two float implementations
rarely agree to the last bit. Integers don't have that problem. Given the same int8
inputs, weights and int32 bias, `acc` has exactly one right answer, and so does the
requant. (Even overflow is defined: the accumulator wraps at 32 bits, and `wrap32()` in
`intmodel.py` models it.)

So this project treats **`ml/intmodel.py` as the specification**. The RTL, the
firmware, the simulation and the board must all match it **exactly**, image by image
and byte by byte. A single wrong bit anywhere is a bug, with no "close enough". That's
what makes the verification in [12. Verification](12-verification.md) so sharp. For
example, `detect_cam.py check` sends COCO frames to the real board and compares every
grid byte against `intmodel.py`.

## 2.7 Batch norm folding (detector only)

The detector trains with **batch normalization** after each conv: `y = γ·(x−μ)/σ + β`
per channel. At inference μ, σ, γ and β are constants, so the whole thing is a
per-channel scale and shift, and it can be folded into the conv's weights and bias:

```
k = γ / sqrt(var + eps)
w' = w * k            (per output channel)
b' = (b − μ) * k + β
```

`fold()` in `ml/det_quant.py` does this before quantizing, so the hardware never knows
batch norm existed.

## 2.8 The last layer

The layers that feed another layer use ReLU and clamp to [0, 127]. The last layers
don't:

- **Digits, fc (raw mode):** no requant at all. The accelerator writes the int32 sums
  to `SCORE[0..15]`, and `argmax` picks the digit. Scaling every score by the same
  positive number doesn't change which one is largest, so there's no need to rescale.
- **Detector, head:** requantized to int8 **without** ReLU (`REQ_CFG = 0x17`, S = 23
  and no RELU bit), because objectness and box values can be negative. The PC needs the
  real values to decode boxes, so the head's `s_out` (0.0938) is saved in
  `mem/det/meta.json` and `detect_cam.py` multiplies by it. A handy consequence is that
  objectness ≥ 0.5 ⟺ logit ≥ 0 ⟺ the int8's sign bit is clear. That's exactly the test
  the firmware's `show()` does to light the LEDs, with no float math.

## 2.9 Common pitfalls

| symptom | likely cause |
|---|---|
| everything saturates at 127 | `s_out` too small, or `S` too small / `M` too big |
| everything is 0 after a layer | wrong sign of the shift, ReLU on a layer that shouldn't have it, or a bias in the wrong scale |
| works in float, accuracy collapses in int8 | the input preprocessing differs between training and the hardware (that's why this repo trains on `pixel >> 1`) |
| board differs from the model by ±1 now and then | rounding: truncating instead of `+2^(S-1)`, or a logical instead of arithmetic shift |

## Check yourself

1. Why is the bias stored as int32 and not int8?
2. `S = 0` is a legal REQ_CFG. What does requant do then? (Hint: look at `requant.sv`.)
3. Why can the digit network's last layer skip requantization entirely?

<details><summary>Answers</summary>

1. It's added into the accumulator, so it has to be at the accumulator's scale
   `s_in*s_w`, which is tiny, so the integer values are large (up to 9251 in conv1).
2. No rounding term and no shift: `y = clamp(acc * M)`.
3. Only the argmax is needed, and a common positive scale doesn't change the argmax.

</details>

Next: [3. Convolution on a MAC array](03-conv-on-a-mac-array.md).
