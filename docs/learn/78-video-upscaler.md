# 78. A neural-network video upscaler in hardware: sharper pictures with no CPU

`sr/` turns the Nexys A7 into a live video upscaler. The PC sends small video (160 x 120) over
Ethernet. A small convolutional neural network, run in RTL, makes each frame twice as wide and
twice as tall (320 x 240), and the VGA monitor shows it doubled again to 640 x 480. A split
screen puts the network next to plain bicubic interpolation, with a divider you move with the
buttons, so you can see the difference. No CPU: the network is four streaming convolution
stages, about 160 multipliers, all at 50 MHz, about 71 frames a second.

This is called **super-resolution**. TVs and game consoles do it (DLSS, FSR, the "upscaling" in
a 4K TV), with much bigger networks. The ideas fit on a small FPGA if the network is small, and
the honest question is how much a small one buys over the classical answer. Section 78.10 has
that number, measured on pictures the network never saw during training.

What you'll meet:

- what an upscaler can and can't recover, and why bicubic is the baseline to beat
- MATLAB's bicubic resize as an exact integer filter
- a residual network with pixel shuffle: the network only adds detail to bicubic
- training honestly: training, validation and test pictures kept apart, and what the test set
  is not allowed to choose
- quantization-aware training: making int8 weights and uint8 activations lose almost nothing
- a convolution layer as a streaming hardware stage: a ring of 4 row buffers, a sliding 3 x 3
  window, multiply-accumulate steps, a pipelined requantizer, and why nothing ever stalls
- three frame buffers shared by the input, the network and the screen, reusing a proven block
- bicubic computed on the fly while the VGA beam scans, for the comparison side
- a k-induction proof of the convolution stage, and the bug in the proof (not the RTL) that a
  taller test frame exposed

## 78.1 What an upscaler can and can't do

A 160 x 120 picture has 19,200 pixels; 320 x 240 has 76,800. Three quarters of the output
pixels have to be made up. **Interpolation** makes them up from the neighbours: nearest (copy
the closest pixel, blocky), bilinear (a weighted average of 2 x 2, blurry) or bicubic (4 x 4
with a curve that slightly overshoots at edges, a bit sharper). All of them treat every picture
the same way.

A **learned** upscaler has seen thousands of pictures and their shrunk versions, and has learnt
what a sharp edge, a line of text or a brick pattern usually looks like before shrinking. It
can't recover detail that is truly gone (a licence plate that is two pixels high stays
unreadable), but it can put edges back where they belong and make them crisp instead of soft.

The usual score is **PSNR** (peak signal-to-noise ratio) between the upscaled picture and the
original big one, in dB, on the brightness channel (Y) only, with a 2-pixel border cut off.
Higher is better; +1 dB is a clearly visible improvement, +0.1 dB is not. **SSIM** (structural
similarity, 0..1) tracks what people notice a little better.

## 78.2 Bicubic, exactly

Everyone compares against MATLAB's `imresize(x, 2, 'bicubic')`, so the board's comparison side
should be exactly that. For a factor of 2, every output pixel sits a quarter of an input pixel
from its nearest input pixel, and the cubic kernel (a = -0.5) gives the same four weights every
time:

```
even output (2k):   -0.0234  0.2266  0.8672 -0.0703   on inputs k-2 .. k+1
odd output (2k+1):  -0.0703  0.8672  0.2266 -0.0234   on inputs k-1 .. k+2
```

Times 128 these are exactly **-3, 29, 111, -9**. So the hardware does integer sums: a vertical
pass (4 rows, weights /128), then a horizontal pass, then `(sum + 8192) >> 14` and a clamp to
0..255. At the edges MATLAB mirrors (input -1 is input 0, -2 is 1). The model
(`sr/model/sr_model.py`, `bicubic()`) is checked against a float `imresize` copy: never more
than one level apart, and different only on rare rounding ties (`test_model.py`).

## 78.3 A network that only adds detail

The network (`sr/ml/srnet.py`) is four 3 x 3 convolution layers on the brightness channel:

```
LR Y (1 channel) ─ conv 3x3 → 16, ReLU ─ conv 16 → 16, ReLU ─ conv 16 → 16, ReLU ─ conv 16 → 4
                                                                                         │
                                       pixel shuffle: 4 channels at 160 x 120 → 1 at 320 x 240
                                                                                         │
HR Y = clamp( bicubic(LR) + residual )  ◄────────────────────────────────────────────────┘
```

Two tricks make it small:

- **Residual**: the network doesn't draw the output picture, it draws the *difference* from
  bicubic. Most of that difference is near zero, so a small network can spend everything on
  edges and texture.
- **Pixel shuffle** (from ESPCN): all four layers run at the small size. The last layer has 4
  outputs per input pixel, one for each of the 2 x 2 output pixels it covers (channel 2*dy + dx).
  That is 4x cheaper than enlarging first and convolving at the big size.

Cost: 1*16*9 + 16*16*9 + 16*16*9 + 16*4*9 = **5,328 multiply-adds per input pixel**, 102 million
per frame, 5,380 weights. A budget check sets the size: at 50 MHz, 160 multipliers give 8 billion
multiply-adds a second, about 78 frames' worth. 24 channels would need 1.6x the multipliers;
section 78.10 shows it would buy 0.05 dB.

Chroma (colour) isn't run through the network: people see detail in brightness, not colour.
It arrives at 80 x 60 (4:2:0) and is enlarged 4x bilinearly on the way to the screen.

## 78.4 Training honestly

Pictures (`sr/ml/fetch.sh`): 91 images (T91) and the 200 training pictures of the Berkeley set
(BSD200) to train on; Set5, Set14, BSD100 (the Berkeley *test* split) and Urban100 to test on,
with their low-resolution inputs made by MATLAB (the standard everybody reports). The rules:

- **Validation**: every 10th training picture (29 of them) is taken out of training. Every
  choice (network size, skip type, loss, learning rate, training length, which seed, the int8
  fine-tuning length) was made on these.
- **Test**: the four test sets are only scored at the end. They choose nothing. (`check_disjoint`
  also confirms that no test picture appears in the training set, by comparing thumbnails.)

Training (`sr/ml/train.py`, PyTorch on a CPU): random 36 x 36 crops of the shrunk training
pictures (at 4 scales, flipped and rotated), the Charbonnier loss sqrt(d^2 + e^2) (a smooth L1,
which gave sharper results than mean squared error), Adam, cosine learning-rate decay, 40,000
steps of 32 crops, about 20 minutes a run. Three seeds of the 16-channel network ended at
+1.85, +1.87 and +1.99 dB over bicubic on validation; the best one is used. Things that didn't
help on validation: a final phase on mean squared error, a fifth layer, a nearest-neighbour skip
instead of bicubic.

## 78.5 Integers

The hardware uses **int8 weights** (one scale per output channel), **uint8 activations**
between layers, 26-bit accumulators and an integer bias. Between layers a **requantizer** turns
an accumulator back into 8 bits:

```
out = clamp( (acc * M[c] + 2^(SH-1)) >> SH , 0, 255)        M: 16-bit, SH: per layer
```

The clamp at 0 *is* the ReLU, for free. The last layer clamps to -256..255 (the residual is
signed) instead.

Rounding a trained float network to these integers loses a little; **quantization-aware
training** (`sr/ml/quantize.py`) gets it back: the network is fine-tuned while every weight and
activation is rounded in the forward pass (the gradient pretends the rounding isn't there, the
"straight-through estimator"). The activation scales come from the 99.99th percentile of each
layer's outputs on training crops. Then `export()` writes exactly the integers the hardware
uses, and `sr_model.residual()` (the specification the RTL must match bit for bit) computes the
network from them. Section 78.10 shows float vs int8.

## 78.6 A convolution layer as a streaming stage

`sr/rtl/sr_conv.sv` is one layer. Pixels come in in raster order (all input channels of a pixel
in one word), pixels go out in raster order, both with valid/ready handshakes.

**Row buffer.** A 3 x 3 window needs the row above, the row and the row below. The stage keeps
the last **4** rows in a ring (row y in slot y mod 4): three for the window, one more so the
input can write the next row while the window still reads. Row y may be written only once the
window has moved past row y-4's last use; in the RTL, the input may run at most two rows ahead
of the output row.

**Window.** For each output pixel the loader shifts one new column (3 values, read from the ring)
into a 3 x 3 window. Outside the frame it shifts in zeros (zero padding), so the edges need no
special case later. (The network is weak within 2 LR pixels of the sides, so the engine's
writer replaces its residual there with 0; see 78.10.)

**Compute.** A copy of the window goes to the multiply-accumulate part. It takes S steps a pixel;
each step multiplies K window values (one position, K channels) by their weights, for all COUT
outputs at once. So a layer has COUT * K multipliers and S = 9 * CIN / K steps:

| layer | in → out | K | multipliers | steps a pixel |
|---|---|---|---|---|
| 1 | 1 → 16 | 1 | 16 | 9 |
| 2 | 16 → 16 | 4 | 64 | 36 |
| 3 | 16 → 16 | 4 | 64 | 36 |
| 4 | 16 → 4 | 4 | 16 | 36 |

Layers 2-4 set the pace: 36 clocks a pixel, 19,200 pixels, ~705,000 clocks a frame = 14 ms =
**71 frames a second**. The weights sit in a small ROM addressed by the step (word s holds the K
weights of every output channel for that step; `rom_words()` in the model is the layout and
writes the `.hex` files). A 4-stage pipeline: read weights and window values, multiply, add the K
products of each output, accumulate (starting from the bias).

**Requant.** When a pixel's sums finish, they move to an output buffer, and a requantizer does RQ
channels a clock (one multiplier each; layer 1 needs RQ = 4 because it only has 9 steps).

**Why nothing stalls.** A pixel may start only while at most one older pixel is still waiting to
leave. Its sums finish S + 4 clocks later; by then (the RTL checks COUT/RQ + 3 <= S - 1 at
elaboration) the older pixel has left the requant buffer. So the pipeline never has to hold a
value mid-flight, which keeps it simple: back-pressure only stops pixels from *starting*.

Four of these in a row (`sr_engine.sv`) form the network: the engine reads the frame's luma
from a frame buffer, one byte a clock into layer 1, and writes the residual (two 9-bit values a
word) back next to it.

## 78.7 Three frame buffers

The input (Ethernet), the network and the screen all want a frame at once. As in the video
stabilizer (guide 75), there are three frame buffers, and their roles (being written, waiting,
being processed, done, being shown) come from `stab/rtl/vs_bufctl.sv`, reused unchanged. Its
k-induction proof (no two users ever share a buffer; frames reach the network and the screen in
order; the newest frame wins) still holds, because nothing about it changed.

Each buffer holds the frame's luma (19,200 bytes), chroma (4,800 x 16 bits) and the network's
residual (76,800 x 9 bits): about 112 KB, roughly 27 RAMB36 blocks per buffer and 81 of the
chip's 135 for all three.

## 78.8 The display: bicubic while the beam scans

The screen side (`sr_disp.sv`) prepares each 640-pixel VGA line during the previous one:

- a **vertical pass** reads 4 luma rows from the frame buffer (two read ports, 320 clocks) and
  writes the vertically filtered values into 4 small banks (so the horizontal pass can read 4
  neighbours in one clock), with the mirrored edge copies MATLAB uses;
- a **horizontal pass**, one output pixel a clock through an 8-stage pipeline, does the second
  filter, adds the residual (or not, for the comparison side), converts YCbCr to RGB (JFIF) and
  writes a line buffer;
- the VGA side reads the line buffer, each pixel twice (320 → 640), with a 2 x 2 ordered dither
  down to the board's 12-bit colour.

Layouts (SW15..14): network only, bicubic only, **split** (bicubic left of the divider, network
right, a white line between; BTNL/BTNR move it, BTNC centres it) and side by side at 1x. SW13
swaps bicubic for nearest (pixel doubling), SW12 shows the residual itself as grey (128 + 4r):
the detail the network adds, on its own.

## 78.9 Testing

| test | what it checks |
|---|---|
| `make -C sr model` | the model: bicubic vs MATLAB, convolution vs a loop, rounding, accumulators fit 26 bits on extreme pictures, ROM layout, hex files == parameters, layouts |
| `make -C sr units` | `sr_conv` alone against the model, 9 shapes (incl. odd K/RQ, a 2-pixel and a wide frame), random stalls on both sides |
| `make -C sr test` | `sr_core` (input, buffers, network, display): every residual the engine writes and every VGA pixel == model, for clips, all layouts and settings, faulty input (lost, reordered and late line pairs), slow input and overruns |
| `make -C sr board` | the whole board top with a simulated PC on the RMII Ethernet pins: frames, statistics replies, lost/bad/late datagrams, flooding, the divider buttons |
| `make -C formal sr_conv` | k-induction proof of `sr_conv`: output order and count, every pixel's window read only from rows already written and not yet overwritten, outputs held until taken; a 60-clock check from reset; covers |

The proof first ran on a 3 x 2 frame. It passed, and a planted bug (letting the input run three
rows ahead instead of two) also passed: with only two rows, the 4-row ring never wraps, so the
bug could never overwrite anything. On a 3 x 6 frame the planted bug fails, as it should, but so
did the *real* RTL: the property said "the input is at most 3 rows ahead of the row being read",
and the real design legally reaches row+4 *with nothing written to it yet*. The property was
wrong, not the RTL; the fix says "row r's slot is not reused until a byte of row r+4 is actually
written". Lesson: a proof on a design too small to exercise the interesting case proves little,
and planted bugs (`formal/mutate.py`, 6 for this block) are how you find out.

## 78.10 How much better than bicubic?

`make -C sr eval` (`sr/ml/evaluate.py`) scores the four test sets. The int8 row is the hardware:
the integers in `sr/mem/` through the bit-exact model the RTL matches.

| PSNR dB / SSIM (luma) | Set5 | Set14 | BSD100 | Urban100 |
|---|---|---|---|---|
| bicubic (MATLAB; the hardware's integer bicubic scores the same) | 33.64 / 0.9293 | 30.21 / 0.8682 | 29.55 / 0.8426 | 26.65 / 0.8406 |
| float network, 16 channels (no edge rule) | 36.14 / 0.9528 | 32.19 / 0.9046 | 31.14 / 0.8859 | 28.80 / 0.8954 |
| float network, 24 channels (not built, no edge rule) | 36.04 / 0.9535 | 32.20 / 0.9058 | 31.15 / 0.8872 | 28.93 / 0.8984 |
| **int8 network = the hardware** (bicubic on the outer 2 LR pixels) | **36.30 / 0.9521** | **32.24 / 0.9041** | **31.18 / 0.8854** | **28.79 / 0.8948** |
| gain over bicubic | **+2.66 dB** | **+2.03 dB** | **+1.63 dB** | **+2.14 dB** |
| pictures better than bicubic | 5 / 5 | 14 / 14 | 100 / 100 | 100 / 100 |
| smallest gain | +0.75 dB | +0.55 dB | +0.40 dB | +0.63 dB |
| 320 x 240 crops (board size): bicubic → int8 | 38.84 → 40.18 (1) | 29.56 → 31.77 (12) | 28.93 → 30.62 (100) | 25.98 → 28.13 (99) |

The network beats bicubic on every one of the 219 test pictures, by +1.6 to +2.7 dB on average.
Turning it into integers costs 0.01-0.04 dB (compared without the edge rule). 24 channels (1.6x the multipliers) would add
0.00-0.13 dB, so it isn't worth it here. For scale, the x2 numbers usually quoted for SRCNN
(the first CNN upscaler, ~57,000 weights) are 36.66 / 32.45 / 31.36 / 29.50: this network, with
about a tenth of the weights, is 0.2-0.7 dB behind it. The smallest gains
are on fine, aliased texture (the tablecloth in Set14's barbara, +0.19 dB on its centre crop):
once a pattern has folded into a different one in the small picture, no upscaler can unfold it.

**Frame edges.** Near the frame's sides the network sees mostly zero padding, and training never
scored those pixels (`train.py` leaves 8 HR pixels of each patch's edge out of the loss). The
review found it worse than bicubic there: on Set5 the outermost HR ring was 6 dB worse, and
rings 0-3 were worse on all four sets, then better from ring 4 in. So the engine writes a zero
residual for the outer `EDGE` = 2 LR pixels on every side (4 HR pixels): the picture is plain
bicubic there. That raised the scorecard by 0.0-0.2 dB and removed a visible frame on the screen.

## 78.11 Try it

Simulation needs Verilator, Python 3 with numpy and Pillow; the formal proof needs `formal/setup.sh`.
Training and the scorecard need PyTorch and the datasets (`sr/ml/fetch.sh`).

```
make -C sr model units test board      # ~10 min
make -C formal sr_conv
make -C sr eval                        # the table above (needs the datasets)
```

On the board (Vivado `sr/scripts/build.tcl`; see `sr/README.md`): connect the board to the PC's
Ethernet port, set the PC's address to 192.168.7.1/24 (the board is 192.168.7.10), and

```
python3 sr/host/sr_send.py --image photo.jpg        # one picture, shown until the next
python3 sr/host/sr_send.py clip.mp4 --fps 30 --loop # a video (needs ffmpeg)
python3 sr/host/sr_send.py --stats                  # the board's counters
```

Put SW15..14 to 10 (split) and move the divider with BTNL/BTNR across a face or some text.
