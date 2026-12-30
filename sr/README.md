# Neural-network video upscaler

The PC sends 160 x 120 video to the Nexys A7 over Ethernet. A small int8 convolutional network,
run in RTL, enlarges each frame 2x (320 x 240) and sharpens it, and the VGA monitor shows it at
640 x 480, next to plain bicubic interpolation on a split screen. No CPU: four streaming
convolution stages, ~160 multipliers, 50 MHz, ~71 frames/s. Beginner's guide:
[docs/learn/78-video-upscaler.md](../docs/learn/78-video-upscaler.md).

```
 Ethernet ─► vs_udp ─► sr_in ─► 3 frame buffers (sr_fbuf; roles from stab's proven vs_bufctl)
 (UDP 28400)                       │  LR Y, LR CbCr, residual          ▲            │
                                   ▼                                   │            ▼
                    sr_engine: conv 1→16 ─ 16→16 ─ 16→16 ─ 16→4 ───────┘   sr_disp: bicubic (V, H)
                    (sr_conv x4, streaming, residual at 2x by pixel shuffle)     + residual, YCbCr→RGB,
                                                                                 split screen ─► VGA
```

## The network

Luma only: four 3 x 3 convolutions (1→16→16→16→4, ReLU between) at 160 x 120; the 4 outputs of
each pixel are its 2 x 2 output pixels (pixel shuffle); the output is clamp(bicubic + residual).
5,328 multiply-adds per input pixel, 5,380 weights. int8 weights (per-channel scales), uint8
activations, 26-bit accumulators, 16-bit requant multipliers and a shift per layer. The bicubic is
MATLAB's `imresize` as integers (taps -3, 29, 111, -9 over 128, mirrored edges). Chroma: 4x
bilinear. `sr/model/sr_model.py` is the bit-exact specification.

Training (`sr/ml/`): T91 + BSD200 pictures (every 10th held out for validation; every choice was
made on validation), Charbonnier loss, then quantization-aware fine-tuning of the int8 network.
The test sets (Set5, Set14, BSD100, Urban100, MATLAB-made inputs) chose nothing.

## Results on unseen pictures (`make eval`)

None of these pictures were used for training or for any choice. Demo pictures (screen
captures from the bit-exact model, and 4x zooms) are made by `sr/ml/demo.py`.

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

## The hardware

| block | what |
|---|---|
| `sr_conv` | one layer: 4-row ring buffer, sliding 3 x 3 window, S = 9 * CIN / K steps a pixel on COUT * K multipliers, 4-stage pipeline, serial requant; never stalls mid-pipeline (a pixel starts only when the one before can leave in time) |
| `sr_engine` | four `sr_conv` (K = 1, 4, 4, 4): reads LR luma from a frame buffer, writes the residual (two 9-bit values a word) back; ~705k clocks a frame |
| `sr_fbuf` | 3 buffers x (LR Y 19,200 B, chroma 4,800 x 16, residual 38,400 x 18) |
| `sr_in` | UDP line pairs (2 luma rows + 1 chroma row, 480 B) into the written buffer; lost/late counts |
| `sr_disp` | per VGA line: vertical bicubic pass (4 banks), horizontal pass 1 px/clock, residual add, JFIF colour, line buffer, 2x2 dither |
| `sr_core` | the above + `stab/rtl/vs_bufctl.sv` (newest frame wins) |
| `board/nexys_a7_sr_top.sv` | netstack + `stab/rtl/vs_udp.sv` (parameterized port/magic/size) + switches, buttons, 7-segment |

## Board controls

| control | does |
|---|---|
| SW15..14 | layout: 00 network, 01 bicubic, 10 split (bicubic left, network right), 11 side by side at 1x |
| SW13 | the comparison is nearest (pixel doubling) instead of bicubic |
| SW12 | show the residual as grey (128 + 4r) instead of the network's picture |
| SW11..10 | 7-segment: frames processed/shown, lost/dropped, clocks per frame, frames/s |
| SW7..0 | last octet of the IP address (0 = 192.168.7.10) |
| BTNL / BTNR / BTNC | move the split divider left / right / centre |
| LEDs | 15..8 IP octet; busy, pairs lost, frame processed, tx, rx |

## Protocol

UDP 28400, one datagram per line pair: `'S' 'R' flags pair frame_hi frame_lo` then luma rows 2p
and 2p+1 (160 B each) and chroma row p as 80 (Cb, Cr) pairs. flags bit 0 = new stream. UDP 28401:
`'Q'` → `'S' 'R' 'R'` + 18 big-endian 32-bit counters (`host/sr_send.py --stats` prints them).

## Build and test

```
make -C sr model     # the model on its own (~10 s)
make -C sr units     # sr_conv vs model, 9 shapes, random stalls (~2 min)
make -C sr test      # sr_core: residuals + every VGA pixel == model, settings, faulty input (~4 min)
make -C sr board     # whole board top, simulated PC on the RMII pins (~3 min)
make -C formal sr_conv   # k-induction proof of the conv stage (~1 min)
make -C sr eval      # the scorecard (needs sr/ml/fetch.sh datasets)
make -C sr lint est  # Verilator lint; open-source size/timing estimate (study/timing tools)
```

Retraining: `sr/ml/fetch.sh`, `python3 train.py --seed 2 --out build/h_c16s2.pt`, then
`python3 quantize.py --float build/h_c16s2.pt` (writes `sr/mem/`).

## On the board

Vivado: `cd sr && vivado -mode batch -nojournal -log build/vivado.log -source scripts/build.tcl`
→ `sr/build/nexys_a7_sr.bit`. PC on the board's Ethernet port at 192.168.7.1/24:

```
python3 sr/host/sr_send.py --image photo.jpg
python3 sr/host/sr_send.py clip.mp4 --fps 30 --loop
python3 sr/host/sr_send.py --stats
```

Open-source estimate (`make est`, Yosys, which runs ~20% high on LUTs): ~16.4k LUT, 19.6k FF,
202 DSP48 (of 240), 92 RAMB36 + 7 RAMB18 (of 135), worst path ~11.8 ns estimated (Ethernet
stack; the network's worst ~10.3 ns) against the 20 ns clock.

Vivado 2023.2 (f046f46): 50 MHz met, WNS +3.197 ns (RMII input), worst internal +5.929 ns (frame buffer -> display bank), WHS +0.023 ns, 24,199 LUT, 21,287 FF, 106.5 BRAM tiles, 12 DSP. Vivado
builds the 8-bit multipliers from LUTs, not DSP48s, so it uses 12 DSPs where the estimate said
202, and more LUTs. Board: not run yet (testplan SR-08).
