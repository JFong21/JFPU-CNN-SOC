# 0. The whole system, end to end

Before diving into any one part, follow **one video frame** all the way through the
system: from your webcam, into the FPGA, through the RISC-V CPU and the accelerator,
and back to boxes on your screen. Every step names the file that does it and the guide
that explains it.

```
 ┌──────────────────────── PC ────────────────────────┐        ┌──────────────────────── Nexys A7 (FPGA) ─────────────────────────────┐
 │                                                    │        │                                                                      │
 │  webcam ─► detect_cam.py                           │        │   UART RX ─► (CPU copies bytes) ─┐                                   │
 │            crop 4:3, resize 160x120, RGB planar,   │ USB    │                                  ├─► FRAME RAM (57,600 B)            │
 │            >> 1  (57,600 bytes)                    │ serial │   Ethernet RX ─► video_eth  ─────┘   (0x1500_0000)                   │
 │            ─► 'F' + frame + sum8 ────────────────────────────►   (hardware writes pixels)               │                         │
 │               or 42 UDP packets "VF" ──────────────────────────►                                        │ CPU copies             │
 │                                                    │ or     │                                          ▼                         │
 │                                                    │ RJ45   │   rv32i_core runs fw/detect.c:       ACT BUF 0                      │
 │                                                    │        │     for each of 8 layers:            ▲     │                        │
 │                                                    │        │       write descriptor (7 CSRs)      │     ▼  accelerator:          │
 │                                                    │        │       START, poll DONE ──────────────┼─ 8x8 PE array, requant       │
 │                                                    │        │                                      │     │                        │
 │                                                    │        │                                    ACT BUF 1  (ping-pong)         │
 │                                                    │        │   grid (400 B) in ACT BUF 0                                        │
 │  decode: sigmoid, boxes, NMS ◄── 'R' + grid ◄──────────────────  CPU sends it: UART TX, or builds a UDP reply in TX RAM          │
 │  draw green boxes, show / record                   │        │   LEDs and 7-seg show which grid columns see people                 │
 └────────────────────────────────────────────────────┘        └──────────────────────────────────────────────────────────────────────┘
```

---

## Step 1: the PC prepares the frame (about 2 ms)

`host/detect_cam.py`, `to_frame()`:

1. OpenCV grabs a webcam frame, for example 640x480 BGR.
2. **Centre-crop to 4:3** and **resize to 160x120** with area averaging. The network only ever
   saw 160x120 (guide 9).
3. **BGR → RGB**, then **transpose to planar**: all 19,200 R bytes, then all G, then all B. This is
   the `[C][H][W]` layout the accelerator reads (guide 1.2).
4. **`>> 1`**: 0..255 becomes 0..127, the int8 the network was trained on (guide 2.3).

That's 3 × 120 × 160 = **57,600 bytes**.

## Step 2: across the wire (144 ms over USB, about 5 ms over Ethernet)

**Over the USB UART** (`UartLink.infer`): the PC writes `'F'`, the 57,600 bytes and a 1-byte
checksum at 4 Mbaud. Each byte is 10 bits on the wire, so that's 144 ms. The FTDI chip on the board
turns USB back into a serial line into FPGA pin C4 (guide 8).

**Over Ethernet** (`UdpLink.infer`): the PC splits the frame into 42 UDP packets
(`"VF"`, frame id, byte offset, up to 1400 pixels) to 192.168.7.2 port 5005. The board's LAN8720
PHY turns the cable signal into 2-bit RMII nibbles at 50 MHz (guide 6.5).

## Step 3: into the frame RAM

**UART path** (CPU-driven, `fw/detect.c` `uart_poll`):

- `rtl/uart.sv` samples each bit mid-way, assembles the bytes, and queues them in a 64-byte RX FIFO.
- The CPU polls `UART_STATUS`, pops each byte from `UART_DATA`, adds it to a running sum, and
  stores it to the frame RAM at `0x1500_0000 + i`. Each of those is a `lw`/`sb` that leaves the core's
  MEM stage as a one-cycle Wishbone request through `soc_bus` (guides 5.5, 6.2).
- At the end, it checks the checksum and the overrun flag. On a mismatch it replies `E` + code and stops.

**Ethernet path** (hardware-driven, `rtl/video_eth.sv`):

- `eth_rx` checks each header byte as it arrives: IPv4, UDP, port 5005, `"VF"`. It writes the pixels
  **directly** into the frame RAM at the packet's offset. The CPU isn't involved.
- It checks the CRC-32 (FCS) of each packet. When good packets have delivered all 57,600 bytes of one
  frame id, it sets FRAME_READY. The CPU sees that in `eth_poll()`.

## Step 4: the CPU sets up the accelerator (about 0.1 M cycles)

`infer_frame()` in `fw/detect.c`:

```c
for (i = 0; i < FRAME_BYTES/4; i++) d[i] = rd32(s + i);    // frame RAM → act buf 0, word by word
```

That's 14,400 word copies over the bus; each read waits one extra cycle because the BIG
memories register their read data (guide 4.5).

## Step 5: eight layers on the accelerator (1.08 M cycles = 10.8 ms)

```c
for (l = 0; l < N_LAYERS; l++) run_layer(&layers[l]);
```

For each layer, `run_layer()` (`fw/accel.h`) writes 7 CSRs (shape, kernel, MODE, W_BASE, B_BASE,
M, S) with values generated by `ml/det_export.py`, then writes START and polls STATUS until DONE
(guide 4.7).

Inside the accelerator (`rtl/accel/accel_engine.sv`, guide 4.8):

- the sequencer folds the layer into 8x8 tiles: 8 neighbouring output pixels × 8 output channels
- each cycle, the AGU reads 8 (or, with stride 2, 16) activation bytes and one 64-bit weight word
- 64 PEs each do one multiply-accumulate, a systolic wavefront (guide 3)
- after K = C·3·3 cycles, 8 requant units turn the int32 sums into int8 + ReLU
- masked writes put the outputs into the *other* activation buffer, already in `[C][H][W]` order

`MODE` alternates which buffer is input and which is output (ping-pong), so the CPU never moves
data between layers. After the 8th layer (the head), the **8×10×5 grid** is in act buf 0.

## Step 6: the result goes back to the PC

**UART:** the CPU sends `'R'`, the 400 grid bytes (read with `rd8`) and the cycle count, through the
TX FIFO. That takes about 1 ms at 4 Mbaud.

**Ethernet:** `reply_frame()` builds a UDP packet in the TX RAM. It copies the PC's MAC, IP and port
from the request's headers (still in the RX RAM), fills in our own addresses, computes the IPv4
header checksum, appends `'R'` + grid + cycles, and writes TX_LEN. `eth_tx` adds the preamble,
padding and FCS, and sends it.

The board also lights LEDs 0-9 for grid columns that see a person, and shows the frame count on the
7-seg (`show()`).

## Step 7: the PC turns 400 bytes into boxes

`nd.decode()` (`ml/det_netdef.py`, guide 9):

1. Multiply by the head's scale `s_out` (from `mem/det/meta.json`) to get real values.
2. Objectness = sigmoid, and keep cells ≥ 0.4.
3. Each kept cell gives a box: centre from its offsets, size from `sigmoid²`.
4. NMS removes duplicates.

`detect_cam.py` draws the boxes in green, shows the fps and the on-board ms, and with `--record`
saves the video, a per-frame log, and (with `--compare`) the integer model's boxes and a byte-level
mismatch count for every frame. `detect_cam.py review` replays a run (guide 8.6).

## The time budget of one frame over UART

| step | time |
|---|---:|
| PC prepare | ~2 ms |
| UART to the board | 144 ms |
| frame RAM → act buf 0 | ~1 ms |
| 8 layers | 10.8 ms |
| grid back | ~1 ms |
| decode + draw | a few ms |
| **total** | **~160 ms, so 6 fps** |

Over Ethernet, the wire drops to about 5 ms and the 10.8 ms of compute becomes the limit, so about
50 fps is possible.

---

## And the digit build, for comparison

The same SoC with `BIG=0` (`board/nexys_a7_top.sv`). The image comes from the ROM, or 784 bytes over
the UART from `draw_digit.py`. The CPU copies it to act buf 0, the accelerator runs conv1, the CPU
max-pools, the accelerator runs conv2, the CPU pools again, the accelerator runs the FC in raw mode
into `SCORE[0..9]`, and the CPU picks the argmax. The answer goes to the 7-seg, the LEDs and back
over the UART (guide 7.4). That's about 74k cycles, of which pooling is about 64k.

---

## A reading path through the whole system

If you want to study everything, read the guides in this order. Each builds on the one before.

| # | guide | you'll learn |
|---|---|---|
| 0 | this page | the whole flow |
| 1 | [CNN basics](01-cnn-basics.md) | what the network computes |
| 2 | [int8 quantization](02-int8-quantization.md) | why the hardware uses integers, and how they stay exact |
| 3 | [Convolution on a MAC array](03-conv-on-a-mac-array.md) | why an 8x8 array runs any kernel; tiling, skew, cycle counts |
| 4 | [The accelerator RTL](04-accelerator-rtl.md) | every accelerator module, the CSRs, the memories |
| 5 | [The RV32I core](05-rv32i-core.md) | the 5-stage pipeline, hazards, memories, the bus port |
| 6 | [SoC bus and peripherals](06-soc-bus-and-peripherals.md) | address map, interconnect, GPIO, UART, Ethernet MAC, clocks, reset |
| 7 | [Firmware](07-firmware.md) | how C becomes part of the bitstream; infer.c, detect.c |
| 8 | [Host tools and protocols](08-host-tools-and-protocols.md) | the PC side, the wire formats, recording and review |
| 9 | [The person detector](09-person-detector.md) | grid output, decoding, NMS, AP50 |
| 10 | [Training and data](10-training-and-data.md) | MNIST and COCO, the training loop, export |
| 11 | [Vivado and timing closure](11-vivado-and-timing.md) | the build flow; reading the real worst path |
| 12 | [Verification](12-verification.md) | cocotb, pyuvm, coverage, mutation testing |
| 13 | [Hands-on labs](13-labs.md) | exercises, from Python-only to timing fixes |

If you're short on time and want the hardware first, read 0 → 5 → 6 → 7 → 4 → 3 → 11. For the ML
side first, read 0 → 1 → 2 → 9 → 10 → 3.
