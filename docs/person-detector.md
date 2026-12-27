# Person detector (the BIG build)

The same SoC, with a bigger accelerator configuration, finds people in 160x120 colour video
and draws boxes around them. The digit build is unchanged: everything new is behind
the `BIG` parameter and a separate board top, `board/nexys_a7_det_top.sv`.

```sh
python host/detect_cam.py                 # webcam -> board over USB-UART (4 Mbaud), boxes in a window
python host/detect_cam.py check -n 100    # COCO frames, every grid checked bit-exact vs the integer model
python host/detect_cam.py --video clip.mp4 --record --compare   # keep a run to review (below)
python host/detect_cam.py phy             # read the Ethernet PHY over MDIO
python host/detect_cam.py --eth 192.168.7.2   # the same over Ethernet, once a cable is plugged in
```

## Recording and reviewing what the board did

```sh
python host/detect_cam.py --video clip.mp4 --record --compare     # or --images DIR, or the webcam
python host/detect_cam.py review build/runs/<time>
```

`--record` keeps a run folder (default `build/runs/<time>`, or `--record DIR`):

| file | |
|---|---|
| `boxes.mp4` | the video as the network saw it (centre 4:3 crop), the board's boxes in green with scores |
| `log.jsonl` | one line per frame: boxes `[score, x0, y0, x1, y1]` in units of the frame, round trip and board time |
| `summary.json` | frames, skipped frames, mean round trip and board time, link, confidence threshold |
| `frames.bin` | with `--keep-frames`: the exact 57,600 byte frames sent, to replay through `ml/det_export.py run_int` |

`--compare` also runs the integer model on every frame on the PC: its boxes are drawn thin red
under the board's green ones, each log line gets `ref_boxes` and `mismatch_bytes` (how many of
the 400 grid bytes differ), and the summary counts frames that differed. Expect 0: the board
matched on every frame tested so far. It slows the PC side to about 5 fps.

`--compare-float` runs the float PyTorch model (`--float-model`, default
`J:/cnn_soc/det_float_v2.pt`) on the GPU on the same frame, drawn thin blue and logged as
loat_boxes. On COCO val the float model scores AP50 0.316 against the board's 0.308; at
confidence 0.4, 93% of the float model's boxes have a board box at IoU >= 0.5 (mean IoU 0.89).

`review` steps through a run: space plays or pauses, A/D or the arrow keys step a frame, P jumps
to the next frame with people, M to the next one that differed from the integer model, Q quits.
A panel under the frame lists its boxes and timing.

What comes back from the board is the 400-byte grid, not pixels. The frame it ran on is
already pinned down: the UART path rejects a frame whose checksum doesn't match, and Ethernet
drops packets with a bad FCS. So `--keep-frames` and `--compare` together are a complete record.
Echoing the 57.6 KB frame back would double the time on the USB link for no new information.

Build and program (needs no RISC-V toolchain: `fw/hex/detect.hex` and `mem/det/` are committed):

```sh
vivado -mode batch -source scripts/build.tcl -tclargs -prog detect -top nexys_a7_det_top -mem mem/det -effort ExtraPostPlacementOpt
vivado -mode batch -source scripts/program.tcl -tclargs build/detect/nexys_a7_detect.bit
```

`-effort <place directive>` turns on Explore/AggressiveExplore for the other steps. The default
flow misses 100 MHz on this build by a few tenths of a ns, so use it.

## The network

A plain CNN: eight 3x3 convs with zero padding (four of them stride 2), BN folded, ReLU, int8
throughout, 247k weights, 49M MACs per frame. The output is an 8x10 grid, one box per 16x16
cell: objectness, centre x, y (in the cell), width, height. `ml/det_netdef.py` decodes it and
does NMS on the PC. Trained on COCO 2017 people (`ml/det_prep.py`, `det_train.py`, ~1 h on an
RTX 3070), quantized like the digit model (`det_quant.py`), exported by `det_export.py`.

| integer model, COCO val 2017 (5000 images) | AP50 |
|---|---|
| every person | 0.31 |
| people at least 1/8 of the frame tall | 0.51 |
| at least 1/4 | 0.65 |
| at least 1/2 | 0.76 |

At the default confidence of 0.4 it finds about 60% of people a quarter of the frame tall or more,
and most of its boxes are right; at 0.5, precision is 0.83 and recall 0.51 (`ml/det_eval.py`).
People only a few pixels tall at 160x120 are mostly missed, and crowds merge, since each cell
has one box. Quantization costs 0.008 AP50.

## Hardware

| | digit build | BIG |
|---|---|---|
| act buffers | 2 x 8 KB, 8 banks | 2 x 64 KB, 16 banks |
| weight buffer | 8 KB | 256 KB |
| bias RAM | 64 entries | 512 |
| conv modes | stride 1, no padding | + MODE[3] stride 2, MODE[4] zero padding of 1 (3x3) |
| PE array | 8x8 | 8x16 (`COLS`, must match `ml/det_netdef.py COLS`) |
| image source | 78 KB ROM | 57.6 KB frame RAM + 100 Mbit Ethernet MAC (`rtl/video_eth.sv`) |

Stride 2 is why the act buffers have 16 banks: the 8 output columns of a tile read 16
consecutive input bytes. Padding is a per-lane mask computed with each read, so padded rows
and columns feed zeros without being stored. The array is 8 rows (8 output columns of the
image, fixed by the act buffers) by `COLS` kernels. Wider is like more accelerators that share
the activation stream and split each layer's output channels, with the same weight storage
in wider words, so it costs logic, not BRAM. It folds any layer into tiles, so a bigger model
just costs frame rate. Weight memory caps model size.

**Weights in DDR2** (`WMEM=1`, the default for `-prog detect`; `docs/learn/22-weights-in-ddr2.md`).
The 256 KB of weights now live in the board's 128 MB DDR2 behind the Xilinx MIG, and a 32 KB ring
(`rtl/accel/wcache.sv`) streams them on chip ahead of the engine: +55 cycles a frame (0.004%),
and the weights' 64 block RAMs are free (the ring takes 8). DDR2 is empty at power-up, so
after programming run `python host/load_weights.py` (LED14 until then; the script ends with
the golden self-test, `T`). `scripts/build.tcl -wmem 0` builds the block-RAM version.

The BIG memories also register their bus reads, since the BRAMs are spread across a nearly
full device. They ack a read on the second cycle (one wait state) and the core's MEM stage
waits for it, so firmware reads them like any other memory. (Until the core had wait states,
these reads came one access late and firmware read everything twice.)

| Vivado 2023.2, 100 MHz | 8x8 (`-effort ExtraPostPlacementOpt`) | 8x16 (`-effort ExtraTimingOpt`) |
|---|---|---|
| WNS / WHS | +0.072 / +0.041 ns | +0.128 / +0.036 ns |
| LUTs | 13.7k | 20.1k |
| FFs | 9.6k | 13.1k |
| BRAM tiles | 123 of 135 | 123 of 135 |
| DSPs | 43 | 43 (synthesis put the other multipliers in LUTs) |
| board time per frame (measured) | 11.9 ms | 7.0 ms |

## Frame rate

| | per frame |
|---|---|
| accelerator, all 8 layers | 1.08 M cycles at 8x8, 0.59 M at 8x16 |
| firmware (copy frame, report) | ~0.1 M cycles |
| USB-UART at 4 Mbaud, 57.6 KB | 144 ms, so 6 fps measured end to end |
| Ethernet at 100 Mbit | ~5 ms on the wire; with 8x16 about 140 fps of compute, so the wire limits |

## Protocols (`fw/detect.c`)

UART: `P` -> `p` `DET1`. `F` + 57600 bytes + sum8 -> `R` + 400 grid bytes + cycles, or `E`
code. `M` + reg -> `m` + PHY register (u16). Pixels are `pixel >> 1`, planar R, G, B.
`W` + word (u16) + n (u16) -> `+`, then n x 16 weight bytes + sum8 -> `w` (DDR2 build;
`host/load_weights.py`). `T` -> `t` + ok + cycles: run the golden self-test again.

Ethernet: the board is 192.168.7.2 (MAC 02:4a:46:50:55:01) and answers ARP. Video is UDP to
port 5005: `VF`, frame id (u16), byte offset (u32), pixels; `host/detect_cam.py` sends 1400
byte chunks. When every byte of an id has arrived in packets with a good FCS, the board runs
the frame and sends `R` + grid + cycles back to the sender's address and port.

Board: 7-seg digits 7-4 frames so far, digit 0 cells that see a person. LEDs 9-0 light for
grid columns that see someone, 12 UART, 13 Ethernet. LED15 at power-up: the golden frame in
the frame RAM went through every layer and matched the integer model (LED14: it didn't). The
reset button keeps the power-up result: by then the frame RAM may hold a video frame instead.

## Verification

- `make -C dv accel_big`: random layers with stride and padding, the memory limits, the new
  rejections, and the late-read rule, against `intmodel.py`
- `make -C dv video_eth`: a bit-level RMII model, whole frames, bad FCS, CRS_DV toggling,
  ARP held in the RX RAM, TX framing/padding/FCS, TX looped into RX
- `make -C dv det_soc`: the whole SoC running `fw/detect.c`: ARP, then a frame over RMII and a
  UDP reply whose grid matches the integer model exactly
- `make run PROG=detect`: the golden frame through every layer, checksums vs the integer model
- `python scripts/sys_test.py detect` (after `make sim PROG=detect`): system tests, the real
  firmware in the SoC model with the host's own link code (`detect_cam.py`) on the other end,
  UART over TCP and a PC on the RMII pins bridged to UDP (`sim/tb_soc.cpp` `+tcp` `+udp`).
  Frames over both links bit-exact, a 20-frame Ethernet stream, ARP, every UART error reply,
  lost and corrupt packets, a broadcast arriving right after a frame, both links at once, an
  overrun, resets in the middle of a frame on either link, the 7-seg and LEDs, and
  `detect_cam.py check` and `--record --compare` against the model. `sys_test.py infer` does
  the digit demo: the buttons and display, UART mode, `test_draw_digit.py`, `cnn_host.py`. On
  Windows it starts the model through WSL; it runs at about 1 MHz, so it takes ~10 minutes
- 14 of 14 injected bugs (stride, padding, latency, banking, FCS, framing) are caught
- On the board, 100 COCO frames over the UART all matched the integer model bit for bit

## Ethernet bring-up (not yet tried on a cable)

The PHY answers on MDIO at address 1 (ID 0007 c0f1), so its pins and 50 MHz clock are right.
To try it: cable from the board to the PC, set the PC's adapter to 192.168.7.1 / 255.255.255.0,
run `python host/detect_cam.py phy` (status should say link up), then `--eth 192.168.7.2`.
The RMII pins go through IOB flops and aren't constrained against the forwarded clock
(`constraints/nexys_a7_eth.xdc`). If frames show up as bad FCS (`COUNT` register), that's the
first place to look.
