# JFPU-CNN-SOC

A small CNN inference accelerator on the [`jfpu_riscv`](https://github.com/JFong21/jfpu_riscv)
RV32I core, for the Nexys A7-100T. Iteration 1 classifies 100 MNIST test images
held in a ROM and shows the result on the 7-segment display.

The CPU only orchestrates. It copies an image into an activation buffer, writes a
per-layer descriptor, starts the accelerator, polls DONE, and does max-pooling and
argmax in firmware. The accelerator runs every conv and FC layer on an 8x8
output-stationary systolic array, reading and writing its own on-chip buffers.

Hardware, RTL simulation and the Python integer model (`ml/intmodel.py`) agree bit
for bit, image by image.

```
 jfpu_riscv ──Wishbone──┬── GPIO / 7-seg / cycle counter     0x1000_0000
                        ├── accel CSRs ─► sequencer + AGU    0x1100_0000
                        ├── act buf 0 / 1 (8 KB, 8 banks)    0x1200_0000 / 0x1300_0000
                        ├── weight buf (1024 x 64)           0x1400_0000
                        ├── image ROM (100 x 784 B)          0x1500_0000
                        ├── bias RAM (64 x int32)            0x1600_0000
                        └── default slave: 0xDEAD_BEEF       anything else
          engine: act(64b) + weight(64b) ─► 8x8 PEs ─► 8x requant+ReLU ─► other act buf / SCORE
```

## Layout

| path | |
|---|---|
| `ip/riscv-core` | the core, a submodule pinned to a tag. Never edited here |
| `rtl/` | `soc_top`, the bus, GPIO, image ROM, `tdp_ram`, bus SVAs (`wb_checker`) |
| `rtl/accel/` | `accel_top` (CSRs + memories), `accel_engine` (sequencer/AGU, drain, writeback), `pe_array`, `pe`, `requant`, `act_buf` |
| `board/`, `constraints/` | Nexys A7 top (clock, reset sync, pins) and XDC |
| `fw/` | `count` (M0), `memtest` (M2), `infer` (iteration 1), `swbase` (software baseline), `link.ld` for 16 KiB |
| `ml/` | `train.py`, `quantize.py`, `intmodel.py` (the spec of truth), `export.py`, `netdef.py` |
| `mem/` | generated: `weights.hex`, `bias.hex`, `images.hex`, `labels.hex` |
| `golden/` | generated: per-image scores and predictions, per-layer dumps for the first 10 images |
| `sim/` | Verilator testbench for the whole SoC running real firmware |
| `dv/` | cocotb unit tests: PE, array, act buf, requant, accel top |
| `scripts/` | Vivado `build.tcl` and `program.tcl` |

## Running it

Needs Verilator 5.020+, `riscv64-unknown-elf-gcc`, Python with numpy and cocotb 1.9.2
(`torch` and `torchvision` only to retrain).

```sh
git clone --recursive <this repo>
make test                    # count, memtest and infer in the SoC model, then every cocotb test
make run PROG=infer          # 100 images through the SoC model, compared with the integer model
make -C dv accel N_IMAGES=10 N_SHAPES=100 SEED=1
make ml                      # retrain, requantize, re-export (rewrites mem/, golden/, fw/*.h)
```

Board (Vivado 2023.2, non-project):

```sh
make fw
vivado -mode batch -source scripts/build.tcl -tclargs -prog infer -clk_mhz 100   # uses fw/hex/infer.hex
vivado -mode batch -source scripts/program.tcl -tclargs build/infer/nexys_a7_infer.bit
```

`-clk_mhz 50` puts an MMCM in front if 100 MHz doesn't close.

Vivado 2023.2 crashes inside timing-driven synthesis of this design, so `build.tcl`
synthesizes without the XDC and applies it for place and route (see the comment
there). At 100 MHz: WNS +0.214 ns, WHS +0.056 ns. 12,259 LUTs, 7,601 FFs, 48 BRAM
tiles, 43 DSPs (the accelerator is 10,040 LUTs and all 43 DSPs).

## The network and the numbers

conv 3x3x1x8 + ReLU, maxpool, conv 3x3x8x16 + ReLU, maxpool, FC 400 -> 10, no padding.
int8 activations and weights, int32 bias and accumulators, per-layer requant
`y = clamp((acc * M + 2^(S-1)) >>> S)`. FC runs as a 5x5x16 conv with a 1x1 output,
so the AGU has no FC mode.

| | accuracy (10k test images) |
|---|---|
| float model | 98.41% |
| integer model | 98.38% |

The input is `pixel >> 1` (0..127), and the float model is trained on exactly that
divided by 128, so input quantization loses nothing.

### Cycles (SoC simulation, same at any clock)

| | accelerated (`fw/infer.c`) | software only (`fw/swbase.c`) | speedup |
|---|---|---|---|
| conv1 | 3,659 | 6,718,781 | 1836x |
| conv2 | 4,340 | 13,047,645 | 3006x |
| fc | 880 | 300,910 | 342x |
| conv + fc layers | 8,879 | 20,067,336 | 2260x |
| whole image (copy, layers, both pools, argmax) | ~74,000 | ~20,134,000 | ~272x |

At 100 MHz that's about 0.74 ms per image against 201 ms. The accelerated numbers
are `RUN_CYCLES` per layer, constant for every image. The software baseline computes
the same integer network on the core (and matches the integer model exactly), with
strength-reduced address math and an 8-bit shift-add multiply, since there's no M
extension. With libgcc's `__mulsi3` instead (`-DLIBGCC_MUL`) it's 38.8M cycles.

On the accelerated path, the firmware's max-pooling over the bus is now about 64k of
the 74k cycles, so pooling (word-wide reads, or hardware pooling) is the next thing
to speed up.

## Board UI (`fw/infer.c`)

- 7-seg: digits 7-6 image index, 5 prediction, 4 true label, 2-0 running correct count
- LEDs 9-0 one-hot prediction, 13 prediction == label, 15 scores match the integer
  model exactly (14 if they don't)
- BTNC next image. BTNU runs all 100 and shows `A`, correct count, mismatch count
- BTND diagnostics: per-layer checksums of image 0 vs the golden dump (`d1A9 600d`)
- SW0 shows the last inference's cycle count. SW15 is the simulation batch mode

## Differences from the spec

- GPIO has two extra registers: `0x18 SCRATCH` (the simulation testbench ends the run
  when firmware writes it) and `0x1C CONSOLE` (a byte the testbench prints). Both are
  harmless on the board.
- A rejected descriptor sets ERR **together with** DONE, so a DONE poll still ends.
- For the one cycle START is in flight, STATUS already reads BUSY and not DONE, so a
  poll right behind the START write can't see the previous run's DONE.
- Extra ERR checks: input over 8 KB, bias past entry 64, zero sizes, raw mode with
  C_out > 16.
- `fw/model_params.h` also carries labels, golden predictions and checksums, and
  `fw/golden_scores.h` the integer model's scores, so the board checks scores exactly,
  not just predictions.
