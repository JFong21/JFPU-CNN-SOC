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
                        ├── UART, 1 Mbaud 8N1 (USB port)     0x1700_0000
                        └── default slave: 0xDEAD_BEEF       anything else
          engine: act(64b) + weight(64b) ─► 8x8 PEs ─► 8x requant+ReLU ─► other act buf / SCORE
```

## Layout

| path | |
|---|---|
| `ip/riscv-core` | the core, a submodule pinned to a tag. Never edited here |
| `rtl/` | `soc_top` (core + `soc_fabric`), `soc_fabric` (the bus and every slave), GPIO, image ROM, UART, `tdp_ram`, bus SVAs (`wb_checker`) |
| `rtl/accel/` | `accel_top` (CSRs + memories), `accel_engine` (sequencer/AGU, drain, writeback), `pe_array`, `pe`, `requant`, `act_buf` |
| `board/`, `constraints/` | Nexys A7 top (clock, reset sync, pins) and XDC |
| `fw/` | `count` (M0), `memtest` (M2), `infer` (iteration 1), `swbase` (software baseline), `systest` (SoC system test), `link.ld` for 16 KiB |
| `ml/` | `train.py`, `quantize.py`, `intmodel.py` (the spec of truth), `export.py`, `netdef.py` |
| `mem/` | generated: `weights.hex`, `bias.hex`, `images.hex`, `labels.hex` |
| `golden/` | generated: per-image scores and predictions, per-layer dumps for the first 10 images |
| `sim/` | Verilator testbench for the whole SoC running real firmware |
| `dv/` | cocotb block tests (PE, array, act buf, requant, UART, GPIO, ROM, bus, accel), the `soc_fabric` pyuvm integration env, coverage and mutation scripts. Status in `dv/COVERAGE.md` |
| `host/` | `draw_digit.py`: draw a digit, the board classifies it. `cnn_host.py`: send images from a PC over the UART and check the scores |
| `scripts/` | Vivado `build.tcl` and `program.tcl`, `uart_sim.py` |

## Running it

Needs Verilator 5.020+, `riscv64-unknown-elf-gcc`, Python with numpy and cocotb 1.9.2
(`torch` and `torchvision` only to retrain).

```sh
git clone --recursive <this repo>
make test                    # count, memtest and infer in the SoC model, then every cocotb test
make run PROG=infer          # 100 images through the SoC model, compared with the integer model
make -C dv accel N_IMAGES=10 N_SHAPES=100 SEED=1
make -C dv fabric            # integration: interconnect + every slave under the pyuvm scoreboard
make -C dv cov-regress       # every test with coverage, then the reports (dv/COVERAGE.md)
python3 dv/scripts/mutate.py # inject 29 known bugs, check every one is caught
make ml                      # retrain, requantize, re-export (rewrites mem/, golden/, fw/*.h)
```

Board (Vivado 2023.2, non-project):

```sh
make fw
vivado -mode batch -source scripts/build.tcl -tclargs -prog infer -clk_mhz 100   # uses fw/hex/infer.hex
vivado -mode batch -source scripts/program.tcl -tclargs build/infer/nexys_a7_infer.bit
```

`-clk_mhz 50` puts an MMCM in front if 100 MHz doesn't close.

For the GUI, `scripts/create_project.tcl` makes a regular Vivado project from the same
sources (`-run 1` also runs synthesis through bitstream), then open
`build/vivado_project/jfpu_cnn_soc.xpr`.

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

## Drawing a digit

```sh
pip install -r host/requirements.txt
python host/draw_digit.py          # finds the board's USB serial port, or pass --port COM5
```

Draw with the mouse. Each time the pen lifts, the app sends the drawing to the board,
and the prediction appears on the rightmost 7-seg digit, the one-hot LEDs and in the
window, next to the 28x28 image the CNN actually saw. Add strokes to refine it, and
press C to start over. Keep SW0 down, since SW0 up shows cycles instead.

The drawing is treated the way MNIST was made: strokes redrawn at a fixed relative
width, fit to a 20x20 box, then centered by center of mass in 28x28.
`python host/test_draw_digit.py` checks that against the integer model.

## Sending images from a PC (iteration 2)

The board's USB port is also a serial port. `fw/infer.c` accepts images on it at
any time, at 1 Mbaud 8N1, alongside the button UI:

```sh
pip install -r host/requirements.txt
python host/cnn_host.py --port COM5 ping                 # the board's USB serial port (the higher one if it shows two)
python host/cnn_host.py --port COM5 mnist -n 10000       # all 10k test images, each checked
                                                         # bit-exact against ml/intmodel.py
python host/cnn_host.py --port COM5 image digit.png      # your own image: grayscale, inverted if
                                                         # it's dark-on-light, resized to 28x28
```

Protocol (all little-endian), defined in `fw/infer.c`:

| PC sends | board replies |
|---|---|
| `P` | `p` `CNN1` |
| `I` + 784 raw pixels (uint8) + sum of the pixels mod 256 | `R` + prediction (1 B) + 10 int32 scores + total cycles + 3 layer cycles (58 B), or `E` + code (1 bad checksum, 2 timeout, 3 overrun, 4 unknown command) |

The board quantizes pixels (`>> 1`) as it stores them, the same way the ROM images
were made, so a PC image and a ROM image go through identical hardware.

`make uart-sim` runs the same script against the Verilator model: the testbench puts
the SoC's UART on a pseudo-terminal (`+pty`), and the script sends the last 100 test
images (ones that aren't in the ROM) plus some deliberately bad frames. All 100
match the integer model exactly. A frame is about 7.9 ms on the wire at 1 Mbaud,
so expect around 110 images/s on the board, about 90 s for all 10k.

## Board UI (`fw/infer.c`)

- 7-seg: digits 7-6 image index, 5 prediction, 4 true label, 2-0 running correct count
- LEDs 9-0 one-hot prediction, 13 prediction == label, 15 scores match the integer
  model exactly (14 if they don't)
- BTNC next image. BTNU runs all 100 and shows `A`, correct count, mismatch count
- BTND diagnostics: per-layer checksums of image 0 vs the golden dump (`d1A9 600d`)
- SW0 shows the last inference's cycle count. SW15 is the simulation batch mode
- after an image arrives over the UART: digit 7 `C`, digits 5-2 images received,
  digit 0 the prediction, LED12 on, LEDs 9-0 one-hot prediction. Any button goes back

## Differences from the spec

- GPIO has two extra registers: `0x18 SCRATCH` (the simulation testbench ends the run
  when firmware writes it) and `0x1C CONSOLE` (a byte the testbench prints). Both are
  harmless on the board.
- A rejected descriptor sets ERR **together with** DONE, so a DONE poll still ends.
- START and the config registers are ignored while BUSY, and BUSY includes the cycle a
  START is in flight. STATUS always reads BUSY or DONE between a START and the end of
  its run. After SOFT_RST, read STATUS once before touching a buffer.
- For the one cycle START is in flight, STATUS already reads BUSY and not DONE, so a
  poll right behind the START write can't see the previous run's DONE.
- Extra ERR checks: input over 8 KB, bias past entry 64, zero sizes, raw mode with
  C_out > 16.
- `fw/model_params.h` also carries labels, golden predictions and checksums, and
  `fw/golden_scores.h` the integer model's scores, so the board checks scores exactly,
  not just predictions.
