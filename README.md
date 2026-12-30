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
| `fw/` | `count` (M0), `memtest` (M2), `infer` (iteration 1), `swbase` (software baseline), `systest` (SoC system test), `irqdemo` (interrupts and the timer), `rtos` (FreeRTOS: tasks sharing the CPU, kernel vendored in `fw/freertos/`, guide 33), `link.ld` for 16 KiB |
| `ml/` | `train.py`, `quantize.py`, `intmodel.py` (the spec of truth), `export.py`, `netdef.py` |
| `mem/` | generated: `weights.hex`, `bias.hex`, `images.hex`, `labels.hex` |
| `golden/` | generated: per-image scores and predictions, per-layer dumps for the first 10 images |
| `sim/` | Verilator testbench for the whole SoC running real firmware |
| `rtl/systolic/`, `study/systolic/` | a design study: output-stationary, pipelined output-stationary and weight-stationary GEMM engines at any array size, cycles per inference for both networks, Vivado resources at 100 MHz. See `docs/learn/16-systolic-tradeoffs.md` |
| `study/sparsity/` | how many of the detector's accelerator cycles are all zeros (after ReLU most activations are), and the zero skipping built from it (`accel_engine` `ZSKIP`, MODE[5]): about 25% fewer accelerator cycles, outputs bit-exact. See `docs/learn/30-zero-skipping.md` |
| `formal/` | formal proofs with SymbiYosys: the systolic array computes a matmul, requant matches the Python model, the engine and CSRs keep their contracts, the bus can never hang the CPU, UART frames. See `docs/learn/15-formal.md` |
| `dv/` | cocotb block tests (PE, array, act buf, requant, UART, GPIO, ROM, bus, accel), the `soc_fabric` pyuvm integration env, coverage and mutation scripts. Status in `dv/COVERAGE.md` |
| `host/` | `draw_digit.py`: draw a digit, the board classifies it. `cnn_host.py`: send images from a PC over the UART and check the scores |
| `scripts/` | Vivado `build.tcl` and `program.tcl`, `uart_sim.py` |
| `netstack/` | a UDP/IP stack in pure RTL (RMII MAC, ARP, IPv4, ping, UDP, and PTP clock sync with hardware timestamps) with its own board top, cocotb/scapy tests, formal proofs and a beginner's guide to the protocols. See `netstack/README.md` |
| `rtl/video_sys.sv`, `cam_dvp.sv`, `vga_overlay.sv` | the smart camera's video subsystem (BIG build): camera in, VGA out, see below |
| `rtl/snd_track.sv`, `servo_pwm.sv`, `fw/tracker.h` | the sound-tracking pan head (BIG build): the mic array finds a sound, a servo turns the camera, the detector keeps the person centred. See below and `docs/learn/18-sound-tracking-camera.md` |
| `spectro/` | a live sound spectrogram with its own board top: the board's PDM mic, a 512-point FFT in RTL, a scrolling spectrogram on VGA. See `spectro/README.md` |
| `synth/` | a 16-voice music synthesizer with its own board top: a USB keyboard (the board's PS/2 emulation) in, the audio jack out, a spectrogram of what you play on VGA. See `synth/README.md` |
| `gb/` | a handheld game console compatible with the original Game Boy, with its own board top: SM83 CPU, pixel-FIFO picture unit, four sound channels, timer and cartridge mappers in RTL; a USB keyboard as the buttons, 3x scaled VGA, the audio jack, homebrew cartridges loaded over the USB-UART, and an original demo game. Checked against free test suites (498,000 CPU cases, mooneye 79/86, dmg-acid2 pixel exact). See `gb/README.md` and `docs/learn/59-handheld-console.md` |
| `la/` | an on-chip logic analyzer for any board design: trigger comparators (value, mask, edges, A then B, N-th hit), a pre-trigger ring in block RAM with change-only compression, read over the design's own USB-UART (taken with a serial break) by `la/host/la.py`, which writes a VCD for GTKWave. Built into the console with `LA=1`. See `la/README.md` and `docs/learn/60-logic-analyzer.md` |
| `denoise/` | a noise-removing microphone with its own board top: the onboard PDM mic, a 512-point STFT, a small GRU network (90k int8 weights, one multiply-add a clock) that turns each frequency bin down when it holds noise, the inverse STFT to the audio jack 12 ms later. Trained on Speech Commands + ESC-50, scored against a classical Wiener filter on held-out speakers and noises. See `denoise/README.md` and `docs/learn/61-noise-removing-microphone.md` |
| `wg/` | a WireGuard VPN endpoint (soc WG=1): ChaCha20-Poly1305, the replay windows and inner ping/UDP echo in RTL at Ethernet speed, an X25519 core, the Noise IK handshake and timers in RISC-V firmware; checked against RFC test vectors and, in simulation over a TAP device, against an unmodified wireguard-go (forged, replayed, truncated packets, rekeys). Test keys and weak random numbers only. See `wg/README.md` and `docs/learn/62-wireguard-vpn.md` |
| `efpga/` | an FPGA inside the FPGA, with its own board top: an 8x8 fabric of 4-input LUTs and flip-flops (256 cells, mux-based routing, 192 pads on the switches, buttons, LEDs and display) loaded over the USB-UART with a CRC-checked bitstream, and the flow that targets it: Yosys LUT mapping, packing, an annealing placer, a PathFinder router, timing and bitstream generation in Python, checked against each design's own Verilog in simulation and by a formal equivalence proof. See `efpga/README.md` and `docs/learn/63-fpga-in-an-fpga.md` |
| `deflate/` | a gzip compressor in hardware, with its own board top: a PC sends a file over Ethernet (netstack, UDP port 5005) and gets back a standard .gz file. Greedy hash-chain LZ77 with a 32 KiB history, stored / fixed / dynamic Huffman blocks chosen by exact bit count with the codes built in RTL, CRC-32 and gzip framing, no CPU; byte exact with a Python model, opened by stock gunzip, and in simulation driven by Linux over a TAP device. See `deflate/README.md` and `docs/learn/65-gzip-compressor.md` |
| `manycore/` | a many-core chip with its own board top: 16 RV32IM tiles (own memories, no sharing) on a 4 x 4 mesh network-on-chip of wormhole XY routers; the cores pass messages through a network interface. Router contract proven unbounded (SymbiYosys, ABC PDR), deadlock freedom from the cycle-free channel dependency graph, random-traffic tests, a demo that measures speed-up (Mandelbrot 12.3x on 15 workers, a halo-exchange stencil 3.5x). See `manycore/README.md` and `docs/learn/66-many-core-chip.md` |
| `board/nexys_a7_xv6_top.sv`, `fw/sdboot.c` | xv6 on the Nexys A7: a board top with the MMU core, DDR2 behind the MIG, the microSD slot and the Ethernet PHY (50 MHz by default); a boot loader that reads the kernel off the card's first partition into DDR2; `make xv6-board-image` makes the card (`os/xv6/build/sd_board.img`), `make xv6-board-test` boots it on the board top through its pins with a card model and a Linux TAP device. See `docs/learn/67-xv6-on-the-board.md` |
| `kws/`, `fw/kws.c`, `board/nexys_a7_kws_top.sv` | a keyword spotter on the MNIST-size SoC: the board's PDM mic, an FFT and 24 log bands in RTL (`kws_io`, slot 8), and an int8 CNN for ten spoken words on the unchanged 8x8 accelerator. See `kws/README.md` and `docs/learn/29-keyword-spotting.md` |
| `gfx/`, `fw/gfx.c`, `board/nexys_a7_gfx_top.sv` | a 3D graphics unit on the MNIST-size SoC (slot 8): the CPU rotates, projects and lights a torus, the hardware sets up triangles and fills them tile by tile with a depth test and smooth shading into a double-buffered DDR2 framebuffer, shown on VGA. Every frame bit exact with a Python model. See `gfx/README.md` and `docs/learn/39-3d-graphics.md` |
| `llm/`, `fw/llm.c`, `fw/llm_model.h` | a tiny language model on the MNIST-size SoC (LLM=1, slot 8): a 0.8M-parameter character transformer trained on Shakespeare writes text over the UART; a 16-lane int8 matrix-vector engine streams the weights out of DDR2 and requantizes in hardware, the core does norms, softmax, the KV cache and sampling in integer fixed point. 190 characters/s at 100 MHz over the full context (257 vs 27 software-only on the same first 16 characters), identical to a PC reference (`make llm-test`). See `docs/learn/46-tiny-language-model.md` |
| `board/nexys_a7_llm_top.sv`, `fw/llmchat.c`, `host/llm_chat.py` | the language model on the Nexys A7: a board top with the DDR2 controller and caches, a chat program that takes the model over the USB-UART into DDR2 (~9 s) and writes a story of any length from your prompt (the context slides), and a PC program that prints it as each character arrives (`make llm-chat-test`, `make llm-board-test`). See `docs/learn/47-language-model-on-the-board.md` |
| `sboot/`, `fw/sboot.c`, `formal/sbu/` | optional secure boot (SECURE=1, off by default): a SHA-256 engine with an LMS chain mode in slot 10, a boot ROM that starts a DDR2 program only if its hash-based signature (LMS/HSS, RFC 8554) verifies under the trusted key, a boot lock that keeps JTAG shut unless the signed image allows debug, and a PC signing tool. Verify 8.4 ms with the engine vs 478 ms in software at 100 MHz (`make sb-test`). Test keys only, and no bitstream security: see `docs/learn/49-secure-boot.md` |
| `gps/`, `fw/gps.c`, `board/nexys_a7_gps_top.sv` | a receive-only GPS L1 C/A receiver on the MNIST-size SoC (GPS=1, slot 8): a PC plays a recording over Ethernet (UDP, lost datagrams filled), hardware acquires (128 code delays at once) and tracks 12 satellites (PLL/FLL/DLL in one shared loop engine, a 20 ms bit loop for weak signals), the RISC-V firmware decodes the navigation message and solves the position. In simulation 0.6-1.6 m from the true position and identical to a Python reference to under 1 mm (`make gps-soc-test`); fixes after a fade down to 28 dB-Hz. See `gps/README.md` and `docs/learn/56-gps-receiver.md` |
| `learn/`, `fw/learn.c`, `host/learn_digits.py` | on-device learning (LEARN=1, slot 8, off by default): an engine that trains the digit network's last layer on the chip (forward pass, base-2 softmax, cross-entropy gradient, SGD update on int16 master weights, all integer), so the SoC adapts to one person's handwriting from a few labelled digits; 879 clocks a training step vs 134,642 on the CPU alone (153x), bit-exact with a Python spec. 20 digits cut the errors of the writers it reads worst by a quarter, at ~0.5% of MNIST accuracy (`make learn-test`). See `docs/learn/50-on-device-learning.md` |
| `board/nexys_a7_learn_top.sv`, `host/draw_digit.py` | the learning build on the Nexys A7: draw a digit on the PC, see the board's guess, teach it the right answer (0-9), press L to train on the chip and see before/after on your digits; the PC saves what the board learned (layer + taught digits) and puts it back after a power cycle (`U` command, R key); BTNC or X forgets (`make learn-board-test`). See `docs/learn/51-learning-on-the-board.md` |
| `jpeg/` | camera video as JPEG over Ethernet, no CPU: an OV7670 (or a test picture) compressed to baseline JPEG in RTL (colour conversion, 4:2:0, DCT, quantization, Huffman) and streamed as RTP/JPEG through `netstack/` to any player (ffplay, VLC, `jpeg/host/jpeg_view.py`). Every scan byte exact with a Python model; ffmpeg's RTP receiver plays the simulated board's stream. See `jpeg/README.md` and `docs/learn/40-jpeg-video.md` |
| `stab/` | a video stabilizer, no CPU: shaky video from Ethernet or an OV7670 camera, camera motion from Harris corners, block matching and RANSAC, an alpha-beta filter on the camera path, the frame warped (bilinear, crop zoom) on VGA. Bit exact with a Python model that removes as much shake as a float OpenCV pipeline; the buffer controller proven by k-induction. See `stab/README.md` and `docs/learn/75-video-stabilizer.md` |
| `sr/` | a video upscaler with a neural network, no CPU: 160x120 video from Ethernet enlarged 2x by a 4-layer int8 CNN (four streaming convolution stages, ~160 multipliers) on top of MATLAB-exact bicubic, shown on VGA with a split screen against bicubic. +1.6 to +2.5 dB PSNR over bicubic on the standard test sets (better on all 219 pictures); RTL bit exact with a Python model; the convolution stage proven by k-induction. See `sr/README.md` and `docs/learn/78-video-upscaler.md` |
| `wind/` | a wind tunnel in hardware, no CPU: a lattice Boltzmann (D2Q9) fluid solver on a 256 x 64 grid in place in one block RAM, one cell per clock (~6,100 steps/s at 100 MHz); draw obstacles with a USB keyboard, watch speed and vorticity live on VGA. Matches the Schafer-Turek cylinder benchmark (Strouhal 0.294 vs 0.295-0.305) and plane Poiseuille flow; RTL bit exact with a Python model; the control protocol proven by k-induction. See `wind/README.md` and `docs/learn/80-wind-tunnel.md` |
| `rtl/sar_io.sv`, `fw/sar.c`, `sar/` | the search-and-rescue drone payload (BIG build): FLIR Lepton thermal camera, MAVLink to the flight controller, geotagged finds, a drop release behind a hardware interlock, strobe and siren; ground tools for search plans and maps. See below and `docs/learn/20-search-and-rescue-drone.md` |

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
python3 dv/scripts/testplan_check.py   # the full-chip testplan (docs/testplan.md) against the repo;
                                     # --results --strict scores it against a regression's coverage
formal/setup.sh && make -C formal   # every formal proof (SymbiYosys + Yices), about 12 minutes
python3 study/systolic/sweep.py     # systolic array study: 15 array variants x both networks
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

## Person detector (the BIG build)

The same SoC, with a bigger accelerator configuration, finds people in 160x120 colour video
and draws boxes around them. The digit build above is unchanged: everything new is behind
the `BIG` parameter and a separate board top, `board/nexys_a7_det_top.sv`.

```sh
python host/detect_cam.py                 # webcam -> board over USB-UART (4 Mbaud), boxes in a window
python host/detect_cam.py check -n 100    # COCO frames, every grid checked bit-exact vs the integer model
python host/detect_cam.py --video clip.mp4 --record --compare   # keep a run to review (below)
python host/detect_cam.py phy             # read the Ethernet PHY over MDIO
python host/detect_cam.py --eth 192.168.7.2   # the same over Ethernet, once a cable is plugged in
```

### Recording and reviewing what the board did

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

--compare-float runs the float PyTorch model (`--float-model`, default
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

### The network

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

### Hardware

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

### Frame rate

| | per frame |
|---|---|
| accelerator, all 8 layers | 1.08 M cycles at 8x8, 0.59 M at 8x16 |
| firmware (copy frame, report) | ~0.1 M cycles |
| USB-UART at 4 Mbaud, 57.6 KB | 144 ms, so 6 fps measured end to end |
| Ethernet at 100 Mbit | ~5 ms on the wire; with 8x16 about 140 fps of compute, so the wire limits |

### Protocols (`fw/detect.c`)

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

### Verification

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

### Ethernet bring-up (not yet tried on a cable)

The PHY answers on MDIO at address 1 (ID 0007 c0f1), so its pins and 50 MHz clock are right.
To try it: cable from the board to the PC, set the PC's adapter to 192.168.7.1 / 255.255.255.0,
run `python host/detect_cam.py phy` (status should say link up), then `--eth 192.168.7.2`.
The RMII pins go through IOB flops and aren't constrained against the forwarded clock
(`constraints/nexys_a7_eth.xdc`). If frames show up as bad FCS (`COUNT` register), that's the
first place to look.

## Smart camera (the BIG build, standalone)

The detector board also works with no PC: an OV7670 camera on two Pmods feeds it, a VGA monitor
shows the picture with a box around each person, and a zone alarm drives an LED and a Pmod pin.
Same bitstream as above (`nexys_a7_det_top`); the camera and the monitor are optional.

| | |
|---|---|
| SW1 up | camera mode: frames from the OV7670 instead of Ethernet/UART (no replies are sent) |
| BTNL / BTNR | step the alarm zone: none, left third, middle third, right third, whole frame |
| LED10 | the camera answered on SCCB (product id 0x76) and is capturing |
| LED11, Pmod JB pin 1 | alarm: a person's box centre is inside the zone (buzzer or relay here) |
| VGA port | 640x480 at 60 Hz: the frame RAM scaled 4x, boxes in green, the zone yellow (red in alarm) |

The monitor shows the frame RAM in every mode, so Ethernet frames from `host/detect_cam.py` show up
on it too, with the board's own boxes. Wiring (Pmod pin numbers, all 3.3 V): JC 1-4, 7-10 = D0..D7;
JD 1 PCLK, 2 HREF, 3 VSYNC, 4 XCLK, 7 SIOC, 8 SIOD, 9 RESET, 10 PWDN; power from the Pmod's 3.3 V
and GND. Pins are in `constraints/nexys_a7_cam.xdc`.

### How it works

| block | |
|---|---|
| `rtl/cam_dvp.sv` (0x150F_0000) | OV7670 DVP, RGB565. Its pins are sampled on eth_clk (50 MHz), not clocked by PCLK, so PCLK must stay at or under 12.5 MHz (the firmware sets 6.25 MHz, QVGA ~15 fps). Keeps every other pixel and line of QVGA (or takes QQVGA as is), converts to the frame RAM's planar `>> 1` bytes, and raises the same FRAME_READY as an Ethernet frame. ARM captures exactly one whole frame, so the firmware re-arms right after copying a frame out and the next one is captured while the accelerator runs. SCCB is bit-banged through a register, like the PHY's MDIO |
| `rtl/vga_overlay.sv` (0x150E_0000) | 640x480 at 59.5 Hz from eth_clk / 2. No frame buffer of its own: it reads the frame RAM a line ahead (120 words per line, in cycles nobody is writing) into a two-line buffer. 8 rectangles (border or filled), double-buffered and swapped at the vertical blank by COMMIT |
| `rtl/video_sys.sv` | video_eth + the two above in the video slot. The frame RAM's second port is shared: the camera (when it owns the RAM, `CTRL.OWN`) or Ethernet writes, the display reads in the other cycles |
| `fw/boxes.h` | the grid decoded to boxes on the board: table-driven integer sigmoid/size (`fw/det_boxes.h`, made by `ml/det_fw_tables.py`), NMS at IoU 45%, up to 8 boxes. Bit-exact with `ml/det_netdef.py decode_int` (`python3 fw/test_boxes.py`: 20k grids); within 1.5 px of the float decode for 99.4% of boxes on realistic grids |
| `fw/smartcam.h` | OV7670 setup (QVGA RGB565, Linux driver values; colour tuning left at the sensor's auto defaults), the overlay, the zone alarm |

Verification: `make -C dv vga` (whole frames compared with a Python model at every pixel clock,
both syncs, borders, fills, overlap order, commit timing, the frame RAM's writers taking 90% of
the cycles, underrun), `make -C dv cam` (a DVP sensor model on its own PCLK: QQVGA, decimated QVGA,
byte swap, single shot, short and oversize frames, PCLK rates and phases, counters saturating,
SCCB), `make -C dv video_sys` (camera, VGA and Ethernet on one frame RAM: ownership, FRAME_READY,
the monitor exact while the camera or Ethernet writes). Line and branch coverage of both new
blocks is 100%. 14 more injected bugs in `dv/scripts/mutate.py`.

Not tried on hardware yet: the camera (none on hand) and the monitor. If the picture's colours
are off, try `CAM_CTRL` bit 3 (SWAP); `CAM_SIZE` reads what the sensor actually sends (expect 640
bytes x 240 lines).

## Sound-tracking camera (the BIG build)

Eight PDM microphones on Pmod JA (the array from `beamformer/`, fixed to the base) and a hobby
servo on Pmod JB pin 2 that pans the camera. A loud sound swings the camera to it; in camera
mode the detector's person found there is then kept in the middle of the picture, and drawn in
magenta. Same bitstream and firmware as the smart camera.

| | |
|---|---|
| SW3 up | tracking on (servo driven); down: back to straight ahead, then no pulses |
| SW12..8 | loudness threshold: a sound counts at mean beam power >= 2^SW (try 20, lower until a clap shows) |
| 7-seg (SW3 up, SW2 down) | digit 7 state (0 listen, 1 slew, 2 look, 3 track), 6 `S` when loud, 5 sound direction (0 = -90 .. 9 = +90 deg), 3-0 servo pulse in us |

```sh
make -C dv snd                 # the sound tracker block, bit-exact against beamformer/model
python3 fw/test_tracker.py     # the tracker in a simulated room (servo, camera, people, motor noise)
make -C dv track_soc           # fw/detect.c on the SoC: a sound at +40 deg moves the servo pin to 1945 us
make -C formal servo           # the servo can't be jerked, overshoot, hit its stops or runt-pulse
```

Parts beyond the smart camera's and the mic array's: an MG90S servo, a 5 V 2 A supply for it
(shared ground with the board), a pan bracket (guide 18, section 6). Not built on hardware yet.

**All the way round (guide 19).** The default detector bitstream builds the 360-degree version:
the eight mics on a 12 cm circle (72 beams, -180..+175 degrees, so it hears front from back)
and a stepper motor (TMC2209 STEP/DIR/EN on Pmod JB pins 3/4/7, a hall home switch on pin 8)
turning the camera on a 3:1 belt, +-270 degrees of cable wrap. Switching on homes it; a person
walked round and round is followed, with a whole-turn unwind at the cable's limit. `build.tcl
-mics line` builds the row-and-servo version above; the firmware works with either (the 7-seg's
digits 3-0 show the pan angle, 0..359, in the ring build).

```sh
make -C dv snd_ring            # the ring: 72 beams bit-exact against the model, sounds from behind
make -C dv stepper             # the stepper drive: ramps, reversals, limits, homing
make -C dv track_soc_ring      # fw/detect.c on the SoC: homes, then turns to a sound at +140 deg
make -C formal stepper         # never loses count, DIR setup, pulse widths, limits, speed ramp
```

## Search-and-rescue drone payload (the BIG build)

The same bitstream also has a payload slot for a drone (`rtl/sar_io.sv`, bus slot 9): a FLIR
Lepton 3.5 thermal camera read straight from its SPI stream, a serial port for the flight
controller (MAVLink 2, 115200 baud), a release servo behind a hardware arm/fire interlock, and
strobe and siren outputs. `fw/sar.c` fuses the colour detector with body heat, works out each
find's latitude and longitude from the drone's position, and sends alerts the pilot's ground
station reads aloud: `SAR W3 37.4219983 -122.0840000 87%`. Pins are on the JXADC Pmod
(`constraints/nexys_a7_sar.xdc`); SW14 is the drop safety switch.

The drone has its own detector weights, fine-tuned on drone photos (VisDrone): `mem/det_aerial/`,
`fw/det_aerial_params.h`, `fw/det_aerial_boxes.h`. Same layers and memory layout as the ground
detector, so only the bitstream's memory files differ:

```sh
vivado -mode batch -source scripts/build.tcl -tclargs -prog sar -top nexys_a7_det_top -mem mem/det_aerial -effort ExtraPostPlacementOpt
python3 ml/aerial_eval.py --cache J:/cnn_soc/aerial_cache   # ground vs aerial weights from the air
```

How they were trained and how much they help (held-out VisDrone test-dev: AP50 for people 6+ px
tall 0.047 to 0.109; at the same confidence about twice the people found with fewer false
alarms): `docs/learn/21-aerial-person-detector.md`.
VisDrone is CC BY-NC-SA 3.0, so the drone's weights are for non-commercial use.

The colour camera also zooms: by default the OV7670 runs in VGA mode and the firmware steps a
320x240 window over the view in serpentine order (2x the pixels per person, 4 windows per sweep);
MAVLink command 31012 param4 picks 1, 2 or 4. Boxes are mapped back to the whole view before
geotagging. At 40 m this takes the lone people found from 15% (no zoom) to 44% (2x) or 63% (4x),
but each sweep takes longer, so the planner caps the speed (`python3 sar/plan.py ... --zoom 2`).
Measured with `python3 ml/zoom_eval.py --visdrone J:/cnn_soc/visdrone`; details in guide 21, section 21.8.

| | |
|---|---|
| LEDs | 0 position fresh, 1 drone armed, 2 thermal frames arriving, 3 colour camera, 4 release armed, 5 safety switch on, 15 self-test passed |
| 7-seg | digits 7-4 thermal frames, 3-0 alerts sent |
| SW13 | bench mode: the frame RAM's picture goes through the detector once a second |

```sh
python3 fw/test_sar.py         # geotag (bit-exact vs sar/geo.py), MAVLink (vs pymavlink), fusion
python3 -m pytest sar/tests    # Lepton model, search planner, ground station
python3 fw/test_boxes.py --set aerial   # the drone's box tables, bit-exact vs decode_int
make -C dv sar                 # the payload slot: Lepton frames and errors, UART, drop, beacon
make -C dv sar_soc             # fw/sar.c on the SoC: thermal finds, commands, the drop, zoom scan with a model OV7670
make -C formal drop vospi      # the drop interlock and the Lepton receiver, proven
```

Parts, prices, the airframe comparison and the rules for flying it are in the project report;
the ground tools are in `sar/README.md`. Not built on hardware yet.

## People counter (the BIG build, standalone)

The smart camera also counts people crossing a line, and reports only counts and events over
Ethernet, never pictures. It's the first feature of the product plan: a privacy-first occupancy
sensor. Same bitstream and firmware as above (`fw/counter.h`, `fw/people.h`).

| | |
|---|---|
| BTNU | step the counting line: none, vertical through the middle, horizontal through the middle |
| BTND | zero the in/out totals |
| SW2 up | 7-seg: people in (digits 7-4) and out (digits 3-0), decimal |
| VGA | the counting line in cyan (vertical or horizontal lines only; any line still counts) |

```sh
python host/counter_listen.py listen                       # every report, readable
python host/counter_listen.py listen --log counts.jsonl --mqtt localhost --ha   # + MQTT, Home Assistant
python host/counter_listen.py line 80 0 80 119             # the counting line, A -> B in frame pixels
python host/counter_listen.py status | reset | period 1000 | here
```

Give the PC's adapter 192.168.7.1, as for `detect_cam.py --eth`. `--mqtt` needs `paho-mqtt`;
with `--ha` the occupancy, in, out, people-in-view and uptime sensors appear in Home Assistant
by MQTT discovery.

### How it counts

Every frame's boxes (`fw/boxes.h`, from any source: camera, Ethernet or UART) go to a small
tracker: each box centre is matched to the nearest live track, closest pair first, within 24
pixels; a track unmatched for more than 4 frames is dropped, and a leftover box starts a new
track. A track whose centre goes from one side of the line to the other is one crossing. A dead
band of 6 pixels either side of the line stops a person standing on it from counting over and
over, and moving the line never counts anyone. A line drawn top to bottom counts left-to-right
walkers as "in"; drawn left to right, bottom-to-top walkers. Swap the end points to flip it.
Occupancy is in minus out, never below 0.

### What it reports

One JSON object per UDP datagram, from the board's port 5006 to the report host (192.168.7.1:5006
until a `CH` command moves it, back to that at reset). The board learns the report host's MAC from
any ARP or IPv4 packet it sends; until then it sends an ARP request (at most one a second, only
when there's a report to send) and the report itself to the broadcast MAC with the report host's
IP, so nothing is held back.

```json
{"v":1,"dev":"jfcam-5501","t":"cross","seq":41,"frame":1207,"id":19,"dir":"in","in":12,"out":9,"occ":3}
{"v":1,"dev":"jfcam-5501","t":"status","seq":42,"up":3600,"frames":52011,"fps_x10":144,"people":2,"tracks":2,"in":12,"out":9,"occ":3,"src":"cam","line":[80,0,80,119],"zone":0,"alarm":false,"selftest":true}
```

`status` goes out every 5 s (`CP` changes it) and answers every command. A reply goes to whoever
sent the command, tagged `"re":"CL"` (the command), and doesn't advance `seq`, so a gap in a report
host's `seq` means lost reports. `fps_x10` is the frames of the last 10 s. Uptime and the period
assume a 100 MHz clock: for `-clk_mhz 50`, rebuild the firmware with `make -C fw clean all CLK_MHZ=50`.

| command (UDP to port 5006) | |
|---|---|
| `CQ` | status now |
| `CL` ax ay bx by | the counting line (4 bytes, frame pixels 160x120); A == B turns it off |
| `CR` | zero the totals |
| `CH` port (u16 LE) | the sender becomes the report host, at port (0: the sender's own) |
| `CP` ms (u32 LE) | status period, 0 = off, at most an hour |

A bad command gets `{"t":"error","code":1}` (unknown) or `2` (too short). There's no
authentication: anything on the LAN can send these. The MQTT side is a bridge on the PC
(`counter_listen.py`) because a TCP stack doesn't fit in the core's 16 KB. Only `listen` binds
the report port, so commands from the same PC don't take reports away from a running bridge.
The VGA overlay now draws up to 6 people's boxes (rect 6 is the line, 7 the zone); counting uses
all 8 that the decode keeps.

### Verification

- `python3 fw/test_counter.py`: `fw/counter.h` compiled for the PC against the reference model
  `host/people_counter.py`, track for track after every frame, on 18 scenes with a known answer
  (both directions across vertical, horizontal and diagonal lines, standing and wobbling on the
  line, missed detections, a lost track, two people crossing at once, turning back, moving the
  line, id wrap, more boxes than the limit, resets) and 3000 random scenes with noise, dropouts,
  false detections and random lines
- `python3 scripts/sys_test.py detect -k count` (after `make sim PROG=detect`): the real firmware
  in the SoC model. The golden frame's two people are rolled across the frame 10 px per frame, over
  Ethernet; the crossings the board reports must equal the model's run on the integer model's
  boxes, message for message, both ways. Also the broadcast MAC and one ARP request before the PC
  is known, the ARP reply learned (`sim/tb_soc.cpp` only delivers UDP addressed to the PC's MAC),
  every command and error reply, the report host moving (frame headers, IP checksum, ports
  checked), periodic status, BTNU/BTND, the SW2 display
- `python3 host/test_counter_listen.py`: the command encodings, a fake board, the MQTT topics and
  Home Assistant discovery, the CLI

Not measured yet: counting accuracy on real people in front of a real camera.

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
