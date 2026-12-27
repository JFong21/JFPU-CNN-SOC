# JFPU-CNN-SOC

A CNN accelerator SoC for the Nexys A7-100T, built around a RISC-V core,
[jfpu_riscv](https://github.com/JFong21/jfpu_riscv). The first version reads handwritten
digits. A bigger build finds people in 160x120 video and draws boxes around them.

The CPU sets up each layer and starts it. An 8x8 systolic array (8x16 in the detector build)
does the convolutions and fully connected layers in int8, out of on-chip buffers.
The RTL has to match a Python integer model (`ml/intmodel.py`) bit for bit, on every image.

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

## Results

| Vivado 2023.2, 100 MHz | digits | person detector, 8x16 |
|---|---|---|
| WNS / WHS | +0.214 / +0.056 ns | +0.128 / +0.036 ns |
| LUTs / FFs | 12,259 / 7,601 | 20.1k / 13.1k |
| BRAM tiles / DSPs | 48 / 43 | 123 / 43 |
| time per image | 0.74 ms (simulated cycles) | 7.0 ms (measured on the board) |
| accuracy, integer model | 98.38% on MNIST | AP50 0.31 on COCO people, 0.65 if at least 1/4 of the frame tall |

These builds predate most of the options added to the core since (caches, MMU, floating point and
so on). Those only have open-source timing estimates so far.

Cycles for one digit, against the same network in C on the core without a hardware multiplier:

| | accelerator | software |
|---|---|---|
| conv1 | 3,659 | 6,718,781 |
| conv2 | 4,340 | 13,047,645 |
| fc | 880 | 300,910 |
| whole image | ~74,000 | ~20,134,000 |

About 64k of the 74k cycles are max-pooling, which the firmware still does over the bus, so that's
the next thing to speed up. With the core's multiply instructions the software version
takes 5.6M cycles ([guide 28](docs/learn/28-hardware-multiply.md)).

## What has run on hardware

- **On the board:** the person detector over USB. 100 COCO frames matched the integer model
  exactly.
- **Through Vivado at 100 MHz, not on the board:** `beamformer/`, and `netstack/` before PTP
  and the web server were added.
- **Simulation only:** everything else in the table below, plus the camera, VGA and Ethernet
  parts of the detector build.

## Running it

Needs Verilator 5.020+, `riscv64-unknown-elf-gcc`, and Python with numpy and cocotb 1.9.2.
PyTorch only if you want to retrain.

```sh
git clone --recursive https://github.com/JFong21/jfpu-cnn-soc
make test               # firmware on the simulated SoC, then every cocotb block test
make run PROG=infer     # 100 images through the SoC, compared with the integer model
make -C dv fabric       # bus and every slave under a pyuvm scoreboard
formal/setup.sh && make -C formal    # SymbiYosys proofs, about 12 minutes
python3 dv/scripts/mutate.py         # put known bugs in the RTL, check the tests catch them
```

On the board, with Vivado 2023.2:

```sh
make fw
vivado -mode batch -source scripts/build.tcl -tclargs -prog infer -clk_mhz 100
vivado -mode batch -source scripts/program.tcl -tclargs build/infer/nexys_a7_infer.bit
python host/draw_digit.py       # draw a digit on the PC, the board classifies it
```

`scripts/create_project.tcl` makes a normal Vivado project if you'd rather use the GUI.
Vivado 2023.2 crashes in timing-driven synthesis of this design, so `build.tcl` applies the XDC
after synthesis (the comment there has the details).

## Where things are

| path | |
|---|---|
| `rtl/`, `rtl/accel/` | the SoC, bus and peripherals; the accelerator |
| `ip/riscv-core` | the CPU, as a submodule |
| `board/`, `constraints/`, `scripts/` | board tops, XDC, Vivado scripts |
| `fw/` | firmware |
| `ml/`, `mem/`, `golden/` | training and quantization, and the weights and reference results they generate |
| `dv/`, `formal/`, `sim/` | cocotb and pyuvm tests, formal proofs, the Verilator SoC model |
| `host/` | PC side: draw a digit, send images, run the detector |
| `study/` | array sizes and dataflows, sparsity, open-source timing |

Built on the detector: a [smart camera](docs/smart-camera.md) with sound tracking and people
counting, and a [search-and-rescue drone payload](docs/sar-payload.md).

Side projects on the same board or SoC:

| | |
|---|---|
| [`netstack/`](netstack/README.md) | UDP/IP in plain RTL: ARP, ping, UDP, PTP, a small web page |
| [`beamformer/`](beamformer/README.md) | eight-microphone array that finds where a sound comes from |
| [`spectro/`](spectro/README.md), [`synth/`](synth/README.md), [`modem/`](modem/README.md) | live spectrogram, 16-voice synthesizer, data over sound |
| [`kws/`](kws/README.md) | ten-word keyword spotter on the same accelerator |
| [`gfx/`](gfx/README.md), [`jpeg/`](jpeg/README.md) | tile-based 3D rasterizer, camera video as JPEG over Ethernet |
| [`llm/`](docs/learn/46-tiny-language-model.md), [`learn/`](docs/learn/50-on-device-learning.md) | a 0.8M-parameter text model, training the last layer on the chip |
| [`os/`](docs/learn/41-unix-xv6.md), [`sd/`](sd/README.md), [`nic/`](nic/README.md), [`sboot/`](sboot/README.md) | xv6, microSD, Ethernet for xv6, secure boot |

## Docs

- [docs/host-tools.md](docs/host-tools.md): PC tools, the UART protocol, buttons and display
- [docs/person-detector.md](docs/person-detector.md): network, hardware changes, frame rate, protocols, tests
- [docs/design-notes.md](docs/design-notes.md): register behaviour that isn't obvious
- [dv/COVERAGE.md](dv/COVERAGE.md) and [docs/testplan.md](docs/testplan.md): what's tested, and what isn't
- [docs/learn/](docs/learn/README.md): longer write-ups on each part
