# Microphone-array beamformer (acoustic phased array)

An 8-microphone "acoustic radar" for the Nexys A7-100T. Eight PDM MEMS microphones in a line
on Pmod JA; the FPGA turns their 1-bit streams into audio, steers 37 beams from -90 to +90
degrees, finds the loudest one every 42 ms, shows the direction on the LEDs and 7-segment
display, and broadcasts the powers and the steered audio over Ethernet (UDP).

It is the same idea as a phased-array radar or a 5G antenna panel, at sound speed instead of
light speed, which is what makes it buildable with $40 of parts.

```
 8 PDM mics ── pdm_rx ── cic_decim ── fir_dc ── beamformer ──┬── bf_display  (LEDs, 7-seg)
 3.125 MHz     1 bit     195 kHz     48.8 kHz   37 beams     └── bf_pkt ── udp_tx ── RMII PHY
 x 8 mics                18-bit      16-bit     power, DOA        676-byte UDP payload / 5.2 ms
```

Everything is self-contained in this folder. It doesn't use the RV32I core: the whole job is a
fixed stream of arithmetic, so dedicated hardware is simpler and uses one DSP slice for the FIR
bank and two for the beamformer (3 DSP slices in all) (see [docs/learn/04](docs/learn/04-rtl-walkthrough.md) for the
budget, and [lab 8](docs/learn/08-labs.md) for adding the CPU back).

## Status

| | |
|---|---|
| Python model (bit-exact) | done: `model/bfmodel.py` |
| RTL | done: `rtl/`, `board/nexys_a7_bf_top.sv` |
| Simulation | 28 tests pass: every stage bit-exact against the model, incl. the board top and the Ethernet frames |
| Coverage | 100% line, branch and toggle (waivers with reasons in `dv/coverage_waivers.txt`), 104/104 functional bins (`make cov`) |
| Direction accuracy (model) | 27 directions, voice and noise sources: max error 5 deg (one beam step), rms 1.7 deg |
| Vivado 100 MHz | closes: WNS +0.457 ns, WHS +0.021 ns (2026-12-18, Vivado 2023.2) |
| Hardware | not built yet: parts list in [docs/learn/07](docs/learn/07-parts-and-build.md) |

## Quick start

```sh
cd beamformer
pip install numpy scipy matplotlib pytest     # and Verilator 5.x on PATH
make test        # 28 tests, a few minutes: RTL bit-exact against the model
make cov         # the same with Verilator coverage: code + functional coverage report
make eval        # accuracy sweep and the plots in docs/learn/img/
make bit         # Vivado 2023.2 bitstream -> build/nexys_a7_bf.bit
make listen      # on the PC, with the board on the Ethernet port
```

Switches: **SW4..0** quiet threshold (display blanks when the loudest beam's power is below
2^SW). **SW15** steers the audio by hand to beam **SW13..8** (0 = -90 deg, 18 = 0 deg,
36 = +90 deg). **SW14** (wiring check) sends one raw mic, **SW10..8**, as the audio instead.
**CPU_RESET** resets.

## Vivado results

Built with `scripts/build.tcl` on Vivado 2023.2, xc7a100tcsg324-1, 2026-12-18:

| | |
|---|---|
| timing at 100 MHz | WNS +0.457 ns, WHS +0.021 ns, 0 failing endpoints of 17,567 |
| Slice LUTs | 2,771 (4.4%) |
| registers | 5,901 (4.7%) |
| block RAM | 2.5 tiles |
| DSP48 | 3 |

The first build missed by 1.8 ns: the switch-to-LED display math (dividers), the CIC's chained
adders, and the power accumulate + argmax in one clock. Each got a pipeline stage or a lookup
table (guide 4); the outputs are unchanged, bit for bit. The tightest paths are now the FIR's
round-and-saturate.

## Learn it

Start at [docs/learn/README.md](docs/learn/README.md): sound and arrays, PDM and decimation
filters, fixed point, the RTL block by block, the network side, verification, parts and
build, and labs.

## Layout

| path | what |
|---|---|
| `model/bfmodel.py` | the spec: bit-exact model of every stage, all constants |
| `model/acoustics.py` | simulated room: sources, delays to each mic, a PDM modulator |
| `model/gen.py` | writes `rtl/bf_cfg.svh`, `mem/fir_coef.hex`, `mem/delay_tab.hex` |
| `model/evaluate.py` | plots and the direction-accuracy sweep |
| `rtl/` | `pdm_rx`, `cic_decim`, `fir_dc`, `beamformer`, `bf_pkt`, `udp_tx`, `bf_display`, `bf_core` |
| `board/`, `constraints/`, `scripts/build.tcl` | Nexys A7 top, pins, Vivado batch build |
| `dv/` | `test_bf.py` (RTL vs model), `test_model.py`, `tb/bf_tb.sv` |
| `host/bf_listen.py` | PC receiver: text radar, WAV recording |
