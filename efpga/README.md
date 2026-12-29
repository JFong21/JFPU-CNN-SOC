# efpga: an FPGA inside the FPGA

A small reconfigurable logic fabric written in SystemVerilog, built into the Nexys A7 like any
other design, and an open-source flow that turns Verilog into a bitstream for it. The point is
to see the FPGA flow from the inside: what synthesis, packing, placement, routing, timing and a
bitstream really are, by writing each of them. The beginner's guide is
[docs/learn/63-fpga-in-an-fpga.md](../docs/learn/63-fpga-in-an-fpga.md).

```
 my.v + my.pins ──► Yosys ──► pack ──► place ──► route ──► timing ──► my.jfb ──USB-UART──► fabric on the board
                   (LUT4+FF)  (BLEs)  (annealing) (PathFinder) (divider)  (17,600 bits)     (efprog.py)
```

## The fabric

| | |
|---|---|
| grid | 8 x 8 tiles |
| tile | 4 BLEs: a 4-input LUT and a D flip-flop each, one output (flip-flop or LUT) |
| routing | unidirectional wires one tile long, 6 per tile side per direction; every wire is the output of a 23:1 mux (other sides' arriving wires, the tile's BLE outputs, constant 0) |
| BLE inputs | 29:1 mux each (every arriving wire, the tile's own BLE outputs, constant 0) |
| pads | 192 around the edge; 16 switches + 5 buttons in, 16 LEDs + 8 digit anodes + 8 segments out, with an output enable per pad |
| configuration | one 17,600-bit shift chain; file header + CRC-32 checked before the fabric runs (DONE) |
| clock | one global clock: an enable every `div` host clocks (div >= 4, set by the flow's timing) |
| reset | global set/reset at DONE loads every flip-flop with its Verilog initial value |

The same architecture is described once in [flow/device.py](flow/device.py); the RTL
([rtl/ef_tile.sv](rtl/ef_tile.sv), [rtl/ef_fabric.sv](rtl/ef_fabric.sv)) builds the same
muxes in the same bit order, and the tests check that the two agree.

## Use it

```
make -C efpga examples                 # all examples -> efpga/build/<name>.jfb, .rpt, .svg
python3 efpga/flow/efflow.py my.v --top my --pins my.pins -o build/my.jfb
python3 efpga/flow/efprove.py my.v --top my --pins my.pins     # formal: bitstream == Verilog
```

A pin file names the board pin of every port bit, as an XDC does:

```
set_io pause  SW0
set_io led[0] LED0
```

Pins: `SW0`..`SW15`, `BTNC BTNU BTNL BTNR BTND`, `LED0`..`LED15`, `AN0`..`AN7` (active low),
`CA`..`CG`, `DP` (active low). The clock port (whatever the flip-flops are clocked by) needs no
pin. Designs: one clock, flip-flops with synchronous resets only, initial values with
`reg x = 1;`, no memories with ports (small ones become flip-flops), up to 256 BLEs.

On the board (once Vivado has built the fabric, `make -C efpga bit`):

```
python3 efpga/host/efprog.py --port COM6 program efpga/build/hexcount.jfb
python3 efpga/host/efprog.py --port COM6 status
python3 efpga/host/efprog.py --port COM6 readback --check efpga/build/hexcount.jfb
```

LED16 is green when the fabric is configured and red when the last bitstream was refused.

## Examples

| example | what | BLEs | wires | estimate x 1.25 | div | fabric clock | Vivado slowest path |
|---|---|---|---|---|---|---|---|
| blinky | 20-bit counter on LED7..0, SW0 pauses, BTNC clears | 35 | 50 | 87.9 ns | 9 | 11.1 MHz | 67.9 ns |
| adder | 4-bit sum, difference, compare from the switches (no clock) | 17 | 106 | - | 4 | (25 MHz) | - |
| knight | a light running back and forth on 16 LEDs, SW3..0 speed | 64 | 119 | 123.0 ns | 13 | 7.7 MHz | 92.4 ns |
| hexcount | 16-bit hex counter on four 7-segment digits, buttons +1/-1/clear | 96 | 174 | 180.6 ns | 19 | 5.3 MHz | 141.3 ns |
| lock | combination lock (3-1-4-1 on SW3..0, enter with BTNC) | 20 | 87 | 81.3 ns | 9 | 11.1 MHz | 61.1 ns |
| mult | 8 x 8 multiplier, switches to LEDs | 160 | 431 | - | 4 | (25 MHz) | - |

The flow picks `div` from its timing estimate (flow/sta.py with flow/device.py `Delays`) times a
margin of 1.25, rounded up to whole host clocks. `Delays` is a least-squares fit to Vivado's
post-route timing of these examples (`make fabric-sta`, scripts/fabric_sta.tcl: the bitstream as
case analysis on the routed board). The last column is Vivado's slowest path into
a used flip-flop, from `make fabric-sta` on the board build of 2026-12-29: all four clocked
examples PASS (ghigh paths about 10,250 ns of slack, no loops left). The first run, with the old
estimates (no margin), had clocked them at 60, 70, 110 and 50 ns and failed all four. Refit from new runs with
`python3 flow/calibrate.py build/*.fabric_ends.csv`. After configuration, a readback or a
restart the loader waits 1,024 host clocks (`SETTLE`) before the first fabric clock, which
covers the paths from `ghigh`.

## Files

| | |
|---|---|
| `flow/device.py` | the architecture: sizes, mux sources, bit layout, pads, board pins, delays |
| `flow/synth.py` | Yosys script and its JSON netlist -> LUTs and flip-flops |
| `flow/pack.py` `place.py` `route.py` `sta.py` `bitstream.py` | the flow's steps |
| `flow/efflow.py` | the whole flow, reports (`.rpt`, `.ends.csv`) and a floorplan picture (`.svg`, `render.py`) |
| `flow/fabsim.py` | runs a bitstream: decodes the bits as the hardware does |
| `flow/casefile.py` `scripts/fabric_sta.tcl` `flow/calibrate.py` | Vivado's timing of one bitstream on the routed board, and the fit of `Delays` to it |
| `flow/efprove.py` | formal equivalence: the bitstream on the RTL fabric vs the Verilog (Yosys miter + ABC PDR) |
| `rtl/` | the fabric (`ef_tile`, `ef_fabric`) and its loader (`ef_loader`) |
| `board/nexys_a7_ef_top.sv` | the Nexys A7 top; `constraints/nexys_a7_ef.xdc`; `scripts/build.tcl` (Vivado) |
| `host/efprog.py` | PC programmer over the USB-UART |
| `dv/` | tests (`make test`): reference = the design's own Verilog in Icarus Verilog |

## Tests

`make -C efpga test` (about 10 minutes in a 4-core container; needs yosys, iverilog, verilator,
pytest). Every bitstream is checked against the design's own Verilog, cycle for cycle, on the
fabric model, on the RTL fabric and through the board top's pins with the loader; random
designs fuzz the flow; the formal proof covers every input sequence for the examples, and
one-bit mutants show it fails when it should. Testplan section EF in `docs/testplan.md`.

## Status

Simulation and formal, plus a Vivado 2023.2 build of the fabric itself at 100 MHz (WNS +2.718 ns,
WHS +0.026 ns, 23,827 LUTs, 17,375 flip-flops; PR #89), and Vivado's timing of every example's
bitstream on that build (`make fabric-sta`: all PASS). No design has been loaded on the board
yet (EF-10 in the testplan). The fabric's routing is combinational loops by construction, which
Vivado reports (`scripts/build.tcl` downgrades that check), and the board's timing can't cover a
design inside the fabric: the flow's estimates times a 1.25 margin and the loader's divider do
that, and `make fabric-sta` checks each bitstream against Vivado's delays.
