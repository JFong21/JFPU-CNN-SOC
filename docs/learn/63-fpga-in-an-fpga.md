# 63. An FPGA inside the FPGA: the whole flow, written by hand

Every design in this repo goes through the same black box: Vivado reads Verilog and, many minutes
later, writes a `.bit` file that makes the Artix-7 behave like the design. This guide opens the
box by building a much smaller one. `efpga/` is a reconfigurable fabric written in
SystemVerilog (an "FPGA" of 256 logic cells that itself runs inside the Artix-7) and a flow, in
about 1,700 lines of Python plus Yosys, that compiles Verilog into a bitstream for it:
synthesis, packing, placement, routing, timing, bitstream generation, a loader on the board,
and a formal proof that the bitstream really is the design.

What you'll meet:

- what an FPGA is made of: look-up tables, flip-flops, routing muxes, pads and a configuration
  memory, and how the bits in the memory become a circuit
- LUT mapping with Yosys and ABC, and why every flip-flop with an enable becomes a plain one
- packing: why a LUT and a flip-flop share a cell only sometimes
- placement by simulated annealing, and why it is "annealing"
- routing by negotiated congestion (PathFinder), the algorithm inside every FPGA router
- static timing on a routed design, and why Vivado cannot time a design inside this fabric
- the bitstream: header, payload, CRC, DONE, global set/reset, and why a real FPGA keeps its
  wires quiet while it loads
- testing a compiler: a reference simulator, a fuzzer, and a formal equivalence check (and how
  a proof that passes can still be wrong)

## 63.1 The fabric

```
   north pads (BTNC..BTND)
   ┌─────┬─────┬─────┬─ ─ ─┬─────┐
   │tile │tile │tile │     │tile │         a tile:
   ├─────┼─────┼─────┼─ ─ ─┼─────┤           4 x BLE (LUT4 -> D flip-flop, one output)
 W │     │     │     │     │     │ E         16 BLE input muxes (29:1)
 SW│     │  8 x 8 tiles      │     │LED        24 output wire muxes (23:1): 6 wires out of each side
   │     │     │     │     │     │
   ├─────┼─────┼─────┼─ ─ ─┼─────┤
   │tile │tile │tile │     │tile │
   └─────┴─────┴─────┴─ ─ ─┴─────┘
   south pads (AN0..7, CA..DP)
```

A **BLE** (basic logic element) is a 4-input look-up table followed by a flip-flop. A LUT is a
16-bit memory: its four inputs are an address, and the bit stored there is the output. Any
function of four inputs is just a different 16 bits. One configuration bit chooses whether the
BLE's output is the flip-flop or the LUT itself; another is the flip-flop's initial value.

Tiles talk through **wires one tile long, one direction each**. Every tile drives six wires out
of each of its four sides; each wire is the output of a mux whose inputs are the wires arriving
from the other three sides, the tile's four BLE outputs and a constant 0. Selecting an arriving
wire continues it straight on or around a corner, so a signal crosses the chip hop by hop. Each
BLE input has a mux too, over every arriving wire and the tile's own outputs. Wires that would
arrive from outside the grid come from **pads**, and wires leaving the grid go to pads. This is
how commercial FPGAs have routed for many generations (direction-fixed wires, each driven by a
mux; theirs are longer and far more numerous); older FPGAs used bidirectional wires with pass
transistors.

All the choices (16 LUT bits, the flip-flop bits, a 5-bit select for every mux, an output enable
per pad) are **configuration bits**: 272 per tile, 17,600 in all. They sit in one long shift
register, the configuration chain. Load different bits, get a different circuit.

`efpga/flow/device.py` describes this once: the sizes, each mux's sources in order, where each
bit sits in the chain, which pad is which board pin. The RTL builds the same muxes in the same
order, and the tests make sure the two never disagree.

Why 6 wires per side and not 4? The first version had 4, and the 8x8 multiplier example (160
of the 256 BLEs) would not route: PathFinder stopped with 22 wires still wanted by two nets. 5
left 2. 6 routes it in 5 iterations. Channel width is the first thing an FPGA architect sizes,
by exactly this experiment on many designs.

## 63.2 Synthesis: Verilog to LUTs (flow/synth.py)

Yosys does the logic synthesis. The script is short:

```
synth -run :fine              # parse, flatten, find adders/FSMs/memories, optimize
memory_map; techmap           # memories to flip-flops, everything to single-bit gates
dfflegalize -cell $_DFF_P_ 01 # every flip-flop -> plain D flip-flop with an initial value
abc -lut 4                    # ABC covers the gates with 4-input LUTs
```

`dfflegalize` is where the fabric's limits show. Our flip-flop has a D input and a clock, nothing
else. A flip-flop with an enable becomes a plain one with a mux in front (`d = en ? x : q`), which
ABC then folds into a LUT; a synchronous reset becomes an AND gate. An asynchronous reset cannot
be made from logic in front of a flip-flop, so Yosys refuses it and the flow says so. Real
FPGAs give the flip-flop enable, reset and set pins exactly so that this logic doesn't cost LUTs.

ABC's LUT mapper covers the gate network with cones of at most four inputs, trying to minimize
depth first and then area. The result (`*_synth.json`) is read into `Lut` and `Ff` objects. A
LUT input tied to a constant is folded into the table, so the fabric never routes a constant.

## 63.3 Packing (flow/pack.py)

A BLE has one output. So a LUT and the flip-flop it feeds can share a BLE only when nothing else
needs the LUT's output; otherwise the LUT gets its own BLE and the flip-flop another, with its
LUT set to copy input 0 (table `0xAAAA`). blinky's counter packs perfectly (each bit's next value
is one LUT); its carry logic needs LUT-only BLEs. Real FPGAs pack further: BLEs into clusters
that share local routing (a Xilinx 7-series CLB: 8 LUTs and 16 flip-flops in two slices). Here each tile's input
muxes already see every wire, so the placer places BLEs one by one.

## 63.4 Placement by simulated annealing (flow/place.py)

Every BLE needs a slot (tile and position), every port the pad its pin constraint names. A
port with no constraint is an error, as Vivado's "unconstrained I/O" check is. A good placement
puts connected BLEs close together, because every tile a signal crosses is a mux hop: delay,
and one more wire taken.

The cost is the estimated wiring: for every net, the half-perimeter of the box around its
terminals, times a factor that grows with the number of terminals. The placer starts from a
random placement and repeats: pick a BLE, pick a slot near it, swap, see how the cost changed.

- A swap that lowers the cost is always kept.
- A swap that raises it by d is kept with probability e^(-d/T).

T, the temperature, starts high: nearly every swap is kept and the placement wanders out of bad
corners. Then T falls a little after each batch of moves, faster when most moves are being
accepted (nothing useful happens) and slower in the middle range where the structure forms. The
distance a BLE may jump shrinks with it, so late moves are local polishing. This is the schedule
of VPR, the academic FPGA tool (Betz and Rose, 1997), and the name comes from metallurgy: cooling
a metal slowly lets its atoms find a low-energy arrangement. The report (`build/<design>.rpt`)
lists every temperature: watch the acceptance rate fall from 0.97 to almost 0.

## 63.5 Routing with PathFinder (flow/route.py)

The routing resources are a graph: a node for every wire, every BLE input pin, every BLE
output and every input pad; an edge a -> b when b's mux can select a (3,008 nodes). Routing a
net means choosing a tree in the graph from its source to all its sinks; the bitstream then sets
every mux on the tree to select its parent. Two nets may not share a node.

Routing nets one at a time fails: the first nets take the best wires and the last ones find
nothing. PathFinder (McMurchie and Ebeling, 1995) routes every net as if it were alone, lets them
overlap, and then makes overlap expensive:

```
cost(node) = (base + history) * (1 + pres_fac * nets_already_on_it)
```

Every iteration, every net is ripped up and routed again with these costs. `pres_fac` grows each
iteration (overlap now gets more expensive), and `history` grows on every node still shared at
the end of an iteration (a wire that is always fought over gets expensive for good). Nets that
have other options drift away; the net that really needs a contested wire keeps it. The report
shows it working on the multiplier:

```
iteration  1: 22 overused nodes, 387 wires used, pres_fac 0.50
iteration  2: 18 overused nodes, 392 wires used, pres_fac 0.80
iteration  3: 11 overused nodes, 404 wires used, pres_fac 1.28
iteration  4:  1 overused nodes, 426 wires used, pres_fac 2.05
iteration  5:  0 overused nodes, 431 wires used, pres_fac 3.28
```

The nets spread out (387 wires become 431) until no wire carries two nets.

Each net is routed sink by sink with A*, a shortest-path search guided by the Manhattan distance
to the sink, starting from every node already in the net's tree so later sinks branch off it.
`flow/render.py` draws the result (`build/<design>.svg`):

![hexcount placed and routed: BLEs blue (LUT only) and orange (LUT and flip-flop), wires coloured by net, pads labelled](img/63-hexcount-floorplan.png)

## 63.6 Timing (flow/sta.py)

Each element has a delay (`device.Delays`): a wire mux hop 4.1 ns, a BLE input mux 2.5 ns, a LUT
2.2 ns. Static timing pushes arrival times from every start point (flip-flop outputs, input pads)
along the routed trees and through the LUTs, in topological order, to every end point; the
slowest path into a flip-flop sets the fabric clock period. hexcount's worst path is 144.5 ns
(through the 16-bit counter's carry logic, made of LUTs: 19 wire hops and 14 LUTs). The flow
then multiplies by a margin of 1.25 and rounds up to whole host clocks: 180.6 ns needs 19, so
the fabric clock is 100 MHz / 19 = 5.3 MHz. The board's loader runs the fabric flip-flops once
every `div` host clocks, and the flow writes `div` into the bitstream.

Where do the delays come from? The first table came from `efpga/scripts/est.sh`, which
synthesizes one of each element between flip-flops with Yosys and measures it with this repo's
depth estimator (docs/learn/31): wire 2.4, input mux 2.4, LUT 2.0 ns, and no margin. Then
Vivado timed the six examples on the routed board (below), and every slowest path came out
1.29x to 1.65x the estimate: blinky 68.7 ns where the flow said 51.5 and clocked it at 60. The
miss was almost all in the wires. A hop between tiles in the real chip is a LUT6 + MUXF7 mux
*and* a long net, because Vivado spreads the 64 tiles over most of the die. A least-squares fit
to the 30 slowest endpoints gives wire 4.03 ns and input mux + LUT 4.68 ns, which is the table
now. A fit is not a bound: with it, those endpoints are 0.90x to 1.14x the estimate. So the
margin of 1.25 covers the worst of them with 9% to spare. That is measured on the same
paths the fit came from, on one route of the board: a new route (the loader change below forces
one) or a new design can come out differently, so a bitstream's clock is only checked once
`make fabric-sta` has passed on it. `flow/calibrate.py` redoes the fit
from new Vivado results.

That check came next, on a fresh route of the board (the loader changed) with the new dividers.
All four clocked examples pass, and every slowest path is now just under its estimate:

| example | Vivado slowest path | estimate | x 1.25 | clock period (div) | slack |
|---|---|---|---|---|---|
| blinky | 67.9 ns | 70.3 ns | 87.9 ns | 90 ns (9) | +22.2 ns |
| knight | 92.4 ns | 98.4 ns | 123.0 ns | 130 ns (13) | +37.7 ns |
| hexcount | 141.3 ns | 144.5 ns | 180.6 ns | 190 ns (19) | +48.6 ns |
| lock | 61.1 ns | 65.0 ns | 81.3 ns | 90 ns (9) | +29.0 ns |

Paths from `ghigh` have about 10,250 ns of slack against `SETTLE` + `div`. Adder and mult have
no flip-flops, so nothing is timed. The run also wrote Vivado's arrival at every used BLE, 392 of
them. The long paths (at least half their design's slowest) are 0.83x to 1.15x the estimate.
The short ones, a LUT or two from their source, run up to 1.6x. That is because every path pays
a fixed start-up cost (the source's clock-to-out and its first net) that is bigger than the
table's 0.5 ns. Short paths never set the clock, so `flow/calibrate.py` fits only the long
ones by default. On this run it gives wire 3.46 ns and input mux + LUT 5.70 ns. The split
moves between runs because longer paths have more of both. The table stays as it is: its
estimates already sit slightly above Vivado for every slowest path.

Why not let Vivado time it? Vivado sees the fabric, not your design: every wire mux can select
a wire that leads back to itself through other muxes, so the netlist is full of combinational
loops, and which paths exist depends on bits Vivado never sees. So the board's XDC tells Vivado
only what is true for every bitstream: hold is checked on every fabric path (a flip-flop's new
value must not race into its neighbour in the same clock), but setup between fabric flip-flops
is a false path, because a fabric path gets `div` host clocks and `div` comes from the loaded
design. A 4-clock multicycle (`DIV_MIN`) looks tempting, but through the mux graph Vivado finds
paths of 5,600 LUTs that no bitstream can build and fails them by 3.6 microseconds. The board's
WNS (+1.669 ns at 100 MHz) is about the loader, the UART and the pins; it says nothing about the
design you load. What holds the fabric's flip-flops to `div` is the loader: a flip-flop loads
only on `ce`, once every `div` host clocks. After `ghigh` falls (end of configuration or of a
readback) or a restart (`'G'`), the loader waits `SETTLE` = 1,024 host clocks before the divider
starts. The board bench checks both on every clock of every test. The restart wait fixed a real
bug: `'G'` reloads every flip-flop at whatever phase the divider is in, and the next load could
come 1 clock later. The bench caught it (10 clocks apart at div 13) once it counted a restart as
a load.

For one bitstream Vivado *can* time the fabric: fix every configuration flip-flop to its bit
with `set_case_analysis` and the mux graph collapses into exactly your routed design.
`scripts/fabric_sta.tcl` does that on the routed board (`make -C efpga fabric-sta` after
`make bit` and `make examples`; `flow/casefile.py` turns a `.jfb` into the constants). It times
the paths into every input pin (D, and CE/R/S if Vivado moved logic there) of every flip-flop the bitstream enables against `div` host clocks, with Vivado's
post-route delays, and writes Vivado's arrival next to the flow's estimate for every used BLE
(`<name>.fabric_ends.csv`, which `flow/calibrate.py` reads). Two lessons from its first run:

- Only enabled flip-flops are endpoints. A BLE used as a plain LUT still has a flip-flop that
  loads the LUT's output every fabric clock, but its output select picks the LUT, so nothing
  reads that flip-flop. The first version timed it anyway, so the adder (no flip-flops at all)
  "failed".
- Paths from `ghigh` are 13 to 19 ns longer than the design's own, because `ghigh` gates every
  wire mux and reaches all of them through one big net. It only falls at the end of
  configuration or readback, so it gets its own budget: `SETTLE` + `div` host clocks.

The script refuses to say PASS if any loop is left (a sign that some bit didn't become a
constant), if an endpoint isn't found, or if an enabled flip-flop has no path where the flow
has one. What it does not time: paths to output pins. The pin registers load every host clock,
so an LED can show a half-settled value for a few host clocks after a fabric clock, or after a
readback ends (the ghigh paths), which no eye sees. A design with no flip-flops at all (adder,
mult) has nothing to time, and the result line says so. This is how eFPGA IP and FPGA overlays are built: the host tool signs off the fabric,
the fabric's own flow signs off the designs in it.

Without carry chains, a 20-bit counter's carry ripples through LUTs. Real FPGAs add a dedicated
carry chain (CARRY4 in the Artix-7) next to each LUT for this reason.

## 63.7 The bitstream and the loader (flow/bitstream.py, rtl/ef_loader.sv)

```
'JFB1' | NX NY W N | div | 0 | nbits | 2,200 payload bytes | CRC-32
```

The loader on the board does what a real FPGA's configuration logic does:

1. `'P'` starts configuration: DONE low, every flip-flop held in reset (**GSR**), every wire and
   BLE output held at 0 (**GHIGH**). A half-loaded configuration could otherwise connect an
   inverting LUT into a ring and oscillate; Xilinx parts hold their interconnect the same way.
2. The header must be for this fabric (8x8, W 6, N 4), the right length, and a divider of at
   least 4. Otherwise `'E'` and a code, and the rest of the file is drained.
3. The payload shifts into the chain, eight bits per byte; the CRC accumulates.
4. If the CRC matches: DONE high, GHIGH off, and one clock later GSR off, so every flip-flop
   starts from its init bit. The board's outputs follow their pads only now, and only the pads
   whose output-enable bit is set (an unused pin stays at its idle level, as an unused pin of
   a real FPGA floats with a pull resistor). LED16 turns green.
5. If not, the fabric stays dark and LED16 turns red.

`'R'` reads the configuration back by rotating the chain once (bit 0 out and back in at the top)
while the design pauses: no fabric clock enable, GHIGH on while the chain moves, the pins
frozen at their last values. `'S'` reports status, `'G'` pulses GSR to restart the design.

The review of this loader found a one-clock race in the pause. The clock enable is a register,
so it is decided a clock ahead. When `'R'` arrived in the very clock the divider fired, the
enable was already on its way while GHIGH went up in the same clock: one clock later every
flip-flop loaded its LUT's value with every wire held at 0, and the paused design came back
corrupted (and that load broke the 4-clock timing the XDC promises Vivado). It hit one
readback in `div`. The original test did one readback at the end and never looked at the
design afterwards. The fix holds the enable off in the clock `'R'` arrives, and the board
bench now checks on every clock of every test that no fabric flip-flop loads within 4 clocks
of GHIGH falling, plus a test that reads back at every phase of the fabric clock and compares
all 256 flip-flops before and after.
`efpga/host/efprog.py` is the PC side: about 20 ms per bitstream at 1 Mbaud.

Inputs pass through a two-flop synchronizer and then an input register that loads with the
fabric clock, so a design sees its pins one fabric clock after they change and every path
in the fabric starts at a fabric clock edge.

## 63.8 Checking it

A compiler is only as good as its tests. The reference for every design is its own Verilog, run
in Icarus Verilog (`efpga/dv/efcheck.py`). The same random inputs go to:

- **the fabric model** (`flow/fabsim.py`): decodes the bitstream bit by bit with device.py's
  layout, as the hardware does, and evaluates the muxes and LUTs. It knows nothing about the
  flow's netlist, so a bug in the flow can't hide in a shared data structure.
- **the RTL fabric** (Verilator), with the chain shifted in bit by bit, then read back.
- **the whole board top**, loaded over its UART pin at 1 Mbaud and driven from its switch and
  button pins, with the LEDs and display compared every fabric cycle.

Outputs must match every cycle. Then a **fuzzer** (`dv/randdesign.py`) writes random designs:
registers with random initial values and random arithmetic, logic, compares and slices between
them. It found a real bug on its first run: initial values whose Yosys attribute was wider than
the register were read as 0. None of the hand-written examples had a nonzero initial value.

Tests try the inputs they try. `flow/efprove.py` covers all of them. Yosys reads the design's
Verilog (gold) and the RTL fabric with the bitstream as its configuration's initial value and
the shift input tied off (gate). Constant configuration folds the 17,600 chain flip-flops and
every mux away, leaving about one cell per BLE. `miter -equiv` joins the two into a circuit
whose single output rises if gold and gate ever disagree, and ABC's PDR (property-directed
reachability) proves it never can, from the initial state, for any inputs, in any number of
cycles. All six examples prove, the multiplier in about 40 s.

The first version of the proof passed everything, including a deliberately broken bitstream.
The miter's assertion was being dropped on the way to ABC, so ABC proved a circuit with nothing
in it. A proof that passes is not evidence until you have seen it fail. So the tests flip single
configuration bits of a working bitstream (a LUT entry, a flip-flop's init and enable, a routing
select, a pad's output enable); whenever simulation sees a difference the proof must fail with
a counterexample, and `efprove.py` refuses a miter that folds to nothing. The miter compares
pad values, which the board shows only where the pad's output-enable bit is set, so the proof
also requires those bits to be exactly the design's output pads (a mutant that cleared one
passed the fabric model, which ignores those bits, and the old proof).

## 63.9 Size and timing of the fabric itself (estimates, no Vivado)

`make -C efpga est` (Yosys `synth_xilinx` for the Artix-7):

| | LUTs | flip-flops | MUXF7/F8 |
|---|---|---|---|
| one tile (4 BLEs, its muxes) | 485 | 4 (+272 configuration bits outside it) | 48 / 16 |
| whole board top (64 tiles, chain, loader, UART, pins) | 30,157 (48% of the A100T) | 17,319 (14%) | 3,210 / 988 |

Yosys counts about 20% more LUTs than Vivado on this repo's designs (docs/learn/31), so expect
roughly 25k in Vivado. The element delays behind `device.Delays` (each between flip-flops,
clock-to-out and setup included): a wire mux 2.8 ns, a BLE input mux up to 3.4 ns, a LUT with
its output select 2.8 ns, three to four logic levels each.

The configuration chain is most of the flip-flops; the routing muxes are most of the LUTs. That
is the price of programmability: a 4-input LUT in the fabric costs about 120 Artix-7 LUTs of
muxes and wires around it. Commercial FPGAs pay the same way, in transistors: most of an FPGA's
area is routing.

## 63.10 What's left

- The board (testplan EF-10): Vivado 2023.2 builds the fabric at 100 MHz (WNS +2.718 ns, WHS
  +0.026 ns, 23,827 LUTs, 17,375 flip-flops; synthesis not timing driven, the XDC read after
  it), and `make fabric-sta` passes for every example with the dividers above. Nobody has
  loaded a design on the board yet.
- Fabric timing is a fit to Vivado plus a 1.25 margin. It was checked on two routes of the
  board, but only for these six designs; a new design is signed off only by its own
  `make fabric-sta`. Measuring a few paths on the board (a ring oscillator in the fabric,
  counted by the host) would check the fit against silicon.
- Carry chains, longer wires (length 2 or 4), clusters with local crossbars, block RAM tiles,
  timing-driven placement: each is a step toward a real architecture and a good next exercise.

## Try this

1. `make -C efpga examples`, then open `efpga/build/mult.svg`. Re-run the multiplier with
   `Device(W=5)` and `Device(W=8)`: find the smallest channel width that routes each example.
2. Read the placement section of `build/blinky.rpt`. Run with `--effort 0.1` and `--effort 4`:
   what happens to the wiring estimate and to the fabric clock?
3. Add a `const1` source to every mux (index 1 after `const0`). What do device.py, ef_tile.sv
   and the flow need? Which designs get smaller?
4. Write a 4-bit Johnson counter for the LEDs, build it, and prove it. Then break your pin file
   (swap two LEDs): does the proof notice? Why or why not?
5. Change `PASS` packing so a flip-flop fed by an input pad takes the pad's wire directly. Which
   part of the BLE would need to change in RTL?
