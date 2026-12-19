# 16. Systolic array design tradeoffs

[Guide 3](03-conv-on-a-mac-array.md) explained how this repo's accelerator runs a convolution
on an 8x8 output-stationary systolic array, and [guide 4](04-accelerator-rtl.md) walked through
its RTL. Both took that design as given. This guide asks the question an architect asks first:
**which array, and which dataflow?**

To answer it with numbers instead of opinions, `rtl/systolic/` has three complete GEMM engines,
each parameterized for any power-of-two array size, and `study/systolic/` runs both of this
repo's networks through every combination in simulation, checks every output against a plain
matrix multiply, and measures the cycles. Vivado then implements each one at 100 MHz for LUTs,
DSPs, block RAMs and timing slack. Formal proofs (guide 15) cover all three engines and found a
bug that the simulations had missed.

| file | what it is |
|---|---|
| `rtl/systolic/gemm_os.sv` | output-stationary engine; `PIPE=0` is the scheme of `rtl/accel` (it reuses the same `pe_array`), `PIPE=1` runs tiles back to back |
| `rtl/systolic/os_pipe_array.sv` | the array behind `PIPE=1`: a "first" flag rides the wavefront, shadow registers hold finished sums |
| `rtl/systolic/gemm_ws.sv`, `ws_array.sv` | weight-stationary engine and array (the dataflow of Google's TPU v1) |
| `rtl/systolic/sa_gemm.sv` | the top: `DF` 0, 1, 2 picks the engine, `R` x `C` the array (powers of two, at least 2) |
| `study/systolic/sweep.py` | builds 15 Verilator models, runs 165 layer GEMMs, checks results and the cycle formulas |
| `study/systolic/ooc.tcl` | Vivado out-of-context place and route of one variant at 100 MHz |
| `study/systolic/charts.py` | the charts in this guide |
| `formal/systolic/` | end-to-end formal checks of all three engines |

```sh
make -C study/systolic smoke        # quick: a few random GEMMs on 11 variants
python3 study/systolic/sweep.py     # the whole study, about 4 minutes
python3 study/systolic/charts.py    # redraw docs/learn/img/systolic_*.svg
make -C formal systolic             # the formal checks, about 25 minutes
vivado -mode batch -source study/systolic/ooc.tcl -tclargs 1 16 16   # one variant's resources and WNS
```

## 16.1 Everything is a matrix multiply

Every layer of both networks becomes one GEMM (general matrix multiply) by **im2col** (guide 3.2):

```
OUT[m][n] = sum over k of A[m][k] * W[k][n]

  M = output positions   (H_out x W_out)
  K = reduction length   (C_in x KH x KW)
  N = output channels    (C_out)
```

| network | layer | M | K | N | MACs |
|---|---|---:|---:|---:|---:|
| MNIST | conv1 | 676 | 9 | 8 | 48,672 |
| | conv2 | 121 | 72 | 16 | 139,392 |
| | fc | 1 | 400 | 10 | 4,000 |
| detector | c1 | 4800 | 27 | 12 | 1,555,200 |
| | c2 | 1200 | 108 | 24 | 3,110,400 |
| | c3 | 1200 | 216 | 48 | 12,441,600 |
| | c4 | 300 | 432 | 48 | 6,220,800 |
| | c5 | 300 | 432 | 96 | 12,441,600 |
| | c6, c7 | 80 | 864 | 96 | 6,635,520 each |
| | head | 80 | 864 | 5 | 345,600 |

Notice how different the shapes are. MNIST conv1 has a huge M and a tiny K. The FC layer has
M = 1 (one image, one output position). The detector's late layers have small M and big K.
**The whole design question is how well each dataflow copes with each shape.**

The study engines take A and W already laid out in memory (the real accelerator computes
im2col addresses on the fly in its AGU, guide 4). That keeps the comparison about the array
and the dataflow, not the address generator.

## 16.2 A systolic array, and what "stationary" means

An R x C systolic array is a grid of processing elements (PEs). Each PE multiplies two int8
numbers and adds the product to an int32 sum, every cycle. Data enters at the edges and moves
one PE per cycle, so each PE only talks to its neighbours. That is what makes it fast in an
FPGA: no long wires, no big multiplexers, every path is one PE long.

There are three operands: A (activations), W (weights) and the partial sums of OUT. In
a systolic array **one of them stays put in the PEs** while the other two flow through.
Which one stays is the **dataflow**:

| dataflow | stays in each PE | flows right | flows down | a tile is |
|---|---|---|---|---|
| output-stationary (OS) | one OUT sum | A (row i = position m) | W (column j = channel n) | R positions x C channels, for all K |
| weight-stationary (WS) | one weight | A (row i = index k) | partial sums | R k-values x C channels, for all M |
| input-stationary (IS) | one activation | W | partial sums | the mirror image of WS, with A and W swapped |

Input-stationary is WS with the roles of A and W exchanged, so its behaviour is WS's with M and
N swapped. It is not built here; everything said about WS applies to it with that swap.

### Output-stationary, tile by tile (`os`, the current accelerator)

```
         W[k][j] for j = 0..C-1, skewed: column j starts j cycles late
            |    |    |    |
            v    v    v    v
A[m][k] -> PE  PE   PE   PE      each PE: acc += a * w
rows i,  -> PE  PE   PE   PE      a moves right, w moves down,
skewed   -> PE  PE   PE   PE      acc stays: it is OUT[m0+i][n0+j]
         -> PE  PE   PE   PE
```

One tile: reset the sums (LOAD, 1 cycle), stream K values of k (FEED, K cycles), wait until
the last values have rippled to the far corner (WAIT, R + C + 1 cycles), read the C columns of
results out (DRAIN, C cycles). Then the next tile.

```
cycles = ceil(M/R) * ceil(N/C) * (K + R + 2C + 2) + 3
```

The `R + 2C + 2` is pure overhead. When K is big (detector c6, K = 864) it hardly matters.
When K is small (MNIST conv1, K = 9, on 8x8: 9 useful cycles out of 35) it dominates.

### Output-stationary, pipelined (`os_pipe`)

The overhead exists because LOAD resets every accumulator at the same moment, so the array
must be empty first. But data reaches PE(i,j) i + j cycles after it enters. If the "start of a
new tile" signal travels *with the data*, each PE can switch to the new tile exactly when the
new tile's data arrives, and tiles can follow each other with no gap.

That is `os_pipe_array.sv`. A `first` bit rides along with the first element of each tile.
When it reaches a PE, the PE copies its finished sum into a **shadow register** and starts
the new sum from the new product, in the same cycle. The engine reads the shadow registers out
while the accumulators already work on the next tile.

```
cycles = ceil(M/R) * ceil(N/C) * max(K, R, C) + R + C + 6
```

A tile now costs max(K, R, C) cycles instead of K + R + 2C + 2. Why the max: reading the C
columns of shadows takes C cycles, and a shadow must not be overwritten before it is read,
which takes R cycles to become true for every row. When K is smaller than R or C, the engine
feeds zeros to pad the tile out. The price: one more 32-bit register per PE (a 16x16 array
has 256 x 32 = 8,192 extra flip-flops) and a few flag bits.

### Weight-stationary (`ws`)

```
          (nothing enters at the top: partial sums start at 0)
A[m][k] -> PE  PE  PE  PE      each PE holds W[k0+i][n0+j]
row i =  -> PE  PE  PE  PE      psum_out = psum_in + a * w
k0+i,    -> PE  PE  PE  PE      a moves right, partial sums move down
skewed   -> PE  PE  PE  PE
            |   |   |   |
            v   v   v   v      C partial sums per cycle, one per output channel
          deskew, then OUT[m][n0+j] += (read, add, write the output memory)
```

The array holds an R x C block of the weight matrix. Every cycle one output position m
streams in (R values of A, for k = k0 .. k0+R-1) and the bottom produces C partial sums for
it. When K > R the dot product is split across several weight tiles, so the engine reads the
running sum from the output memory, adds, and writes it back.

Loading R x C weights takes R cycles. Each PE has a second, **shadow** weight register, so the
next tile's weights load row by row in the background while the current tile streams; a `swap`
bit travels one cycle ahead of the first activation of the next tile, so each PE copies the
new weight into its active register the cycle before the new data reaches it. (Running the
flag one cycle ahead keeps a multiplexer out of the multiplier's input, which is what lets
Vivado map the PE onto a DSP48; section 16.5 shows what happened before that change.) (TPU v1 does the same: its weight FIFO and double-buffered weights
are exactly this.)

```
cycles = ceil(K/R) * ceil(N/C) * max(M, R, C) + 2R + C + 8
```

The roles of M and K have swapped compared with output-stationary: WS wants many output
positions per weight tile (big M), OS wants a long reduction per output tile (big K).

## 16.3 What the numbers say

Every number below is a measured simulation cycle count, start pulse to done pulse, with
every output checked against a C++ matrix multiply. Each one also matches the formula above
exactly (`sweep.py` checks this; 165 GEMMs, 0 mismatches), so you can trust the formulas for
shapes not listed. **MAC utilization** is useful MACs / (cycles x R x C): the fraction of the
array doing real work.

![Cycles per inference against array size](img/systolic_cycles.svg)

![MAC utilization against array size](img/systolic_util.svg)

| array | PEs | MNIST os | MNIST os_pipe | MNIST ws | detector os | detector os_pipe | detector ws |
|---|---:|---:|---:|---:|---:|---:|---:|
| 4x4 | 16 | 19,689 (61%) | 13,212 (91%) | 14,028 (86%) | 3,277,424 (94%) | 3,099,712 (>99%) | 3,103,360 (99%) |
| 8x8 | 64 | 6,972 (43%) | 3,935 (76%) | 4,426 (68%) | 877,496 (88%) | 787,064 (98%) | 791,056 (98%) |
| 8x16 | 128 | 6,610 (23%) | 3,002 (50%) | 3,361 (45%) | 482,412 (80%) | 406,104 (95%) | 408,440 (94%) |
| 16x16 | 256 | 3,972 (19%) | 1,778 (42%) | 1,849 (41%) | 248,506 (78%) | 203,236 (95%) | 206,308 (94%) |
| 32x32 | 1024 | 3,541 (5%) | 1,602 (12%) | 1,767 (11%) | 97,168 (50%) | 65,624 (73%) | 63,352 (76%) |

(Full per-layer data: `study/systolic/results/cycles.json` and `cycles.md`.)

**Lesson 1: the overhead of tile-by-tile output-stationary is real, and pipelining removes
it.** On the detector at 16x16, `os` spends 22% more cycles than `os_pipe` for the same
array. On MNIST at 8x8 it is 77% more, because K is tiny. A sanity check against the real
accelerator: its MNIST layers take 8,879 cycles on 8x8 (guide 3), close to `os` 8x8's 6,972;
the difference is the real engine's per-output-row tiling and bias reads.

**Lesson 2: a bigger array stops paying off when the layers are smaller than it.** Going
from 16x16 to 32x32 quadruples the PEs but only cuts MNIST from 1,778 to 1,602 cycles
(`os_pipe`). MNIST conv1 has N = 8 output channels: on a 32-wide array, 24 of every 32
columns compute zeros. The FC layer has M = 1: on 32 rows, 31 compute nothing. Utilization
falls to 12%. Even the detector, which has much bigger layers, drops to about 73% at 32x32.

**Lesson 3: the dataflow should match the shape.** Look at the detector, layer by layer:

![Detector utilization per layer on 16x16](img/systolic_layers_16x16.svg)

- **c1** (M = 4800, K = 27, N = 12): K is tiny, so `os` is mostly overhead (26%).
  `ws` uses only 27 of 32 rows (two k tiles of 16) and 12 of 16 columns (63%). `os_pipe`
  wastes only the 4 missing columns (75%).
- **c3 to c7** (K = 216 .. 864): everyone is near 100% except `os`, which still loses 5 to 20%
  to WAIT and DRAIN.
- **head** (N = 5): every dataflow wastes 11 of 16 columns. Nothing but a different array
  shape fixes that.

And MNIST on 8x8:

![MNIST utilization per layer on 8x8](img/systolic_layers_8x8.svg)

- **conv1** (K = 9): `os` 26%, `ws` 55% (9 of 16 rows in two k tiles), `os_pipe` 97%.
- **conv2** (M = 121, K = 72): `ws` wins with 99%; `os_pipe` 94% because 121 positions don't
  fill 16 tiles of 8 evenly.
- **fc** (M = 1): 7 to 8% for every dataflow. With one image there is one output position,
  and a 2D array needs two big dimensions. The standard fix is **batching**: classify 8 images
  at once and M = 8. That is why datacenter accelerators like big batches.

**Lesson 4: pipelined OS and WS end up close; the difference is elsewhere.** On the
detector the two pipelined dataflows are within 4% of each other at every size (WS wins at
32x32), on MNIST `os_pipe` is 4 to 12% ahead. Where they really
differ is in what they cost to build and how much memory bandwidth they need, which is next.

## 16.4 What each dataflow costs in hardware

Per cycle, at full speed:

| | os / os_pipe | ws |
|---|---|---|
| A read | R bytes | R bytes |
| W read | C bytes | C bytes, but only R cycles per tile |
| partial sums | stay in the PEs | **C int32 read and C int32 written to the output memory every cycle** |
| results out | C cycles of R int32 per tile | (already in the output memory) |
| registers per PE | 8-bit a and w pipeline, 16-bit product, 32-bit sum (+32-bit shadow for os_pipe) | 8-bit a pipeline, two 8-bit weights, 32-bit partial sum on its way down |
| extra | | deskew lines on the C outputs: 32 x C(C-1)/2 flip-flops |
| maps to a DSP48 as | multiply-accumulate (P feeds back to itself) | multiply-add with the sum from the PE above (the PCIN cascade) |

The weight-stationary output memory needs read-modify-write every cycle: C x 32 bits wide,
both ports busy. Output-stationary keeps its sums inside the PEs and only writes finished
results. On an FPGA, wide RAMs mean many block RAM tiles, and that is where WS pays.

The Vivado results (`study/systolic/results/ooc.csv`, out-of-context place and route on the
Nexys A7's XC7A100T, 10 ns clock) are in the next section.

## 16.5 Resources and timing at 100 MHz

`study/systolic/ooc.tcl` implements one variant on its own (out of context) for the Nexys
A7's XC7A100T against a 10 ns clock, and appends a line to `study/systolic/results/ooc.csv`
(LUTs, flip-flops, block RAM tiles, DSP slices, worst negative slack). The memories are
`sa_gemm`'s defaults, the same for every variant: A 16 KB, W 16 KB, OUT 8K int32 (32 KB),
each as wide as the array edge it feeds. (The simulations used much bigger memories so
the detector's largest layer fits in one go; those would not fit on this part.)

The study went through two rounds. The first version of the RTL is measured here, the
lessons it taught are below, and section 16.5.1 shows the second version that applied them.
Raw data: `study/systolic/results/ooc_v1.csv` (first) and `ooc.csv` (current).

![LUTs, DSP slices and timing slack against array size, first version](img/systolic_resources_v1.svg)

| variant | LUTs | flip-flops | BRAM tiles | DSP48 | WNS (ns) |
|---|---:|---:|---:|---:|---:|
| os 4x4 | 1,994 | 1,332 | 15.5 | 0 | +1.192 |
| os_pipe 4x4 | 1,351 | 1,502 | 15.5 | 14 | +2.074 |
| ws 4x4 | 1,660 | 1,151 | 15.5 | 2 | +1.025 |
| os 8x8 | 6,943 | 4,620 | 15.5 | 0 | +1.255 |
| os_pipe 8x8 | 3,840 | 4,917 | 15.5 | 64 | +0.388 |
| ws 8x8 | 6,123 | 3,556 | 15.5 | 6 | +0.264 |
| os 8x16 | 13,302 | 8,628 | 15.5 | 0 | +0.223 |
| os_pipe 8x16 | 4,767 | 8,120 | 15.5 | 184 | +0.321 |
| ws 8x16 | 11,906 | 6,881 | 15.5 | 14 | +0.230 |
| os 16x16 | 26,335 | 17,106 | 15.5 | 0 | +0.185 |
| os_pipe 16x16 | 16,790 | 19,336 | 15.5 | 217 | +0.123 |
| ws 16x16 | 25,274 | 13,632 | 15.5 | 14 | +0.085 |
| os 32x32 (200T) | 105,103 | 66,906 | 22.5 | 0 | +0.262 |
| os_pipe 32x32 (200T) | 82,705 | 81,902 | 22.5 | 660 | +0.070 |
| ws 32x32 (200T) | 104,407 | 56,246 | 22.5 | 30 | **-0.146** |

The XC7A100T has 63,400 LUTs, 126,800 flip-flops, 135 BRAM tiles and 240 DSP48 slices.
No 32x32 variant fits it (105k to 112k LUTs, and more CARRY4s than it has), so the 32x32 rows
are the larger XC7A200T.

**Lesson 5: Vivado does not always put a multiply-accumulate into a DSP48, and that decides
everything.** Only `os_pipe` got its MACs into DSP slices: 14 for 16 PEs at 4x4, 64 at 8x8, 184 for
128 PEs at 8x16 (so some PEs take more than one), and 217 at 16x16, where Vivado stopped and
left the remaining PEs in fabric. `os` used none and `ws` almost none: their multipliers and adders were built from LUTs
and CARRY4 carry chains, so they cost 50 to 60% more LUTs at 16x16. At 32x32 even `os_pipe` overflows the 100T:
1024 MACs against 240 DSPs puts most of them in fabric whatever the dataflow.
Why: a DSP48E1 has a fixed shape (pre-adder, multiplier, M register, ALU, P register), and
Vivado only maps RTL that matches one of its templates.
- In `ws_array` the weight going into the multiplier is chosen by a multiplexer
  (`s_h ? w_sh : w_act`), and the multiply and the add are in one unregistered step. That shape
  does not match.
- In `pe` (used by `os`), the product register and the accumulator register *do* match the
  multiply-accumulate template. Here it was still built in fabric. The full SoC build of the
  same `pe` gets 43 DSPs for its 64 PEs (README), so the choice depends on the context it is
  synthesized in. When the DSP count matters, don't rely on inference: check
  `report_utilization` and, if needed, force the mapping with `(* use_dsp = "yes" *)` or by
  instantiating the DSP48E1 directly.

**Lesson 6: block RAM is not the limit here.** Every variant uses 15.5 to 22.5 tiles of
135, because the memories are fixed at 64 KB in total. Width adds tiles only at 32x32 (1024-bit
OUT words).

**Lesson 7: as the array grows, the critical path moves from the PE to the wires.** At 8x8
the worst paths are logic: a k_len compare into the FSM (os, +1.255 ns), a fabric
multiply-add inside a PE (ws, 11 logic levels). At 16x16 they are almost all routing:
- `os` 16x16: the FSM state drives the reset/load input of every accumulator (80% route).
- `os_pipe` 16x16: the path starts at the `f_d` flag of PE(5,15) and ends in the
  accumulator of PE(14,6). In the RTL every PE has its own `f_d`, but all PEs on the same
  anti-diagonal (same i+j) hold the same value every cycle, so Vivado merged them into one
  register that now drives the accumulator muxes of many PEs (85% route). Keeping them apart
  (`(* dont_touch *)`, which the second version uses) undoes that.
- `ws` 16x16: the weight-write enable of a row drives the clock enable of all its weight
  registers (95% route, 0 logic levels).
- `ws` 32x32 on the 200T fails by 0.146 ns: from a PE's `swap` flag through the `w_use`
  weight multiplexer into a 13-level fabric multiply-add, exactly the shape that kept these
  MACs out of the DSPs (lesson 5).

The fixes are the classic ones from guide 11: duplicate or pipeline high-fanout control
signals (one copy per row or per group of PEs), and put the MACs into DSP48s so the
multiply-add is a hard block instead of a carry chain.

### 16.5.1 Second version: PEs shaped for the DSP48

Two changes, from lessons 5 and 7:

- `ws_array`: the swap flag now runs one cycle *ahead* of the data, so each PE loads its new
  weight into a plain register the cycle before it is needed. The multiplier sees a register
  (no multiplexer), its product is registered, and the add takes the partial sum from above:
  exactly `A*B -> M -> P = PCIN + M`, the DSP48E1 cascade. Cost: 2 cycles per GEMM.
- Both arrays carry `(* use_dsp = "yes" *)`; `os_pipe_array` marks `f_d` `dont_touch` so the
  per-PE flags are not merged; the row write enables of `gemm_ws` get a `max_fanout`.

`os` is unchanged: it uses the real accelerator's `pe.sv`, which this study does not touch.

![LUTs, DSP slices and timing slack against array size, second version](img/systolic_resources.svg)

| variant | LUTs | flip-flops | DSP48 | WNS (ns) | first version: LUTs, WNS |
|---|---:|---:|---:|---:|---|
| os_pipe 4x4 | 522 | 1,006 | 16 | +2.282 | 1,351, +2.074 |
| ws 4x4 | 377 | 701 | 16 | +2.503 | 1,660, +1.025 |
| os_pipe 8x8 | 893 | 3,250 | 64 | +1.685 | 3,840, +0.388 |
| ws 8x8 | 631 | 1,483 | 64 | +2.202 | 6,123, +0.264 |
| os_pipe 8x16 | 1,507 | 5,955 | 128 | +0.554 | 4,767, +0.321 |
| ws 8x16 | 1,076 | 2,800 | 128 | +0.142 | 11,906, +0.230 |
| os_pipe 16x16 | 4,232 | 12,646 | 240 | +0.403 | 16,790, +0.123 |
| ws 16x16 | 2,545 | 4,732 | 240 | +0.091 | 25,274, +0.085 |
| ws 32x32 (100T) | 74,269 | 61,167 | 240 | does not fit | |
| os_pipe 32x32 (200T) | 37,431 | 59,254 | 740 | does not place | 82,705, +0.070 |
| ws 32x32 (200T) | 28,713 | 29,159 | 740 | does not place | 104,407, -0.146 |

BRAM is unchanged (15.5 tiles; 22.5 at 32x32).

**Lesson 8: get the MACs into the DSPs and the array almost disappears from the LUT count.**
At 16x16, `ws` went from 25.3k LUTs to 2.5k (10x) and `os_pipe` from 16.8k to 4.2k. Now one
DSP per PE, until the 240 run out: at 16x16, 16 of the 256 MACs still sit in fabric. What is
left in LUTs is control, the memories' muxes and (for `os_pipe`) the drain multiplexer.

**Lesson 9: once the array is cheap, the wires around it set the clock.** The worst paths at
16x16 are now 90% routing, and neither is inside a PE:
- `os_pipe` (+0.403 ns): the drain/readback multiplexer that picks one of 16 columns into the
  output register.
- `ws` (+0.091 ns): the weight RAM's output goes straight to the B inputs of DSPs all over
  the array (Vivado pulled the engine's edge register into the block RAM). One more register
  stage, or a copy per group of rows, would fix it.

**Lesson 10: forcing every MAC into a DSP can make placement impossible.** With
`use_dsp = "yes"` the 32x32 arrays ask for 1024 DSPs. On the XC7A200T (740) all of them get
used and the placer gives up ("macros could not be placed"): `ws` builds 32-long DSP
cascades, one per array column, which do not fit the chip's DSP columns. Real designs break
long cascades every few rows with a fabric register, and cap DSP use so the overflow lands
in LUTs on purpose. For this board 32x32 is out of reach either way.

## 16.6 Formal verification of the engines

`formal/systolic/gemm_formal.sv` is a test bench whose inputs the solver chooses. It resets
the engine, loads A and W through the load port with bytes the solver picks (in -2..2, to
keep the multipliers cheap for the solver; guide 15.9 explains why), starts a GEMM, and checks:

- `p_done_on_time`: done arrives on exactly the cycle the formula of 16.2 predicts, and busy
  is high until then,
- `p_result`: the output entry OUT[sel_m][sel_n] read back is the true dot product, where
  sel_m and sel_n are also chosen by the solver, so every entry is checked,
- `c_end` and `c_result` (covers): the run reaches its end with a nonzero result. Without
  them a depth that is one cycle too short passes `p_result` without ever checking it. That
  happened while writing these checks, and the covers caught it, the same lesson as in 15.

Each dataflow is checked on four shapes: 3x3x3 on 2x2, where every dimension spills into a
partial second tile; K = 1 on 2x4, where the pipelined tile period is set by C; M = 1 on 2x2,
an FC layer; and a 4x2 array whose tile period equals R, the tightest case for the shadow
registers (os_pipe) and for back-to-back weight loads (ws). That last one was added after the
AI review showed that a mutant dropping R from the period computation passed every other
task.

**The bug it found.** `ws_m1` (2x2 array, M = 1, K = 5) failed: the second k tile read a
partial sum from the output memory in the same cycle the first k tile wrote it, and got the
old value. The tile period is max(M, R, C) = 2 there, and the read-add-write loop needs 3. The
simulation sweep never saw it, because its smallest array was 4x4, where the period is at
least 4. The fix is a bypass: when the address being read is the one being written, use the
value being written (`byp` in `gemm_ws.sv`). Eight mutants in `formal/mutate.py` (wrong WAIT,
early capture, early drain, late swap, late weights, no bypass, and the tile period ignoring R
in either engine) are each caught.

These checks are bounded (BMC) on small arrays, one GEMM per trace, with the result read
right after done. A second GEMM after the first, or a stray write after done, is not covered;
the simulation sweep runs many GEMMs back to back on one model. The `pe_array` proofs in guide 15 are
unbounded (k-induction); writing similar invariants for `os_pipe_array` and `ws_array` is lab 5
below.

## 16.7 So which one?

For **this** project (Artix-7 100T, small CNNs, batch 1):

- After the DSP fixes (16.5.1) both pipelined dataflows are cheap at 16x16: `os_pipe` 4.2k
  LUTs at +0.403 ns, `ws` 2.5k LUTs at +0.091 ns, each 240 DSPs. In cycles they are within
  2% of each other on the detector (about 95% utilization); today's tile-by-tile scheme
  needs 20 to 22% more cycles at the same size.
- `os_pipe` 16x16 is still the pick for this project: more timing margin, no read-modify-write
  traffic on the output memory, and it keeps the real accelerator's memory layout (only the
  array and the tile sequencing change), so it is the natural next step for `rtl/accel`.
- `ws` is the smaller one and the better base for a TPU-style design with big batches; it
  needs its weight path registered before it has real margin at 100 MHz.
- 32x32 does not fit this part (240 DSPs, 63k LUTs) and does not pay for these networks at
  batch 1 anyway.

For **other** workloads the answer changes: large batches favour WS (big M), very deep
reductions with few output positions favour OS (big K, small M), and depthwise convolutions
(K = 9 per channel) are bad for both, which is why mobile accelerators add a separate vector
unit for them.

## 16.8 Labs

1. **Predict, then measure.** Use the formulas of 16.2 to predict the cycles of a 64 x 300 x 20
   GEMM on `os_pipe` 8x8 and `ws` 8x8. Check with
   `make -C study/systolic sim DF=1 R=8 C=8 && study/systolic/build/df1_8x8/Vsa_gemm 1 64 300 20`.
2. **Non-square arrays.** Add (4, 32) and (32, 4) to `SIZES` in `sweep.py`. Which networks
   prefer tall arrays and which wide ones? Explain using M, K and N.
3. **Batching.** Run MNIST's FC layer with M = 1, 8 and 32 on `ws` 8x8. At what batch does it
   reach 50% utilization?
4. **Input-stationary.** Write its cycle formula by swapping A and W in the WS one, and add it
   to `model()` in `sweep.py` as a model-only column. Which detector layers would it win?
5. **Unbounded proof.** Write a k-induction proof for `os_pipe_array` in the style of
   `formal/pe_array/pe_array_formal.sv`: tie the skew registers and the flag bits to a feed
   history, then prove each shadow equals the sum of the tile before.
6. **Timing.** The `ws` 16x16 worst path runs from the weight RAM straight to DSP B inputs
   (16.5.1). Add a register stage on `e_wdata` *and* `e_wwe` (they must stay in step), start
   the weight loader one cycle earlier so the writes still land inside the window of
   `ws_array`'s header (C = 2 needs a special case), re-run `ooc.tcl` and compare the slack.
7. **32x32 on a big part.** Break the `ws` DSP cascade every 8 rows with a fabric register
   and see whether it places on the XC7A200T. Every row below the break gets its partial sum one
   cycle later, so those rows' activations and swap flags need one more cycle of skew too,
   and the output delay line grows by the number of breaks.
