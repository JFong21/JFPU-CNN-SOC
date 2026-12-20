# 17. Putting the pipelined array into the detector

Guide 16 compared array designs on paper and in a test bench. This guide is the next step:
the winner, the pipelined output-stationary array, now runs inside the real person detector.
It is a short guide about one idea, **stop waiting between tiles**, and what it took to make
that safe.

Files: `rtl/accel/pe_array_pipe.sv` (the array), `rtl/accel/accel_engine.sv` (the `PIPE`
parameter), `formal/pe_array/pe_array_pipe_formal.sv`, `formal/accel_engine/` (new properties).

## 17.1 Where the time went

The detector's accelerator has 8 rows (8 output pixels) and 16 columns (16 output channels).
For every tile of 8 x 16 outputs the old engine did this:

```
LOAD  1      every PE's sum := bias
FEED  K      K multiply-accumulates (K = C x 3 x 3, 27 .. 864)
WAIT  27     until the last products have crossed the array (memory read 4 + array 24 - 1)
DRAIN 16     read the 16 columns out, one per cycle
```

So each tile cost **K + 44** cycles, and only K of them did any multiplying. The array sat idle
during WAIT and DRAIN because the next tile's LOAD would wipe sums that were still being
finished or read out.

## 17.2 The fix: let the "new tile" signal travel with the data

Data enters the array at the top-left corner and takes `i + j` cycles to reach PE(i, j). So
there is no single moment when "the tile is over" for the whole array; each PE finishes at its
own time. The pipelined array uses that:

- A one-bit **FIRST** flag goes in together with element 0 of each tile and moves through the
  array exactly like the data does.
- When FIRST reaches a PE, in that same cycle the PE copies its finished sum into a
  **shadow register** and starts the new sum at `bias + first product`.

```
acc    <= (f_d ? bias[j] : acc) + prod      // one DSP48: the adder's input mux picks bias or acc
shadow <= acc          when f_d
```

Now the next tile can start the very next cycle. While the accumulators work on tile t+1, the
engine reads tile t out of the shadows. A tile costs **max(K, 16)** cycles: K when there is
enough work, 16 at least so one drain (16 columns, one per cycle) is done before the next.

## 17.3 What the engine had to learn

The engine (`PIPE=1`) no longer has WAIT and DRAIN states. Instead:

1. **FEED goes straight into the next tile's FEED.** The first read of every tile also sends
   FIRST. If K < 16 a short **PAD** state feeds zeros until 16 cycles have passed.
2. **The drain runs by itself.** Tile t's sums land in the shadows when tile t+1's FIRST passes.
   So tile t's drain starts N + 1 = 9 cycles after *tile t+1's* FIRST reaches the array, and
   reads column f at exactly 9 + f cycles after it. The tile's output address, valid rows and
   columns travel along with that FIRST in a small delay line, because by then the main state
   machine is already working on a later tile.
3. **PUSH ends a run.** The last tile has no "next tile" to push it into the shadows, so the
   engine sends one FIRST with no data, then waits for that final drain.
4. **Bias is read inside the array now.** Each PE adds `bias[j]` at the moment FIRST passes
   it. Between column tiles (every 16 output channels) the engine loads new biases; it must not
   change `bias[j]` before the last tile's FIRST has passed all 8 rows of column j. That needs a
   tile period of at least RD_LAT + N - 1 = 11 cycles. The minimum of 16 comes from the drain:
   one drain (16 columns) must finish before the next one starts.

## 17.4 Results (Verilator, the golden frame, `make run PROG=detect`)

| | before | after | change |
|---|---:|---:|---:|
| accelerator cycles per frame (8 layers, RUN_CYCLES) | 587,408 | 501,296 | -14.7% |
| whole golden-frame run (incl. CPU copy + checksums) | 1,515,015 | 1,428,915 | -5.7% |
| layer outputs | bit-exact | bit-exact | |

Per layer, the gain is biggest where K is small: layer c1 (K = 27) went from 42,628 to 16,258 cycles,
2.6x faster. The deep layers (K = 432 or 864) were already 95% busy and gain 5 to 10%.

Why less than guide 16's 22%? That number was for a 16 x 16 array. The detector's array has 8
rows, so it runs twice as many tiles, and its deep layers have big K, where the old overhead
(44 cycles) was already small next to K. The rest of the frame is the CPU (copying the camera
frame in, and in the golden test, checksumming every layer), which this change does not touch.

### Vivado (Nexys A7-100T, 100 MHz, `-prog detect -top nexys_a7_det_top -effort ExtraPostPlacementOpt`)

| | main (pe_array) | PIPE=1 (pe_array_pipe) |
|---|---:|---:|
| LUTs | 21,405 | 9,612 |
| flip-flops | 14,508 | 11,223 |
| DSP48E1 | 43 | 171 |
| BRAM tiles | 123 | 123 |
| WNS / WHS at 100 MHz | +0.091 / +0.024 ns | +0.100 / +0.037 ns |

The 128 multiply-accumulates now sit in DSP slices (the bias-or-sum choice is the DSP's own
input mux), so the design uses 55% fewer LUTs and still meets 100 MHz. On main the worst path
was in the CPU (forwarding into the ALU). Now it is the bias memory feeding the C input of the
DSPs: one memory fans out to all 128 PEs, and the path is pure wire (0 logic levels). If margin
ever gets tight, a register stage between the bias memory and the array, or one copy of the
bias per row, would fix it.

## 17.5 How we know it is right

- **Simulation.** The golden frame matches the Python integer model bit for bit at every layer.
  `make -C dv accel_big` runs random layers with stride and padding, the detector's own layers,
  memory limits and `SOFT_RST` at random points plus every cycle of the start and the end of one
  small run (where the one-cycle LOAD and PUSH states are), and checks `RUN_CYCLES` against the
  formula `11 + n_nt*(COLS + 2 + tiles*max(K, 16)) + 29`. `make -C dv accel_big_load` keeps
  the old schedule (`PIPE=0`) tested too.
- **Formal, the array** (`pe_array.sby: pipe_*`). Every data and FIRST register holds exactly
  what was fed i + j cycles earlier, every accumulator and shadow equals a simple model, for
  runs of any length. A bounded check compares the corner shadow with an untimed sum.
- **Formal, the engine** (`accel_engine.sby: prove_big`, `prove_small_pipe`, `bmc_small_pipe`):
  - `p_drain_window`: column f is read exactly 9 + f cycles after the FIRST that closed the tile,
    and the next FIRST is late enough that the shadow still holds it;
  - `p_drain_complete`: every drain reads all 16 columns before the next starts;
  - `p_bias_safe`: new biases are never written while a FIRST still needs the old ones;
  - `p_first_gap`: tiles are at least one period apart;
  - `p_all_pushed`: a run ends with PUSH, so the last tile is drained.
- **Mutation.** `formal/mutate.py` has five new mutants (capture one cycle early, lose the first
  product, drain one cycle early, period too short, no PUSH); each one is caught.

## 17.6 Things to try

1. In `pe_array_pipe.sv`, change `if (f_d)` to `if (f_h[i][j])` and run
   `make -C formal pe_array`. Read the counterexample: which register is off, and by what?
2. In `rtl/accel/accel_top.sv` change `parameter bit PIPE = BIG` to `PIPE = 0` (soc_top doesn't
   pass PIPE down, so a command-line `-GPIPE` won't reach it), delete `sim/obj/detect` and rerun
   `make run PROG=detect`. Compare the cycle count with the table.
3. Work out the tile period for a layer with K = 9. Where do the 7 PAD cycles go, and could a
   smarter engine use them? (Hint: two tiles of different output rows could share them.)
4. The 8 rows are fixed by the 8-byte activation reads. What would it take to make the array
   16 rows, and how many tiles would layer c1 need then?
