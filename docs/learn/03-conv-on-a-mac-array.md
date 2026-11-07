# 3. Convolution on a MAC array

**The question this guide answers:** the accelerator is an 8x8 grid of
multipliers. How does an 8x8 grid run 3x3 kernels, or 5x5 ones, or a 96-channel
layer?

The short answer: **the array never sees the kernel's shape.** The 8x8 is
"8 output pixels × 8 output channels, computed at once", and *any* kernel is just a
longer or shorter stream of multiply-accumulates fed through it over time. The rest
of this guide builds that up slowly.

To check every claim here in code, run:

```sh
python3 docs/learn/examples/dataflow_demo.py
```

It computes one layer three ways (im2col matrix multiply, the accelerator's tile loop,
and a cycle-by-cycle model of the systolic array) and checks all three against
`ml/intmodel.py`.

---

## 3.1 Step 1: a convolution is a matrix multiply in disguise

Take the conv loop from guide 1 and look at one output number:

```
out[co][y][x] = bias[co] + Σ over (c, r, s) of  inp[c][y+r][x+s] * w[co][c][r][s]
```

Number the `(c, r, s)` combinations `k = 0 .. K-1`, with `k = c*KH*KW + r*KW + s`. This
is the order `ml/netdef.py flatten_kernel` uses and the order the hardware walks. Then:

- for each output **pixel** `p = (y, x)`, collect the K input values it needs into a
  row `A[p][k]` (the "patch", unrolled)
- for each output **channel** `co`, unroll its kernel into a column `B[k][co]`

Now every output is a dot product of a row of A with a column of B:

```
out[co][p] = bias[co] + Σ_k A[p][k] * B[k][co]        ← that's (A @ B)[p][co]
```

```
           K columns                    C_out columns            C_out columns
        ┌─────────────┐              ┌───────────┐            ┌───────────┐
 Ho*Wo  │  A (im2col) │      @     K │  B        │   =  Ho*Wo │  out      │
 rows   │ one patch   │              │ one kernel│            │           │
        │ per row     │              │ per column│            │           │
        └─────────────┘              └───────────┘            └───────────┘
```

Building A explicitly is called **im2col** ("image to columns"). It's how many
CPU and GPU libraries run convolutions: they lower conv to a matrix multiply (GEMM),
because GEMM is the most optimised routine there is.

For the demo's conv2-like layer (8x13x13 input, 3x3, 16 kernels), A is 121 × 72:
121 output pixels, each needing K = 8·3·3 = 72 inputs.

**The kernel shape only decides two things:** how long K is, and *which input bytes*
go into each row of A. A 3x3 kernel on 8 channels gives K = 72, and a 5x5 kernel on
16 channels (the digit network's FC) gives K = 400. The multiply itself doesn't change.

## 3.2 Step 2: compute the matrix multiply 8x8 at a time

A matrix multiply's output is `(Ho*Wo) × C_out`. That's 676 × 8 for digit conv1 and
2400 × 48 for detector c3. The array can't hold all of it, so the output is cut into
**8 × 8 tiles**:

- array **row i** = output **pixel** `x0 + i` of the current output row `y`, so 8 neighbours side by side
- array **column j** = output **channel** `nt*8 + j`, so 8 kernels

Each of the 64 PEs owns one output number of the tile and keeps its running sum
locally. That's what **output-stationary** means: the outputs stay put in the PEs,
and the inputs stream past.

For one tile, the engine steps through `k = 0 .. K-1`. On each step it delivers:

- **8 activation bytes**, one per row: `inp[c][y+r][x0+i+s]` for i = 0..7
- **8 weight bytes**, one per column: `w[nt*8+j][c][r][s]` for j = 0..7

and every PE does `acc[i][j] += act[i] * wt[j]`. That's one **outer product** per step:
8 numbers times 8 numbers gives 64 MACs. After K steps, each PE holds the full sum for its
`(pixel, channel)`.

```
                 wt[0] wt[1] ...  wt[7]     ← 8 kernels' weights at index k (one 64-bit word)
                   │     │          │
   act[0] ───►   PE00  PE01  ...  PE07      acc[i][j] += act[i] * wt[j]
   act[1] ───►   PE10  PE11  ...  PE17
     ...           ...
   act[7] ───►   PE70  PE71  ...  PE77
     ↑
   8 input bytes at index k, one per output pixel x0..x0+7
```

The key point is that the two 8-byte inputs for step k can be fetched in **one cycle**:

- The **8 weights** are pre-packed in one 64-bit word of the weight buffer. Word
  `W_BASE + nt*K + k`, byte j = kernel `nt*8+j` at index k (`pack_weights` in
  `ml/netdef.py`).
- The **8 activations** are `inp[c][y+r][x0+s .. x0+s+7]`, which are **8 consecutive bytes**
  in memory (same channel, same row, neighbouring columns). Address:
  `c*H*W + (y+r)*W + x0 + s`. They start at any byte offset, so the activation buffer is
  built from 8 byte-wide banks so it can return 8 *unaligned* consecutive bytes per cycle
  (see [4. The accelerator RTL](04-accelerator-rtl.md), `act_buf.sv`).

So the hardware never builds the im2col matrix. Its **address generator (AGU)** reads
row `k` of the tile's 8 im2col rows on the fly, straight from the normal `[C][H][W]`
tensor. This is sometimes called *implicit im2col*.

### Answer to "why does an 8x8 array run 3x3 kernels?"

Because "3x3" isn't in the array at all. The AGU turns a 3x3 kernel over C channels
into a stream of `K = 9·C` steps. For each step it computes one address for the
activations and one for the weights. A 1x1 kernel would be C steps, and a 5x5 kernel
25·C steps. The array's 8 and 8 are **how many output pixels and how many output
channels are computed together**, and they have nothing to do with the kernel size.

## 3.3 Step 3: folding: covering a whole layer with 8x8 tiles

A layer is "folded" onto the array by looping over tiles, in the order
`accel_engine.sv` uses (innermost first):

```
for nt in 0 .. ceil(C_out/8)-1:          # column tile: 8 kernels at a time
    read 8 biases                        # BIAS state, 9 cycles
    for y in 0 .. H_out-1:               # output row
        for x0 in 0, 8, 16, ...:         # 8 output pixels at a time
            LOAD   acc[i][j] = bias[j]           1 cycle
            FEED   k = 0 .. K-1                  K cycles
            WAIT   for the pipeline to empty     RD_LAT + 15 cycles
            DRAIN  8 kernels' outputs → requant → write    8 cycles
```

That's what lets one small array run any size of layer, and it's why a bigger model
"just costs frame rate". The detector's 49M MACs are folded into 1.07M cycles.

**Partial tiles.** If `W_out` isn't a multiple of 8 (26 for digit conv1), the last
x-tile has fewer valid rows. If `C_out` isn't a multiple of 8 (the detector's head has 5),
the last column tile has fewer valid columns. The array still runs all 64 PEs. The extra
weights are zero-padded in the weight buffer, extra activation lanes read whatever's there,
and the writeback's **byte mask** (`vrows`) and column count (`vcols`) throw the garbage away.

### Where the output goes

During DRAIN, cycle `f` takes column `f` (kernel `nt*8+f`): the 8 accumulators
`acc[0..7][f]`, which are 8 neighbouring pixels of one output channel. They go through 8
requant units and become **8 consecutive output bytes**, written in one banked write at

```
(nt*8 + f) * Ho*Wo  +  y*Wo + x0
```

So the output lands in the same `[C][H][W]` layout the next layer reads, with no
reshuffling. That's what lets the detector chain 8 layers with the CPU only flipping
which buffer is input and which is output (ping-pong, `MODE[0]` / `MODE[1]`).

## 3.4 Step 4: the systolic part, or why "skew"?

So far every PE got its two inputs "at once". Wiring 8 activations to 8 PEs each and 8
weights to 8 PEs each would mean long, slow wires with 8-way fan-out. A **systolic array**
instead passes data PE to PE through registers, so each wire only reaches a neighbour:

- activations enter on the left and move **one PE right per cycle**
- weights enter at the top and move **one PE down per cycle**

There's a catch: PE(i, j) must see `act[i]` and `wt[j]` *of the same step k* at the same time.
`act[i]` needs j cycles to travel to column j, and `wt[j]` needs i cycles to travel to row i.
To line them up, the edges are **skewed**: row i's input is delayed by i cycles and column j's
by j cycles (the triangular shift registers in `pe_array.sv`). Then

```
PE(i,j) sees act_i[k] and wt_j[k] together at cycle  k + i + j
```

The data moves through the array as a diagonal **wavefront**:

```
cycle:   0    1    2    3   ...
         k=0  k=1  k=2  k=3         PE(0,0)
              k=0  k=1  k=2         PE(0,1), PE(1,0)
                   k=0  k=1         PE(0,2), PE(1,1), PE(2,0)
                        k=0         ...
```

The last PE, (7,7), gets step k at cycle k+14. Add the PE's two internal registers (product,
then accumulate; `pe.sv`) and the array's latency is `2·(N−1) + 2 = 16` cycles. That's why
WAIT lasts `RD_LAT + 16 − 1` cycles before DRAIN can read finished sums. The demo's cycle-level
model shows the same: one tile with K = 72 takes 72 + 16 = 88 cycles.

Because zeros contribute nothing to a sum, the engine feeds zeros whenever it has no data
(`edge_act <= feed_sr[...] ? lane_act : 0`). The tail of one tile and the start of the
next can't corrupt each other, since LOAD resets all 64 accumulators at once.

## 3.5 Step 5: how long does a layer take?

From `accel_engine.sv`, and checked by `expected_cycles` in `dv/tests/test_accel.py`:

```
RUN_CYCLES = 10 + n_nt * ( 9 + tiles * (K + 24 + RD_LAT) )

    n_nt  = ceil(C_out / 8)           column tiles
    tiles = H_out * ceil(W_out / 8)   output tiles per column tile
    RD_LAT = 2 (digit build) or 4 (BIG / detector build)
    10    = CFG1..3, CHECK, FLUSH;  9 = bias reads per column tile
    24 + RD_LAT = LOAD 1 + WAIT (RD_LAT + 15) + DRAIN 8, the per-tile overhead
```

Digit conv1: `10 + 1*(9 + 104*(9 + 26)) = 3659` cycles, exactly the README's number.

### Utilization: how busy are the 64 PEs?

`utilization = useful MACs / (cycles × 64)`. For the person detector
(`python3 ml/det_netdef.py` gives the cycle counts):

| layer | K | per-tile overhead | rows used | cols used | cycles | utilization |
|---|---:|---:|---:|---:|---:|---:|
| c1 | 27 | 28 | 100% | 75% (12 of 16) | 66,028 | 37% |
| c2 | 108 | 28 | 100% | 100% | 61,237 | 79% |
| c3 | 216 | 28 | 100% | 100% | 219,664 | 89% |
| c4 | 432 | 28 | 83% (W_out 20) | 100% | 124,264 | 78% |
| c5 | 432 | 28 | 83% | 100% | 248,518 | 78% |
| c6 | 864 | 28 | 62% (W_out 10) | 100% | 171,382 | 60% |
| c7 | 864 | 28 | 62% | 100% | 171,382 | 60% |
| head | 864 | 28 | 62% | 62% (5 of 8) | 14,291 | 38% |
| **all** | | | | | **1,076,766** | **72%** (45.9 MACs/cycle) |

The table shows the three ways an array loses efficiency, and they're worth knowing:

1. **Short K** (c1): 27 useful FEED cycles against 28 overhead cycles per tile. The
   pipeline fill and drain cost as much as the work.
2. **Ragged rows** (c4 to head): `W_out = 10` needs two 8-wide x-tiles, and the second one
   only uses 2 of its 8 rows.
3. **Ragged columns** (c1, head): 12 or 5 output channels on an 8-wide array.

The digit network is much worse off (21%, 50% and 7%) because its layers are tiny. That's
fine, since its total is only 8,879 cycles.

## 3.6 Other dataflows (for context)

Accelerators are usually classified by what stays put in the PEs:

| dataflow | what stays in the PE | what moves | examples |
|---|---|---|---|
| **output-stationary** (this repo) | partial sums | activations and weights | many small FPGA accelerators, ShiDianNao |
| weight-stationary | weights | activations in, partial sums out | Google TPU v1 |
| row-stationary | rows of a 2-D conv | a mix | MIT Eyeriss |

Output-stationary suits this design because the 32-bit sums never leave the PE until
they're finished. Only int8 crosses the array edges, and requant happens once per output.

## 3.7 What would change with a bigger array

Making the array wider adds parallelism along one of the two tile dimensions. For example,
16 columns would mean 16 kernels per tile, so `n_nt` halves and the weight word gets 16
bytes wide. 16 rows would mean 16 output pixels per tile, so the act read gets 16 bytes
wide. For layers that fill the extra width (c3 to c7 have 48 to 96 channels), the cycles
nearly halve. For layers that don't (the head's 5 channels, c6's 10-wide rows), the
utilization drops further. The same table and formula tell you which layers win.

## Check yourself

1. In one FEED cycle of detector layer c3, which input bytes does array row 3 get, for `y = 5, x0 = 16, c = 2, r = 1, s = 0`? (Stride 1, padding 1.)
2. Why does the activation buffer need to return *unaligned* 8-byte groups?
3. Why does LOAD (bias into every accumulator) make it safe to start the next tile while the previous one is still draining?

<details><summary>Answers</summary>

1. Input row `y + r − pad = 5`, column `x0 + i + s − pad = 16 + 3 − 1 = 18`, channel 2, so
   byte `2*30*40 + 5*40 + 18` of the input buffer.
2. The 8 bytes start at column `x0 + s` (and minus the padding), and `s` varies 0..KW−1, so the
   start isn't a multiple of 8.
3. LOAD overwrites the accumulators with the bias. Anything the previous tile left there is
   discarded, and DRAIN has already copied the previous results into the requant pipeline
   before LOAD runs. (The requant and writeback of the old tile overlap the new tile's FEED,
   which is safe because they only touch the output buffer.)

</details>

Next: [4. The accelerator RTL](04-accelerator-rtl.md).
