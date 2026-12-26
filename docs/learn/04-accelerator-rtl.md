# 4. The accelerator RTL, file by file

This guide walks through `rtl/accel/` from the smallest block up. Read
[3. Convolution on a MAC array](03-conv-on-a-mac-array.md) first. This guide
assumes you know what a tile, K, FEED and DRAIN are.

```
rtl/accel/
  pe.sv            one multiply-accumulate cell                       24 lines
  pe_array.sv      8x8 of them, plus the input skew                   68
  requant.sv       int32 → int8, 4 pipeline stages                    47
  act_buf.sv       banked activation buffer, unaligned 8/16-byte reads 118
  accel_engine.sv  sequencer + address generator + drain/writeback    434
  accel_top.sv     CSRs, the four memories, bus ports                 288
rtl/tdp_ram.sv     true dual-port RAM that Vivado maps to block RAM
```

## 4.1 The big picture

```
            Wishbone (from the CPU, through soc_bus)
   ┌────────┬─────────┬─────────┬─────────┬─────────┐
   │ CSRs   │ act0    │ act1    │ wbuf    │ bias    │   port A of each memory = the bus
   │0x1100..│0x1200.. │0x1300.. │0x1400.. │0x1600.. │
   └───┬────┴────┬────┴────┬────┴────┬────┴────┬────┘
       │ config  │ port B  │ port B  │ port B  │ port B = the engine
       ▼         ▼         ▼         ▼         ▼
   ┌──────────────────────────────────────────────────┐
   │ accel_engine                                     │
   │   FSM: IDLE CFG1-3 CHECK BIAS LOAD FEED WAIT     │
   │        DRAIN FLUSH                               │
   │   AGU ─► act read addr, weight read addr         │
   │   8 act bytes + 8 weight bytes ─► pe_array 8x8   │
   │   acc[0..7][f] ─► 8 x requant ─► masked write    │
   │                                ─► SCORE (raw)    │
   └──────────────────────────────────────────────────┘
```

**Each memory has two ports.** Port A belongs to the bus outright, and port B to the
engine. So the CPU can load buffers without any arbitration logic. The software rule
is to not touch a buffer while BUSY, and the simulation checks it (`accel_top.sv`
prints `$error("accel: bus access to an accelerator buffer while BUSY")`).

## 4.2 `pe.sv`: one processing element

```systemverilog
always_ff @(posedge clk) begin
    a_out <= a_in;                         // pass the activation right
    b_out <= b_in;                         // pass the weight down
    prod  <= a_in * b_in;                  // int8 x int8 → int16
    acc   <= load ? bias : acc + 32'(prod);
end
```

That's all of it. Some points worth noticing:

- `prod` is a **register**. The multiply and the add happen in different cycles, which
  lets Vivado map each PE onto a DSP48E1 slice using its internal pipeline registers.
  That's how 64 PEs plus requant use 43 DSPs and close at 100 MHz. (Some of the
  multipliers end up in LUTs.)
- `load` overrides the add, so starting a tile is one cycle.
- `acc` is 32 bits and wraps on overflow, exactly like `wrap32()` in `intmodel.py`.
  `dv/tests/test_pe.py` checks all 65,536 (a, b) pairs and the wraparound.

## 4.3 `pe_array.sv`: 8x8 plus skew

It generates the triangular delay lines (lane d delayed d cycles) for both edges, then
an 8x8 grid of `pe`, with `a_h[i][j]` the horizontal wires and `b_v[i][j]` the vertical
ones. `LATENCY = 2*(N-1) + 2 = 16`, as explained in guide 3. The testbench
`dv/tests/test_array.py` drives random matrices and checks every accumulator against a
numpy outer-product sum.

## 4.4 `requant.sv`: four stages

```
1  acc1 = sign-extend(acc) to 48 bits; m1 = M          (DSP A/B input registers)
2  prod2 = acc1 * m1                                    (DSP M register)
3  q3 = (2 * prod2) >>> S                               arithmetic shift, no adder
4  y = clamp((q3 + 1) >>> 1, relu ? 0 : -128, 127)      the rounding, clamp tested on q3
```

Stages 3 and 4 together are `(prod2 + 2^(S-1)) >>> S` (round half up), with no rounding when
S = 0. They used to be written that way, but an adder followed by a shifter in one clock was
too slow for 100 MHz; guide 52 shows why shifting first and adding one bit later gives the
same answer.

There are 8 requant units, one per array row. During DRAIN, cycle f feeds them
column f's 8 accumulators. `in_valid` travels alongside as `out_valid`.
`dv/tests/test_requant.py` checks it against `intmodel.requant` with M and S at
their edges (M = 0 and 0xFFFF, S = 0 and 31, both saturation directions).

## 4.5 `act_buf.sv`: why there are banks

The engine needs **8 consecutive bytes starting at any address, every cycle**
(16 bytes in the BIG build, for stride 2). One wide RAM can't do that. A 64-bit-wide
RAM returns bytes 0-7 or 8-15, but not bytes 5-12.

The trick is to store byte address `a` in **bank `a % BANKS`**, at row `a / BANKS`. Then
any `BANKS` consecutive bytes are in *different* banks, so they can all be read in the
same cycle, each bank at its own row:

```
BANKS = 8, read 8 bytes starting at a = 13 (row 1, offset 5):

bank:      0    1    2    3    4    5    6    7
row 1:    [8]  [9] [10] [11] [12] [13] [14] [15]   ← banks 5,6,7 read row 1
row 2:   [16] [17] [18] [19] [20] [21] [22] [23]   ← banks 0..4 read row 2
                                                     (bank b < offset → row + 1)
bank outputs:  16 17 18 19 20 | 13 14 15
rotate by 5:   13 14 15 16 17 18 19 20             ← logical byte order
```

In the RTL: `row = b_row0 + (k < b_off)` per bank, and on the way out
`b_rdata[i] = bank_r[i + off_r]`, a barrel rotate. Writes work the same way in
reverse, with `b_wmask` gating each logical byte. That's how DRAIN writes 1 to 8 valid
outputs of a partial tile without disturbing neighbours.

**Port A (the CPU side)** is 32 bits wide. Since 4 divides BANKS, an aligned word
always lands in 4 banks of one row, so it's simple.

**`RD_REG` (BIG only).** The detector build has 64 KB per buffer, spread across a
nearly full chip, so the BRAM-to-CPU path is long. `RD_REG=1` adds a register on both
ports' read data. The engine just accounts for the extra cycle (`RD_LAT = 4`), and so does
the bus: a CPU read of a BIG memory is **acked on the second cycle** (`ack <= rd_q`, one
wait state), and the core's MEM stage waits for it (see [5. The RV32I core](05-rv32i-core.md)).
Before the core could wait, such a read returned what the *previous* read had addressed and
firmware read everything twice; that workaround is gone.

## 4.6 The weight buffer and bias RAM

- **Weight buffer**: `tdp_ram` 64 bits × 1024 (digit) or × 32768 (BIG, 256 KB). One
  word is the 8 weights of a column tile at one k. The bus sees it as pairs of 32-bit
  words: bus word `2w` is bits 31:0 of word `w`, and `2w+1` is bits 63:32 (byte lane
  enables `{sel, 4'b0}` or `{4'b0, sel}`).
- **Bias RAM**: 32 bits × 64 (digit) or × 512 (BIG).

Both are normally **preloaded at FPGA configuration** from `mem/weights.hex` and
`mem/bias.hex` (the `WEIGHT_INIT` and `BIAS_INIT` parameters → `$readmemh`). So the
firmware doesn't load weights at all. It only writes descriptors. The bus ports exist so
tests can load anything, and so firmware *could* swap models.

## 4.7 `accel_top.sv`: the registers software sees

| offset | name | | bits |
|---|---|---|---|
| 0x00 | CTRL | W | [0] START, [1] SOFT_RST (write 1 to pulse). Both at once: SOFT_RST only |
| 0x04 | STATUS | R | [0] BUSY, [1] DONE (sticky, cleared by START), [2] ERR |
| 0x08 | RUN_CYCLES | R | cycles from START to DONE of the last run |
| 0x10 | SHAPE_IN | RW | [7:0] H, [15:8] W, [24:16] C |
| 0x14 | SHAPE_K | RW | [3:0] KH, [7:4] KW, [15:8] C_out |
| 0x18 | MODE | RW | [0] IN_BUF, [1] OUT_BUF, [2] OUT_RAW, BIG: [3] stride 2, [4] pad 1 |
| 0x1C | W_BASE | RW | first weight word of this layer |
| 0x20 | B_BASE | RW | first bias entry |
| 0x24 | REQ_M | RW | [15:0] M |
| 0x28 | REQ_CFG | RW | [4:0] S, [8] RELU |
| 0x40-0x7C | SCORE[0..15] | R | int32 results of a raw-mode run |

These seven config registers are called a **layer descriptor**. The Python export
writes them as a C struct (`layer_desc_t` in `fw/model_params.h` and `fw/det_params.h`),
and `run_layer()` in `fw/accel.h` copies them in and starts the run:

```c
ACC_SHAPE_IN = d->shape_in;  ...  ACC_REQ_CFG = d->req_cfg;
ACC_CTRL     = CTRL_START;                       // clears DONE
while (!((st = ACC_STATUS) & STATUS_DONE)) ;     // poll
return (st & STATUS_ERR) ? -1 : 0;
```

Decoding one, detector c1: `shape_in = 0x0003a078`, so H = 0x78 = 120, W = 0xa0 = 160,
C = 3. `shape_k = 0x0c33` means KH = 3, KW = 3, C_out = 12. `mode = 0x1a` means
IN_BUF 0, OUT_BUF 1, stride 2, pad 1.

**STATUS semantics** were tightened after the testbench found bugs (see
[12. Verification](12-verification.md)):

- START and config writes are ignored while BUSY, **including the cycle a START is in
  flight** (`locked = busy || start`).
- In the START cycle, STATUS already reads BUSY and not DONE, so a poll right behind
  the START can't see the *previous* run's DONE.
- On the cycle the engine finishes, DONE comes straight from the engine's pulse, so
  STATUS never reads 0 between START and the end.
- A rejected descriptor sets **ERR together with DONE**, so a DONE poll always ends.
- After SOFT_RST, read STATUS once before touching a buffer.

## 4.8 `accel_engine.sv`: the sequencer

### The states

```
 IDLE ──start──► CFG1 ─► CFG2 ─► CFG3 ─► CHECK ──bad──► IDLE (ERR + DONE)
                                           │
                                           ▼
                 ┌────────────────────── BIAS (9 cycles: 8 reads + 1)
                 │                         │
                 │          ┌──────────► LOAD (acc = bias, 1 cycle)
                 │          │              │
                 │          │            FEED (K cycles, one (c,r,s) each)
                 │          │              │
                 │          │            WAIT (RD_LAT + 15)
                 │          │              │
                 │          │            DRAIN (8 cycles, one kernel each)
                 │          │              │
                 │          └── next x0 or next y ◄┤
                 └──────────── next nt ◄───────────┤
                                                   └── last ──► FLUSH ──► IDLE (DONE)
```

**CFG1-3** compute the derived sizes (`ho`, `wo`, `K`, byte counts, the end of the
weights) over three cycles, so no single cycle has a long multiply chain. That's a
timing choice.

**CHECK** rejects descriptors that would read or write out of bounds. There are 13
causes in total: a zero size, a kernel bigger than the padded input, padding with a
non-3x3 kernel, input or output larger than a buffer, weights or biases past the end
of their memory, IN_BUF == OUT_BUF, and raw mode with more than one output position or
more than 16 channels. The hardware can't corrupt memory no matter what software writes.

### The AGU: addresses without multipliers

The activation address for one FEED cycle is

```
c*H*W + (y+r)*W + x0 + s
```

A multiplier per cycle would be slow and big, so the engine keeps **running sums**
and only ever adds:

| register | holds | updated |
|---|---|---|
| `c_off` | c·H·W | `+= hw` when c advances |
| `r_off` | r·W | `+= W` when r advances, reset with c |
| `in_tile` | y·W + x0 (or the stride/pad version) | `+= 8` (or 16) per x-tile, per row |
| `wt_tile` | W_BASE + nt·K | `+= K` per column tile |
| `drain_addr` | (nt·8+f)·Ho·Wo + y·Wo + x0 | `+= Ho·Wo` per DRAIN cycle |

`act_addr_d = in_tile + c_off + r_off + s` and `wt_addr_d = wt_tile + k`. Each is a short
add.

### Stride 2 and padding (BIG only)

- **Stride 2:** output pixel `x0+i` needs input column `2·(x0+i) + s`, so the 8 lanes
  need bytes 0, 2, 4, …, 14 of a 16-byte span. That's why BIG act buffers have
  **16 banks**: one read returns 16 consecutive bytes, and the engine keeps every other one
  (`act_rd_data[8*(cfg_s2 ? 2*i : i) +: 8]`). `in_tile` steps by 16 per x-tile and
  `in_row` by 2W per output row.
- **Padding 1:** the read starts one row up and one column left (`in_tile = -W-1`
  initially). Padding is **never stored**. With each read, the engine computes the
  real input coordinates (`yy`, `xx` per lane) and a per-lane valid bit `ok_d[i]`, carries
  it 3 cycles alongside the read, and zeroes any lane that fell outside the input. Since
  the zero point is 0, a zero byte *is* the padding value.

### DRAIN, writeback, and the sideband

DRAIN cycle f sends `acc[0..7][f]` into the 8 requant units. The write address and
byte mask can't be applied until requant finishes (4 or 5 cycles later), so they travel
in a small shift register beside it (`sb_we`, `sb_addr`, `sb_mask`, RQ_LAT long).
When the data comes out the other end, the address arrives with it.

The next tile's LOAD and FEED overlap the previous tile's requant tail. That's safe
because the tail only writes the *output* buffer. FLUSH, at the very end, waits for the
last writes to leave the pipeline before DONE.

**Raw mode** (`MODE[2]`) skips requant. Column f's `acc[0][f]` goes to `SCORE[nt*8+f]`.

**SOFT_RST** (`abort`) returns to IDLE at once and also clears `sb_we`, so no late
write lands after BUSY drops. That was one of the bugs the DV found.

The array itself has no reset, so after an abort (or a reset) bytes from the interrupted
run can still be travelling through its skew registers. CHECK therefore waits until
`quiet_cnt`, the cycles since the last read, plus the COLS+1 read-free cycles of BIAS, cover
the read pipeline and the array, before the first LOAD. In a normal run it has long saturated and costs nothing. Formal verification
found this one ([guide 15.7](15-formal.md)).

## 4.9 The digit build and the BIG build

One RTL, two configurations, selected by the `BIG` parameter (set by
`board/nexys_a7_det_top.sv`):

| | digit (`BIG=0`) | detector (`BIG=1`) |
|---|---|---|
| act buffers | 2 × 8 KB, 8 banks | 2 × 64 KB, 16 banks |
| weight buffer | 1024 × 64 b (8 KB) | 32768 × 64 b (256 KB) |
| bias RAM | 64 entries | 512 |
| conv modes | stride 1, no padding | + stride 2, + pad 1 |
| read latency | RD_LAT 2 | RD_LAT 4 (address reg + BRAM + data reg + edge reg), +1 on the write |
| bus reads of memories | acked next cycle | acked on the second cycle (one wait state) |
| array | 8x8 | 8x8 (unchanged) |

The array is the same 8x8 in both. The memories are what limit model size.

## Check yourself

1. Why does `act_buf` use 8 byte-wide RAMs instead of one 64-bit RAM?
2. What prevents a buggy descriptor from writing past the end of an act buffer?
3. Where does the per-lane padding mask come from, and why is it delayed 3 cycles?

<details><summary>Answers</summary>

1. To read 8 consecutive bytes at *any* byte offset in one cycle, with each bank at its own row.
2. CHECK computes `out_bytes` and rejects it if it's over `1 << ACT_AW` (ERR + DONE, nothing runs).
3. It's computed from the same y, x0, r and s that make the address, and it must meet the
   read data, which comes back RD_LAT − 1 = 3 cycles later in the BIG build.

</details>

Next: [5. The RV32I core](05-rv32i-core.md).
