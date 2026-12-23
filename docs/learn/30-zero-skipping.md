# 30. Skipping zeros

After every ReLU, every negative number becomes 0. In the person detector's later layers that
is most of them: 60 to 80 % of the bytes the accelerator reads are zeros, and a zero times any
weight adds nothing to a sum. This guide measures how many of the accelerator's cycles that
could save, explains which zeros an output-stationary array can actually skip, and walks through
the design that was built: a **row reader** that looks ahead, a small **FIFO**, and a **feeder**
that only spends a cycle on work that isn't all zeros. The result is the same output, bit for
bit, in about a quarter fewer accelerator cycles.

Files: `rtl/accel/accel_engine.sv` (`ZSKIP`, block `g_zs`), `rtl/accel/accel_top.sv` (MODE[5]),
`fw/accel.h` and `fw/detect.c` (on by default, UART command `S`), `dv/tb/zs_model.py` (the
cycle-exact model), `study/sparsity/measure.py` (the study), `formal/accel_engine/`
(`bmc_big_zs`, `cover_big_zs`).

## 30.1 Which zeros can an array skip?

Recall the detector's array (guides 4 and 17): 8 rows are 8 neighbouring output pixels of one
row, 16 columns are 16 output channels. Every cycle the engine feeds one **k**, one
`(c, r, s)` position of the 3x3xC kernel window:

```
              16 weights, one per column (kernel)
              w[0][k] w[1][k] ... w[15][k]
               |       |           |
 act[x0+0][k] -PE------PE-- ... ---PE        row i: output pixel x0+i
 act[x0+1][k] -PE------PE-- ... ---PE
     ...
 act[x0+7][k] -PE------PE-- ... ---PE
```

One cycle does 8 x 16 = 128 multiplies. It can only be dropped if **all 128 products are
zero**, which means one of:

- **all 8 activations are zero** (8 neighbouring pixels of channel c, at offset r, s), or
- **all 16 weights are zero** (weight k of 16 kernels at once).

A single zero activation or weight doesn't help: the other 127 products still need the cycle.
Designs that skip single multiplies (each PE with its own queue of non-zero operands) exist,
but they are much bigger; this guide stays with the array we have.

## 30.2 Measuring before building

`study/sparsity/measure.py` runs the integer model (`ml/intmodel.py`, the same arithmetic as
the RTL) on 128 photos (the `coco128` set, real COCO pictures with people in them), prepared
the way training prepared them, and counts, for every layer, what each kind of skipping would
remove. Results in `study/sparsity/results/coco128.txt`:

| layer | K | activations = 0 | weights = 0 | 16 weights all 0 | 8 lanes all 0 |
|-------|---|-----------------|-------------|------------------|---------------|
| c1 | 27 | 18 % | 2 % | 0 % | 16 % |
| c2 | 108 | 25 % | 4 % | 0 % | 11 % |
| c3 | 216 | 47 % | 6 % | 0 % | 12 % |
| c4 | 432 | 56 % | 3 % | 0 % | 20 % |
| c5 | 432 | 59 % | 4 % | 0 % | 27 % |
| c6 | 864 | 81 % | 4 % | 0 % | 62 % |
| c7 | 864 | 67 % | 12 % | 0 % | 49 % |
| head | 864 | 68 % | 47 % | 3 % | 53 % |

Two things jump out.

**Weights are not sparse.** A trained int8 network has few exact zeros (2 to 12 %), and there
is not one k where all 16 kernels of a column tile have a zero (the head's 47 % is mostly the
11 padding columns: it has only 5 kernels). Skipping on weights would save **0.1 %**. Making
weights sparse on purpose (pruning whole groups of 16, then retraining to win the accuracy
back) is possible, but it changes the network and needs the full training set, which this
study didn't have. That is left as an idea (30.8).

**Activations are.** Zeros come in patches: a channel that doesn't fire in one part of the
image doesn't fire for many pixels in a row. So "8 neighbours all zero" is common, especially
in c6..head, which are also the layers with the most work per tile (K = 864).

Turning that into cycles (per tile `max(K_left, 16)`, see guide 17 for the 16):

| what is skipped | accelerator cycles per frame | saving |
|-----------------|------------------------------|--------|
| nothing (main) | 501,296 | |
| 16 weights all 0 | 500,864 | 0.1 % |
| whole channel windows (9 k at once) all 0 | 436,476 | 12.9 % |
| **any feed cycle whose 8 lanes are all 0** (the ideal) | 342,802 | 31.6 % |
| the design built here (exact, 30.6) | **373,575** | **25.5 %** |

The study said the activation side was worth building and the weight side wasn't. That is the
whole point of measuring first.

## 30.3 The catch: you have to look before you leap

The old FEED state spends one cycle per k: it reads the 8 activation bytes and the 16 weights,
and they arrive at the array 4 cycles later. To skip a k it would have to know the 8 bytes are
zero *before* spending its cycle on them. Reading them is what costs the cycle. So skipping only
helps if the engine can look at **more than one k per cycle**.

Here the activation buffer helps. In the detector build it has 16 byte-wide banks and returns 16
consecutive bytes from any address (guide 4). Lane i of k = (c, r, s) reads input column
`x0 + s + i` (stride 1). So one read at `x0 + 0` returns bytes `x0 .. x0+15`, which hold the
lanes of **s = 0, 1 and 2 at once**:

```
bytes from one read:  b0 b1 b2 b3 b4 b5 b6 b7 b8 b9 b10 ... b15
s = 0 lanes:          b0 .......................... b7
s = 1 lanes:             b1 .......................... b8
s = 2 lanes:                b2 .......................... b9
```

One read, three k's examined. At stride 2, lane i reads column `2(x0+i) + s`, so s = 0 and 1 fit
in the 16 bytes (`b0..b15`) but s = 2 needs `b16`: a second read. That makes stride 2 layers
(c1, c2, c4, c6) slower to examine: 1.5 k per read instead of 3.

## 30.4 The design: reader, FIFO, feeder

With `ZSKIP = 1` the engine's FEED loop is split in two halves joined by an 8-entry FIFO:

```
            act buffer (16 bytes per read)
                 |
   +-------------v--------------+      slot: up to 3 k's (s0 .. s0+2), their 8 lanes each,
   | row reader                 |            a bit per k "not all zero", k of the first,
   |  tile -> c -> r -> s0      |            and for a tile's first slot the tile's output
   |  read, cut lanes, test 0   |            address, valid rows/columns, column tile nt
   +-------------+--------------+
                 | only slots with a non-zero k (and every tile's first slot, and END)
          +------v------+
          |  FIFO (8)   |
          +------+------+
                 | one non-zero k per cycle
   +-------------v--------------+
   | feeder (the FEED state)    |----> weight read  wt_tile + k
   |  FIRST, P_MIN, BIAS, PUSH  |----> the k's 8 lanes, delayed 3 cycles to meet the weights
   +----------------------------+----> array
```

**The row reader** walks the same loops as before (x0, then y, then nt; inside a tile c, r)
but one **slot** at a time instead of one k: the 16 bytes at `in_tile + c*H*W + r*W + s0`.
It computes which lanes are inside the image for each of the slot's k's (padding and the row
end read as zero, as before) and also masks lanes past the tile's last valid output pixel. The
data comes back 3 cycles later; a fourth stage cuts out each k's 8 lanes and ORs them together.
A slot whose k's are all zero is simply not written into the FIFO. The reader only issues a
read when there is a FIFO entry free for it, counting the ones still in flight, so the FIFO
can't overflow.

**The feeder** is the old FEED state. Each cycle it takes the lowest non-zero k of the slot at
the FIFO head, issues its weight read (`wt_tile + k`) and sends its 8 lanes down a 3-stage delay
line, so they reach the array in the same cycle as the weights, exactly where the old read data
used to arrive. When the slot's last non-zero k goes out it pops the slot.

**Tile boundaries** are where the care goes. The pipelined array (guide 17) needs:

- **FIRST with a tile's first element.** The reader marks the first slot of every tile and
  always writes it into the FIFO, even when it is all zero. Then the feeder sends one cycle of
  zeros with FIRST: a tile of nothing but zeros still needs its bias written out.
- **FIRSTs at least P_MIN = 16 cycles apart**, so two drains never overlap. A skipped tile can
  be much shorter than K, so the feeder counts cycles since the last FIRST and waits at the
  next tile's first slot until 16 have passed.
- **BIAS between column tiles**, only after the last FIRST of the old nt has passed (same wait).
  The first slot of a tile carries its nt; when it differs from the bias the feeder has loaded,
  it goes to BIAS (17 cycles) first. Meanwhile the reader is already filling the FIFO with the
  new nt's slots.
- **PUSH at the end.** After the last slot the reader writes an END entry; the feeder waits the
  16 cycles and goes to PUSH, and from there the run ends as before.

The drain and requant side doesn't change at all: the tile's output address, valid rows and
columns now come from its first slot instead of the FEED counters, and ride the same delay line.

## 30.5 On and off, and why "off" is exactly the old count

Skipping is turned on per run by **MODE[5]** (`MODE_ZSKIP` in `fw/soc.h`). `fw/accel.h` sets it
for every layer by default; builds without `ZSKIP` ignore the bit. `fw/detect.c` has a UART
command to compare the two on the board:

```
'S' 0x00   -> 's' 0x00     zero skipping off (RUN_CYCLES as before)
'S' 0x01   -> 's' 0x01     on (the default)
```

With MODE[5] off every k counts as non-zero, the reader and feeder still run, and RUN_CYCLES is
**exactly** the PIPE formula of guide 17. That took one trick: the feeder needs a cycle to see
END or a new nt at the FIFO head before it moves to PUSH or BIAS, one cycle more than the old
FEED, which knew from its counter. So BIAS now goes straight to FEED with no LOAD state, and the
two cancel out. That matters for testing: every test that checked the old formula still checks
it, on the new hardware.

## 30.6 A model you can trust to the cycle

With skipping on, RUN_CYCLES depends on the data, so a formula can't check it. Instead
`dv/tb/zs_model.py` walks the same slots the RTL reads and plays the reader, its 4-stage
pipeline, the FIFO and the feeder cycle by cycle. `make -C dv accel_big` checks every run
against it, outputs **and** RUN_CYCLES. With skipping off the model must also give the PIPE
formula; checked on 600 random shapes.

Writing the model found the one real bug. The first RTL version tested every lane the read
returned. In the last tile of a row, lanes past the end of the output row (say pixels 12..15
when the row is 12 wide) still read real input bytes. They aren't written out, so the outputs
were right, but a non-zero byte there kept a k from being skipped: the RTL was 14 cycles slower
than the model on one layer. The fix masks those lanes in the reader. A test that only checked
outputs would never have noticed.

The model gives exact numbers for the real network on real photos
(`python3 study/sparsity/measure.py --images <folder>`):

| layer | off | on, golden frame | saving |
|-------|-----|------------------|--------|
| c1 | 16,258 | 15,536 | 4 % |
| c2 | 32,476 | 30,926 | 5 % |
| c3 | 97,294 | 90,478 | 7 % |
| c4 | 58,414 | 49,060 | 16 % |
| c5 | 116,788 | 91,558 | 22 % |
| c6 | 83,092 | 57,132 | 31 % |
| c7 | 83,092 | 46,096 | 45 % |
| head | 13,882 | 5,790 | 58 % |
| **frame** | **501,296** | **386,576** | **22.9 %** |

On the 128 photos the average is **373,575** cycles, 25.5 % fewer, and every photo gains: from
21 % (busy scenes) to 40 % (dark or plain ones).

On the whole SoC (`make -C dv det_soc`: the detect firmware, a frame in over Ethernet, the
reply out) the frame takes **484,755** cycles instead of 617,011 on main, **21.4 % fewer**, with
the reply bit-exact. That test's frames are random noise, not photos; the accelerator is about
80 % of a frame's time there, the rest is the firmware and the packets. c6 is the layer that loses most to the read
limit of 30.3: it could skip 61 % of its cycles but the reader can only examine 1.5 k per read,
so it gets 31 %.

## 30.7 How it was checked

- `make -C dv accel_big` (now a `ZSKIP=1` model, `ACCEL_ZSKIP=1`): every run picks MODE[5] and
  the input's sparsity (dense, sparse, all zero, zero blocks) at random; outputs exact against
  the integer model and RUN_CYCLES equal to the cycle model. `test_det_layers` feeds every
  detector layer the golden frame's own activations with skipping on. `test_soft_reset_big`
  aborts skipping runs in every state. New coverage group `zs` in `dv/tb/fcov.py`.
- `make -C dv accel_ddr`: the same tests with the weights in DDR2 behind the weight ring, the
  detector board's real combination. There, while BIAS waits for a weight block, the row reader
  keeps going (and slots it drops take no FIFO room), so weight stalls partly hide behind it.
  A monitor records each BIAS's stall (the engine's `wwait` cycles up to its `wtake`), the cycle
  model replays them, and RUN_CYCLES must match that exactly.
- `make -C dv accel_big_pipe`: the pipelined engine without zero skipping (`ZSKIP=0`), so the
  old FEED loop stays tested.
- `make -C dv det_soc`: the detect firmware (skipping on by default) on the whole SoC, Ethernet
  and UART frames bit-exact against the integer model.
- `dv/scripts/mutate.py`: 10 new mutants in the reader, FIFO and feeder, each killed by
  `accel_big` (several only by the RUN_CYCLES check, like the lane mask bug above).
- `formal/accel_engine`: `bmc_big_zs` checks every engine property for 30 cycles from reset on
  the zero-skipping build (the pipelined array's contracts: FIRSTs at least P_MIN apart, drains
  in their window, bias safe; plus weight reads inside the block, the FIFO never overflows, all
  of it empty when the engine is idle), and `cover_big_zs` shows a dropped slot, a second column
  tile's BIAS, a PUSH and a drain. It is a bounded check, not a full proof: the reader and FIFO would
  need their own induction helpers. Even bounded, the solver struggles once the reader starts:
  on the 16-column build with any layer size it took 25 minutes to reach cycle 33, and each
  cycle about doubles the time (depth 30 here takes 8 minutes, 31 took 23). So these
  tasks use 8 columns (a shorter BIAS) and small layers (H up to 3, W up to 12, C up to 2, up
  to 16 kernels: still two output tiles per row and two column tiles, every kernel shape up to
  3x3, stride, padding and MODE[5] free).
- `dv/testplan.yaml`: DET-17, DET-18, DET-19.

Not checked yet: **Vivado**. The reader adds about 24 small comparators, a 4-stage pipeline of
the slot (about 250 bits), and an 8 x 250-bit FIFO (distributed RAM), so a few hundred LUTs and
about 1,000 flip-flops are expected; the cut-and-test stage was given its own register so the
16-byte rotate, lane select and 64-input OR don't share a cycle. Timing and resources need a
build on the PC.

## 30.8 What would go further

- **A second read port.** The activation buffer's bus port is idle while the engine runs. If the
  reader used it too it could examine 6 k per cycle at stride 1 and 3 at stride 2, which takes
  the design from 25.5 % to almost the 31.6 % ideal, mostly in c6.
- **Weight pruning.** Train with groups of 16 weights (one k of a column tile) forced to zero;
  the reader would then also skip by a per-tile list of the k's that are left. Needs the full
  COCO set and an accuracy check, because unlike activation skipping it changes the answers.
- **ReLU-friendly training.** Fewer non-zero activations (a small L1 penalty on them) make this
  hardware faster with no RTL change at all.
- **Fewer reads.** Every k still reads its weights, and every slot its activations, even when
  the same 16 bytes come round again for the next r. Caching them saves power, not cycles.

## 30.9 Try it

```
python3 study/sparsity/measure.py --images <a folder of photos> --n 32
make -C dv accel_big                       # ~4 min
cd formal/accel_engine && sby -f accel_engine.sby bmc_big_zs cover_big_zs
```

On the board: send `S` `0x00`, then a frame (`F`), then `S` `0x01` and the same frame. The two
grids must be identical and the second RUN_CYCLES about a quarter smaller in the accelerator's
share (the whole-frame number includes the firmware's copy and checksums).
