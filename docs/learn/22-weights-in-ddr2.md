# 22. Moving the weights to DDR2

The person detector's weights are 16,384 words of 16 bytes: 256 KB. Until now they sat in block
RAM, and they were most of the reason the detector build used about 123 of the XC7A100T's 135
block RAMs. Anything new (a bigger network, a frame buffer, a second camera) had nowhere to go.

The Nexys A7 has a 128 MB DDR2 chip on the board, 500 times more than the weights need. This
guide is about putting the weights there without slowing the accelerator down:

```
                 clk (100 MHz)                          |  ui_clk (81.25 MHz)
                                                        |
 accel_engine --req/gnt/take--> wcache  --c_*--> ddr_bridge --app_*--> MIG --> DDR2 chip
      ^                         (ring of 2048 words,    |  (async FIFOs)      (325 MHz,
      |  rd_addr / rd_data       32 KB, block RAM)      |                      16 bits DDR)
      +-------------------------+                       |
 CPU bus writes (weight window) -+-> write combining ---+
 CPU readback (DDR_RADDR/RDATA) -+
```

Files: `rtl/accel/wcache.sv` (the on-chip ring), `rtl/ddr/ddr_bridge.sv` and
`rtl/ddr/async_fifo.sv` (the clock crossing), `rtl/ddr/mig_ui_model.sv` (a DDR2 model for
simulation), `scripts/mig/` (generating the real controller), `host/load_weights.py` (filling
DDR2 after power-up). The build switch is `WMEM` (accel_top, soc_top, the detector board top).

## 1. Why DDR2 is harder than block RAM

Block RAM answers every read in one cycle, every cycle, forever. DDR2 doesn't:

- **Latency.** A read goes through the controller's queue, opens a row in one of 8 banks
  (tRCD 15 ns), waits the CAS latency (5 memory clocks), comes back through the PHY's
  deserializers and crosses into our clock. From `app_en` to data is roughly 20-30 ui_clk
  cycles, and more if the row was the wrong one (tRP to close it first).
- **Refresh.** Every 7.8 µs the controller stops everything for about 130 ns to refresh.
- **Width and bursts.** The chip is 16 bits wide but transfers on both clock edges at 325 MHz, in
  bursts of 8. The MIG's 4:1 user interface turns that into one 128-bit word per ui_clk cycle,
  at 81.25 MHz: 1.3 GB/s peak.
- **A different clock.** The user interface runs on the MIG's own `ui_clk`, so every signal to
  and from it crosses a clock domain.
- **Calibration and power.** At power-up the MIG spends a few hundred microseconds training the
  read timing (`init_calib_complete`), and DDR2 forgets everything when power goes away. The
  weights can't be baked into the bitstream like a block RAM's initial contents.

So the questions are: which controller, how to cross clocks, how to hide the latency, and how to
get the weights in.

## 2. The controller: the MIG, not our own

Two options were on the table:

| | Xilinx MIG 7 series | a small custom DDR2 controller |
|---|---|---|
| PHY (the hard part) | done: IDELAY/ISERDES calibration of every DQS group, write leveling, temperature tracking (XADC) | we'd write it: per-bit read capture at 650 Mb/s, calibration state machines |
| timing closure | Xilinx's job, proven on this exact board (Digilent's reference uses it) | ours, at 325 MHz, in IOBs |
| cost | ~6-8k LUTs, 1 MMCM, 0 block RAM | maybe 2-3k LUTs |
| learning value | the user interface and the system around it | the PHY |

The detector needs memory that works the first time on real hardware, and the interesting part
for this SoC is the system: keeping an accelerator fed from a slow memory. The MIG it is, with
Digilent's pinout and timing (`scripts/mig/mig_ddr2.prj`). Two settings were changed from
Digilent's file: the **native** interface instead of AXI (no AXI interconnect, one 128-bit
command port), and **strict ordering**, so requests come out of the controller in the order they
went in. That one matters: the CPU may write a weight and read it back, and the cache relies on
fills seeing every earlier write.

## 3. Crossing the clocks: `ddr_bridge`

The SoC runs at 100 MHz; the MIG's user side at 81.25 MHz. `ddr_bridge` has two asynchronous
FIFOs:

- **commands** (clk to ui_clk): `{write?, address, 128 data bits, 16 byte enables}`, 16 deep.
  A read waits on `app_rdy`. A write is offered only when both `app_rdy` and `app_wdf_rdy` are
  high, so its command and data go into the MIG in the same cycle.
- **read data** (ui_clk to clk): 32 deep, **no backpressure**. The MIG can't be told to wait
  with read data, so the cache never has more than 32 reads in flight (its *credits*), and the
  FIFO can't overflow.

`async_fifo` is the classic design: binary pointers for addressing, Gray-coded copies (only one
bit changes per step) sent through two-flop synchronizers to the other side, so the other side
sees either the old or the new value, never a mix. The `constraints/nexys_a7_ddr.xdc` file tells
Vivado this: `set_max_delay -datapath_only` of one period between the two clocks, and a bus-skew
limit on the Gray pointers.

Resets cross too. The bridge holds both sides in reset while either the SoC or the MIG is in
reset, keeps the ui side in reset until every read the MIG had already taken has come back
(their words are dropped), and only then reports `calib` to the SoC. An earlier version reported calibration a few cycles before the ui side was
out of reset, and the first write was lost: the dv test for reset with requests in flight found it.

## 4. Hiding the latency: a stream buffer, not a cache

How does the engine use weights? For each layer it walks column tiles `nt = 0, 1, ...`. Tile
`nt` needs the block of `K` words starting at `W_BASE + nt*K` (K = C·KH·KW, at most 864 words in
the detector), and reads that block once for **every** output tile: hundreds of times. Then it
moves to the next block and never comes back. The layers sit back to back in weight memory, so
over a whole frame the engine walks the 16,384 words **in order, once**.

A general cache (tags, sets, replacement) would be wasted on that. What fits is a **stream
buffer**: a ring of 2048 words (32 KB, eight block RAMs) that holds a window of the stream:

```
   lo                         fptr          iptr          lo + 2048
   |== block in use ==|.. arrived ..|.. on the way ..|..... free .....|
```

- `lo`: first word of the block the engine is using. Nothing before it is needed again.
- the filler keeps issuing reads for the words after it, in order, until the ring is full.
- word `w` lives at ring address `w mod 2048`, so blocks wrap around the end of the ring, and
  the engine's address adder (11 bits) wraps with them for free.

While one block runs (thousands to tens of thousands of cycles) the next 2048 − K words arrive.
At 1.3 GB/s the whole 256 KB of weights would take 0.2 ms; a frame takes about 14 ms. The
bandwidth needed is about 1.5% of what DDR2 offers, so the only real cost is latency, and only
when the window has to restart.

### The engine's side

`accel_engine` with `WCACHE = 1` asks for its block during its BIAS state (loading the column
tile's biases, 16 cycles anyway): `wreq` with `wreq_base`, `wreq_len`. `wcache` answers
`wgnt` with `wgnt_addr` (the ring address of the first word) once every word of the block has
**arrived**. If it hasn't yet, the engine waits at the end of BIAS (`wwait`), and the CSR
`WSTALL` counts those cycles. When it takes the grant (`wtake`), its weight pointer becomes
`wgnt_addr` and `wcache` moves `lo` up to the block, freeing the old one.

A request outside the window (behind `lo`, as at the start of every frame, when the engine goes
back to layer c1) is a **miss**: in-flight reads are marked dead (a live bit per read in flight; DDR
answers in order, so the oldest read's bit says whether to keep the word that arrives), and the window restarts at the requested block.

### What it costs

| golden frame (`make run PROG=detect`) | cycles |
|---|---|
| weights in block RAM (`WMEM=0`) | 1,428,975 |
| weights in DDR2 behind the ring (`WMEM=1`) | 1,429,030 |
| difference | **+55 (0.004%)** |

`WSTALL` reports 56: the first block of the frame (one restart) and nothing after it. `WFILL`
reports 16,384: every weight was fetched exactly once.

The first design was different and taught the lesson: two fixed slots, "current block" and "next
block". It stalled 1,130 cycles when layer c5's last tile handed over to c6, because c6's first
block (864 words) couldn't start arriving until c5's slot was released. A ring doesn't care
where blocks begin and end, so it can always run ahead by everything that isn't in use.

### What it frees

The weights' 64 RAMB36 are gone; the ring adds 8. The detector firmware outgrew 16 KB with the new
commands, so its two CPU memories doubled (8 more RAMB36 between them). Net: about **48 RAMB36
fewer** (the Vivado report on the board build is the real number; see "On the PC" below).

### What the review changed

An AI review of the first version found three ways the DDR2 path could go wrong that no test
had hit yet, all now fixed and tested (`test_restart_storm`, a 60-cycle model latency):

- **Dropped reads coming back late.** Reads dropped by a restart were told apart by a 3-bit
  generation number, which wraps after 8 restarts. Eight bus writes and a miss within one DDR
  latency would have let a stale word into the ring. Now each read in flight has a live bit, and
  a restart clears the bits of every older read of its kind.
- **A SoC reset with reads inside the MIG.** The bridge used to wait a fixed 64 cycles. It now
  counts the reads the MIG has taken and not answered, and waits until that count is zero.
- **A reset in the middle of a ui_clk cycle** (second review). The SoC's reset used to reach the
  ui side asynchronously, so `app_en` could fall just as the MIG sampled it, and the MIG and the
  bridge could disagree on whether a read was taken. Resets now go through a handshake: the clk
  side asks, the ui side goes into reset on its own clock edge, the clk side resets its FIFO
  halves only once the ui side has, and both come out in order. A one-cycle reset pulse can't
  be missed. (The cycle-level DDR2 model can't show this kind of bug: it is a clock-crossing
  question, settled by reading the design, not by a test.)
- **Half a write.** The MIG takes a write's command (`app_rdy`) and data (`app_wdf_rdy`)
  separately. A reset between the two could leave it holding a command without data. The
  bridge now offers a write only when both readies are up, so it goes in whole or not at all.

The firmware also stopped trusting DDR2 blindly: if it never calibrates, inference and the
self-test report failure instead of waiting forever for weights.

## 5. Writes and readback

The CPU still writes weights through the same window (`0x1400_0000`), 32 bits at a time. DDR2
works in 16-byte words, and a write of 4 bytes would be a read-modify-write... except the MIG
has byte masks. `wcache` gathers the four 32-bit lanes of a word in a **line buffer** (write
combining) and sends one masked 16-byte write when the word changes, all 16 bytes are in, or 8
quiet cycles pass. Finished lines wait in a 16-line queue for the DDR port. If the CPU writes
faster than DDR2 takes them, `DDR_STAT.OVF` goes sticky and the firmware reports it.

**A bug the full regression found:** the queue used to be a single register. When the CPU starts
writing, the port can still have up to 32 prefetch reads queued ahead of the first line (the
filler runs until the ring is full), and a CPU storing a word every 4 cycles outran that one
register within a few words. One random layer out of hundreds lost three weight words and set
OVF, which the test didn't look at. Now every accelerator test checks OVF, and the queue holds
the backlog.

Reading DDR2 back goes through CSRs (`DDR_RADDR` starts it, `DDR_STAT.RB_VALID` says when,
`DDR_RDATA0..3` hold the word); the window itself reads 0. **A bug the dv test found:** a
readback right after a partial write could overtake the write still sitting in the line buffer
and return the old word. Readback now waits until the line buffer is empty.

Any write empties the ring (its contents might be stale), so the next run refetches.

## 6. Getting the weights in

DDR2 is empty at power-up. `fw/detect.c` has two commands for it:

- `'W' word n` → `'+'`, then `n·16` bytes + checksum → `'w'`. The firmware writes the bytes
  straight into the weight window as they arrive.
- `'T'` → `'t' ok cycles`: re-run the golden frame and compare every layer's checksum
  (LED15 pass / LED14 fail).

`host/load_weights.py` sends `mem/det/weights.hex` in 256-word chunks (under a second at the board's 4 Mbaud) and
then asks for `'T'`. In simulation the DDR2 model starts out holding the weights, so the power-up
self-test passes without it; `make uart-proto` corrupts 8 words, checks that `'T'` notices, and
puts them back with the host loader's own code.

## 7. Simulating DDR2: `mig_ui_model`

You can't simulate the MIG's PHY in Verilator, and you don't need to: what matters to the bridge
is the user interface's behaviour. `rtl/ddr/mig_ui_model.sv` models it at the cycle level:

- calibration after 200 cycles; `app_rdy` and `app_wdf_rdy` drop at random (`STALL_PCT`);
- 8 banks with an open row each (the MIG's BANK_ROW_COLUMN mapping), extra cycles for a row miss,
  read/write turnarounds, a refresh every 634 cycles (7.8 µs at 81.25 MHz);
- a fixed read latency and in-order returns, like strict ordering;
- **protocol checks**: a command or data changed before `rdy`, an unaligned address, anything
  before calibration, an address past the modelled memory.

It is a model of the contract, not of the chip: on the board, the MIG's real latency may differ,
and the `WSTALL` CSR reports what really happened.

## 8. Verification

- `make -C dv wcache`: the ring against the model, with random blocks, writes, readbacks, stalls
  and a reset with reads in flight. A Python dictionary is the reference DDR2.
- `make -C dv accel_ddr`: every accelerator test (random layers, limits, the 8 detector layers)
  with the weights behind the ring. Each layer's `RUN_CYCLES` must equal the block-RAM formula
  plus `WSTALL` exactly, so a stall can only ever cost time, never change the schedule.
- formal (`formal/accel_engine`, `prove_big_wc`): the engine never feeds the array before it
  took a grant, every weight address it reads lies inside the granted block, and the block it
  asks for is `W_BASE + nt·K` of length K.
- `make run PROG=detect` and `make uart-proto`: the whole SoC, two clocks, bit-exact frames.

## 9. On the PC

```sh
# generate the MIG once (build/ip/mig_ddr2), then the bitstream; build.tcl does both
vivado -mode batch -source scripts/build.tcl -tclargs -prog detect -top nexys_a7_det_top
# program, then
python host/load_weights.py --port COM6
```

Compare `build/detect/utilization.rpt` (Block RAM Tile) with the block-RAM build
(`-wmem 0 -tag _bram`). `-wmem 0` still builds the old way, with the DDR2 pins parked.

## Things to try

1. Shrink the ring (`WDEPTH` 1024): which layers start to stall, and why exactly those?
2. The miss at the start of every frame costs ~56 cycles. Could the ring prefetch layer c1's
   first block while the last layer runs? (Hint: what has to be true about `lo`?)
3. Put the frame buffer or the activations in DDR2 too. What is different about their access
   pattern, and what would the cache have to look like?
