# Verification status, CNN SoC

Measured with `make -C dv cov-regress` (Verilator 5.020, cocotb 1.9.2, pyuvm 3.0.0),
about 13 minutes in the cloud. It runs every block test and the fabric tests with
Verilator coverage, then the firmware programs `systest`, `count`, `memtest` and
`infer` (100 images) on the full SoC with coverage, then both reports. The core
(`ip/riscv-core`) is left out of these numbers; its own `dv/` closes it (920/920 bins,
100% line/branch/toggle).

"Before" is the testbench as it was on PR #1's branch: the PE/array/act_buf/requant/
UART/accel tests and the count/memtest/infer firmware runs, measured with the same
instruments and the same waivers.

## Test layers

| layer | what | where |
|---|---|---|
| block | PE, PE array, act buf, requant (unchanged), and new or rewritten: GPIO, UART, image ROM, interconnect, accelerator. Each against a Python model, constrained-random, with every bin below enumerated up front | `dv/tests/test_*.py` |
| integration, no CPU | `soc_fabric` (interconnect + every slave) under a pyuvm env whose scoreboard models the whole address map and predicts every accelerator run from its own image of the buffers; random traffic, layers with traffic during the run, ROM image → conv1, UART both ways, async resets mid-run and mid-frame | `dv/tb/soc_env.py`, `dv/tests/test_fabric.py` |
| integration, with CPU | `fw/systest.c` on the real core: every load/store width on every RAM-like slave, the default slave, ROM narrow loads, a rejected descriptor, SOFT_RST mid-run, random layers checked against a C model, UART loopback | `make run PROG=systest` |
| system | `infer` (100 ROM images bit-exact), `memtest`, `count`, and `make uart-sim` (host script over a pty) | top-level `make test` |
| checker quality | 29 injected bugs, each must be caught | `python3 dv/scripts/mutate.py` |

## Functional coverage

400 bins in `dv/tb/fcov.py`, every one named up front.

| group | what's in it | after |
|---|---|---:|
| bus | every slave read and write, each window's first and last word, the hole just above each window, the 8 empty slots, the default slave, stb without cyc, all 81 back-to-back target pairs | 132/132 |
| gpio | every register both ways (and an unmapped offset), all 15 write-lane sets, each button's press / release / rejected bounce / sticky clear, a clear through the wrong lane, each 7-seg digit lit and blanked, all 16 glyphs, CYCLES against the clock | 89/89 |
| uart | RX byte classes, ±3% baud, glitch, framing error, break, back-to-back frames, FIFO full, overrun set / kept / cleared, data after overrun, empty read, aliased reads, TX full / drop / sel[0]=0 / idle / back-to-back, RX and TX at once, every legal STATUS value | 35/35 |
| rom | first, last and past-the-end words, the first and last image, image boundaries, writes dropped | 7/7 |
| csr | every config register written, read, and written while BUSY; START while BUSY; every CTRL value; SOFT_RST idle, after ERR and in each of the 10 engine states; every SCORE; every STATUS value; back-to-back runs | 63/63 |
| accel | all 13 rejection causes and a multi-cause one; raw / requant, both directions, raw from buffer 1; partial widths 1-8; 1, 2 and 3+ column tiles; K = 1 and K >= 256; 1x1, wide, tall and 8+ tap kernels; every size check exactly at its legal limit; M = 0 / 0xFFFF, S = 0 / 31, saturation both ways; a good run after an abort and after an ERR; RUN_CYCLES against the cycle formula | 57/57 |
| soc | traffic to each slave during a run, polling while BUSY, ROM → act buf copy, reset mid-run and mid-UART-frame, and the 9 firmware checks in `systest` | 17/17 |
| **total** | | **400/400** |

The old tests had no functional model, so there is no "before" for this table.

## Code coverage (Verilator line / branch / toggle, this repo's `rtl/` only)

| | before | after |
|---|---:|---:|
| line | 120/134 (89.6%) | 137/137 (100%) |
| branch | 136/140 (97.1%) | 138/138 (100%) |
| toggle | 5074/5616 (90.3%) | 5803/5803 (100%) |

(Before and after have different denominators because `soc_fabric.sv` is new and
the waiver list grew with the new block tests' parameters.) The biggest gains:
`gpio.sv` from 51% to 100% toggle and 81% to 100% line (there was no GPIO test),
`accel_top.sv` from 76% to 100% line and 85% to 100% toggle (the CSR register model,
writes while BUSY, SOFT_RST paths), `soc_bus.sv` 87% to 100% toggle (addresses in every
window and hole), `accel_engine.sv` 94% to 100% toggle (the boundary layers: K = 1024,
C = 511, 15x15 kernels, a 190k-cycle run).

### Waivers

`coverage_waivers.txt`, 236 points, each with a reason. In groups:

- **Structurally constant bits.** Address and loop counters whose range the size checks
  bound (`in_tile` < 8 KB, `k` <= 1024, `nt` < 8, `x0` and `nt_out` multiples of 8, ...),
  `requant`'s zero-extended `m1`, the UART's 8-bit DATA / 4-bit STATUS read data.
- **Data the SoC never carries.** ROM bytes are `pixel >> 1`, so bit 7 of each byte is 0
  on the fabric's ROM port. The ROM block test uses a synthetic image that toggles them.
- **Long counters.** `RUN_CYCLES` above bit 17 (the longest test run is 190k cycles) and
  `CYCLES` above bit 22 (`infer` runs 7.7M cycles).
- **Testbench-held pins at the CPU-level top.** `tb_soc.cpp` holds the switches and
  buttons; the same nets toggle in the GPIO block and fabric tests.
- **Unreachable code.** The state machine's `default` arm, the ROM's no-INIT branch.
- **Verilator 5.020 drops the counters** for a function that returns from inside a case
  (`hex7`) and for an `if` in a function's loop (`merge`), as in the core's waivers. The
  functional bins `gpio:glyph:*` and `gpio:wsel:*` cover the same code.

## Bugs found

All three were in the accelerator's control path, and all three are fixed in this PR.

1. **A START write in flight let a second START, or a config write, through.**
   `accel_top` gated START and the config registers with `!busy`, but for the one cycle
   a START is registered the engine is still IDLE. A second START then restarted
   `RUN_CYCLES` one cycle late (it read one short), and a config write landed while the
   engine was already reading the descriptor, so half the run used the old shape and
   half the new. Fixed with `locked = busy || start`.
   Found by `test_status` (double START) and `test_csr_regs`.
2. **STATUS read 0 for one cycle at the end of every run.** BUSY dropped on the edge the
   engine finished, DONE was set one edge later, so a read in between saw neither. A
   firmware loop of the form `while (STATUS & BUSY); if (!(STATUS & DONE)) error` would
   misfire. STATUS now takes DONE/ERR straight from the engine's done pulse for that
   cycle. Found by `test_csr_regs`; every STATUS poll in the tests now asserts BUSY or DONE.
3. **After SOFT_RST the engine kept writing.** BUSY dropped at once, but the requant
   pipeline still held up to four rows of writes, and they landed in the output buffer
   after the bus had been told it owned it. SOFT_RST now empties the writeback pipeline
   and blocks the SCORE write. Found by `test_soft_reset`'s check that the engine writes
   nothing after a SOFT_RST.

Also found, in the testbench rather than the RTL: the old `test_random_shapes` asserted
its own width coverage, and with some seeds it never drew width 7, so it failed
randomly (it failed on one of the runs made for this report). The new version forces
widths 1-8 up front.

### Software contract this makes explicit

After SOFT_RST, BUSY drops one cycle after the CTRL write. Firmware reads STATUS once
before touching a buffer (`fw/systest.c` does). Writing a buffer in the very next cycle
would trip `accel_top`'s "bus access while BUSY" check.

## The detector build (BIG): accelerator, buffers, video_eth, detector SoC

Added on top of PR #3, measured with Verilator 5.032 on Joseph's PC (WSL1).

| block | line | branch | toggle | fcov |
|---|---:|---:|---:|---:|
| accel_engine, accel_top, act_buf, pe, pe_array, requant (accel + accel_big + block runs merged) | 100% | 100% | 100% | big 44/44 |
| tdp_ram | 100% | 9/10 (INIT branch; the fabric and SoC runs pass INIT) | 100% | |
| video_eth | 97.4% | 98.2% | 95.6% (frame counters' top bits, constant read bits) | eth 62/62 |
| detector SoC (fw/detect.c) | | | | det 11/11 |

Verilator has no FSM coverage: every state and transition is a case arm, so line and branch
coverage count them, and the fcov bins name the use cases.

New tests: every detector layer at its own W_BASE / B_BASE (`test_det_layers`), read twice
with the bus address wandering between the loads (`test_mem_reads_random`), SOFT_RST anywhere
in a BIG run (`test_soft_reset_big`), K at the weight buffer's size, a 255x255 output and
Cout 255 (`test_big_extremes`); for video_eth, back-to-back frames with padded packets, frame
edges, each header check, FCS errors, false carrier, oversize frames, resets mid-RX and mid-TX,
every TX length class; in `det_soc`, a frame over the UART bit-exact, a bad checksum (E1), a
short frame (E2), MDIO, an unknown command (E4) and two Ethernet frames back to back, both
replies bit-exact. The accel_big tests read COLS / WB_DEPTH / STRIDE when test_accel_big
defines them, so they run on the 8x16 build too.

Bugs found and fixed:

1. **BIG bus reads returned the wrong lane.** act_buf's `a_grp_q` and accel_top's `wbuf_hi_q`
   loaded every cycle, and with RD_REG the read data register keeps reloading from them, so the
   second read of a pair used whatever address was on the bus the cycle before. The core's
   address is the ALU result of whatever is in MEM, so an instruction between the two loads
   broke it; detect.hex only has back-to-back pairs today. Both now load on a request only.
2. **Short video packets never completed a frame.** Ethernet pads a packet to 60 bytes, and
   eth_rx counted the padding as pixels. Pixels now come from the UDP length, which also keeps
   padding and the FCS out of the frame RAM (the old shortcut comment is gone).
3. **A huge offset wrapped onto the frame.** `off` kept counting past 2^32; it now stops at
   the end of the frame.
4. **Frames over 4 KB wrapped the byte count** onto the RX RAM and RX_LEN. It stops at 4095.

Mutation: 24 new mutants (14 BIG accelerator: stride, padding, latency, mask pipeline,
banking, the read lane; 10 Ethernet: FCS, padding, SFD, CRS_DV, header checks, the three
eth_rx fixes), and 4 PR #1 mutants whose text PR #3 had changed are current again. The 27
accelerator mutants are all killed.

## Mutation check

`python3 dv/scripts/mutate.py` makes 29 one-line bugs, one at a time, in a private copy of
the tree, and runs the tests that should catch each. All 29 are caught. Three mutants
survived the first version of the tests and drove fixes:

- a bias window one bit too big (`WIN_BITS` 8 → 9): random hole addresses never landed
  just above a window, so the bus and fabric tests now pick right-above-the-window
  addresses on purpose;
- the ROM's last word reading 0: the real images are 0 there, so the ROM block test now
  runs on a synthetic image where every word is different and nonzero;
- `out_bytes > 8193`: 8193 bytes is not a reachable output size, so that mutant was
  equivalent; it was replaced by `>= 8192`, which the at-the-limit layer catches.

`accel_wbuf_half` (weight-buffer bus halves swapped) is only caught by the fabric test:
the accelerator block test loads weights over the bus and reads them through the engine,
so a consistent swap on the bus side cancels out. The fabric scoreboard reads them back.

## Not covered yet

- `wb_stall_i`: the core ignores it and no slave stalls, so there is nothing to test.
- The board top (`board/nexys_a7_top.sv`: clock, reset synchronizer, pins) runs only in
  Vivado.
- Random firmware (the core's random-program generator driving SoC traffic). `systest`
  is directed with randomized data.
