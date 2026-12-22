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
- The board tops' real Xilinx primitives (MMCM jitter and phase, the ODDR's output timing):
  `test_board` uses stand-ins, so it checks the tops' logic, not the vendor models.
- Random firmware (the core's random-program generator driving SoC traffic). `systest`
  is directed with randomized data.

## Detector build (BIG): bus, UART, GPIO, board tops

Added with the person detector (PR #3). Everything below is in `make -C dv cov-regress`;
the numbers come from the runs it makes (`uart gpio rom bus bus_big fabric fabric_big
board_base board_mmcm board_det`, `make soc-cov`, `make uart-proto VCOV=1`).

| layer | what | where |
|---|---|---|
| block | the bus block test on the BIG map | `make -C dv bus_big` |
| integration, no CPU | `soc_fabric` with BIG=1: the BIG map at every window's edges, and the memories whose registered reads are acked on the second cycle (act buffers, weight buffer, bias, video_eth's RAMs; until 2026-12-22 they answered one access late and firmware read twice), each read checked for its own word and its exact ack latency under every spacing: back to back, idle cycles with junk on the address lines, junk while the master waits, other slaves in between, after a write, byte lanes; the registers acked the next cycle (CSRs, GPIO, UART, video_eth's) | `dv/tests/test_fabric_big.py` |
| board | both Nexys A7 tops (direct 100 MHz, the 50 MHz MMCM fallback, the detector top) with stand-ins for MMCME2_BASE / BUFG / ODDR / IOBUF and the real core running `fw/boardtest.c`: reset held until lock, released on the 4th clock edge, asserted at once by CPU_RESETN (also a pulse between edges) and by losing lock; every switch, LED, segment, anode, button and UART pin; the MDIO pad's direction, pull-up and read-back; ETH_REFCLK at 50 MHz; the RMII TX pins | `dv/tests/test_board.py`, `make -C dv board` |
| system, UART protocol | the PC end of `detect.c`'s and `infer.c`'s UART protocol over TCP (the model's +tcp mode, so it also runs on WSL1, whose ptys reject tcsetattr): ping, unknown commands, frames / images bit-exact against the integer model / golden scores, bad checksum, timeout mid-frame and before the checksum (and in `M`), commands queued while busy (the FIFO overruns; the 64 that fit are answered and the next frame is not blamed), the PHY register read (against a clause 22 PHY model in `tb_soc.cpp`) raw and through `host/detect_cam.py`'s own `UartLink`, and, with a UART faster than the firmware (UART_DIV=3), the mid-frame overrun reply `E 3` | `scripts/uart_proto_sim.py`, `make uart-proto` |

### Numbers (this repo's `rtl/` and `board/`, the files this section covers)

| file | line | branch | toggle |
|---|---:|---:|---:|
| `uart.sv` | 16/16 | 34/34 | 170/170 |
| `gpio.sv` | 31/31 | 23/23 | 384/384 |
| `soc_bus.sv` | 5/5 | 2/2 | 351/351 |
| `soc_fabric.sv` | - | - | 459/459 |
| `soc_top.sv` | - | - | 162/162 |
| `image_rom.sv` | 3/3 | 3/3 | 116/116 |
| `wb_checker.sv` | - | - | 21/21 |
| `board/nexys_a7_top.sv` | 1/1 | 2/2 | 73/73 |
| `board/nexys_a7_det_top.sv` | 1/1 | 2/2 | 91/91 |

No new waivers were needed. The board runs build gpio / uart with the board's real
parameters (a 10 ms debounce counter, 1 and 4 Mbaud), so their counters are wider than
in the block tests; `cov_report.py` takes only `board/` points from `board_*.dat`.

Functional bins, all hit: `bus_big` 42/42, `big` 61/61, `board` 16/16, `proto` 28/28
(on top of the existing bus 132, gpio 89, uart 35, rom 7, soc 17).

### Bug found and fixed

**"Read twice" only worked when the two loads were adjacent instructions.** In the BIG
build the act buffers' and the weight buffer's bus reads are registered (to close timing),
so a read returns the word the previous access addressed. But the select that picks the
word out of the RAM output (`act_buf`'s bank group `a_grp_q`, `accel_top`'s weight-buffer
half `wbuf_hi_q`) was registered every cycle from whatever was on `adr`, and it is used a
cycle after the request. The core's address lines show its MEM stage even without a
strobe, so with any instruction between the two loads (or another slave's access) the
second read returned bytes from the wrong bank group or the wrong half. Today's
`detect.hex` happens to keep every pair adjacent (checked in its disassembly), so it
worked by luck of scheduling; a compiler change or a stall would have broken it. Both
selects now load only on a request. Found by `test_fabric_big` (`gap` and `other`
spacings); the mutants `big_act_sel_any_cycle` and `big_wbuf_half_any_cycle` put the old
code back and are caught.

The contract (`act_buf.sv`, `accel_top.sv`, `video_eth.sv`): a BIG memory read returns the
word the previous access to that same memory addressed (read or write; for a write, the
word as it was before), however far apart the accesses and whatever is on the bus between.

Also fixed, in the testbench: `test_gpio.test_registers` lost a write on its first cycle
with some seeds (SEED=744599230): its clock model and its bus driver both woke on the
same edge, and the driver cleared the pending request before the model had read it if it
ran first. The model now takes and clears the request itself.

### Measured along the way

- The detector firmware's UART receive loop keeps up with bytes 40 cycles apart
  (UART_DIV=4, 25 Mbaud at 100 MHz) and overruns at 30. The board runs 4 Mbaud (250
  cycles per byte), about 6x margin.
- A frame sent while the board is still in its power-up self-test (about 2M cycles, 20 ms)
  overruns the FIFO; the host's `UartLink` pings first and waits for the answer, which
  avoids it.

### Mutation check

9 more mutants (38 in all): the two read-twice selects, the BIG act and video windows,
the reset synchronizer one stage short, without its async CPU_RESETN assert, ignoring
LOCKED (both tops), and the MDIO buffer's direction inverted. All caught.

### Running it

    make -C dv bus_big fabric_big board        # ~2 min
    make uart-proto                            # ~5 min (detector frames are 57,600 bytes)

## Sound tracker and the pipelined array (PR #23)

The blocks added in PRs #20-#22, measured for the first time. Block runs: `make -C dv VCOV=1
accel_big accel_big_load snd snd_ring stepper` (about 40 minutes with coverage on), report with
`make -C dv cov-report`, which also reads `beamformer/dv/coverage_waivers.txt` for the
beamformer front end that `snd_track` reuses.

| file | line | branch | toggle |
|---|---:|---:|---:|
| `pe_array_pipe.sv` | 7/7 | 6/6 | 531/531 |
| `servo_pwm.sv` | 4/4 | 8/8 | 103/103 |
| `snd_track.sv` | 44/44 | 28/28 | 800/800 (with `track_soc_ring` for the bus address bits) |
| `stepper_ctl.sv` | 16/16 | 40/40 | 693/693 |
| beamformer front end (`pdm_rx`, `cic_decim`, `fir_dc`, `beamformer`) | 100% | 100% | 100% |

New checks in `test_snd_track.py`: two quiet blocks that must not displace PEAK (`snd:peak_kept`),
a 60 % and a full-scale block (mean power above 2^29 on the line array), POS / TGT holding any
32-bit pattern, a full-speed move clamped to the pulse timing (VEL reads 250,000 steps/s), the
braking products at the largest distance (2^32 - 1 steps at ACC 0xFFFF, driver off), and an odd
servo width; the quiet source moved from +60 to +75 degrees (beam 33) so PEAK's beam index
uses its top bit. Waivers are bits the arithmetic can't reach (speeds capped at 250k steps/s, a
square is 0 or 1 mod 4, x2000 leaves bits 0..3 at 0, phase < STEP_CLK_HZ), timers loaded from
parameters, and the block / PEAK / homing counters.

The whole-SoC runs (`det_soc`, `track_soc`, `track_soc_ring`) pass, but with coverage on they
now run 40x or more slower than without (track_soc: 2.5 minutes without, hours with), so
`cov-regress` takes most of a day. Speeding them up (coverage only on the files each run is
there for) is open.

## Full-chip testplan and the smart camera / people counter on the SoC

The whole chip now has one plan: `dv/testplan.yaml`, rendered as `docs/testplan.md`. Every
functional bin of every model (soc, netstack, beamformer, the core) belongs to a scenario, and
`python3 dv/scripts/testplan_check.py` fails if one doesn't, if a scenario names a test that
doesn't exist, or if a simulation target or formal task file is missing from the plan. After a
regression, `--results --strict` scores each scenario from the coverage JSONs and result XMLs
on disk.

Writing it turned up these gaps, now closed:

- `make -C dv cam_soc` (`dv/tests/test_cam_soc.py`, `dv/tb/cam_soc_tb.sv`): `fw/detect.c` on
  the detector SoC with a model OV7670 and a PC on RMII. The people counter's UDP commands and
  errors, line crossings from Ethernet frames checked against `host/people_counter.py`, the
  overlay's rectangles every frame, camera mode with the zone alarm, the line presets, and a
  CPU reset while the accelerator runs a frame (bins `cam_soc:*`). About 15 minutes.
- **Bug found by it**: `fw/boxes.h` kept its 80 candidate boxes (400 bytes) on the stack at the
  bottom of `detect.c`'s deepest call path, which needed 864 bytes with 660 free above `.bss`.
  Every frame with a person in it overwrote the people counter (line, totals, tracks). The
  candidates are now one-byte cell numbers (bit exact, `fw/test_boxes.py`), the path takes 560
  bytes, `detect.elf` links with `STACK_MIN=576`, and `cam_soc_tb` measures the stack's
  low-water mark against `_end` (`fw/hex/detect.end`) in every test: 72 bytes to spare.
- `test_sar_io.py` hit `sar:*` bins that weren't in `fcov.ALL_BINS` and never saved them, so
  the SAR payload slot had no scored functional coverage. 18 bins now, all hit.
- `test_snd_track.py test_cross_blocks` stopped after 40 blocks and missed
  `xsnd:blk:line:louder` on some seeds; it now runs until every block bin of its build is hit
  (160 blocks at most).

Still open, listed in the plan's Gaps table: camera/VGA pins at the detector board top, the
sound tracker and the camera together on the SoC, the core's missing trap/CSR logic, the SAR
review's accepted limitations, and what only hardware shows. The DDR2 weights (PR #27) join
the plan when that PR merges.

Scored on 2026-12-22 with `testplan_check.py --results --strict` after the block targets, core
regress, netstack, beamformer, snd/snd_ring, sar, track_soc(+ring), soc-cov, uart-proto,
det_soc, sar_soc and cam_soc: 95 PASS, 0 HOLE, 0 FAIL, 25 NOT RUN. The NOT RUN ones are the
gaps, the pending DDR2 scenarios, and scenarios checked only by formal proofs, pytest or make
targets that leave no result file the script reads.

## 2026-12-22: wait states replace "read twice"

The core now waits for slow slaves (core PR jfpu_riscv#6), so the BIG build's registered
memories ack a read on the second cycle instead of answering one access late, and firmware
reads them once. `test_fabric_big.py` (`test_late_reads`, `test_not_late`, `test_map`),
`test_accel_big.py`'s memory tests and `test_video_eth.py` check each access's exact ack
latency (reads of the late memories 2, everything else 1) with the address lines wandering
while the master waits; `rtl/wb_checker.sv` now flags a second request while one waits for its
ack, a missing ack after 2 cycles, and an ack with nothing waiting.

Mutants: 5 new (act buffer / weight buffer reads acked early, bias write acked late,
video_eth RAM read acked early, video_eth's read-data select off by a cycle), all killed. The
four "select latched on every cycle" mutants (`big_act_sel_any_cycle`,
`big_wbuf_half_any_cycle`, `big_act_grp_ungated`, `big_wbuf_lane_ungated`) were removed: the
select is now used in the cycle right after the strobe, so they are equivalent. Two stale UART
mutants (`uart_pop_empty`, `uart_clear_any_lane`, text changed by the 2-bit UART offset) are
current again and killed.
