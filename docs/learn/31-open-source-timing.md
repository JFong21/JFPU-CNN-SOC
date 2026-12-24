# 31. Timing and size without Vivado

Many changes since the last Vivado build of the detector have only ever been simulated: interrupts,
bus wait states and misaligned traps, the M extension, the weights in DDR2, the pipelined array
and zero skipping. Vivado only runs on the PC. This guide builds an open-source Xilinx flow in a
Linux box (the cloud container), checks how far its numbers can be trusted against old Vivado
reports, and uses it to ask two questions: **how big is the detector build now**, and **which
paths are likely to miss 100 MHz**. It found one clearly long path (the stepper's braking
arithmetic, ~15 ns) and fixed it.

**Every number here is an estimate, not Vivado sign-off.** The next Vivado build on the PC is
still the answer; this tells you what to look at in its report.

Files: `study/timing/` (scripts, `README.md`), `study/timing/results/` (the numbers below),
`rtl/stepper_ctl.sv` (the fix).

## 31.1 The tools, and what each one can and can't do

| tool | job | works here? |
|---|---|---|
| **Yosys** `synth_xilinx` | synthesis to 7-series cells (LUT1-6, CARRY4, FD*, RAMB18/36, DSP48E1, SRL, LUTRAM) | yes, built from source (the pip/WebAssembly Yosys can't run its ABC step) |
| **read_slang** (in the pip Yosys) | a real SystemVerilog front end | yes: elaborates the SoC, hands RTLIL to the native Yosys |
| **sv2v** | converts SystemVerilog to Verilog-2005 for Yosys' own parser | yes, but see 31.4: it can make some designs look twice their size |
| **nextpnr-xilinx** (openXC7) | place and route with timing, on a chip database built from Project X-Ray | the core alone: yes. The detector: **no**, it can't legally place the accelerator's DSPs (70% of the 240) |
| `study/timing/depth.py` | a post-synthesis path estimate: fixed delay per cell, net delay by fanout, no placement, like Vivado's post-synth timing | yes, deterministic, seconds |

So for the detector this is a **synthesis-only** comparison. For the core on its own there is
place and route as well.

## 31.2 How good are the estimates? Checking against old Vivado runs

The project files keep Vivado 2023.2 out-of-context runs of the core from September (commit
a657a54), for all four memory setups (IMEM/DMEM as LUTRAM or block RAM). Same commit, same part,
three estimates:

| IMEM / DMEM | Vivado post-synth path | depth.py raw | x 0.865 | nextpnr post-route (median of seeds) |
|---|---:|---:|---:|---:|
| LUTRAM / LUTRAM (i0d0) | 9.46 ns | 10.75 | 9.30 | 14.3 ns (69.8 MHz) |
| LUTRAM / BRAM (i0d1) | 10.57 ns | 12.65 | 10.94 | 16.7 ns (59.9 MHz) |
| BRAM / LUTRAM (i1d0) | 9.46 ns | 10.95 | 9.47 | 13.5 ns (74.1 MHz) |
| BRAM / BRAM (i1d1, the SoC's) | 10.56 ns | 12.00 | 10.38 | 14.5 ns (68.9 MHz) |

(Vivado's column is 10 ns minus its reg-to-reg WNS.)

- **depth.py** runs about 16% long, the same for all four (0.84-0.88). One scale factor, 0.865,
  puts it within ±4% of Vivado's post-synth paths, and it picks the same kind of worst path
  (the data RAM's read into the pipeline enables when DMEM is block RAM). From here on "est"
  means depth.py x 0.865: a stand-in for **Vivado's post-synth estimate**, which itself is
  usually a little optimistic next to the routed result.
- **How much that calibration is worth.** It is one factor fitted to the very points it is
  scored on, from one commit of one design, and the four configs are really two: the IMEM
  setting didn't change Vivado's worst path (i0d0 and i1d0 report the same 0.537 ns path, i0d1
  and i1d1 nearly the same BRAM path). So "±4%" means "agrees on two CPU paths after fitting".
  The SoC has paths of other kinds (DSPs, block RAM outputs, big muxes, wide fanout) that no
  Vivado run has checked this factor on; expect more than ±4% there.
- **nextpnr** is ~30-45% pessimistic in absolute terms (its routing delay model is coarse: 12 ns
  of the 14.6 ns worst path is wire) and moves ±10% between placement seeds. It still gets the
  direction right (DMEM in BRAM is slower). Use medians of several seeds, and only for
  comparisons between versions, never as a frequency.
- **Yosys LUT counts** run about 20% above Vivado's (core: 2,626 vs 2,149); flip-flops within 7%.

## 31.3 The core: which change cost what

Core out of context, BRAM/BRAM like the SoC, every version since September
(`study/timing/core/run_core.sh <commit> 1 1`, 6 nextpnr seeds each):

| commit | change | Yosys LUTs | FFs | DSP | est path | levels | nextpnr median |
|---|---|---:|---:|---:|---:|---:|---:|
| a657a54 | September snapshot (Vivado: -0.555 ns) | 2,626 | 1,504 | 0 | 10.38 ns | 12 | 68.9 MHz |
| ac740f8 | November timing fix (load data off EX) | 2,366 | 1,504 | 0 | **8.50 ns** | 9 | 70.1 MHz |
| 8770f72 | traps, CSRs, interrupts, timer | 3,396 | 1,952 | 0 | 9.64 ns | 8 | 69.1 MHz |
| 0659340 | misaligned traps, bus wait states | 3,487 | 2,016 | 0 | 9.15 ns | 11 | 65.7 MHz |
| 85dfa65 | M extension (today) | 3,860 | 2,220 | 4 | 8.95 ns | 7 | 66.3 MHz |

What it says, with the error bars above in mind:

- The November fix was real: about 1.9 ns off the worst path, and the core on its own met
  100 MHz in synthesis with room to spare.
- Since then the core is 63% bigger (traps and CSRs most of it, the M extension's 4 DSPs and
  divider the rest) and **0.5-1 ns slower**. Both tools agree on that much. They disagree on
  which step cost it (depth.py blames interrupts, nextpnr the wait states); the steps are
  within each tool's noise, so treat it as one combined cost.
- Every version's worst path ends at the same place: **`pc_en`**, the enable of the PC, IF/ID
  and IMEM's address mux (fanout 64), where load-use, the MDU's busy and the bus stall all
  meet. Since the interrupts it usually starts at the instruction coming out of IMEM, through
  the hazard check.
- The M extension is not on the critical path: the multiplier's operand registers sit in
  front of the DSPs (guide 28), so the DSP paths are ~6.5 ns est.

## 31.4 The detector build: how big

`study/timing/soc/run_soc.sh 1` synthesizes `nexys_a7_det_top` the way `build.tcl -prog detect`
does (WMEM=1, weights in DDR2), with one difference: the MIG is Xilinx IP that only Vivado can
generate, so `soc/mig_stub.sv` stands in for it. The stub makes an 81.25 MHz `ui_clk` from the
200 MHz clock as the MIG does and loops the app interface through flip-flops, so the DDR bridge,
async FIFOs and wcache are kept and timed in the right clock. **The MIG's own logic is not counted.**

| resource | estimate | of XC7A100T | last Vivado build (guide 17, PR #20) |
|---|---:|---:|---:|
| LUTs (logic) | 24,032 | | 9,612 |
| LUTs as RAM/SRL | 1,049 | | |
| LUTs total | 25,081 | 40% (63,400) | |
| flip-flops | 26,864 | 21% | 11,223 |
| DSP48E1 | 170 | 71% (240) | 171 |
| block RAM tiles | 83 (61 RAMB36 + 44 RAMB18) | 61% (135) | 123 |

With the ~20% LUT inflation, Vivado would land nearer 20k LUTs. The DSP total (170) is close
to the old build's 171, but that is not a check: the old build had no sound tracker, SAR
payload or M extension (20 DSPs today: 10 + 6 + 4), so the accelerator is mapped to ~20 fewer
DSPs here than Vivado used (150: the 128 PEs, 16 in requant and the rest in its engine).
Whether that is a real change or Yosys putting some small multiplies in LUTs is for the next
Vivado build to say. Block RAM is 83 tiles, down from 123 now that the weights are in
DDR2 (guide 22 guessed ~75; the CPU's 32 KiB memories, 16 tiles, are the difference).

Where it goes (`run_soc.sh 1 hier`, Yosys LUTs, so ~20% high; BRAM in tiles):

| block | LUTs | FFs | DSP | BRAM | since the last Vivado build |
|---|---:|---:|---:|---:|---|
| accelerator (`accel_top`) | 7,388 | 9,272 | 150 | 41 | zero skipping, wcache (weights from DDR2) |
| . engine + PE array + requant | 5,177 | 8,046 | 150 | 0 | |
| . two activation buffers | 1,204 | 344 | 0 | 32 | |
| . wcache | 444 | 497 | 0 | 8 | new |
| sound tracker (`snd_track`) | 6,135 | 9,045 | 10 | 2 | ring of mics, 72 beams, stepper |
| . beamformer | 3,155 | 5,787 | 2 | 1.5 | 72 x 43-bit power sums in flip-flops |
| . CIC decimators | 1,178 | 1,889 | 0 | 0 | |
| . stepper | 822 | 441 | 7 | 0 | |
| SAR payload (`sar_io`) | 3,943 | 3,800 | 6 | 7.5 | new: voice detector 2,587 LUTs, thermal stats 649 |
| CPU (`rv32i_core`) | 4,094 | 2,162 | 4 | 16 | traps/CSRs, timer, M extension, 32 KiB memories |
| . register file | 1,207 | 992 | 0 | 0 | in flip-flops (two async read ports) |
| video (`video_sys`) | 2,038 | 1,825 | 0 | 18 | |
| GPIO, bus, DDR bridge, rest | ~700 | ~600 | 0 | 0 | |

The CPU was 1,951 LUTs in the November Vivado build (guide 11); its 4,094 Yosys LUTs here
would be ~3,300 in Vivado. The largest single growth is the sound tracker and the SAR payload,
which did not exist at the last build.

**A trap: sv2v made the beamformer look like 25,000 LUTs.** The first pass converted the RTL
with sv2v and came out at 50,300 LUTs, half of them in `beamformer`. Its power accumulators are
arrays (`pacc[NBEAM]`, 72 x 43 bits) read at a variable index. sv2v flattens such an array into
one 3,096-bit vector and turns `pacc[bb]` into a part-select at `bb * 43`, which Yosys builds
as a general barrel shifter. A real SystemVerilog front end (read_slang) keeps it a 72-way
mux, and the beamformer drops to its real size. Vivado reads SystemVerilog itself, so it never
had this problem; any open-source estimate should use read_slang.

## 31.5 The detector build: which paths

depth.py over the flattened detector, the worst path for each pair of blocks
(`build/timing/soc_wmem1/paths.txt`). The clock is 100 MHz unless noted.

| est | from -> to | what it is |
|---:|---|---|
| ~~14.8~~ | snd_track registers -> stepper_ctl | **fixed** (31.6): target clamp, subtract, abs, multiply in one clock; no longer in the top 30 |
| 12.3 | vga_overlay -> vga_overlay | 50 MHz `vclk` domain: 20 ns budget, fine |
| 10.7-11.9 | IMEM -> `pc_en` (PC, IF/ID) | the core's hazard-to-enable path (31.3) |
| 10.5-11.1 | a slave's select register -> bus ack -> CPU stall -> timer, CSRs, PC | the ack -> stall path guide 26 warned about |
| 10.1-11.0 | IMEM -> ID/EX | decode into the pipeline register |
| 10.0 | accel_top config -> requant | a register the CPU writes, into requant's multiply |
| 9.8-10.0 | vd_core -> vd_core | the voice detector's shared multiplier datapath |
| 9.4-9.7 | MEM/WB -> CSR, EX/MEM | forwarding from WB |

(Ranges: two synthesis runs that differed only in the stepper fix. ABC maps the core's logic a
little differently each time, so paths outside the changed block moved by up to ~1 ns. That
is the noise floor of this method for the SoC.)

Before the fix the stepper's path (~14.9 ns est, on the block alone and in the first SoC pass)
was the longest in the design by about 3 ns. After it, the top of the list is the core, at
roughly 0.7-1.9 ns over 10 ns by this estimate. Some of that is this method's noise and
Yosys' weaker logic optimization, so it is a **risk, not a verdict**: these are the paths to
read first in the Vivado report.

**Update:** both core paths below are fixed in guide 34 without adding a cycle (load-use
checked in EX from flops, the bus ack from the bus's own flop). By this estimate every CPU path
is now under 10 ns.

What the core paths would need, if Vivado confirms them:

- **ack -> stall** (guide 26's warning, now measured): every slave's ack goes through the
  fabric's mux into `stall`, which gates the whole pipeline and the timer's write. The fix
  guide 26 names is to register the ack, costing one cycle on every slow access. That changes
  the bus protocol, the formal bus contract and several tests, so it should wait for Vivado.
- **IMEM -> hazard -> pc_en**: fan the enable out from duplicated registers, or move the
  load-use check a stage earlier (decode rs1/rs2 from IF's instruction); both are core changes
  with DV and formal to redo.

## 31.6 The fix: the stepper's braking test

`stepper_ctl` (guide 19) decides each update whether to brake with exact arithmetic:

```
brake when (v + acc)^2 >= 2 * acc * UPD_HZ * |target - pos|
```

The target was clamped into the soft limits combinationally (two 32-bit compares and muxes),
then `tc - pos`, its absolute value and `acc * |tc - pos|` (two DSPs) all happened in the tick's
clock: 19 levels, ~14.9 ns est. The arithmetic already had three clocks (t1, t2, t3) to finish
in; it just didn't use them. Now:

- `tc` (the clamped target) is a register. A new target or limit reaches it one clock later.
  The step itself checks `lim_lo`/`lim_hi` directly, so a limit is never late.
- `vlim` (vmax clamped to what the pulse timing allows) is a register too: it fed the speed
  update's compares. So a lowered vmax counts one clock late: an update in exactly that clock
  can still speed up to the old vmax, and the next update brakes. Formal `p_vmax` now states
  this against the vmax input of two clocks before (and fails against one clock before).
- The braking test is staged: at the tick, sample `|tc - pos|` and `acc`; at t1 multiply them
  (and square `v + acc`); at t2 scale by `2 * UPD_HZ`; at t3 compare, as before. Same numbers,
  same clock as before for the decision.

Stepper alone: worst path 17.3 -> 9.6 ns raw (~14.9 -> ~8.3 est), same 7 DSPs, 818 LUTs.
Checked: `formal/stepper` prove + cover pass, `make -C dv stepper` 8/8, `snd` and `snd_ring`
6/6 each, `track_soc_ring` passes.

## 31.7 Running it yourself

```sh
TOOLS=~/fpga-tools bash study/timing/setup.sh        # once: ~40 min, builds Yosys, nextpnr-xilinx, the chip database
bash formal/setup.sh                                  # the pip Yosys with read_slang
study/timing/core/run_core.sh 85dfa65 1 1 "1 2 3"    # one core version: stat, paths.txt, nextpnr per seed
study/timing/soc/run_soc.sh 1                         # the detector, flat: stat_flat.txt, paths.txt (~45 min)
study/timing/soc/run_soc.sh 1 hier                    # the per-block table
```

Reading `depth.py` output: `est = raw x 0.865`. A line is the worst path into one group of
endpoints: start register (with its RTL file and line), end pin, levels of logic. `--trace K`
prints the K-th path cell by cell with arrival times and fanouts.

What depth.py does not know: clock domains (it times everything against one clock, so check
which clock a path is on), multicycle or false paths, placement, and routing congestion. A
path that is long here is worth a look in Vivado; a short one here can still be long after
routing if its nets are huge.
