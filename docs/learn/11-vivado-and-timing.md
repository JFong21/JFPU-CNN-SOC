# 11. Vivado and timing closure

This guide covers how SystemVerilog becomes a bitstream, how the build scripts drive
Vivado, how to read the timing and utilization reports, and **why the RV32I core's timing is
tight**, worked through on the detector build's real worst path.

The report excerpts are from your PC's build
(`C:\Users\jofong\dev\JFPU-CNN-SOC\build\detect_ExtraPostPlacementOpt\`), copied into
[`examples/worst_path_detect.txt`](examples/worst_path_detect.txt) and
[`examples/timing_summary_detect.txt`](examples/timing_summary_detect.txt).

---

## 11.1 What's inside the FPGA

The Nexys A7-100T has an Artix-7 **xc7a100tcsg324-1** (the `-1` is the speed grade, the
slowest). Its building blocks, with what the detector build uses:

| resource | what it is | available | detector build |
|---|---|---:|---:|
| **LUT** (look-up table) | a 6-input truth table, so any logic function of 6 inputs | 63,400 | 13,681 (22%) |
| **FF** (flip-flop) | a 1-bit register | 126,800 | 9,621 (8%) |
| **CARRY4** | a fast 4-bit carry chain for adders and comparators | 15,850 | |
| **DSP48E1** | a 25x18 multiplier + 48-bit adder, with pipeline registers | 240 | 43 (18%) |
| **RAMB36** (block RAM) | a 36 Kbit dual-port memory | 135 | **123 (91%)** |
| **MMCM** | a clock synthesizer | 6 | 1 |
| **routing** | programmable wires between all of the above | | |

LUTs, FFs and carry chains are grouped into **slices** (4 LUTs and 8 FFs each), arranged in a
grid of columns. DSP and BRAM sit in their own columns. A **slice location** in a report,
like `SLICE_X72Y67`, is a grid coordinate, which tells you how far apart two cells are.

Remember the bottom line: **block RAM is 91% full.** It drives most of this guide.

## 11.2 The flow

```
 RTL (.sv) + constraints (.xdc)
   │
   ├─ synth_design      elaborate, optimise, map to LUT/FF/DSP/BRAM    → post_synth.dcp
   ├─ opt_design        remove redundant logic, merge, propagate constants
   ├─ place_design      choose a location for every cell
   ├─ phys_opt_design   fix timing with placement info: replicate drivers, retime, ...
   ├─ route_design      choose the actual wires                         → post_route.dcp
   ├─ report_*          timing, utilization, DRC
   └─ write_bitstream   the .bit file the FPGA loads
```

A **.dcp** (design checkpoint) is a snapshot you can open later in the GUI
(`File → Checkpoint → Open`) to look at the placed design and the timing paths.

## 11.3 The build scripts

### `scripts/build.tcl` (non-project, batch)

```sh
vivado -mode batch -source scripts/build.tcl -tclargs -prog infer -clk_mhz 100
vivado -mode batch -source scripts/build.tcl -tclargs -prog detect -top nexys_a7_det_top \
       -mem mem/det -effort ExtraPostPlacementOpt
```

What it does, in order:

1. Parses the options: `-prog` (which `fw/hex/<prog>.hex`), `-top`, `-mem`, `-clk_mhz`,
   `-effort`, `-baud`, `-tag`.
2. `source ip/riscv-core/rv32i_core.tcl` (the core's file list), then every file in
   `rtl/soc.f`, then the board top.
3. `synth_design -generic FW_HEX="<absolute path>" ...`. The memory images are passed as
   **absolute** paths, so `$readmemh` can't silently find nothing because synthesis ran in
   another directory. (An empty memory would build fine and do nothing on the board.)
4. **Reads the XDC after synthesis.** Vivado 2023.2 crashes (access violation) in
   timing-driven synthesis of this design, so synthesis runs unconstrained and the
   constraints apply to placement and routing. Timing still closes. `-synth_xdc 1` brings
   back the normal order to retry.
5. Runs opt, place, phys_opt and route, with `-effort <directive>` switching to
   Explore/AggressiveExplore directives (and skipping post-route phys_opt, which also crashes
   2023.2 here).
6. Writes reports and `timing_summary.txt` (`prog detect clk_mhz 100 WNS 0.072 WHS 0.041`),
   then the bitstream.

### `scripts/create_project.tcl` (a GUI project)

This makes a normal Vivado project (`build/vivado_project/jfpu_cnn_soc.xpr`) from the same
file lists and XDC, for exploring in the GUI (Flow Navigator, schematic, device view). The
XDC is marked "not used in synthesis" for the same crash. The batch flow is the one to
trust for releases. The project is for looking around.

### `scripts/program.tcl`

```sh
vivado -mode batch -source scripts/program.tcl -tclargs build/detect/nexys_a7_detect.bit
```

This opens the hardware manager, connects over JTAG (the same USB cable), and programs the
FPGA. The programming is **volatile**: power off and it's gone. Making it permanent means
writing the configuration flash (`write_cfgmem` + program the QSPI flash), which this repo
doesn't do yet.

## 11.4 Constraints: telling the tools what "fast enough" means

`constraints/nexys_a7.xdc`:

```tcl
set_property -dict { PACKAGE_PIN E3 IOSTANDARD LVCMOS33 } [get_ports CLK100MHZ]
create_clock -name sys_clk -period 10.000 [get_ports CLK100MHZ]
```

- `PACKAGE_PIN` and `IOSTANDARD` connect each top-level port to a physical pin, at 3.3 V.
- `create_clock` says the clock is 100 MHz. Vivado then knows that **every path from one
  flip-flop to the next must take less than 10 ns.** Clocks made by the MMCM (the detector's
  `clk_m`, `eth_m`) are derived automatically.
- `set_false_path` (in `nexys_a7_eth.xdc`) tells Vivado to ignore timing on certain pins.
  It's used for the RMII pins, whose timing is fixed by the IOB flops.

## 11.5 Reading the timing summary

From the detector build:

```
WNS(ns)  TNS(ns)  TNS Failing Endpoints  TNS Total Endpoints  WHS(ns)  THS(ns) ...  WPWS(ns)
  0.072    0.000                      0                21716    0.041    0.000 ...     3.000
All user specified timing constraints are met.
```

| term | meaning | here |
|---|---|---|
| **WNS**, worst negative slack (setup) | the margin on the slowest path. Positive = met, negative = too slow | +0.072 ns: met, with 72 picoseconds to spare |
| **TNS**, total negative slack | the sum over all failing endpoints. Shows how much is broken, not just how badly | 0: nothing fails |
| **WHS / THS**, hold slack | data must not change *too soon* after the clock edge. Hold is about fast paths | +0.041: met |
| **WPWS**, pulse width | clock high/low time limits of the cells (BRAM, MMCM) | fine |
| **endpoints** | flip-flop and RAM inputs checked | 21,716 |

**Setup** = "arrives in time for the next edge" (a slow path is the problem).
**Hold** = "doesn't arrive so fast it corrupts the current capture" (a fast path is the problem).
Setup gets fixed with design changes. Hold is almost always fixed by the router adding delay.

## 11.6 Reading one path, line by line

The worst path (full text in `examples/worst_path_detect.txt`):

```
Slack (MET) :     0.072ns  (required time - arrival time)
  Source:         u_soc/u_cpu/dp/u_pipe_ex_mem/q_reg[rd][3]/C      ← launching flop: EX/MEM's rd, bit 3
  Destination:    u_soc/u_cpu/dp/u_pc_reg/pc_reg[4]/CE              ← capturing flop: the PC's clock enable
  Requirement:    10.000ns
  Data Path Delay: 9.628ns  (logic 2.216ns (23.017%)  route 7.412ns (76.983%))
  Logic Levels:    11  (CARRY4=4 LUT2=1 LUT3=2 LUT4=1 LUT6=3)
  Clock Path Skew: -0.021ns
  Clock Uncertainty: 0.074ns
```

**The timing equation.** The launch flop's clock arrives at 6.325 ns (through the input
buffer, MMCM and BUFG). The data leaves and arrives at the destination at **15.952 ns**. The
next clock edge reaches the capture flop at 16.064 ns, plus 0.239 pessimism removal, minus
0.074 uncertainty (jitter), minus 0.205 setup time, so the **required time is 16.025 ns**.
`16.025 − 15.952 = 0.072 ns` of slack.

**The data path, annotated** (Incr = this step, Path = running total):

```
 Incr   Path    cell / net                                   what it is in the RTL
 0.456  6.781   FDCE C→Q  ex_mem.rd[3]                        EX/MEM register output
 1.131  7.912   net fo=7                                       ← wire, 1.1 ns
 0.124  8.036   LUT6  ...store_data[31]_i_7                    forwarding: mem_rd == ex_rs2 ?
 0.854  8.890   net fo=3
 0.124  9.014   LUT3  ...store_data[31]_i_2                    → fwd_b select
 1.094 10.108   net fo=32                                      ← one select drives 32 mux bits
 0.124 10.232   LUT6  ...store_data[3]_i_1 → op_b[3]           the forwarding mux: op_b bit 3
 1.026 11.259   net fo=8
 0.124 11.383   LUT4  i___0_i_101                              branch compare, first bits
 0.550 11.933   CARRY4                                         ┐
 0.114 12.047   CARRY4                                         │ 32-bit compare = 4 carry blocks
 0.114 12.161   CARRY4                                         │ (fast: dedicated wires, 0 ns between)
 0.114 12.275   CARRY4 → u_branch_unit/data4                   ┘
 0.900 13.174   net fo=1
 0.124 13.298   LUT6  → branch_taken                           branch unit: pick by funct3
 1.107 14.405   net fo=1                                       ← SLICE_X69Y66 → X69Y50: 16 rows away
 0.124 14.529   LUT3  → q_reg[Jump]_0                          redirect_taken = branch || jump
 0.440 14.969   net fo=41
 0.124 15.093   LUT2  pc[31]_i_1 → E[0]                        pc_en = redirect || !load_use
 0.859 15.952   net fo=95                                      → CE of 32 PC bits + IF/ID's flops
```

Matched to `rv32i_datapath.sv`: **forward compare → operand mux → branch comparator →
redirect → PC enable**, all in one cycle. That's the core's "where do I fetch next" loop.

## 11.7 Why is it tight? Four reasons

### 1. Routing, not logic, is most of the delay

Logic is **2.2 ns (23%)**, and **routing is 7.4 ns (77%)**. Each LUT costs only 0.124 ns, but
almost every wire between them costs 0.4 to 1.1 ns. On modern FPGAs, a path is usually
slow because its pieces are *far apart* or *drive many loads*, not because there are too many
gates.

### 2. Fanout

Look at the `fo=` numbers: **32** (one forwarding select steering 32 mux bits), **41**
(redirect_taken), **95** (the PC/IF-ID enable). A net with many loads is physically spread
across the chip and has to reach every one, so it gets slow. The same signals are inherently
high-fanout. "Should the pipeline advance?" really does go to every pipeline flop.

Vivado already fights this. The second-worst paths end at registers like
`q_reg[ex_result][15]_rep__3`. **`_rep`** means phys_opt **replicated** that register, making
copies so each drives fewer loads.

### 3. Block RAM congestion stretches the CPU

The CPU is only about 2,000 of the 13,700 LUTs (`utilization_hier.rpt`: `u_cpu` 1,951 LUTs, 8
RAMB36). But block RAM is **123 of 135 tiles**. BRAMs sit in fixed columns, so with 91% in
use, the placer has to put the CPU's IMEM and DMEM wherever there's room left, and the CPU's
logic ends up stretched between them, the bus, and the accelerator's buffers. The 16-row jump
on the way to `branch_taken` is that stretching. The same RTL in the digit build (only 48 BRAM
tiles) had more slack. Its worst path, also in the CPU's forwarding, met with +0.148 ns.

This is also why the BIG memories register their read data (guide 4). Long BRAM → CPU wires
across a full chip couldn't make 10 ns.

### 4. The architecture asks a lot of one cycle

A classic 5-stage pipeline resolves branches in EX and redirects fetch in the same cycle.
Adding forwarding in front of the comparator puts **forward-mux + 32-bit compare + redirect +
high-fanout enable** in series. Bigger cores split this across cycles, predict branches, or both.

### The second family of near-critical paths

Paths at +0.090 to +0.138 ns go `EX/MEM.rd or MEM/WB.rd → forward compare → operand mux → ALU
add (CARRY4 ×4) → ex_result` (13 logic levels, about 70% routing). It's the same story through
the ALU instead of the branch unit. Any fix has to handle both, or the next path just becomes
the worst one.

## 11.8 How to fix it, from easiest to most work

| fix | idea | cost |
|---|---|---|
| **Register the redirect** | compute `branch_taken` in EX, but apply it to the PC one cycle later (from a flop). Breaks the path in half | a taken branch costs 3 slots instead of 2 |
| **No forwarding into the branch compare** | if a branch's operand would need forwarding, stall one cycle (like `LATE_LOAD` does for loads) | a cycle on back-to-back compare-and-branch |
| **Replicate high-fanout nets** | `(* max_fanout = 16 *)` on the enable, or `phys_opt_design -force_replication_on_nets` | a few FFs |
| **Pblocks** | `create_pblock` + `resize_pblock` to pin `u_cpu` and its two RAMB36 columns to one region, so wires stay short | needs some floorplanning by hand |
| **A slower CPU clock** | run the CPU on a 50 MHz MMCM output and the accelerator at 100 (or faster). The CPU only orchestrates (the detector's firmware is about 0.1M of 1.18M cycles per frame), so fps barely changes. Needs a clock-domain crossing on the bus | CDC logic, plus verification |
| **Fewer BRAMs** | 123 tiles is mostly the 2 × 64 KB act buffers and the 256 KB weights. Smaller buffers or a different memory split relieve the whole chip | a model-size trade-off |
| **Retiming** | `synth_design -retiming` or `phys_opt -retime` lets Vivado move registers across logic | small, sometimes enough |

A good habit is to change one thing, rebuild, and compare WNS, the worst path's route %,
and its endpoints. `build.tcl -tag` keeps runs side by side (`build/detect_w16_...`).

## 11.9 Reading the utilization report

`utilization.rpt` has whole-chip totals (section 1 slice logic, section 3 memory, section 4
DSP). `utilization_hier.rpt` breaks them down by instance, and it's the most useful one:

```
| Instance        | Module       | Total LUTs | FFs  | RAMB36 | DSP |
| nexys_a7_det_top|              |      13681 | 9621 |    123 |  43 |
|   u_cpu         | rv32i_core   |       1951 | 1609 |      8 |   0 |
|   u_video       | video_eth    |        427 |  377 |     18 |   0 |
|   u_accel       | accel_top    |      10449 | 7172 |     97 |  43 |
|   u_gpio        | gpio         |        172 |  369 |      0 |   0 |
|   u_uart        | uart         |        109 |   89 |      0 |   0 |
```

How to read it: the accelerator is about three quarters of the logic and almost all the
memory and DSP. The CPU is small. When you change one block, compare its own row before and
after. That's how you spot synthesis surprises, like a memory meant for BRAM that turned into
thousands of LUTs.

## 11.10 Clock basics worth knowing

- **Clock skew**: the clock reaches different flops at slightly different times
  (`Clock Path Skew: −0.021 ns`). It's small here thanks to the global clock buffer (BUFG,
  `fo=9841`).
- **Clock uncertainty**: jitter from the oscillator and MMCM (0.074 ns), subtracted for safety.
- **Clock pessimism removal (CPR)**: the launch and capture clocks share part of their path,
  and that common part can't be early for one and late for the other, so 0.239 ns is given back.
- **Related clocks**: the 100 MHz and 50 MHz clocks from one MMCM are timed against each other
  automatically. Unrelated clocks need synchronizers and `set_clock_groups`.

## Check yourself

1. The worst path has 11 logic levels but only 2.2 ns of logic. Where does the rest go?
2. What does `_rep__3` on a register name tell you?
3. Why would a slower CPU clock barely change the detector's frame rate?

<details><summary>Answers</summary>

1. Routing: 7.4 ns, made worse by high fanout (32, 41, 95) and cells placed far apart in a nearly full chip.
2. Vivado replicated that register (this is copy 3) to cut its fanout.
3. The accelerator runs about 1.08M cycles of a ~1.18M-cycle frame, and the UART or Ethernet transfer
   dominates anyway. The CPU's part is small.

</details>

Next: [12. Verification](12-verification.md).
