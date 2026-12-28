# 64. The CPU's own paths at 100 MHz

Guide 58 took the peripheral RAMs off the CPU's paths, and the Vivado builds that followed
(PR #73, then the runs of 2026-12-28) moved most boards close to 100 MHz. The handwriting learner
now passes, by 0.009 ns. But four boards still missed, and this time **every failing path was
inside the CPU core**:

| board | worst slack at 100 MHz | failing paths |
|---|---|---|
| language model (`llmchat`, extra effort) | -0.109 ns | `ex_mem RegWrite` -> ... -> `minstret`, `mtval`, `mepc` enables, the NNU accumulators |
| DDR2 person detector (with PR #81) | -0.447 ns | the same, plus `id_ex rs2` -> ALU -> `ex_result` and `mtval` |
| keyword spotter | -0.341 ns | the activation RAM's read into `rs2_val`, the register file and the debugger's `data0`; the UART's `tx_wp` into the trap enables |
| graphics | -0.631 ns | the activation RAM into `rs2_val` (and one graphics-unit path, fixed in its own thread) |

This guide removes those paths. Most fixes cost **no clocks at all**; the rest cost one clock in
situations a normal program never meets. As always, the timing numbers here are estimates until
the next Vivado run on the PC (section 64.6).

## 64.1 Reading the worst path

Here is the detector's worst path, from Vivado's report, with the cell names translated back to
the RTL:

| delay so far | what | |
|---|---|---|
| 0.46 | `ex_mem_q.RegWrite` (a flop) | does the instruction in MEM write a register? |
| 1.34 -> 3.15 | 3 LUTs | the forwarding unit: compare `ex_mem_q.rd` with `id_ex_q.rs1`, check `rd != 0`, pick |
| 4.40 | `op_a` | the forwarded operand, fanout 15 |
| 4.53 -> 5.80 | 4 CARRY4 | the branch compare (`a < b`) |
| 7.17 -> 7.76 | 2 LUTs | `branch_taken`, then `bp_redirect` (with the predictor folded in) |
| 8.29 | `trap` | a branch to a misaligned target traps, but only if it is taken |
| 8.80 | `retire` | the instruction retires if it doesn't trap |
| 9.45 -> 10.15 | `minstret` enable, fanout 64 | count it |

Two things are wrong with this path, and they are separate:

1. **The forwarding compare** is done in the same cycle as everything after it. The register
   numbers it compares were all known a cycle earlier.
2. **The branch compare reaches the commit enables.** Every instruction's `retire` waited for
   it, because one rare case (a misaligned branch) can only decide whether to trap after it.

The ALU path (`id_ex rs2` -> forwarding -> ALU adder -> result mux -> `ex_result`) shares the
first problem.

## 64.2 Forwarding selects from flops

The forwarding unit picks each operand from MEM's result, WB's result, or the register file. It
needs, for each of `rs1` and `rs2`: is it MEM's `rd` (and not x0)? Is it WB's? And does that
instruction really write a register (`RegWrite`)?

The register numbers are all in pipeline registers, and we know what each pipeline register will
hold next cycle:

- ID/EX takes ID's instruction when `id_ex_en`, otherwise keeps its own,
- EX/MEM's `rd` is always ID/EX's (when the bus doesn't freeze the pipe),
- MEM/WB's `rd` is EX/MEM's, or a debugger's register write.

So the core does the compares a cycle ahead, on those next values, and keeps four flops
(`fm1_q`, `fm2_q`, `fw1_q`, `fw2_q`). This is the same trick guide 34 used for the load-use
flags. Only `RegWrite` is left for the cycle itself, because it depends on whether EX/MEM's
instruction was killed. The selects go from three LUTs to one or two, on every EX path.

Two details came from the estimate, not from the idea:

- **The bus freeze only enables the flags.** The first version picked "what the register holds
  next" with `mem_stall ? q : d` muxes. `mem_stall` (a bus slave hasn't answered) is late, and
  those muxes hung ten more loads on it; its paths into `retire` and the CSRs grew by about a
  nanosecond in the detector estimate. While the bus freezes the pipe nothing moves, so the
  flags can simply keep their value: `mem_stall` now reaches four flop enables and nothing else.
- **A debugger's register write is left out.** It goes into MEM/WB while the core is halted, and
  following it would put the debugger's grant (`dbg_go`, also late) in front of the flags. While
  halted EX runs nothing, and WB has written the value long before a resume refills EX, so the
  flags are only promised to match the direct compare **while EX holds a valid instruction**
  (`ex_v`), which is exactly when anybody uses them.

The old compare is still in the RTL (`fwd_a_ref`, `fwd_b_ref`), and three checkers insist the
two agree every cycle: the formal ISA harness (`fwd_flags`), the core's cocotb testbench, and
`tb_sys` (the core with caches and MMU). Two new formal mutants break the flops on purpose
(`fwd_rs_from_id`: ID/EX's next `rs1` taken from ID even while EX holds; `fwd_rd_in_stall`: the
bus freeze ignored) and must be caught.

The first version of `fwd_rs_from_id` broke the MEM flag (`fm1_q`) instead, and no proof caught
it. That wasn't a weak proof: the mutant was harmless. When EX holds, EX/MEM gets a bubble, so on
the second held cycle MEM's `RegWrite` is 0 and nobody looks at the stale flag. The WB flag is
different: on the first held cycle WB receives the instruction that was in MEM, which really
writes, so `fw1_q` must keep EX's compare. The mutant now breaks `fw1_q` and `stall_reg_i0d0`
catches it. (The MEM flag keeps its hold anyway: an AMO or `sc` that finishes in the MMU's check
state writes `rd` while EX is busy, in builds the formal configurations don't make.)

## 64.3 Late checks: one more cycle, only when it can matter

A branch to a target with bit 1 set traps if it is taken. Without the C extension every pc is a
multiple of 4, so the target is misaligned exactly when `pc[1] ^ imm[1]` is set. Both are flops:
**whether a branch can trap is known early. Only whether it does is late.**

So such a branch now waits one cycle in EX (`lc_hold`, added to `ex_busy`, which holds IF, ID and
EX and sends a bubble into MEM, as for a multiply). Whether an instruction needs the extra cycle
is itself worked out in ID and loaded with ID/EX (`lcn_q`, the same way as the MMU's `xm_q`):
`ex_busy` feeds every pipeline enable, and the estimate showed four LUTs from `imm[1]` to it when
the check sat in EX. Now it is one LUT from flops, and `lcn_ref` (the check done in EX) is
asserted equal in formal and both testbenches. In that cycle the branch compare runs as
usual, and its answer goes into a flop (`lc_br_q`). The next cycle the branch traps or retires
from that flop, and `trap` and `retire` never see the compare again.

While EX waits, the instructions ahead of it drain out of MEM and WB, and the forwarding mux loses
the values they were giving. The core already handles this for load-use waits: `upd1`/`upd2`
write what WB writes into ID/EX's `rs1_val`/`rs2_val` (guide 34). `lc_hold` joins them, so the
branch compare in the second cycle, which still steers the redirect, gets the same answer as the
flop.

No compiler emits a branch with bit 1 of its offset set: a branch always goes to a real,
4-aligned instruction. riscv-tests' `ma_fetch` does it on purpose, twice, and takes 2 more cycles.
Every other test and program is cycle-for-cycle the same.

**Debug watchpoints** had the same shape. A load/store trigger compares `rs1` with `tdata2 - imm`
(guide 58 moved the subtraction to ID), and a match halts the core, so that 32-bit compare also
reached `retire` and every enable after it. Now, **while the debugger has a load/store trigger
set**, every load and store waits one cycle in EX the same way and the match comes from a flop
(`lc_dt_q`). A held load or store doesn't go to MEM during the extra cycle. With no watchpoint
set, nothing changes.

The formal trap checks (`trap_*`, `regtrap_*`) already take any instruction word, so misaligned
branches, taken and not, are in their streams: a trap must have the right `mepc`, `mcause` and
`mtval`, and a not-taken one must retire. Two new mutants: `lc_no_refresh` (operands not kept
fresh during the hold) and `lc_no_hold` (no hold, so the trap uses a flop nobody loaded).

## 64.4 Three more paths from the keyword-spotter build

1. **Peripheral RAM reads in the keyword-spotter and graphics builds.** Vivado showed the same
   path as guide 58.1 there: the MNIST accelerator's activation RAM, through the bus and the
   load alignment, into `rs2_val`. Guide 58's `RD_REG` fixes it, and it was only on for the
   language model and the learner. Now it is on in those two builds too:
   `RD_REG = !BIG && (LLM || LEARN || KWS || GFX)`. It costs one clock per CPU read of those
   RAMs. `formal/bus/fabric_formal.sv` keeps its own map of which reads are slow, written from
   the spec rather than read from the RTL, and it has to follow. The first try turned on the
   whole of slot 8 there, as for the language model, and `prove_kws` failed at once: the
   keyword spotter's slot 8 is `kws_io`, which still answers in one clock (`soc_bus` only makes
   slot 8 slow for `LLM || LEARN`). That is what the separate map is for. With slot 8 left fast,
   all 16 fabric tasks pass.
2. **The debugger's register read.** An abstract register read takes `rd2` from the register
   file, whose write-first bypass carries WB's data, so the same RAM read ran on into the debug
   module's `data0`. The core now answers the debug module (ack, error, data) from flops, a clock
   after the access. A register access takes one more clock, which only GDB notices.
3. **The external interrupt.** `irq_ext` is the OR of the devices' interrupt lines, and the
   comment above it said they were all flops. The console UART's TX interrupt isn't: it is a
   compare of the FIFO's pointers (`tx_used <= DEPTH/2`). Inside the core, `irq_ext` runs
   through `irq_pending` into the trap and every commit enable. `soc_fabric` now registers the
   OR, so an interrupt arrives one clock later. Nothing counts on that clock: `irqdemo`, FreeRTOS
   and the drone's interrupt-driven UART all still pass.

## 64.5 Results

Cycle counts, this change against main (`make run`, same session):

| program | main | this change |
|---|---|---|
| `irqdemo` | 131,275 | 131,275 |
| `systest` | 278,353 | 278,353 |
| `infer` (10 digits) | 6,517,051 | 6,517,051 |
| `detect` (DDR2 weights) | 1,086,904 | 1,086,904 |
| `rtos` (FreeRTOS) | 25,924,185 | 25,924,185 |
| `kws`, per 1 s window | 103,555 | 116,012 (+12%, `RD_REG`) |
| riscv-tests `ma_fetch` (M / S) | 1,070 / 1,048 | 1,072 / 1,050 |

Every other riscv-test and the learner (879 clocks a training step) are unchanged, and the
graphics test still draws the same frame, pixel for pixel. The keyword spotter's 12% is CPU reads of the activation RAM, now a clock slower;
one window still takes 1.2 ms of the 42 ms it has between windows, so it keeps up just the same.
The two `ma_fetch` tests take a misaligned branch, the only instruction the late check holds
(each costs one clock). The drone's interrupt-driven MAVLink UART still loses nothing at
1 Mbaud (lost 0, overruns 0).

Estimated worst paths (Yosys 0.60 + depth.py, raw x 0.865, guide 31; about 0.5-1 ns of noise
between runs):

| build, worst CPU path | main | this change |
|---|---|---|
| language model | 10.22 ns (D-cache -> CSR) | 11.13 ns (D-cache -> `mem_stall` -> NNU enable) |
| DDR2 detector | 9.74 ns (bus -> NNU) | 10.24 ns (instruction RAM -> ID/EX) |
| core alone, debug on | 10.73 ns (debug module) | 10.71 ns |
| core alone, debug path left out | 9.62 ns | 9.50 ns |

Read this table with care: the estimate doesn't confirm the change, and it doesn't refute it
either. The same language-model build, with nearly the same RTL, came out at 9.14, 10.07 and
11.13 ns in three runs during this work, so differences under about 1 ns at the SoC level are
the synthesis tool's luck (ABC's mapping), not the design. What the estimate does show is that
the specific paths Vivado reported are gone from its lists: no path from `ex_mem.RegWrite`
through the branch compare into a commit enable, and no `rs2_val` path from a peripheral RAM.
In the language model the worst path now ends at the NNU's enable from `mem_stall`, whose
fanout grew from 19 to 57 loads: they are the new flags' clock enables, which Vivado
replicates, so it is worth watching but not a mux in the data path. The real answer is the
next Vivado run.

## 64.6 What to look at in the next Vivado run

- The language model and the DDR2 detector should lose every `minstret`, `mepc`, `mtval` and
  NNU path. If something from `ex_mem RegWrite` is still at the top, it will be the ALU path
  (forwarding -> adder -> `ex_result`), now one LUT shorter.
- The keyword spotter and graphics builds should lose the activation RAM paths and the UART path.
- If a board still misses by a little, the next step is the ALU result itself: `ex_result` folds
  the ALU, the CSR read and the M unit's answer in one mux after the adder.
