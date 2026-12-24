# 35. Predicting branches

Every loop in the firmware ends with a branch back to its top. In the core, until now, each of
those cost two wasted cycles. This guide measures how much that added up to (between a sixth
and a quarter of every program's run time), picks a predictor from the measurements, and
builds it without making the core's longest paths any longer.

Files: `ip/riscv-core/rtl/rv32i_btb.sv` (the predictor), `rv32i_datapath.sv` ("branch
prediction"), `ip/riscv-core/docs/branch_prediction.md` (the reference),
`ip/riscv-core/tools/bp_model.py` (the predictor models).

## 35.1 Why a taken branch costs two cycles

The core is a five-stage pipeline (guide 5): IF fetches, ID decodes, EX computes, MEM accesses
memory, WB writes the register. A branch's compare happens in EX. By the time EX knows the
branch is taken, IF and ID have already fetched the next two instructions after it, which are
the wrong ones:

```
cycle        1      2      3      4      5
IF         beq    add    sub    T      T+4       add, sub: fetched behind the branch
ID                beq    add    sub->x T         flushed when EX says "taken"
EX                       beq    add->x  -        two bubbles
```

Until now the core simply guessed "not taken": it kept fetching pc + 4, and a taken branch or
jump threw two instructions away. That guess is right for an `if` that's usually skipped and
wrong for every loop.

## 35.2 Measure first

Before building anything: how many cycles does this cost on the real firmware? A small
simulation-only hook in the core (`+define+BP_TRACE`) writes one line for every branch and jump
that retires: its pc, its kind, taken or not, and its target. Four programs, run in the SoC
model:

| program | cycles | taken branches + jumps | their bubbles | share |
|---|---|---|---|---|
| MNIST infer, 100 images | 7.71 M | 838 k | 1.68 M | 21.7% |
| person detector, 1 frame | 1.32 M | 172 k | 344 k | 26.1% |
| keyword spotter, 64 windows | 9.28 M | 1.05 M | 2.09 M | 22.5% |
| FreeRTOS self-test | 28.5 M | 2.19 M | 4.39 M | 15.4% |

Not all of that is waste you can win back. The hottest loop in three of the programs is a
*status poll*: the CPU spins on `while (!(ACCEL_STATUS & DONE));` while the accelerator works.
Spinning faster doesn't make the accelerator finish sooner. Disassembling the hot pcs
(`riscv64-unknown-elf-objdump -d fw/build/detect.elf`) shows which branches are polls; leaving
them out, 12-18% of each run is real work slowed by branches: max-pooling, copying, the CRC,
the software layers.

## 35.3 Choosing the predictor

The trace can be replayed through models of predictors in Python (`tools/bp_model.py`) in
seconds, instead of building each one in RTL. The candidates:

- a **branch target buffer** (BTB): a small table, looked up by the pc during fetch, that
  remembers where a branch went last time. If the pc is in the table, fetch goes straight to
  that target on the next cycle
- with **1-bit** or **2-bit counters** per entry: a 2-bit counter needs to be wrong twice in a
  row to change its mind, so a loop's exit doesn't make it mispredict the loop's next entry
- a **return stack**: remembers where each function call came from, to predict `ret`

| model | infer | detector | keyword spotter | FreeRTOS |
|---|---|---|---|---|
| 8 entries | 17.9% | 26.0% | 16.8% | 10.5% |
| 16 entries | 18.8% | 26.0% | 19.7% | 11.5% |
| **32 entries** | **18.8%** | **26.0%** | **19.8%** | **13.2%** |
| 64 entries | 18.8% | 26.0% | 19.8% | 13.2% |
| 32 entries, 1-bit counters | 18.1% | 26.0% | 18.3% | 11.7% |
| return stack only | 0.1% | 0.0% | 0.0% | 0.0% |

(cycles saved, polls included.) Embedded firmware is a handful of small hot loops, so a small
table holds all of them: 32 entries is where every program stops gaining. 2-bit counters are
worth their extra bit. Returns are rare in the hot code, so a return stack would buy nothing.
The choice: **32 entries, 2-bit counters, no return stack.**

## 35.4 How the table works

Each of the 32 entries holds three things:

- a **tag**: the whole pc, minus the 5 bits that pick the entry. A hit means *this exact
  instruction* was put in, never another one that happens to share the entry
- the instruction's **offset** (19 bits): IF adds it to the pc to get the target. Storing the
  offset instead of the target saves 11 bits per entry, and lets ID check it (below)
- the **2-bit counter**: 2 or 3 means "predict taken"

```
 IF: pc ---> [ table: tag | offset | counter ] ---> hit and counter >= 2 ?
                                                    yes: next pc = pc + offset
                                                    no:  next pc = pc + 4
```

The table is *distributed RAM*: the FPGA's LUTs used as tiny 32-word memories, which can be
read in the same cycle without a clock (a block RAM can't: its data comes out a cycle later).
Eight RAM32M primitives hold the whole table. The valid bits are ordinary flip-flops, so reset
empties the table.

A branch goes in the first time it is **taken**, as "weakly taken" (counter 2). So a loop's
branch is predicted from its second pass. Each later pass moves the counter. `jalr` (a jump to
a register's value, mostly `ret`) never goes in, since its target changes.

## 35.5 Every guess is checked

A predictor never has to be right, but the pipeline must always end up on the right path. EX
still compares every branch, exactly as before, and then:

| fetch went to | branch actually | EX does | cost |
|---|---|---|---|
| target (predicted) | taken | nothing | 0 |
| target (predicted) | not taken | redirect to pc + 4 | 2 bubbles |
| pc + 4 | taken | redirect to target | 2 bubbles |
| pc + 4 | not taken | nothing | 0 |

ID adds one more check, `bp_ok`: the instruction really is a branch or `jal`, and its offset is
the one the table predicted with. With a full-pc tag and an instruction memory nobody writes,
that is always true. But if it ever weren't, the predicted address could be anything, so the
instruction is **replayed**: killed like a trap but without one, fetched again, and its table
entry dropped. On the board this never happens. In the formal proof it does, because the
solver can return a different instruction every time it fetches the same pc, and that's how the
replay logic gets checked (35.7).

`bp_ok` reads the instruction's bits directly (the opcode, funct3, and the offset bits of the
B and J formats) rather than going through the control unit and the immediate generator. The
instruction comes out of a block RAM late in the cycle (guide 34), and the first version, which
compared the decoded immediate, came to 9.7 ns (est) of the 10 ns budget.

## 35.6 Not making the long paths longer

Guide 34 got the CPU's longest paths down to about 10 ns, the whole budget at 100 MHz. The
latest signal in the core is the branch compare in EX, and its paths end at the PC and the
pipeline enables. The predictor is built so that it adds almost nothing after that compare:

- "redirect" used to be "taken". Now it is "taken, unless predicted; not taken, if predicted".
  The first version computed that as an XOR after the compare. Place and route (guide 31)
  put exactly that path, compare -> redirect -> flush, on the critical path (the median clock
  also came out 8% lower, though see below for how noisy that number is). The fix is a RISC-V encoding trick: the six branch conditions
  come in opposite pairs that differ only in bit 0 of funct3 (`beq`/`bne`, `blt`/`bge`,
  `bltu`/`bgeu`). A predicted branch redirects when its condition is *false*, which is the
  opposite condition being *true*. So the branch unit simply gets `funct3 ^ predicted`, and
  its output is the redirect. The prediction is a flip-flop that only reaches the compare's
  select inputs, which were never late, and the logic after the compare is the same as
  without a predictor
- where to redirect to (pc + 4 or the target) is decided by flip-flops (`bp_pt`, `bp_rp`),
  not by the compare
- the table isn't written by EX directly: EX's update goes into registers, and the table is
  written on the next clock. So the compare doesn't reach the RAM's write enable. A lookup of
  an entry whose update is still waiting reads as a miss
- the lookup itself (pc flop -> table -> 25-bit tag compare and a 32-bit add -> next-pc mux)
  is a path of its own, starting from a flip-flop, about 6 ns

What it costs, from the open-source flow (guide 31). These are **estimates, not Vivado**:

| | before | with the predictor |
|---|---|---|
| core alone: LUTs / LUTs as RAM / flip-flops | 3,578 / 0 / 2,246 | 3,975 / 32 / 2,360 |
| core alone: post-synth worst path (raw logic depth) | 10.90 ns | 10.31 ns |
| core alone: nextpnr Fmax, median of 6 seeds | 71.4 MHz | 62.4 MHz |
| detector SoC: CPU's worst path (est) | 9.95 ns | 9.55 ns |
| detector SoC: LUTs (whole chip) | 23,870 | 24,055 (+0.8%) |

The two timing estimates point opposite ways, which is worth understanding. The logic-depth
estimate, the one guide 31 calibrated against Vivado, got slightly *shorter*: the paths moved
around a little and the worst CPU path in the detector is now the ALU forwarding path into the
CSRs. nextpnr, which really places and routes, came out 12% slower for the core alone. But all
six of its critical paths are ones the core had before (a forwarded result -> the branch or ALU
compare -> trap logic -> a CSR), and none touch the predictor. The revision just before this
one, with the same predictor and a 10-line difference in `bp_ok`, placed at 70.2 MHz and
synthesized to 210 fewer LUTs. When a 10-line change moves the result 12%, the tool's noise is
bigger than the thing you are trying to measure. Only Vivado on the real board settles it.

## 35.7 How it was checked

- core `make test`: every unit testbench, the pipeline and firmware tests in all four memory
  setups, and M_EXT=0
- core formal (`formal/run_all.sh`): every ISA check with the predictor in. Four new covers
  show each case happens inside the proof's depth: a predicted taken branch, a predicted one
  falling through, a predicted `jal`, and a replay. Ten new mutants in `formal/mutate.py`
  break the predictor on purpose (the ID check removed, falling through left uncorrected, the
  fix-up sent to the wrong address, a replayed instruction that retires or stores, replaying to
  the next instruction, an unsigned offset); each one makes a proof fail. Six of them first
  *passed*, which is the interesting part. The pc check follows wherever the pipeline really
  went, so a redirect to the wrong place looks fine to it; only the check against the spec
  sees that. And a replay takes ~9 steps to set up (a branch must retire and then be fetched
  again as something else), so its damage lands past the pc proofs' depth of 12. Moved to the
  spec check and the depth-16 trap proofs, all ten fail as they should. A mutant that passes
  is only good news if it *could* have failed inside the proof. The review added four
  more (a replayed instruction that writes its register, loads, writes a CSR or returns
  from `mret`), and one of those passed too: the proof checked that only real instructions
  *store*, not that only real instructions *load*. On this SoC a load can change something
  (reading the UART's data register pops its FIFO), so the proof now checks loads as well,
  and all fourteen fail as they should
- core cocotb (`make -C dv cov-regress`): 18 new coverage bins (each predicted and
  mispredicted case, counters crossing and saturating, predictions waiting behind loads, M
  instructions and bus waits, an interrupt on a predicted branch, a lookup that misses because
  its update is pending). Two bins are *illegal*: a replay, and a hit that isn't the branch put
  in. With a real program either one means the table is broken, and the test fails
- SoC: the firmware programs print exactly what they printed before; the full-chip tests

## 35.8 Results

| program | before | after | change |
|---|---|---|---|
| MNIST infer, 100 images | 7,705,632 | 6,517,051 | -15.4% |
| person detector, frame | 1,314,274 | 1,082,527 | -17.6% |
| keyword spotter, 64 windows | 9,283,261 | 7,768,907 | -16.3% |
| FreeRTOS self-test | 28,519,583 | 25,924,185 | -9.1% |

The Python model, with the polls taken out, had predicted 15.5%, 17.7%, 16.3% and 12.3%: close
for the three programs that run to completion. FreeRTOS gains less because part of its run is
waiting for timer ticks, which no predictor shortens.

One side effect to know about: busy-wait delay loops (`for (volatile int i = 0; i < n; i++);`)
now run about 30% faster, because their back branch is predicted. The firmware's delays (the
camera's SCCB bit time and reset waits, the Ethernet PHY's MDIO clock and reset hold) all
stay inside their chips' limits with the shorter times, but a delay that has to be exact
should use the timer (`mtime`), not a loop.

## 35.9 The idea to keep

Measure before building: a ten-line trace hook and a fifty-line Python model told us the size
of the table, the counter width and that a return stack would be wasted, before any RTL was
written. And when adding something speculative to a pipeline, make it impossible for a wrong
guess to do anything but cost time: check every prediction, and keep the check off the paths
that were already the longest.
