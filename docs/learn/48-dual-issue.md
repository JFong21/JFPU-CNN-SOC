# 48. Two instructions a cycle: a dual-issue CPU

The CPU finishes at most one instruction per clock. Most programs don't even reach that:
CoreMark runs at about 0.75 instructions per cycle, because loads, multiplies and taken branches
leave bubbles. A *superscalar* CPU starts more than one instruction each cycle. This guide
builds the simplest kind, an in-order dual-issue pipeline, as an option of the core
(`ISSUE = 2`). It then asks the question that decides whether it was worth it: does the
program finish sooner in *seconds*, not just in cycles?

Spoiler: in cycles, yes (1.23x fewer on CoreMark). In seconds, on this FPGA, roughly a draw,
for 2.2 times the logic. How we got there, and why the clock is the whole story, is the point
of the guide.

Files: `ip/riscv-core/rtl/rv32i_dual.sv` (the dual-issue datapath), `rv32i_regfile2.sv` (four
read ports, two write ports), `ip/riscv-core/docs/dual_issue.md` (the reference),
`ip/riscv-core/formal/rv32i_dual_formal.sv` (the proof), `study/timing/core/run_core.sh`
(`ISSUE=2` for the estimates).

## 48.1 What "dual issue" means

The pipeline keeps its five stages (guide 5), but each stage has room for two instructions,
called *lanes*. Lane 0 always holds the older instruction of the pair, and lane 1 the younger.
Each lane has its own ALU, branch compare and forwarding muxes. Some things there is only one of,
and the pair has to share them:

```
            IF              ID                EX                  MEM          WB
         +-------+     +---------+      +-----------+       +---------+  +---------+
 pc ---> | BRAM  | --> | queue   | -->  | ALU 0     | --->  | lane 0  |->| reg     |
 pc+4 -> | port 2| --> | decode  | -->  | ALU 1     | --->  | lane 1  |->| file    |
         +-------+     | pair?   |      | M unit  (one)     | data bus|  | 2 write |
                       +---------+      | redirect (one)    |  (one)  |  | ports   |
                                        +-----------+       +---------+  +---------+
```

"In order" means the pair always leaves together or the older one leaves alone. Nothing ever
overtakes. That keeps traps simple (48.4) and the hardware small, compared with out-of-order
CPUs that reorder instructions to fill the bubbles.

## 48.2 Which pairs may go together

ID looks at two instructions and decides whether the second may go with the first. It may when:

| rule | why |
|---|---|
| neither is a CSR access, ecall/ebreak/mret, fence, a neural-network instruction or illegal | these touch state the other lane would need to see, or trap. Alone, they behave exactly as on the single core |
| at most one load or store | one data bus |
| at most one multiply/divide | one M unit |
| at most one branch or jump | one place to redirect fetch to |
| no load/store second behind a branch first | so a trap in lane 1 and a redirect in lane 0 never happen together (keeps the trap logic off the branch's path) |
| the second doesn't read the first one's result | that would need lane 0's ALU output to feed lane 1's ALU in the same cycle: two adders in a row, half the clock speed |
| they don't write the same register | the later write must win; easier never to pair it |

Everything else pairs: `add` with `lw`, `addi` with `bne`, `lui` with `addi`, `mul` with `sw`,
and so on.

What happens in practice? A statistics counter in the RTL (`+define+DUAL_STATS`) sorts every
cycle on CoreMark:

| ID this cycle | cycles |
|---|---|
| issued two | 1,173,220 |
| issued one | 851,892 |
| held: waiting for a load (load-use) | 696,876 |
| held: multiply/divide busy | 508,280 |
| empty, or redirected | 185,813 |

and when only one went, why: the second needed the first's result 447k, a branch and a load
or store 184k, two loads/stores 165k, two branches 32k, nothing fetched yet 24k. The big
losses are not the pairing rules. They are the program's own dependences (RAW) and the cycles
the whole pipeline waits for loads and multiplies, which dual issue doesn't touch at all.

A compiler can help by interleaving independent instructions. GCC has a scheduling model for
a dual-issue in-order core (`-mtune=sifive-7-series`). It gained 0.6% on the dual core and cost
the single core 3%, so the firmware keeps its normal flags.

## 48.3 Feeding two instructions a cycle

The instruction memory is a block RAM with two read ports, so IF reads the words at pc and
pc + 4 every cycle, and the branch predictor (guide 35) looks up both.

The first version was the obvious one. IF/ID held the pair, and when only the first could
issue, the second had to become the next first. So the two RAM ports read "the second's pc"
and "the pc after it" instead of pc and pc + 4 (call it a re-steer). No cycle is lost. It
worked first time and passed every test. Then the timing estimate came back (48.6), and the
longest path in the core was exactly this: the instruction words come out of the block RAM ->
decode both -> compare registers -> "may they pair?" -> choose the RAM address -> the RAM's
address pins, all in one cycle.

The fix is the standard one: a **fetch queue**. Fetch reads two words a cycle into an 8-entry
queue whenever it is sure there is room, and goes on along the predicted path. ID takes one or
two from the front. Now the fetch address depends only on flip-flops (and on EX's redirect),
never on ID's decision. That decision only moves the queue's head pointer. Two details make it
cost nothing in cycles:

- when the queue has fewer than two instructions, ID takes them straight from the RAM's output
  (a *bypass*), so after a branch redirect the pipeline still loses only two cycles, as before
- a word predicted taken ends its fetch, and the next fetch is at the target. So the queue holds
  the predicted path, and a taken branch can pair with the first instruction at its target.
  The old design couldn't do that

With 4 entries the queue sometimes ran dry ("nothing fetched yet" went from 250k to 334k
cycles). With 8 it is 24k, and CoreMark went from 1.19x to 1.23x fewer cycles than the
single core, better than the re-steer version.

## 48.4 Traps stay precise

A trap is *precise* (guides 24 and 26) when every instruction before the trapping one has finished
and none after it has started, so the handler can return and carry on. With two lanes:

- an interrupt is taken on the pair as a whole: both are cancelled, and mepc is lane 0's pc.
  After `mret` the pair runs again
- an exception in lane 0 (illegal, ecall, misaligned...) cancels both
- an exception in lane 1 lets lane 0 finish, and mepc is lane 1's pc. Only a misaligned access,
  jump or branch target can happen there: everything else that can trap goes alone
- a branch in lane 0 that redirects cancels lane 1, which was on the wrong path

`minstret` counts two when both finish.

## 48.5 Checking it

- the core's 32 firmware tests and the cocotb/pyuvm testbench (`make -C dv dual-regress`:
  firmware, 300 random instruction streams with interrupts, resets, both data-memory types).
  The testbench's scoreboard now takes two finished instructions a cycle, in order
- the SoC: CoreMark and ten firmware programs print the same on both cores (`make dual-test`
  compares six of them automatically, testplan CORE-42). One program
  didn't, at first: `irqdemo` wrote the software-interrupt register and then, one `nop` later,
  read `mip` expecting the bit to be set. On the dual core the store and the `nop` go as a
  pair, so the read came a cycle earlier and saw the old value. Nothing in RISC-V promises how
  soon a store reaches a device, so the firmware now reads the register back, which waits for
  the store properly. The lesson: never count instructions to wait for hardware
- formal (`formal/dual.sby`, 21 tasks): the ISA proof of guide 15 with two retirement
  channels. Lane 0 is checked first, then lane 1, as if they had finished one after the other.
  Each instruction's result against the spec. Operands: lane 1 must see lane 0's write. The
  pc chain: when lane 1 finishes, lane 0's "next pc" *is* lane 1's pc, so the spec's next-pc
  check is what proves lane 1 was the right instruction to pair. The bus: the one access a pair
  makes belongs to its load/store lane. And the trap rules above with free instruction words
  and interrupt lines: which lane trapped, mepc, mcause, mtval, the vector, and that neither lane
  ever finishes an instruction that should have trapped. Covers show each case is reachable:
  a pair, a taken branch paired with its target, the queue full, a lane-1 trap with lane 0
  finishing, an interrupt on a pair
- the single-issue core is unchanged: `formal/equiv.sh` proves it logically identical to the
  previous master in three configurations (every flip-flop and output, 14-19 thousand points)

## 48.6 The clock: the part that decides

A cycle is only worth saving if the cycle doesn't get longer. The open-source flow (guide 31)
estimates both the logic and the clock. These are **estimates, not Vivado**:

| core alone, block RAMs | single-issue | dual-issue |
|---|---|---|
| LUTs / flip-flops (Yosys) | 4,437-4,602 / 2,687 | 10,005 / 3,693 |
| LUTs as RAM / block RAMs / DSPs | 8 / 2 / 10 | 16 / 2 / 10 |
| worst path, logic depth (raw) | 10.0-11.1 ns | 12.8 ns |
| nextpnr Fmax, median | 63.3 MHz (8 seeds) | 55.8 MHz (5 seeds) |

(The single core's two numbers come from two synthesis runs of logically identical RTL,
proven so by the equivalence check. That's the noise.)

The first dual-issue version was much worse: 17.2 ns, and about 41-46 MHz. Each fix below came
from reading the critical path out of the estimate (`depth.py --trace`, `crit.py`) and asking
"why does this signal wait for that one?":

| change | worst path | nextpnr |
|---|---|---|
| first version (re-steer fetch) | 17.2 ns | 41 MHz |
| fetch queue: the RAM address no longer waits for the pairing decision | 18.0 | 41-46 |
| redirect built from EX's contents, the bus wait applied once at the end | 15.9 | 49 |
| `pair_ok` clears 8 bits of lane 1, not all 240; queue selects from flops | 15.4 | 40-56 |
| `minstret`: +1 and +2 both ready, the retire signals only pick | 15.3 | 54-56 |
| the bus slave decoded in EX, so "is the bus waiting?" comes from flops | 12.5 | 51-57 |
| a redirect clears only control bits | 12.4 | 54-58 |
| queue 8 entries (more cycles saved, longer path), then one-hot heads, counts precomputed | 12.8 | 51-59 |

Two patterns come back again and again. First, **a late signal that steers something wide**:
the pairing decision choosing a 32-bit address, a redirect clearing a 240-bit register, a
retire signal feeding a 64-bit adder. The cure is to compute every choice early and let the
late signal only *pick*. Second, **a "hold everything" signal entering at the start of a
long cone**: the bus-wait signal fed every trap term. Since a held pipeline ignores all of
them anyway, it can enter once at the very end.

So, seconds. Run time = cycles x clock period:

| CoreMark | cycles | clock (nextpnr) | relative run time |
|---|---|---|---|
| single-issue | 4,172,508 | 63.3 MHz | 1.00 |
| dual-issue | 3,387,037 | 55.8 MHz | 0.92 (1.09x faster) |

With the logic-depth estimate instead (the one calibrated against Vivado), the dual core's
clock is 0.78-0.87 of the single core's, and the run time comes out between 1.04 and 0.93. So
somewhere from 4% slower to 9% faster (7% by logic depth, 9% by nextpnr), for 2.2x the LUTs. Only Vivado, and the board, can say
which end it is. Both ends sit inside the estimates' own error (guide 31: nextpnr moves about
10% from one seed to the next, and the logic-depth estimate is within about 4% of Vivado on the
few paths it was fitted to), so the fair summary is "about the same speed", not "faster".

## 48.7 Results

Cycles on the SoC (`make run PROG=... ISSUE=1|2`), same output on both:

| program | single-issue | dual-issue | fewer cycles |
|---|---|---|---|
| CoreMark | 4,172,508 | 3,387,037 | 1.23x |
| memtest | 1,573,870 | 1,101,513 | 1.43x |
| software CNN (swbase_m) | 9,883,060 | 8,044,174 | 1.23x |
| systest | 278,353 | 229,131 | 1.21x |
| CNN with NN instructions (swnn) | 516,536 | 436,983 | 1.18x |
| keyword spotter | 7,768,907 | 6,624,532 | 1.17x |
| person detector frame | 1,086,904 | 933,814 | 1.16x |
| MNIST on the accelerator | 6,517,051 | 5,644,913 | 1.15x |
| FreeRTOS self-test | 25,924,185 | 23,997,201 | 1.08x |
| irqdemo | 131,275 | 124,202 | 1.06x |

The programs that wait for hardware (the accelerator, timer ticks) gain least, as in guide 35.
Tight loops of independent work (memtest's fills and checks) gain most.

Using it: `make run PROG=coremark ISSUE=2`. It needs the block-RAM instruction memory and no
debugger, caches, MMU, F or second hart. The core stops at elaboration if you ask for one of
those (`ip/riscv-core/docs/dual_issue.md` says why each is left out).

## 48.8 The idea to keep

Instructions per cycle is half of performance. The other half is how long a cycle is, and
every bit of cleverness that decides something late in the cycle (which pair? which lane? is
the bus waiting?) costs clock speed. Measure both before deciding a design is better. Here
the extra lane bought 23% fewer cycles, and the logic needed to coordinate two lanes gave most
of it back in clock. That is why real CPUs that issue several instructions a cycle also have
longer pipelines: they spread those decisions over more stages.
