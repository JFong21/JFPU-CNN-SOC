# 57. Out of order: a CPU that runs instructions when their inputs are ready

The dual-issue CPU of guide 48 starts two instructions a cycle, but only in program order: when
the older of the two waits for a load, everything behind it waits too. An *out-of-order* CPU
lets the instructions behind it go ahead, as long as their own inputs are ready, and then puts
the results back in program order before anyone can see them. Almost every fast CPU since the
mid-1990s works this way. This guide builds one, as an option of the core (`OOO = 1`), runs it
on the SoC, and asks guide 48's question again: does it finish sooner in *seconds*?

Spoiler: in cycles, yes: 1.34x fewer than the single-issue CPU on CoreMark (the dual-issue CPU
gets 1.23x), and the fewest cycles of the three on 8 of 11 programs. In seconds, no: its clock
is about 1.4x slower than the single-issue CPU's (by logic depth about the dual-issue CPU's,
after place and route slower still), so CoreMark takes about as long or longer. And it costs
about 6 times the single-issue core's logic. And the
biggest lesson came from the SoC, not the textbook: a CPU that reads ahead has to know which
addresses it may read ahead.

Files: `ip/riscv-core/rtl/rv32i_ooo.sv` (the whole out-of-order datapath, its header describes
every stage), `ip/riscv-core/docs/out_of_order.md` (the reference), `make ooo-test`,
`study/timing/core/run_core.sh` (`OOO=1` for the estimates).

## 57.1 The idea in one picture

```
 in order          out of order               in order
 fetch  decode     issue queue  ->  ALU0   \
 2/cycle 2/cycle   (waits for   ->  ALU1    >  result bus  ->  reorder buffer  -> commit
         rename     operands)   ->  M unit /                   (program order)    2/cycle
                    load/store queue -> memory
```

Instructions enter in program order (fetch, decode, *rename*), wait in a queue until their
operands are ready, run on whichever unit is free, and broadcast their result. A *reorder
buffer* (ROB) keeps them in program order the whole time, and they leave it (*commit*) in that
order. Only commit changes what software can see: the architectural registers, memory, CSRs.
Everything before commit is a guess that can be thrown away.

## 57.2 Renaming: why "x5" isn't one register any more

Take `lw x5, 0(x10)` followed, much later in the code, by `addi x5, x0, 1`. The second doesn't
need the first's result; it just reuses the name x5. If it runs first and writes x5, the load
then overwrites it with the wrong value. Renaming fixes that: every instruction that writes a
register gets a new, private home for its result, here its own ROB entry (its *tag*). A rename
table says, for each of the 32 registers, whether an instruction in flight will write it, and
which one. An instruction reading x5 is told "your value comes from tag 7", not "from x5".
When tag 7 commits, its value goes into the real register file (`arf`), and if the rename table
still names tag 7 for x5, it now says "x5 is in the arf".

This style keeps values in the ROB (like the Pentium Pro, 1995). Bigger cores keep a separate
pool of physical registers instead; that is smaller in an FPGA for big windows (57.8).

## 57.3 Waking up: running dependent instructions back to back

An instruction in the issue queue holds its two operands, each either a value or a tag to wait
for. Each unit announces a result **two cycles before** it is on the result bus. A waiting
operand that hears its tag knows exactly when its value will pass by, so the instruction can be
picked the very next cycle and take the value straight off the bus as it executes. Two
dependent adds run in consecutive cycles, as on the in-order pipeline with forwarding.

```
 cycle   1          2          3
 add a   select     execute    on the bus
 add b   (woken)    select     execute (takes a's result off the bus)
```

Four result lanes: ALU0, ALU1, loads, the M unit. ALU0 also does every branch and jalr, so
there is only ever one redirect.

## 57.4 Guessing past branches, and taking it back

The fetch side is guide 48's, with the branch predictor (guide 35) and a small return-address
stack. When a branch dispatches, the CPU saves a *checkpoint*: a copy of the rename table (and
where the load/store queue's tail and the return stack were). If ALU0 finds the guess was
wrong, the next cycle:

- fetch restarts at the right address,
- every instruction younger than the branch is killed (younger = further from the ROB's head),
- the rename table comes back from the checkpoint.

The work done on the wrong path is simply forgotten: none of it had committed. Four
checkpoints means four unresolved branches in flight; the fifth waits.

## 57.5 Memory, and what may be read ahead

Loads and stores go into a load/store queue in program order. A store writes memory only after
it commits (it might be on a wrong path). A load may go early, but not past an older store
whose address isn't known yet, or that writes the same word (then it waits for the store to
reach memory; there is no forwarding from the store, to keep it small).

Then there is IO. Reading the UART's data register pops a byte from its FIFO. A load from it
on a wrong path would lose that byte for good. So an IO load waits until it is the oldest
instruction in the CPU and certain to commit, and goes alone on the bus. That rule is safe,
and on its own it was a disaster for this SoC: the accelerator's activation buffers, weight
buffer and image ROM sit in the IO window too, and the software CNN (`swbase_m`) does almost all
its work in them. With every one of those loads waiting to be the oldest, the out-of-order CPU
took 10.7 M cycles, slower than the single-issue CPU (9.9 M).

So the core got a second window, `IOMEM_LO`/`IOMEM_HI`: IO that reads like memory, where a read
has no side effect. The SoC sets it to the accelerator's buffers and the image ROM. Loads there
go early like RAM loads, with two rules:

- never past an older IO load with side effects that hasn't gone yet. Firmware polls the
  accelerator's STATUS before reading its results, and the bus answers in order, so a buffer
  read that commits always reached the device after the poll that said DONE
- a read on a wrong path may still reach the buffers early, for instance past the poll loop's
  exit while the accelerator still runs. That is harmless here: the bus has its own port on
  each buffer, and the engine uses the other. The accelerator's simulation check for "bus
  access while BUSY" now covers only writes when the CPU is the out-of-order one
  (`accel_top SPEC_RD`), because its reads may be ones the CPU then throws away

A first try made those loads also wait for every older branch to resolve. Safe, but
the MNIST program then took 6.8 M cycles against the single core's 6.5 M, because every loop
iteration's loads waited for the previous iteration's branch. Knowing *why* the reads were safe
(the bus port, the in-order bus) was worth 1.24x.

Two more changes made IO fast: IO accesses may now follow each other back to back on the bus
(only RAM and IO never overlap, because a slow IO access holds the memory stages and the RAM
loads' timing must not be held), and the software CNN went from 10.7 M to 6.9 M cycles, the
fewest of the three CPUs.

## 57.6 Precise traps

An exception (a misaligned address, an illegal instruction, ecall) is written into the
instruction's ROB entry and taken only when it reaches the head: everything older has
committed, nothing younger has. mepc is exactly that instruction's pc, as on the in-order
cores. An interrupt is taken at the head instead of committing it. A trap, an mret and a CSR
write throw away everything after them and refetch, because they change the rules for the
instructions that follow. CSR instructions, mret and the NN instructions run at the head, one at
a time.

One rule came from a failing test. The interrupt handler acknowledges the device with a store,
then returns with mret. In order, the store is on the bus before mret leaves EX. Out of order,
the store commits, then mret commits right behind it, while the store is still waiting to drain.
mret enabled interrupts again, the device line was still high, and the same interrupt was taken
twice. Now a CSR instruction or mret waits for committed stores to reach the bus.

## 57.7 Checking it

- the core's 32 firmware tests,
- the cocotb/pyuvm testbench (`make -C dv ooo-regress`): random programs with interrupts,
  checked instruction by instruction against the ISS, 400 per memory configuration, plus resets,
- `make ooo-test`: six SoC programs print exactly what they print on the single-issue CPU,
  and the other five programs in 57.9 diffed the same way by hand (only timing counters differ),
- `formal/equiv.sh` proves the single-issue and dual-issue cores unchanged.

The random programs found six real bugs before the SoC ever ran: a committed store killed by a
mispredict (its tag was stale), loads leaving the queue early with stale tags, an IO load sent
in the same cycle an interrupt was taken, a second commit beside an IO load with an interrupt
due, a load passing a store to the *same word at a different address* (the test's 4 KB RAM
repeats every 4 KB, so 0x0c44 and 0x4b43ec44 are one word: the queue now compares only the low
address bits), and the double interrupt above. A seventh came after a speed-up: once IO
accesses could follow each other on the bus, an IO store could leave the queue while the one
before it was still waiting for the device, and was lost. The SoC never made a device wait at
that moment; the testbench's random wait states did, in almost every program. Run the random
tests after *every* change, speed-ups included. The review then found two more, in a path the
testbench had never exercised: the memory-like IO window. A wrong-path load from an accelerator
buffer killed while the bus held it (the detector build's buffer reads take a wait state) came
out afterwards carrying its old tag, which by then belonged to a new instruction; and an IO load
picked during a bus wait could mark itself sent without going, deadlocking with an interrupt due
the next cycle. `make -C dv ooo-regress` now also runs with the testbench's IO registers as
memory-like IO, and the core stops any simulation if a result ever carries a tag that isn't in
flight.

Then came a formal check (the core's `formal/ooo.sby`, see guide 15 for the method). A shrunken
core (a 4-entry reorder buffer, 2-entry queues, 2 checkpoints) lets the solver fill and wrap
every queue in a few cycles. Bounded checks (BMC, 10 cycles from reset) compare every committed
instruction, the pc path, every bus store and every IO read against the ISA, for any program.
And a *k-induction* proves internal rules for every reachable state, at any depth: a result on
the result bus always belongs to an unfinished instruction in flight, no committed store is ever
dropped, an IO load is only marked sent once it went out. With those rules, all three IO bugs
above come back as failures when their fixes are taken out. The hard part of an induction is
the extra rules it needs before it can close (about forty here: where each unfinished
instruction can be, what each checkpoint holds), and one of those found a new bug. A
checkpoint saves the load/store queue's tail at its branch. Loads after the branch leave the
queue as soon as they issue, so the head can run past the saved tail; that was handled, but
only while the tail was less than twice the queue size behind, where its wrap bits still tell
behind from ahead. Wrong-path loads come and go as younger branches mispredict, so it could
fall any distance behind, and then a mispredict on the old branch restored a tail ahead of the
head and lost a store. No test had hit it (it needs a branch waiting on slow divides while 16
loads come and go); now one does, and the saved tail moves along with the head. What the
formal check doesn't cover: the full-size queues, the branch predictor, arithmetic (stand-ins),
and the ISA checks beyond 10 cycles, which is too short for anything fetched after a
mispredict to commit (only the internal rules are proven at any depth; restarts after a
mispredict are otherwise checked by the random simulations).

## 57.8 The clock

The first version that passed every test estimated at 18.2 ns (about 55 MHz by logic depth,
44 MHz after place and route, one seed): far slower than the dual-issue CPU. Five rounds of reading the
critical path (guide 48's method) brought it to 13.5 ns without losing a cycle:

| change | worst path (raw) |
|---|---|
| first version | 18.2 ns |
| the queue's new tail after a mispredict from the branch's checkpoint, not counted; wake-up without the kill compare; return stack updated a cycle after decode | 18.3 |
| no rotating by the queue head (age = "at or above the head"), the address unit's report to the ROB registered, decode not gated by the queue count, issue-queue room as "any free / two free" | 14.5 |
| the address unit's writes ignore kills (a dead entry ignores them anyway) | 14.1 |
| queue pops ignore mispredict kills, head/tail sums precomputed, the address unit takes any ready entry, not the oldest | 13.3 |
| memory-like IO window (+2 ns at first: a 16-bit magnitude compare behind the adder), then compared on 8 bits | 13.1 |
| the fix for the lost IO store (see 57.7): the bus stall gates the queue's pop, not its pick | 13.5 |

The pattern from guide 48 again, plus one that is new to out-of-order designs: **don't ask "is
this instruction dead?" in the middle of a decision**. That question compares the instruction's
position with the mispredicted branch's, a subtraction and a comparison, two carry chains. Most
of the time the answer doesn't matter: a dead entry ignores its update, a dead producer's
consumers are dead too. Asking it only where a wrong answer would do harm took four of the five
worst paths away.

Estimates, not Vivado, from the same tools and settings (the in-order cores at their state
before this work, which doesn't change them):

| core | LUTs | flip-flops | LUT RAM (RAM32M) | block RAM | DSP | worst path, raw | after place and route (median of 3 seeds) |
|---|---|---|---|---|---|---|---|
| single-issue | 4,533 | 2,687 | 8 | 2 | 10 | 9.86 ns | 67.7 MHz |
| dual-issue | 10,433 | 3,681 | 16 | 2 | 10 | 13.35 ns | 54.3 MHz |
| out of order | 27,729 | 9,270 | 45 | 2 | 10 | 13.52 ns | 47.0 MHz (47.9 / 46.5 / 47.0) |

Yosys counts LUTs about 20% high against Vivado; the raw depth estimate has matched Vivado's
post-synthesis timing within a few percent once scaled (x 0.865), and nextpnr has been 30-45%
pessimistic with about 10% seed noise (JFPU-CNN-SOC guide 31). The out-of-order core is 6.1x the
single-issue core's LUTs and 2.7x the dual-issue core's.

The LUTs go to moving 32-bit values around: every issue-queue and load/store-queue operand
watches four result lanes, every ROB entry can be written from four lanes and the address unit,
the register file has six read ports, and four checkpoints hold a copy of the rename table each.
A core with a physical register file in LUT RAM (values out of the queues) would be the next
step for size.

## 57.9 Results

Cycles on the SoC, block RAMs, BTB on, the same output on all three CPUs:

| program | single-issue | dual-issue | out of order | fewer cycles than single | than dual |
|---|---|---|---|---|---|
| CoreMark | 4,209,047 | 3,416,085 | 3,148,275 | 1.34x | 1.09x |
| software CNN (swbase_m) | 9,883,060 | 8,044,174 | 6,930,104 | 1.43x | 1.16x |
| memtest | 1,573,870 | 1,101,513 | 1,102,925 | 1.43x | 1.00x |
| systest | 278,353 | 229,131 | 202,816 | 1.37x | 1.13x |
| CNN with NN instructions (swnn) | 516,536 | 436,983 | 387,109 | 1.33x | 1.13x |
| keyword spotter (kws) | 7,768,907 | 6,624,532 | 6,536,299 | 1.19x | 1.01x |
| MNIST on the accelerator (infer) | 6,517,051 | 5,644,913 | 5,486,023 | 1.19x | 1.03x |
| person detector frame (detect) | 1,086,904 | 933,814 | 962,977 | 1.13x | 0.97x |
| FreeRTOS self-test (rtos) | 25,924,185 | 23,997,201 | 25,100,708 | 1.03x | 0.96x |
| irqdemo | 131,275 | 124,202 | 125,589 | 1.05x | 0.99x |
| count | 1,894 | 1,290 | 2,330 | 0.81x | 0.55x |

Where CoreMark's cycles go (`+define+OOO_STATS`): 0.997 instructions per cycle (dual 0.93,
single 0.76). In the cycles where nothing commits, the oldest instruction is waiting for a load
(0.55 M cycles) or for an ALU result or branch, mostly refilling after a mispredict (0.46 M). A
mispredict costs about 5 cycles from ALU0 to the right instruction executing, against 2 on the
single-issue pipeline, and the same 32-entry predictor gets 90 k of them wrong. A bigger ROB
(32) made it *slower* (more work on wrong paths); 8 checkpoints gained 1%. The next steps
would be a better predictor and a shorter mispredict path, not a bigger window.

The three programs where the dual-issue CPU wins (the detector frame, FreeRTOS, irqdemo) and
the tiny `count` spend their time waiting on hardware or the timer, or in short bursts of
code with IO in between, where a deeper pipeline only adds latency.

Run time is cycles x clock period. Two clock estimates, so two answers (CoreMark):

| core | cycles | at the raw estimate | at the place-and-route estimate |
|---|---|---|---|
| single-issue | 4,209,047 | 41.5 ms (9.86 ns) | 62.2 ms (67.7 MHz) |
| dual-issue | 3,416,085 | 45.6 ms (13.35 ns) | 62.9 ms (54.3 MHz) |
| out of order | 3,148,275 | 42.6 ms (13.52 ns) | 67.0 ms (47.0 MHz) |

Neither estimate makes the out-of-order core faster in seconds than the single-issue core: its
1.34x fewer cycles are eaten by a clock about 1.4x slower. It beats the dual-issue core by the
logic-depth estimate and loses to it after place and route, where its 28 k LUTs spread out and
the wires get long. Only Vivado (and a board) can settle the last 10%. The lesson stands either
way: on an FPGA, where a LUT level is slow and wires are slower, a short in-order pipeline is
hard to beat per second, and hopeless to beat per LUT.

Using it: `make run PROG=coremark OOO=1`. Like the dual-issue CPU it needs the block-RAM
instruction memory and no debugger, caches, MMU, F, V or second hart.

## 57.10 The idea to keep

Out-of-order execution is a promise kept by bookkeeping: run in any order, commit in program
order, and make sure nothing uncommitted ever escapes. The textbook parts (renaming, wake-up,
the ROB) worked once the random tests had shaken out the corner cases. The hard part was the
edge of the CPU, where "nothing escapes" meets real devices: which reads have side effects,
which stores must land before interrupts come back on. A CPU that reads ahead needs the system
to tell it what reading ahead means.
