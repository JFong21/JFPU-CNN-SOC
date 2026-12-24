# 37. Running programs from DDR2: caches

The processor has always run from on-chip block RAM: 16 to 32 KB for code and the same for
data, read in one cycle. The Nexys A7 also has **128 MB of DDR2**, four thousand times more,
but each access takes tens of cycles and comes in 16-byte bursts. Since guide 22 the
accelerator streams its weights from it. This guide lets the **CPU** run code and data from
it too, through an **instruction cache** and a **data cache** in the core, and measures what
the caches' size and write policy buy.

Files: `ip/riscv-core/rtl/rv32i_icache.sv`, `rv32i_dcache.sv`, the "caches" parts of
`rv32i_core.sv`, `rv32i_dbus.sv` and `rv32i_datapath.sv`, `ip/riscv-core/docs/caches.md` (the
reference), `rtl/ddr/ddr_arb.sv` (sharing DDR2 with the accelerator), `fw/ddrboot.c` (boot
loader), `fw/link_ddr.ld` + `fw/mkddrimg.py` (a program image for DDR2), `fw/ddrmnist.c` and
`fw/coremark/` (two programs that don't fit on chip), `host/load_ddr.py`, `study/caches/`.

## 37.1 Why a cache

A program whose code and data are in DDR2 would be hopeless without one: every instruction
fetch and every load would wait 30-40 cycles. But programs don't touch memory at random. They
run the same loop again and again (**temporal locality**) and walk through arrays and code in
order (**spatial locality**). A cache keeps a small copy of what was touched recently, in fast
on-chip RAM, in **lines** of several neighbouring bytes, and only goes to DDR2 on a **miss**.

Here a line is **16 bytes**, because that is one DDR2 burst through the MIG (guide 22): one
read brings four instructions, or four words of an array.

```
 address bits:   31 ............ 4+IDX | IDX+3 ... 4 | 3 2 | 1 0
                 tag (which line)      | set (where)  | word | byte
```

Both caches are **direct mapped**: each line of memory can live in exactly one set, chosen by
the address bits above the 16-byte offset. Each set stores the line's data, its **tag** (the
rest of the address, to say *which* line is there) and a **valid** bit. A lookup reads the set,
compares the tag: equal and valid is a **hit**.

## 37.2 Fitting a cache into a 5-stage pipeline

The hard part is not the cache, it is the pipeline. The core's longest paths already end at the
PC and pipeline enables (guide 34), and a tag compare is one more 15-bit comparator. So the
rule here was: **a hit costs nothing, and the tag compare never steers anything directly**.

**Instruction cache.** It is read exactly like the instruction block RAM (`IMEM_SYNC = 1`): the
fetch address goes in, and on the edge IF/ID takes the pc, the cache registers the instruction
*and* the line's tag and valid bit. The hit is worked out in ID, from flops. On a miss:

1. ID turns the instruction into a bubble (it goes into EX as a nop) and asks for the line;
2. a flop, `refetch_q`, sends the fetch back to the missed pc on the next cycle, through the
   same input of the PC mux the branch predictor uses (guide 35), so there is no new path;
3. the fetch keeps retrying until the line has arrived. A branch or trap from EX is older and
   wins: it drops the retry.

**Data cache.** Here the cache answers in WB, like the block RAM and the bus: the tags are in
LUT RAM (read without a clock) and are looked up in MEM; the result goes into a flop. In WB a
hit just delivers the data. A miss **holds the whole pipeline** from WB (the same stall wait
states use, guide 26) while the line comes in.

## 37.3 What happens to stores: write-back or write-through

A store that hits changes the cached copy. When does DDR2 get the change?

- **Write-back** (`DC_WB = 1`): only when the line is thrown out. Each line has a **dirty**
  bit; a miss whose set holds a dirty line first writes that line back (read 4 words out,
  one DDR2 write), then reads the new one. A store miss **allocates**: it reads the line and
  merges its bytes in as it arrives.
- **Write-through** (`DC_WB = 0`): every store also goes to DDR2, through a one-entry write
  buffer, so a store waits only if the previous one hasn't left yet. A store miss doesn't
  bring the line in. Simpler (no dirty bits, no victim write), more DDR2 traffic.

## 37.4 Code that is data: fence.i

The instruction cache never sees stores. That is a problem for exactly the programs this guide
is about: a **boot loader** writes the program into DDR2 as data, then jumps to it. The
instruction cache may still hold old lines for those addresses, and with write-back, part of
the new code may still be sitting dirty in the data cache, not in DDR2.

RISC-V's answer is the `fence.i` instruction (the Zifencei extension): "make my stores visible
to my instruction fetches". In this core it decodes as a jump to the next instruction, and
when it reaches MEM the core:

1. **cleans** the data cache: walks every set and writes each dirty line back,
2. **invalidates** the instruction cache: clears every valid bit at once,

then lets the pipeline go on, so the next instruction is fetched fresh. A debugger resuming the
hart does the same two steps, because GDB writes software breakpoints as data (guide 36).

## 37.5 The SoC side

```
                      0x8000_0000 + x = DDR2 byte x
 rv32i_core ─ m_* (128-bit lines) ─┐
                                    ├─ ddr_arb ─ ddr_bridge ─ MIG ─ DDR2 (128 MB)
 accelerator weight cache (WMEM) ───┘   CPU first; reads answered in order, owner FIFO
```

- `soc_top` parameters `ICACHE_SETS`, `DCACHE_SETS`, `DC_WB`. With both 0 (every existing
  build) nothing changes: the same cycle counts as before (checked on count, irqdemo, rtos and
  infer).
- `ddr_arb` gives the CPU priority (it stalls on every miss and keeps one read in flight; the
  weight cache streams ahead and can wait). DDR2 returns reads in order, so a FIFO of owner
  bits routes each answer. If the CPU resets (or the debugger resets it) with a read in
  flight, that answer is dropped, not handed to the CPU's next read.
- Peripherals stay uncached: the IO window wins over the cached region.
- GPIO counts cache events at `0x40-0x50` (instruction fetches, instruction misses, data
  accesses, data misses, dirty lines written back) for the measurements below.

**Booting.** The core starts at address 0, in block RAM, so that is where `fw/ddrboot.c`
lives. A program for DDR2 links at `0x8010_0000` (`fw/link_ddr.ld`, 1 MB in, above the
detector's weights) and starts with a 16-byte header: magic `JFPU`, length, entry point and a
checksum (`fw/mkddrimg.py`). The boot loader starts an image that is already there (the
simulation preloads it; on a board DDR2 keeps it across a reset), otherwise waits for one on
the UART (`host/load_ddr.py`), then runs `fence.i` and jumps.

## 37.6 Try it

```
make run PROG=ddrmnist                 # software MNIST (100 KB of code + data) from DDR2
make run PROG=ddrcoremark              # CoreMark, 10 iterations, from DDR2
make run PROG=coremark                 # the same CoreMark from on-chip memory, to compare
make run PROG=ddrcoremark ICACHE_SETS=64 DCACHE_SETS=1024 DC_WB=0   # any cache shape
make ddr-uart-test                     # DDR2 starts empty: host/load_ddr.py sends CoreMark
make ddr-test                          # all three
./study/caches/sweep.sh                # the measurements below (~30 min)
```

## 37.7 What the caches buy

Two programs with opposite habits, both from DDR2 (cycles in the full-chip simulation with the
DDR2 model; `study/caches/results.csv`). "Lines" is the number of 16-byte lines, so 256 lines
is 4 KB.

**CoreMark** (list, matrix and state-machine code, small data). On-chip it takes 4,207,918
cycles.

| I lines | D lines | policy | cycles | vs on-chip | I misses | D misses | write-backs |
|---|---|---|---|---|---|---|---|
| 16 | 16 | WB | 16,723,671 | 3.97x | 199,617 | 98,513 | 30,845 |
| 64 | 64 | WB | 5,566,057 | +32% | 24,111 | 7,820 | 4,046 |
| 256 | 256 | WB | 4,369,836 | **+3.8%** | 3,881 | 201 | 45 |
| 1024 | 1024 | WB | 4,238,536 | +0.7% | 623 | 201 | 45 |
| 256 | 256 | WT | 4,384,367 | +4.2% | 3,881 | 1,638 | (all stores) |
| 64 | 1024 | WB | 5,194,814 | +23% | 24,111 | 201 | 45 |
| 1024 | 64 | WB | 4,614,872 | +9.7% | 623 | 7,820 | 4,046 |

**Software MNIST**, 3 images (8 KB of weights read over and over, 78 KB of images read once).

| I lines | D lines | policy | cycles | I misses | D misses | write-backs |
|---|---|---|---|---|---|---|
| 16 | 16 | WB | 51,236,690 | 314,398 | 596,230 | 38,431 |
| 64 | 64 | WB | 24,897,628 | 322 | 289,571 | 18,406 |
| 256 | 256 | WB | 15,082,451 | 82 | 57,428 | 4,701 |
| 1024 | 1024 | WB | 12,888,635 | 82 | 6,201 | 1,946 |
| 256 | 256 | WT | 14,945,401 | 82 | 80,878 | (all stores) |
| 64 | 1024 | WB | 12,898,402 | 322 | 6,201 | 1,946 |
| 1024 | 64 | WB | 24,888,269 | 82 | 289,571 | 18,406 |

What to read out of them:

- **A miss costs about 30-40 cycles** here (a least-squares fit of cycles against misses gives
  40 for CoreMark, 32 for MNIST): the DDR2 model's latency plus the clock crossing to the MIG's
  clock and back. That is why 16 lines are hopeless: CoreMark takes four times as long.
- **The working set decides.** CoreMark's hot code is a few KB: 256 instruction lines (4 KB)
  catch almost all of it, and 1024 leave only the first touch of each line. MNIST's code is a
  tiny loop (82 instruction misses at 256 lines, all first touches), but its 8 KB of weights
  don't fit in 4 KB of data cache and do fit in 16 KB: 57,428 data misses drop to 6,201.
- **Spend the RAM where the program lives.** 64 I + 1024 D is as fast as 1024 + 1024 for MNIST
  and 23% slower for CoreMark; 1024 I + 64 D is the reverse. There is no single best split.
- **Write-back vs write-through is close**, and goes both ways: CoreMark is a little faster with
  write-back (write-through doesn't allocate on a store miss, so the following loads miss:
  1,638 data misses instead of 201), MNIST a little faster with write-through (no dirty victims
  to write back before a miss, and the write buffer hides the stores).
- With 4 KB + 4 KB, CoreMark from DDR2 is **within 4%** of on-chip memory.

## 37.8 What they cost

Yosys estimates for the core alone (`synth_xilinx`, guide 31's caveats: LUTs read ~20% high):

| caches | LUTs | flip-flops | RAMB36 | RAMB18 |
|---|---|---|---|---|
| none (the old core) | 4,176 | 2,256 | 2 | 0 |
| 64 + 64 lines, WB | 5,462 | 2,931 | 2 | 2 |
| 256 + 256 lines, WB | 7,097 | 3,490 | 4 | 1 |
| 256 + 256 lines, WT | 5,931 | 3,307 | 4 | 1 |
| 1024 + 1024 lines, WB | 13,767 | 5,794 | 10 | 1 |

The block RAM is the obvious part: 4 KB of data per cache is one RAMB36, and the instruction
cache's tags take a RAMB18. The surprise is the **LUTs**, and they come from a choice made for
`fence.i`: the valid and dirty bits are **flip-flops**, so that all of them can be cleared in one
cycle. Reading one bit out of 256 flops at a variable index is a 256-to-1 multiplexer (about 85
LUTs), and every place that reads or writes them adds one. At 1024 lines that dominates. The
usual fix, and a good follow-up: keep the valid bits in LUT RAM too and clear them by walking
the sets (one per cycle, like the clean already does), at the price of a slower `fence.i`.
Sharing one read of the valid and dirty bits between the miss and the clean already saved
~360 LUTs.

Timing on the FPGA hasn't been checked (Vivado hasn't been run): the new paths are the tag
compare in MEM (LUT RAM read + 15-bit compare, into a flop) and the hit in ID (into flops), both
short by design.

## 37.9 How it was checked

- **The core's random tests** (`make -C dv cache-regress`): every directed test and 20 random
  programs, compared instruction by instruction with the reference model, in four cache shapes
  (down to 4 instruction lines and 2 data lines, so they thrash), with a memory that answers
  after a random delay. The random programs also overwrite their own code, run `fence.i` and
  then the new code. They found two real bugs while this was built: an interrupt could send the
  fetch to the *old* line of a set that was being refilled and hit on half-written data (the
  old line now goes invalid when the refill starts), and a `fence.i` right behind a load miss
  deadlocked (the data cache waited for the pipeline to move, the pipeline for the clean).
- **Formal** (guide 15): new `ic_*` tasks let the solver decide when *any* instruction misses in
  the instruction cache, as often as it likes; the ISA checks (results, registers, pc sequence,
  memory, traps, bus waits) must all still hold. Four planted refetch bugs are each caught.
  And `formal/ddr_arb` proves, for runs of any length, that every DDR2 answer goes to the side
  that asked for it, and that a CPU reset with reads in flight drops their answers instead of
  handing one to the CPU's next read. Two planted bugs in the orphan count are caught.
- **The debugger** (`DebugTest` with caches): it sometimes rewrites the next instruction over
  the system bus while the core is halted, single-steps it and puts the old one back. The
  write sits in the data cache and the old word may be in the instruction cache, so this only
  matches the reference model if every resume cleans the one and invalidates the other.
- **The SoC**: both programs match their expected results from DDR2 in every cache shape
  above, the UART loader works end to end, and builds without caches keep their old cycle
  counts.

## 37.10 Not done

- Only one read in flight, no critical word first: a miss always waits for the whole line.
- No coherence with the accelerator: it reads DDR2 through its own port, so CPU data it needs
  must be cleaned out of the data cache first (`fence.i` does it). The two use different parts
  of DDR2 today.
- The board: no board top builds the caches yet (the detector top would need its DDR2
  addresses split between weights and programs), and Vivado timing is unknown.
