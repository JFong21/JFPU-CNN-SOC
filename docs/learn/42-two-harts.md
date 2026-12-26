# 42. Two CPUs: coherent caches, atomics and xv6 on both harts

Guide 41 gave the core what a Unix kernel needs and booted xv6 on it. xv6 was written for
several CPUs from the start: every shared structure has a spinlock, each CPU has its own
scheduler loop, and the kernel starts the other CPUs once memory is set up. On one hart all of
that sat idle. This guide builds a second hart into the SoC (`HARTS=2`) and makes the two of them
one machine, then boots xv6 on both.

Two CPUs on one memory sounds like "connect both to the bus". The trouble is the caches. Each
hart has its own data cache (guide 37), and a cache holds *copies*. If hart 0 writes a variable
that hart 1 has in its cache, hart 1 keeps reading the old copy, forever. Making the copies agree
is **cache coherence**, and it is most of this guide. The rest is what software needs on top:
atomic instructions that stay atomic with two harts, fences, a way for one hart to interrupt the
other, and a timer per hart.

Files: core `rtl/rv32i_coh.sv` (the coherent interconnect, new), `rtl/rv32i_clint.sv` (shared
timer, new), the `SNOOP` parts of `rv32i_dcache.sv`/`rv32i_icache.sv`, the `COH` parts of
`rv32i_datapath.sv`, `HART_ID` in `rv32i_csr.sv`, `docs/smp.md` (the reference),
`formal/coh.sby` + `formal/rv32i_coh_formal.sv` (the proof). SoC: `HARTS` in `rtl/soc_top.sv`,
`rtl/wb_arb.sv`, `fw/ddrboot.c` (parks hart 1), `fw/smptest.c` + `fw/smp_start.S`, xv6's
`kernel/entry.S` and `param.h`, the `smp-*` and `xv6-smp-*` targets in the `Makefile`.

## 42.1 What "coherent" means

Take one memory location `x`. Coherence asks for one thing: **all harts see the writes to `x`
in the same order**, and a read returns the latest write in that order (or a later one). It
doesn't say anything about two *different* locations; that is the memory model (42.5).

The classic bug coherence prevents is message passing:

```c
// hart 0                      // hart 1
data = 42;                     while (flag == 0) ;
flag = 1;                      print(data);       // must print 42
```

If hart 1 had `data` in its cache from before, and nothing tells its cache that hart 0 wrote it,
hart 1 prints the old value. `fw/smptest.c`'s `mp` test does exactly this, after first making
the reader load `data` so its cache holds a stale copy.

## 42.2 The design: write-through plus invalidate

There are two families of coherence protocols.

- **Invalidate on write, memory always right.** Every store goes to memory (a *write-through*
  cache). When a store goes out, every other cache that has that line throws it away. Next time
  they read it they miss and fetch the new value from memory.
- **Ownership (MESI and friends).** A cache must own a line to write it, and then writes it as
  often as it likes without touching the bus (*write-back*). Other caches ask the owner for the
  line. Less traffic, much more state: each line is Modified, Exclusive, Shared or Invalid, and
  caches answer each other's requests.

This SoC uses the first. The data cache already had a write-through mode (`DC_WB=0`, guide 37),
which measured within about 1% of write-back on the one-hart programs. Every store still goes
through the cache's write buffer, so the hart doesn't wait for it.

What's left is the "throw it away" part. All memory traffic from both harts goes through one new
block, `rv32i_coh`:

```
   hart 0  I$ D$           hart 1  I$ D$
            \ |                     \ |
             m_* lk snp              m_* lk snp
               \                    /
              +----------------------+
              |      rv32i_coh       |   round-robin, one command a cycle
              +----------------------+
                         |
                     ddr_arb -> DDR2
```

Each cycle it takes at most one command (a line read, or a store) from one hart and passes it to
memory. When it takes a **store** from one hart, it tells every other hart, on the next cycle,
"line L was written" (`snp_valid`, `snp_line`). That's a **snoop**. A cache that gets a snoop
for a line it holds clears the line's valid bit. That's it: the caches only ever hold copies of
memory, and any copy that goes stale is dropped one cycle after the write that made it stale.

Why is one cycle late good enough? Because `rv32i_coh` puts *every* access in one order. A read
that misses goes through it too, and memory answers reads in the order `rv32i_coh` sends them. So
a hart's read either went before the write (it legitimately saw the old value) or after (the
fill brings the new one). The one window that needs care: a hart has sent a line read, and
before the data comes back another hart's write to that line is taken. The fill would bring the
old data and mark it valid *after* the snoop already passed. So a snoop that matches the line
being filled sets a "fill kill" flag: the fill completes (the load that asked gets its word, which
was correct when read) but the line is left invalid.

The I-cache takes snoops too, so code one hart writes doesn't linger in the other's I-cache.

## 42.3 Atomics: a bus lock

xv6's spinlock is `amoswap.w.aq` in a loop: swap 1 into the lock word, and if the old value was
0 you have it. On one hart the core did an AMO as two steps, a read and then a write, with nothing
able to come between. With two harts, hart 1's write could be taken by `rv32i_coh` between hart
0's read and hart 0's write, and both would think they took the lock.

The fix here is the simplest one: a **bus lock**. A hart doing an AMO or an `sc` asks
`rv32i_coh` for the lock. While it holds it, `rv32i_coh` takes no store from any other hart (reads
still go). The hart does its read, then its write, and lets go once its write has been taken.
Three details turned out to matter:

1. **Wait two cycles.** A store taken in the very cycle the lock was granted is snooped one
   cycle later. So the hart waits until it has seen the grant two cycles in a row before it reads
   its reservation or the word.
2. **Let go between atomics.** The first version kept asking whenever the next instruction was
   another AMO. A spinning hart (amoswap, branch back, amoswap...) then held the lock nearly all
   the time, and the hart that owned the spinlock could never get its *release* store through.
   The spinlock test hung. Now the lock state machine drops the request for at least one cycle
   after every atomic, and `rv32i_coh` won't grant the lock while another hart has a store
   waiting.

3. **An atomic can miss in the TLB while it holds the lock** (found later, in xv6). In
   supervisor mode the AMO's address is virtual. It takes the lock, then looks the page up; if
   the page isn't in the TLB, the walker reads the page table and the AMO goes back to the
   lookup. The first version only went on from the lookup when the lock state was *asking*, but
   by then it was already *holding*: the AMO waited forever, kept the lock, and the other hart
   froze at its next store. Now it goes straight on (the lock was never let go). M-mode
   firmware like smptest never translates, so it couldn't see this; xv6 hung before its shell
   (an atomic swap on the timer flags) and on its first network send (an atomic add on the IP
   id counter). The core repo's `make sys-coh-test` runs riscv-tests and the MMU test on a
   two-hart core alone, the lock granted by the testbench, and hangs on the old rule.

`lr`/`sc` use the same machinery. `lr` sets a reservation on a word. A snoop of that word (another
hart wrote it) clears the reservation, so the `sc` fails and the loop retries. The `sc` itself
holds the lock while it checks the reservation and writes.

## 42.4 Interrupting the other hart, and a timer each

Until now the timer (`mtime`, `mtimecmp`, `msip`) lived inside the core. With two harts there
must be one `mtime` for both (so `time` agrees everywhere) but a `mtimecmp` per hart, and each
hart's `msip` must be writable by the other: that's how one CPU interrupts another, an
**inter-processor interrupt** (IPI). The new `rv32i_clint` sits at the same address
(`0x1F00_0000`) with the standard CLINT layout: `msip[h]` at `+4h`, `mtimecmp[h]` at
`+0x4000 + 8h`, `mtime` at `+0xBFF8`. The two harts' Wishbone ports go through an arbiter
(`rtl/wb_arb.sv`) to the CLINT and the rest of the IO. It passes a token round-robin, and only
the hart holding it may go, so neither hart's stall waits on what the other asks for in the same
cycle (wb_stall feeds every pipeline enable in the core); a hart that finds the bus idle without
the token waits one cycle for it.

## 42.5 Memory ordering and fences

Coherence is about one location. With two locations, hardware may let a hart's accesses be seen
out of order, and RISC-V's memory model (RVWMO) says which reorderings are allowed and how
`fence` forbids them. This design reorders only one thing: a store waits in the write buffer
while a later load to a different address reads the cache. Every `fence` waits until the write
buffer is empty and the store in flight has been taken, so after a `fence`, everything before it
has been seen by the other hart. AMOs and `sc` wait for that too before they start, so `.aq` and
`.rl` cost nothing extra. The message-passing code above needs `flag` written with release
ordering and read with acquire (smptest uses `__atomic_store_n(..., __ATOMIC_RELEASE)`, which
compiles to `fence rw,w; sw`).

## 42.6 Starting the second hart

Both harts come out of reset at the same address and run `fw/ddrboot.c`. Hart 1 reads `mhartid`
(now 1, from the new `HART_ID` parameter) and *parks*: it spins on its `msip` bit in the CLINT.
Hart 0 loads and checks the DDR2 image and jumps to it as before. The program decides when hart 1
may start, by setting hart 1's `msip`; hart 1 then clears it and jumps to the same entry point.
Programs written for one hart never set it, so they run unchanged.

For xv6, `kernel/entry.S` changes in two places: only hart 0 clears `.bss` (otherwise hart 1 could
wipe something hart 0 already wrote), and once it's clear hart 0 writes hart 1's `msip`. The rest
of xv6 already handled several CPUs; `NCPU` goes to 2. On the one-hart SoC the `msip[1]` address
isn't decoded and the write does nothing.

## 42.7 Proving coherence

Simulation runs the cases someone thought of. The fill-kill window in 42.2 is a few cycles wide
and needs a particular overlap of a miss and a write from the other side, exactly what directed
tests miss. So, like the MMU (guide 41's follow-up), it has a formal proof: `formal/coh.sby` in
the core repo.

The harness, `formal/rv32i_coh_formal.sv`, connects two real `rv32i_dcache`s (2 sets so the
solver can reach every state) to the real `rv32i_coh` and a memory model. The solver chooses every
load and store from each hart, to any word of a small address space, and memory's reply delay.
The harness picks one word, any word (a free constant), and keeps a copy of what memory holds
there. The checks:

- **coherence**: if a cache holds a valid line containing that word, its copy equals memory's
  value, or this hart's own store that hasn't reached memory yet. (Not during the one cycle
  between a write being taken and its snoop arriving.)
- **fills**: a load that misses returns memory's value.
- the lock really excludes the other hart's writes, read answers go to the hart that asked, and
  every write is snooped to the other hart only.

BMC from reset to 16 cycles finds any bug that shows up within 16 cycles. `coh_prove` goes
further with **k-induction**: if the checks held for 3 cycles in a row from *any* state, they
hold in the next. The first induction attempts failed on unreachable states (a write buffer with
two byte lanes set, a "miss" while the line was present...), and each failure became an
invariant the harness also proves, until the induction closed. Now the property holds at any
depth, in about 1.5 minutes.

A proof is only as good as its checks, so `formal/mutate.py` breaks the RTL on purpose, 9 ways
(no invalidate, no fill kill, fill kill checked a cycle late, a hart snooping its own writes, no
lock, the wrong hart getting a read answer...), and each must make the proof fail. All 9 do.

## 42.8 Try it

```sh
make smp-test          # fw/smptest.c on both harts: SIM PASS
make xv6-smp-test      # xv6 on both harts, the shell test of guide 41, then ^P per-CPU counts
make xv6-smp-run       # the same model on a pseudo-terminal, to type at the shell yourself
# in the core repo
cd ip/riscv-core/formal && sby -f coh.sby coh_prove
```

What `make smp-test` prints, and what each line shows:

| test | what it checks |
|---|---|
| `alive` | hart 1 left the boot loader when its `msip` was set |
| `mp` | message passing both ways, with the reader holding stale copies |
| `amoadd` | 2 x 2,000 `amoadd.w` on one counter: exactly 4,000 |
| `lrsc` | 2 x 2,000 `lr`/`sc` increments: exactly 4,000 |
| `mix` | one hart's `lr`/`sc` increments against the other's `amoadd.w` on the same word, with varying gaps, then the other way round: exactly 8,000 (each amo must kill the reservation; the line after it says how many `sc` failed, about 2,000) |
| `lock` | 2 x 2,000 plain increments of a pair of words under an `amoswap` spinlock: the pair never disagrees, ends at 4,000 |
| `bytes` | both harts increment their own bytes of one 16-byte line, 2,000 times |
| `ipi` | each hart interrupts the other through `msip` |
| `timer` | each hart's own `mtimecmp` fires at its own period |
| `code` | hart 0 rewrites a routine hart 1 already ran; hart 1 runs the new one |
| `speedup` | a checksum over 64 KiB: 325,484 cycles on one hart, 194,298 split over two (1.68x) |

Why not 2x? Both harts share one DDR2 port, and every store goes to memory: the checksum's misses
from both harts queue up in `rv32i_coh`.

xv6 on two harts reached the shell prompt in about 21 million cycles, and its `^P` dump after the
shell test showed both CPUs had run processes (282 and 606 scheduler switches in one run; the
split changes from run to run).

## 42.9 What it costs, and what's next

- The default build (`HARTS=1`) is unchanged: the core repo's `formal/equiv.sh` proves the
  default core and a caches + MMU + atomics + debug core logically identical to before, and its
  `make sys-test` cycle counts are identical.
- Not checked in Vivado (or on the board). The Wishbone arbiter's stall comes from its own
  flops (the token, busy) and the slave side's registered ack, not from the other hart's
  request (changed in review: the first version picked among both harts' strobes each cycle).
- Write-through means every store uses the DDR2 port. With more than two harts, or store-heavy
  code, MESI (write-back with ownership) would cut the traffic. A snoop filter would save the
  other caches' lookups.
- The accelerators that write DDR2 (the CNN accelerator's buffers, the graphics framebuffer) are
  not snooped: software must still treat their buffers as uncached or flush around them.
