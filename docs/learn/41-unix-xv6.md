# 41. A Unix on the CPU: privilege modes, virtual memory and xv6

Every program so far has run alone on the CPU, in machine mode, able to touch every address.
FreeRTOS (guide 33) shares the CPU between tasks, but the tasks share one address space and
trust each other: a wild pointer in one corrupts the others. A Unix-like system promises more.
Each process has **its own address space**, can't reach the kernel or other processes, and the
kernel takes the CPU back whenever it wants. That needs help from the hardware, and this guide
adds it to the core:

- **supervisor and user modes**, so the kernel and programs run with different rights
- **trap delegation**, so the kernel (S-mode) handles system calls and page faults itself
- **virtual memory**: RISC-V's Sv32 paging, with two TLBs and a hardware page-table walker
- the **A extension** (atomic instructions), which every multi-process kernel's locks use

Then it ports **xv6**, MIT's teaching Unix (fork, exec, pipes, a file system with a log, a
shell), from 64-bit RISC-V to this 32-bit core, and boots it from DDR2 in the simulation to a
shell prompt that answers `ls`, `cat README | grep xv6 | wc`, `mkdir`, `forktest`.

Files: core `rtl/rv32i_mmu.sv` (TLBs and walker, new), the `MMU`/`A_EXT` parts of
`rv32i_csr.sv`, `rv32i_control_unit.sv`, `rv32i_datapath.sv`, `rv32i_icache.sv`,
`docs/mmu.md` (the reference), `tests/sys/` (riscv-tests runner and `mmu.S`), `tb/tb_sys.cpp`.
SoC: `os/xv6/` (the port), `scripts/xv6_sim.py`, the `xv6*` targets in the `Makefile`.

## 41.1 What a kernel needs from the CPU

Three things, and the rest is software:

1. **A mode the program can't leave by itself.** User code runs in U-mode. Instructions that
   would let it take over (writing `satp`, the trap vector, the interrupt enables) are illegal
   there and trap. The only doors into the kernel are traps: `ecall`, a fault, an interrupt.
2. **Address translation the program can't change.** Every address user code uses is a
   *virtual* address, translated through page tables that only the kernel writes. A process
   can only reach memory the kernel mapped for it, and each page says whether user code may
   read, write or execute it.
3. **A timer interrupt.** Without one, a program in an endless loop keeps the CPU forever.
   The CLINT timer is already there (guide 24).

RISC-V has three levels: **M** (machine: firmware, everything allowed), **S** (supervisor: the
kernel) and **U** (user). M is the level the core always had. xv6 runs a few lines in M at boot
(`start.c`), drops to S with `mret`, and from then on M only forwards the timer.

## 41.2 Traps go to the kernel: delegation

Without help, every trap goes to M-mode. But a system call or a page fault is the kernel's
business, and bouncing through M would cost time and code. So M can **delegate**: a bit per
cause in `medeleg` (exceptions) and `mideleg` (interrupts). A delegated trap from S or U goes
straight to S: `sepc`, `scause`, `stval` get written, `sstatus.SPP` remembers whether it came
from U or S, and the pc goes to `stvec`. `sret` goes back.

S has its own copies of the M trap CSRs for this: `sstatus` (a view of `mstatus` with only the
S bits), `sie`/`sip` (views of `mie`/`mip` showing only the delegated bits), `stvec`, `sepc`,
`scause`, `stval`, `sscratch`. In the core these are mostly *views*: one `mstatus` register,
read and written through two masks, so the two never disagree.

A trap in M never goes down to S, whatever the delegation bits say. And an interrupt meant for
M is always taken when the hart is below M, even with `mstatus.MIE` off: the kernel can't
block the machine's interrupts.

## 41.3 Virtual memory: Sv32 page tables

Sv32 splits a 32-bit virtual address into a 10-bit index, another 10-bit index and a 12-bit
offset inside a 4 KiB page:

```
 31        22 21        12 11            0
 |  VPN[1]   |  VPN[0]   |    offset     |
```

`satp` holds the physical page number of the **root table**: 1024 entries of 4 bytes, one
page. Entry `VPN[1]` either *is* the answer (a leaf: a 4 MiB **megapage**) or points at a
second-level table, whose entry `VPN[0]` is the leaf for a 4 KiB page. Each entry (PTE):

```
 31                    10 9  8 7 6 5 4 3 2 1 0
 |  PPN (22 bits)       | rsw |D|A|G|U|X|W|R|V|
```

V says valid, R/W/X give the rights (all three 0 means "pointer to the next level"), U says
user code may use it, A and D say the page was accessed and written. With 22 PPN bits a PTE can
name 16 GB of physical memory; this SoC has 128 MB of DDR2.

A few rules matter for a kernel: S-mode can't touch U pages unless `sstatus.SUM` is set (so a
kernel bug can't follow a user pointer by accident; xv6 copies user data through its own
mapping instead), `MXR` lets loads read execute-only pages, and `MPRV` lets M-mode do loads and
stores as if it were in another mode.

**The A and D bits.** The spec lets hardware set them in the PTE, or lets it fault so the
kernel sets them (the "Svade" choice). Hardware updates mean the walker must *write* memory,
atomically, which is a whole extra path. This core faults: an access with A=0, or a store with
D=0, is a page fault. xv6 sets A and D in every PTE it makes (`mappages` in `vm.c`), so it
never sees one. Linux handles them too.

## 41.4 TLBs: remembering translations

Walking two tables on every access would mean two extra memory reads for each load. A **TLB**
(translation lookaside buffer) remembers recent translations. The core has two, one for fetch
(ITLB) and one for data (DTLB), 8 entries each, fully associative (any translation in any
entry, all compared at once). A megapage takes one entry. When the TLB misses, the **walker**
reads the PTEs and fills an entry.

When the kernel changes a page table, the TLB may still hold the old translation. The kernel
says so with `sfence.vma`, which empties both TLBs here (the spec allows flushing more than
asked). Writing `satp` (a new address space) flushes too. There are no ASIDs (address-space
tags that would let entries of several processes live together), so every context switch
starts with empty TLBs. For 8 entries that costs little.

## 41.5 Fitting it into a 5-stage pipeline

The core's rule since guide 24 is that **EX is the commit point**: a trap is decided in EX, and
nothing in MEM or WB can fault. Translation is a new way to fault, so it has to be decided by
EX too. And none of it may lengthen the paths the core already has.

**Fetch.** The ITLB is looked up in IF on the pc, and the answer (hit, fault, physical page) is
registered into the IF/ID register next to the instruction. The instruction cache is indexed
with the virtual address and tagged with the physical one. That works because its 256 sets of
16 bytes cover exactly 4 KiB: the index bits are inside the page offset, which translation
doesn't change. ID then decides a hit from flops, as before (guide 37). A TLB miss acts like a
cache miss: drop the instruction, refetch it, and meanwhile the walker fills the ITLB. A fetch
page fault becomes a trap that travels to EX like an illegal instruction.

**Loads and stores.** An untranslated access goes the old way. A translated one takes a small
state machine in EX that holds the pipeline: register the virtual address, look it up in the
DTLB and register the result, decide from those flops (trap now, walk, or go on). So a
translated load costs 2 extra cycles in EX on a TLB hit. That is slow next to a real CPU, which
looks up the TLB in parallel with the cache, but every decision comes from a register and the
TLB compare sits on no bus path.

**The walker** reads a PTE as an ordinary word load, through the data cache, on the port the
debugger already uses for its memory access (guide 36). Going through the cache matters: the
kernel builds page tables with stores, which may still sit dirty in the D-cache. A walker that
read DDR2 directly would see stale tables.

**Atomics.** `lr.w` reads and sets a reservation, `sc.w` stores only if the reservation still
holds. The AMOs (`amoadd.w`, `amoswap.w`, ...) read, compute and write in one instruction. On a
single in-order hart with nobody else writing memory, the read and write can't be split by
anyone, so the AMO is two micro-operations down the pipe: a read into rd, then the store of
`op(old, rs2)`. Once the read has started, interrupts wait. Any trap clears the reservation,
which makes a context switch safe without the kernel doing anything.

## 41.6 Porting xv6 to 32 bits

xv6-riscv is written for RV64 and Sv39 (three levels of 512 eight-byte PTEs), runs on qemu
with a virtio disk and a PLIC interrupt controller. The port starts from commit `fe940f4` (MIT
licence, `os/xv6/LICENSE`), the last version where M-mode forwards the timer (later ones use the
Sstc extension, which this core doesn't have). The unmodified import is one commit, the port
the next, so `git diff` between them shows every change. The main ones:

| part | change |
|---|---|
| `riscv.h` | Sv32: 10-bit indexes, 2 levels, `SATP_SV32`, `MAXVA` 0xFFFFF000 (the trampoline page sits at the top), `PTE_A`/`PTE_D` |
| `vm.c` | the walk is two levels of 1024 PTEs; `mappages` sets A and D |
| `trampoline.S`, `swtch.S`, `kernelvec.S` | `sd`/`ld` become `sw`/`lw`, every offset halves |
| `start.c` | the timer forward: `mtimecmp` is 64 bits, so `timervec` adds the interval in two halves with a carry |
| `memlayout.h` | the SoC's UART (0x1700_0000) and CLINT (0x1F00_0000); the kernel at 0x8010_0000 in DDR2 |
| `uart.c` | the SoC UART, polled; no PLIC, so the timer tick also drains the receive FIFO |
| `ramdisk.c`, `fsimg.S` | no disk: the file system image is linked into the kernel (`.incbin`) and read from memory |
| `exec.c`, `proc.c` | `fence.i` after loading a program: it was written as data through the D-cache |
| `kernel.ld`, `entry.S` | the DDR2 image header (guide 37) in front, `.bss` cleared by the kernel itself |

The tick is 2 ms (`TICK_US`) and physical memory 8 MB (`PHYS_MB`): enough for xv6's 16 processes,
and small enough for a fast simulation.

**How it boots.** The SoC's on-chip boot loader (`fw/ddrboot.c`, guide 37) checks the image header
at 0x8010_0000 and jumps to it in M-mode. `entry.S` sets a stack, `start.c` delegates all the
exceptions and S interrupts, sets up the timer, puts S in `mstatus.MPP` and `mret`s into
`main()`. The kernel turns paging on (`kvminithart`: `satp` gets the kernel's table, which maps
DDR2 one-to-one), starts the first process, and `init` starts `sh`.

## 41.7 Try it

```
make xv6-test      # build the port, boot it in the Verilator model, run 12 shell commands
make xv6-run       # the same model on a pseudo-terminal: type at the shell yourself
make -C ip/riscv-core sys-sim sys-test   # the core alone: riscv-tests and mmu.S
```

`xv6-test` needs about 80 seconds of wall time to reach the prompt (45 million cycles: 0.45 s
on a 100 MHz board), then types `ls`, a pipeline, `mkdir`, `echo > file`, `rm`, `forktest`,
`stressfs`, and checks every answer. The output looks like this:

```
xv6 kernel is booting

init: starting sh
$ echo hello from xv6
hello from xv6
$ cat README | grep xv6 | wc
5 54 319
$ forktest
fork test
fork test OK
```

## 41.8 How it was checked

- **riscv-tests**, the official ISA tests (pinned at a fixed commit and fetched by the script):
  the `p` environment for rv32ui/um/ua/mi/si, and the `v` environment, which runs each user test
  in U-mode under Sv32 with a tiny kernel that maps pages on demand. 140 tests, run with a fixed
  and a random memory latency (`SYS_ARGS=+rand`).
- **`tests/sys/mmu.S`**, 31 subtests for what riscv-tests leaves out: megapages, SUM, MXR,
  MPRV, A/D faults, U/S rules, `sfence.vma` (including the very next instruction fetched from a
  remapped page), a `satp` switch seen by the next load, LR/SC across a trap, atomics to IO,
  delegated interrupts, and the timing corners: the walker sharing the data bus with loads and
  stores, a `satp` write while a walk is still reading the old tables, an interrupt arriving
  during an AMO. `tests/sys/mutate.py` checks that 28 hand-made RTL bugs each fail it. (The
  first 19 subtests caught 10; an AI review wrote the other 18 bugs, found 13 of them slipped
  past, and added subtests 20-31 to catch them. Writing bugs on purpose is a cheap way to find
  out what a test really checks: see 12.7 on mutation testing.)
- **The old core is unchanged**: with `MMU=0 A_EXT=0` (the default) every existing test, the
  random dv regressions and the formal tasks pass as before.
- **xv6** itself is the biggest test: two address spaces per process, thousands of page faults
  avoided by A/D, fork copying page tables, every system call a delegated `ecall`.

## 41.9 What it costs

The MMU build is a different core: both caches, the TLBs, the walker, the S CSRs. From the
open-source flow (guide 31's Yosys estimate, not Vivado), the core with 256+256-set caches grows
from about 7.6 thousand to 9.2 thousand LUTs and from 3.8 thousand to 5.1 thousand flip-flops.

The slow part was **timing**. The default core's longest path is estimated at about 9.7 ns. The
MMU build's first version was 13.4 ns, and by the time it merged about **12.5 ns** (12.3 to 12.7
across synthesis runs): about 80 MHz, not 100. The walker's bus request, the TLB flush and the
translated access's checks all fed the pipeline's hold signal, which drives the enable of nearly
every register. Each was moved behind a flop (the walker is granted the bus a cycle later, the
flush lands a cycle after the `sfence.vma` retires and lookups miss meanwhile, the access's
verdict is registered).

A second pass (core `docs/mmu.md`, Cost) took it to **9.9 to 10.1 ns**, the same as the default
core, and the worst path is now the same one the default core has (a forwarded operand, the
jump target adder, the misaligned-target trap, the commit enables). Five more things left the
critical path, all by working something out a cycle earlier:

- the walker's bus slot chose the address the data bus decoded into timer / IO / cached, so the
  grant flop sat in front of a 16-bit compare on the way to the stall. The walker's slave is now
  decoded a cycle ahead, and the bus takes the decoded slave.
- "this load or store takes EX's multi-cycle path" was worked out in EX; it is now a flop loaded
  with the ID/EX register. EX's busy signal for that path is a flop too, set with each state
  change.
- the walker took the late flush into its kill flag, which the flush landing a cycle later
  already covers.
- the trap vector added the interrupt offset after choosing S or M, a choice that waits for the
  exception cause. Both get their offset first now.

None of it costs a cycle (the core's MMU tests finish in the same number of cycles as before, and
xv6 still reaches its prompt at about cycle 45.4 million), and a Yosys
equivalence check proves the default core logically unchanged. LUTs went up by about 500
(9.4 thousand), flip-flops by a handful. These are still estimates: the open-source place and
route (pessimistic, guide 31) moved from about 50 MHz to 56, level with the default core's 54-55, and Vivado has not seen any of it.

Address translation also has its own formal proof now (core `formal/mmu.sby`): one page, any
page, a page table that is anything at all, and the TLBs, walker and permission checks must
always agree with the Sv32 spec's walk of it, including across a flush that lands mid-walk.
k-induction makes that hold at any depth, not just to a bound, and 21 deliberately broken copies
of the MMU each fail it. The proof lets the bus take as long as it likes to answer the walker, as
a D-cache miss to DDR2 does.

A debugger writing `satp` while the hart is halted now flushes the TLBs too, and the core's
`make sys-dbg-test` checks it: the testbench plays debugger over JTAG, switches the page table
under a halted program, and the program's next load and call must land on the new pages.

## 41.10 Not done

- Vivado and the board: none of this has been built for the FPGA
- ASIDs, hardware A/D updates, a PLIC, the Sstc timer: xv6 doesn't need them
- a real disk: the file system lives in the kernel image, so writes are lost at reset
- translating in parallel with the cache lookup
- Linux: it needs more memory and drivers, and an SBI firmware layer in M-mode, but the core's
  side (S/U, Sv32, A, delegation) is what it asks for
