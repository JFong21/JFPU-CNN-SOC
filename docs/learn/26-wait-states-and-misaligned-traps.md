# 26. Bus wait states and misaligned-access traps

Until now the core had two shortcuts that every other guide had to work around:

- **It could not wait for the bus.** A load or store had exactly one cycle to be acked, so every
  peripheral was built to ack the next cycle, and the detector build's memories, whose read
  data is registered, returned the word the *previous* read had addressed. Firmware read every
  word twice (`rd32()` in `fw/detect.c`).
- **It ignored misaligned addresses.** `lw` from `0x...02` quietly read the aligned word at
  `0x...00`; a jump to an address with bit 1 set ran whatever was at the aligned address.

Both are gone. This guide shows how each was added to a 5-stage pipeline, and how the change
was checked. The core's own `docs/interrupts.md` has the full contract; this is the tour.

## 26.1 What a wait state is

On a Wishbone B4 pipelined bus a master raises `stb` for one cycle to make a request, and the
slave answers with `ack` some cycles later. The slave can also hold `stall`, meaning "I can't
take a request this cycle, keep it up". So a slave has two ways to take its time:

```
          request      ack after 1 cycle            ack after 2 cycles (one wait state)
clk     _/^\_/^\_/^\_       _/^\_/^\_/^\_                _/^\_/^\_/^\_/^\_
stb     _/^^^\_______       _/^^^\_______                _/^^^\___________
ack     _____/^^^\___       _____/^^^\___                _________/^^^\___
```

The act buffers in the BIG build register their read data (the BRAMs are spread over a nearly
full chip, so the path from BRAM to CPU is long). Their data is ready one cycle later than a
plain BRAM's. Now they simply say so: a read is acked on the second cycle (`act_buf.sv`):

```systemverilog
ack  <= (stb && (we || !RD_REG)) || rd_q;   // writes and the small build: next cycle
rd_q <= stb && !we && RD_REG;               // a BIG read: one cycle later
```

The weight buffer and bias RAM (`accel_top.sv`) and video_eth's three RAMs do the same.
Writes still take one cycle: the data goes in at the request.

## 26.2 Freezing a pipeline

The core has to wait in MEM until the ack arrives. The simplest correct way to wait is to
**freeze the whole pipeline**: nothing moves, nothing commits, until the access finishes.

`rv32i_dbus.sv` computes one signal:

```systemverilog
wb_wait  = io_out && !wb_ack_i;   // a request went out and its ack hasn't come back
mem_wait = stb && wb_stall_i;     // the slave refuses the request this cycle
stall    = wb_wait || mem_wait;
```

and every stage reacts to it:

| where | while `stall` is high |
|---|---|
| PC, IF/ID | hold (their enables get `!mem_stall`) |
| ID/EX | hold (`id_ex_en`), and no bubble is inserted |
| EX | **commits nothing**: no trap, no CSR write, no mret, no retire (`ex_go = ex_v && !mem_stall`) |
| EX/MEM, MEM/WB | hold (their new `en` input) |
| register file | no write (`we = RegWrite && !mem_stall`): WB writes once, when the stall ends |
| the bus | `stb` drops after the first cycle (one request per access); `cyc` stays up |

Why must EX commit nothing? Because EX is this core's commit point (guide 24): a CSR write or
a trap happens there, once. If EX "committed" every cycle of a 3-cycle wait, `csrrw` would
write three times and a counter read would count three. One of the DV mutants below was
exactly that bug, and it took a targeted program to catch it.

Two subtle spots:

- **A load in WB while a later access waits in MEM.** WB's data comes off the bus (or the RAM)
  *this* cycle. When the pipeline freezes, the bus moves on, but WB still needs its word when
  the stall ends. `rv32i_dbus.sv` keeps a copy (`held_d`) taken on the first stalled cycle.
- **The timer is inside the core.** A store to `mtimecmp` while the pipeline is frozen must
  happen once, so the timer's select is gated with `!wb_wait`.

Freezing costs a cycle per wait state, even for instructions that don't touch memory. A fancier
core would let independent work continue (a store buffer, non-blocking loads), at the price of
far harder verification. For a microcontroller, freezing is what everybody does.

## 26.3 Misaligned-access traps

RISC-V lets a core either handle a misaligned access in hardware or trap. Trapping is the
small option:

| what | cause (`mcause`) | `mtval` |
|---|---|---|
| `lh`/`lhu` at an odd address, `lw` not at a multiple of 4 | 4 (load address misaligned) | the address |
| `sh`/`sw` likewise | 6 (store address misaligned) | the address |
| `jal`, `jalr` or a **taken** branch to an address with bit 1 set | 0 (instruction address misaligned) | the target |

The address is known in EX, so the trap is taken in EX like every other one, and the access
never reaches the bus (a misaligned store writes nothing). Only the low 2 bits of the address
matter, so the check adds `op_a[1:0] + imm[1:0]` itself instead of waiting for the ALU's full
32-bit sum, which keeps it off the long carry chain.

The branch rule has a catch: a branch to a misaligned target that is *not taken* must not trap.
So the branch case can't be decided before the comparison, which is already the core's critical
path (guide 24). The design keeps it off that path: a taken branch already redirects the fetch,
and a misaligned taken branch only changes *where* the redirect goes (the trap vector instead of
the target).

## 26.4 How it was checked

- **Unit testbenches** (`tb/tb_rv32i_dbus.cpp` and friends): the bus unit against a model with
  random `stall_i` and late acks, the frozen pipeline registers, the hazard unit with `mem_stall`.
- **A directed program** (`tests/asm/misalign.S`): 41 checks, every misaligned load, store, jump
  and branch, their aligned neighbours, a not-taken branch to a bad target, a store that must
  not land.
- **Random programs against the ISS** (`dv/`): the testbench's Wishbone slave now picks a wait
  profile per run (none / light / heavy: random `stall_i`, acks up to 8 cycles late), and the
  random program generator aims bad offsets at RAM, IO and the timer. 24 new pipeline events
  (`wait:*`, `trap:misalign_*`) are coverage bins, e.g. a wait while an interrupt is due, a
  timer load held in WB across a wait.
- **Formal** (`formal/isa.sby`): the trap checks now expect the misaligned causes and `mtval`,
  and eight `stall_*` tasks let the solver hold the bus for any number of cycles whenever MEM
  has a load or store; every instruction check must still hold.
- **Mutants**: 10 new formal mutants (a half-word check removed, a branch that traps even when
  not taken, the frozen ID/EX that runs anyway, EX committing during a stall, ...) and 10 DV
  ones. Two DV mutants (a CSR write repeated during a wait, a timer store repeated) first
  slipped through and needed new stimulus: random programs now write `mcycle` and `mtime` right
  behind an IO access. One still passes and is harmless: letting the register file write on
  every frozen cycle rewrites the same value, and nothing can read it until the stall ends.

On the SoC side `rtl/wb_checker.sv` now checks the new contract (one request at a time, every
request acked within 2 cycles), and the BIG build's bus tests (`dv/tests/test_fabric_big.py`,
`test_accel_big.py`, `test_video_eth.py`) check each access is acked after exactly the cycles
it should take, while the address lines wander during the wait the way the core's do.

## 26.5 Not checked yet: timing

The new path runs from a slave's `ack` flop, through the bus mux, into the core's `stall`, and
from there to the enable of every pipeline register and (with `IMEM_SYNC`) the instruction
BRAM's address. That is a long, high-fanout path. **Whether the SoC still meets 100 MHz has not
been checked**: there was no Vivado run for this change. If it fails, the usual fix is to
register the ack in the bus unit (costing one more cycle on every slow access), or to give the
BIG memories' acks an earlier source.

**Update (guide 34):** the open-source estimate (guide 31) measured this path at about 11 ns.
It is now gone without costing a cycle: every access's latency is fixed by its address, so
`soc_bus` registers the ack itself on the request, and the formal bus proof checks the slaves
agree.
