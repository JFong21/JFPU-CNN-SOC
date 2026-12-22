# 24. Interrupts and a timer: firmware that reacts instead of polling

Until now every program on this SoC has *polled*: to know whether a byte had arrived at the
UART, firmware read the status register, again and again, until it said yes. That works, but
the CPU can do nothing else while it waits, and if it is busy with something else (a
detector frame takes most of a second) it notices the event late or never.

An **interrupt** turns that round. The device raises a line; the CPU finishes the
instruction it is on, saves where it was, jumps to a *handler*, deals with the event, and
jumps back as if nothing happened. The main program never asks.

This guide explains how that works in general (the RISC-V "machine-mode trap" architecture),
then exactly how the RV32I core in `ip/riscv-core/` now does it in a 5-stage pipeline, the
timer that came with it, and the demo firmware `fw/irqdemo.c`. Read
[guide 5](05-rv32i-core.md) first if the pipeline stages are new to you.

## 24.1 Traps: one mechanism for everything unexpected

RISC-V uses one word, **trap**, for any transfer of control the program didn't write as a
jump. There are two kinds:

| kind | caused by | when | examples |
|---|---|---|---|
| **exception** | the instruction itself | always at that instruction | an illegal instruction, `ecall`, `ebreak` |
| **interrupt** | something outside the instruction stream | between any two instructions | a timer, a UART byte, another core |

Both are handled the same way, which is the elegant part: the hardware does a handful of
register updates, and software does the rest.

## 24.2 The registers involved (CSRs)

The state lives in **Control and Status Registers**, a separate 4096-entry address space read
and written with six special instructions (the *Zicsr* extension):

| instruction | does | typical use |
|---|---|---|
| `csrrw rd, csr, rs1` | rd = csr; csr = rs1 | swap |
| `csrrs rd, csr, rs1` | rd = csr; csr \|= rs1 | set bits (`csrr` is `csrrs rd, csr, x0`) |
| `csrrc rd, csr, rs1` | rd = csr; csr &= ~rs1 | clear bits |
| `csrrwi/csrrsi/csrrci` | the same with a 5-bit constant | `csrsi mstatus, 8` |

The ones that matter for traps:

| CSR | what it holds |
|---|---|
| `mtvec` | where to jump on a trap (the handler's address) |
| `mepc` | the pc of the instruction that was interrupted or that faulted |
| `mcause` | why: bit 31 = interrupt, low bits = which one |
| `mtval` | extra information: the bad instruction word, or the `ebreak`'s pc |
| `mstatus` | bit 3 `MIE` is the global interrupt switch; bit 7 `MPIE` remembers it during a trap |
| `mie` | one enable bit per interrupt source |
| `mip` | one pending bit per source (read-only here: they follow the wires) |
| `mscratch` | a spare register for the handler to park a pointer in |

Plus counters: `mcycle` (clocks) and `minstret` (instructions retired), 64 bits each. The
demo reads them to measure itself.

An interrupt is **taken** only when all three agree: `mstatus.MIE`, its bit in `mie`, and
its bit in `mip`. Firmware enables a source by setting the `mie` bit, then flips the global
switch.

## 24.3 What the hardware does on a trap, and on `mret`

On a trap, in one clock:

1. `mepc` = the pc of the instruction that did not run
2. `mcause`, `mtval` = why
3. `MPIE` = `MIE`, then `MIE` = 0 (so the handler isn't interrupted again straight away)
4. pc = `mtvec`

The handler ends with **`mret`**, which undoes it: pc = `mepc`, `MIE` = `MPIE`.

Everything else (saving registers, figuring out the source, telling the device "got it") is
the handler's job. For an exception the handler usually adds 4 to `mepc`, or `mret` would
re-run the faulting instruction forever. For an interrupt it doesn't: the interrupted
instruction never ran, so re-running it is exactly right.

`mtvec` has a *vectored* mode (bit 0 = 1): interrupts then go to `BASE + 4 * cause`, so each
source gets its own entry and the handler skips the "which one was it?" step. The core
supports both; the demo uses the plain direct mode.

## 24.4 Where in a pipeline do you take a trap?

This is the real design question, and it's worth thinking through before reading the answer.

A 5-stage pipeline has up to five instructions in flight. A trap has to pick one instruction
`I` such that **everything older than `I` completes and nothing from `I` or younger has any
effect**. That is called a *precise* trap, and it's what makes `mret` able to resume.

In this core, once an instruction reaches **EX** nothing can stop it: MEM and WB never stall,
and loads and stores never fault. So EX is the *commit point*. If the trap decision is made
in EX:

- the instructions in MEM and WB are older, and they finish normally;
- the one in EX is `I`: its register write and memory access are cancelled on the way into
  the EX/MEM register (`RegWrite`, `MemRead`, `MemWrite` and `valid` are ANDed with `!trap`);
- the ones in IF/ID and ID/EX are younger: they're flushed, exactly as after a taken branch.

That last point is why it was cheap to add. The pipeline **already** knew how to redirect the
pc and throw away two younger instructions: that's what a taken branch does. A trap is
treated as one more kind of redirect:

```systemverilog
// rtl/rv32i_datapath.sv (core)
assign irq_take  = ex_v && irq_pending;
assign exc_take  = ex_v && id_ex_q.Trap && !irq_pending;
assign trap      = irq_take || exc_take;
assign mret_take = ex_v && id_ex_q.Mret && !irq_pending;

assign sys_redirect        = trap || mret_take;
assign redirect_any        = sys_redirect || redirect_taken;   // the branch decision
assign redirect_any_target = sys_redirect ? sys_target : redirect_target;
```

The CSR instructions also read and write their CSR in EX, for the same reason: it's the
last point where the instruction can still be cancelled, and the first point where it can't
be cancelled by anything *else*.

Exceptions are discovered in ID (the decoder sees an illegal word or an `ecall`) but only
*taken* in EX, carried there by two new fields in the ID/EX register (`Trap`, `TrapCause`).
That way a faulting instruction in the shadow of a taken branch is flushed with it and never
traps, which is what the program meant.

## 24.5 Keeping it off the critical path

The core closed 100 MHz on the Nexys A7 before this change (re-check `timing.rpt` after the
next Vivado build), and its slowest path is already the branch:
compare two registers, decide taken, redirect the pc. Adding interrupt logic in series with
that would cost timing.

The trick is that `irq_pending` = `mstatus.MIE & mie & mip` is built only from flip-flops
(the CSRs, and pending bits that are themselves registered). It is ready at the very start of
the cycle. The only late signal is still the branch decision, and the trap merely gets ORed
with it at the end. Nothing new sits between a register and the branch compare.

An interrupt is taken on the next **valid** instruction in EX. A bubble (from a load-use
stall or a flush) has no pc to return to, so the core waits for the next real instruction:
one cycle after a stall, up to two after a taken branch flushed the two behind it.
And an interrupt beats an exception on the same instruction: the exception isn't lost, it
happens again when `mret` re-runs that instruction.

## 24.6 The timer

An interrupt needs a source, and the most useful one is time. The core now has a small
**CLINT**-style timer (the layout the RISC-V world standardised on), `rtl/rv32i_timer.sv`,
at `0x1F00_0000`:

| address | register |
|---|---|
| `+0x0000` | `msip`: write 1 to interrupt yourself (software interrupt) |
| `+0x4000/4004` | `mtimecmp`, 64 bits, resets to all ones |
| `+0xBFF8/BFFC` | `mtime`, 64 bits, counts up |

The timer interrupt is pending whenever `mtime >= mtimecmp`. A handler clears it by moving
`mtimecmp` into the future. `soc_top.sv` sets `TIMER_DIV = CLK_HZ / 1_000_000`, so on this SoC
`mtime` counts **microseconds** whatever the clock. Firmware asks for "an interrupt in 100 µs"
like this (`fw/irq.h`):

```c
static inline void timer_at(uint64_t t) {
    MTIMECMP_HI = 0xFFFFFFFFu;        // first push it out of reach,
    MTIMECMP_LO = (uint32_t)t;        // so this half-written value
    MTIMECMP_HI = (uint32_t)(t >> 32);//   can't fire early
}
```

Two 32-bit writes can't update a 64-bit register at once. Without the first line there's a
moment where `mtimecmp` holds the new low word and the old high word, which may be in the
past, and the interrupt fires spuriously. Reading `mtime` has the mirror problem (the low word
can wrap between the two reads), which `mtime_now()` solves by reading the high word twice.

## 24.7 Level, not edge: when must the line drop?

The external interrupt input `irq_ext_i` is *level-sensitive*: the core takes an interrupt
whenever it is high and enabled. The device keeps it high until software acknowledges it.

Here is the trap that's easy to fall into. Code acknowledges the device (a store or a read
that should drop the line) and turns interrupts on in the very next instruction:
`sw ack; csrsi mstatus, 8`. The store is taken at the end of its MEM cycle, while the `csrsi`
is in EX, so the instruction after the `csrsi` reaches EX **one cycle** later with interrupts
on. If the line fell one cycle late, that instruction would see it still high and the core
would take an interrupt for nothing. (A handler's `mret` right behind the acknowledgement is
more forgiving: the instruction it returns to needs three cycles to come back through IF and
ID, so a late line has fallen by then. The AI review of this design caught that the first
draft of the docs gave `mret` as the reason, and showed which sequence really breaks by
making the testbench's line a cycle late.)

So the rule, written into the core's integration notes: the line must come straight from
flops and fall on the **same clock edge** that takes the acknowledging access. On this SoC
it's `irq = RX_IE && !rx_empty || ...` in `rtl/uart.sv` (guide 25 added the enables), and
`rx_empty` is a comparison of the FIFO's pointer flops, which move on exactly that edge. The core's own timer follows the same rule:
its pending bit is computed from the values `mtime` and `mtimecmp` are *about to* have, so the
write that moves `mtimecmp` clears it in the same cycle.

## 24.8 Writing a handler in C

gcc can write the save/restore for you:

```c
__attribute__((interrupt("machine"), aligned(4)))
static void trap_handler(void) {
    uint32_t cause = csr_read(mcause);
    if (cause & MCAUSE_IRQ) {
        switch (cause & 0xF) {
        case IRQ_TIMER: ticks++; next_tick += TICK_US; timer_at(next_tick); break;
        case IRQ_EXT:   while (UART_STATUS & UART_RX_VALID) { /* UART_DATA into the ring */ } break;
        case IRQ_SOFT:  soft_hits++; MSIP = 0; break;
        }
    } else {
        ...                                         // ecall, illegal instruction
        csr_write(mepc, csr_read(mepc) + 4);        // step over it
    }
}
```

`interrupt("machine")` tells gcc to save every register the function touches (an ordinary
function may trash the caller-saved ones, but an interrupt has no caller that expected it)
and to end with `mret` instead of `ret`. `aligned(4)` is because `mtvec`'s low two bits are
the mode, not address. Each handler acknowledges its source *inside* the handler, before
`mret`, for the reason in 24.7.

Variables shared between the handler and the main loop are `volatile`, so the compiler
re-reads them each time instead of keeping a stale copy in a register. The UART data goes
into a ring buffer: the handler only writes `rx_head`, the main loop only writes `rx_tail`, so
neither needs to turn interrupts off to stay consistent. When the ring is full the handler
drops the byte and counts it, rather than overwrite bytes the main loop hasn't read.

Two more traps the AI review of the demo found. First, the CSR macros in `fw/irq.h` tell gcc
`"memory"`, or it could move ordinary loads and stores across `irq_disable()`/`irq_enable()`
and out of the section they were meant to protect. Second, the demo's "work while the timer
ticks" loop originally called a pure function with the same argument each time; gcc
noticed, called it once, and the loop became an empty spin that tested nothing.
`__attribute__((noipa))` stops that.

Firmware that uses CSR instructions is built with `-march=rv32i_zicsr` (`fw/Makefile`).

## 24.9 The demo: `fw/irqdemo.c`

```sh
make run PROG=irqdemo
```

It checks, in order:

1. two `ecall`s and one illegal instruction (`mul`, since there's no M extension) trap,
   with the right `mcause` and `mtval`, and the program carries on;
2. writing `msip` interrupts the program once;
3. a 100 µs timer tick runs **while** a checksum loop runs until at least ten ticks have
   passed (the loop only looks between whole checksums, so it sees 12), and the checksum
   still comes out right every time. The run prints
   `timer ok: 12 ticks in 1209 us, 120802 cycles, 72616 instructions`:
   1209 µs at 100 MHz is 120,900 cycles, so the measurement agrees with itself;
4. "interrupts!" sent out of the UART comes back through the testbench loopback and is
   received entirely by the interrupt handler;
5. a software interrupt that is pending but disabled shows in `mip` and is *not* taken.

On the board it then keeps going: the 7-segment display counts seconds from the tick, LED 0
blinks, and anything typed at the UART is echoed. The main loop never polls the UART; it only
looks at the ring buffer the interrupt filled.

## 24.10 How it was verified

New behaviour that only shows up when two things happen at once ("an interrupt arrives during
a load-use stall, one cycle after a taken branch") is exactly what directed tests miss. It was
checked three ways:

- **Directed tests** in the core: `tests/asm/csr.S`, `trap.S`, `irq.S` (94 checks), in both
  the C++ firmware sim and cocotb `FirmwareTest`.
- **Random programs against a reference model.** The core's Python ISS (`dv/tb/iss.py`) now
  models every CSR and trap. Random programs install a handler and throw in CSR ops, illegal
  words, `ecall`/`ebreak`/`mret`, timer writes, and the testbench raises the external
  interrupt at random. Whenever the core takes an interrupt, the scoreboard notes how many
  instructions had retired, and makes the ISS take the same interrupt at the same point; then
  every later register write and store must still match. New coverage bins (`trap:*`,
  `csr:*`, `illegal:*`, `mret:*`, `timer:*`, and 18 `pipe:trap:*` pipeline situations such as
  `irq_during_stall`, `irq_beats_redirect`, `irq_kills_store`) make sure each case was seen.
- **A clock for the reference model.** Some values depend on *when* an instruction runs:
  `mcycle`, `time`, `mip`, a load from the timer. The first version of the scoreboard simply
  accepted whatever the core returned for those, and an AI review showed what that cost: four
  deliberate bugs (MTIP and MSIP swapped in `mip`, wrong interrupt priority, `mcycle` writes
  dropped, `time` off by a constant) all passed 150 random programs. The fix gives the ISS a
  clock. The testbench records the cycle each instruction was in EX and runs its own
  cycle-accurate timer model, fed by the stores the core makes. Now those reads are
  predicted exactly, each interrupt must be the highest-priority one due in its cycle, and
  an instruction that runs while an interrupt is due is an error. The same four bugs, plus a
  timer that compares with `>` instead of `>=`, now fail.
- **Formal.** The core's RVFI harness ([guide 15](15-formal.md), 15.11) gained a shadow copy of
  the CSRs written from the *spec*, and 12 assertions: an interrupt that's enabled is never
  missed, every trap lands at the right vector with the right `mepc`/`mcause`/`mtval`, `mret`
  returns to `mepc`, every illegal word traps, CSR reads return the shadow's value. Each of 12
  hand-made bugs (mutants) is caught. These tasks use ABC's `bmc3` engine, which reached depth
  16 in minutes where the SMT solver was still at step 11 after 15 minutes.

The bugs found on the way were in the *testbench*, which is typical: an interrupt landing on
an `mret` overwrote `mepc` and made the random program loop; a pending timer fired in the
parking loop after the test ended. And one real pipeline subtlety (24.9 step 5): a store to
`msip` only lands at the end of MEM, so a `csrr mip` right behind it still sees the old value.
That's correct behaviour, but the firmware needs a `nop` between them.

## 24.11 What's not here (yet)

- **Misaligned loads, stores and jump targets don't trap**; loads and stores drop the low
  address bits as before, and a `jalr` to an address with bit 1 set fetches the aligned word.
  A compiler never produces the last one without compressed instructions.
- **No wait states**: MEM can't stall, which is why EX could be the commit point. A slow
  memory would need MEM-stage stalls, and then the commit point would have to move.
- **One external line, no PLIC**: several devices are ORed into `irq_ext_i` and the
  handler asks each. [Guide 25](25-interrupt-driven-uart.md) does exactly that for the
  drone's MAVLink port.
- **`wfi` is a nop.** A low-power version would stop fetching until an interrupt arrives.

## Try it

1. Change `TICK_US` in `fw/irqdemo.c` to 10 and rerun. How much do the `cycles` per tick
   go up relative to the `instructions`? That's the handler's cost.
2. Remove the first line of `timer_at` and think about which `next_tick` values could now
   fire early.
3. Switch the demo to vectored mode: put a table of `j` instructions at an aligned address,
   set `mtvec = table | 1`, and give each source its own small handler.
4. In the core, read `ip/riscv-core/dv/tb/rvgen.py`'s `trap_setup` to see how a random
   program can survive an interrupt arriving *on* an `mret`.
