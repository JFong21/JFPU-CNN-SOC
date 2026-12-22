# 28. Hardware multiply and divide

Until now the core had no multiply instruction. RISC-V splits the ISA into a small base
(RV32I) and optional extensions, and the core implemented only the base. `a * b` in C became
a call to libgcc's `__mulsi3`, a shift-and-add loop of 30 to 100+ instructions, and `a / b`
a shift-and-subtract loop. The firmware worked around it everywhere: `putdec` subtracts powers
of ten, `copy_image` adds 784 in a loop, `swbase.c` has its own 7-bit multiply loop.

The core now has the **M extension**, eight instructions, all R-type (two source registers,
one destination) with `funct7 = 0000001`:

| instruction | result |
|---|---|
| `mul rd, a, b` | low 32 bits of `a * b` (the same for signed and unsigned) |
| `mulh` | high 32 bits of the 64-bit product, `a` and `b` signed |
| `mulhsu` | high 32 bits, `a` signed, `b` unsigned |
| `mulhu` | high 32 bits, both unsigned |
| `div` / `divu` | quotient, signed / unsigned, rounded toward zero |
| `rem` / `remu` | remainder, with the sign of the dividend |

Two cases are defined instead of trapping: divide by zero gives a quotient of all ones and a
remainder equal to the dividend, and `INT_MIN / -1` (whose true answer, 2^31, doesn't fit)
gives `INT_MIN` with remainder 0. That way a divide never needs an exception handler, and C
can check for zero itself if it cares.

The firmware is now built with `-march=rv32im_zicsr` (`fw/Makefile`), and gcc emits these
instructions for `*`, `/` and `%`. The core's design notes are in its `docs/m_extension.md`;
this is the tour.

## 28.1 How fast

`fw/swbase.c` computes the whole digit network on the CPU, no accelerator. It stays built for
rv32i (its multiplies are a hand-tuned shift-and-add loop over the int8 weight's 7 bits).
`swbase_m` is the same file built for rv32im with a plain `*`, so every multiply is one `mul`:

| layer | `swbase` (rv32i) | `swbase_m` (rv32im) | speedup |
|---|---|---|---|
| conv1 | 6,718,781 | 1,724,067 | 3.9x |
| conv2 | 13,047,645 | 3,709,469 | 3.5x |
| fc | 300,910 | 90,707 | 3.3x |
| whole image | 20,133,520 | 5,590,269 | 3.6x |

(`make run PROG=swbase` and `make run PROG=swbase_m`, cycles from the first image.) The
accelerator still does the same image in about 74,000 cycles, 75 times faster than even
this: the point of the accelerator is the 64 multipliers working at once, not one fast one.

## 28.2 Multiplying 32 x 32 bits on an FPGA

A product of two 32-bit numbers is 64 bits. An Artix-7 has hard multiplier blocks, the
DSP48E1, each a 25 x 18 signed multiplier. A 33 x 33 multiply (33 bits so one circuit can do
signed and unsigned: the operand is extended with a sign bit, or a 0, depending on the op)
doesn't fit one, so the core splits each operand into a low 16-bit and a high 17-bit half:

```
a = aH * 2^16 + aL        aL: bits 15..0, unsigned (0..65535)
b = bH * 2^16 + bL        aH: bits 32..16, signed (17 bits, carries the sign)

a * b = aH*bH * 2^32  +  (aH*bL + aL*bH) * 2^16  +  aL*bL
```

Four partial products, each at most 17 x 17 signed, so each fits one DSP. They are added up
over two more cycles. The whole multiply takes 4 cycles after the instruction reaches EX:

```
cycle  S     a_q, b_q <- the operands           (fabric flops: they have a reset)
       S+1   ll, lh, hl, hh <- the four products (the DSPs' multiplier registers)
       S+2   mid <- lh + hl
       S+3   result <- low or high word of ll + (mid << 16) + (hh << 32)
```

Why not one cycle? A 32 x 32 multiply out of four DSPs plus the adds is easily 12-15 ns of
logic, and the core wants 100 MHz (10 ns). Registers between the steps keep each step short,
and the DSP48 has those registers built in, so they cost nothing.

## 28.3 Dividing, one bit a cycle

Division has no hardware block; it is the long division you learned at school, in binary.
At each step, bring down the next bit of the dividend; if the divisor fits into what you have,
subtract it and write a 1 in the quotient, otherwise write a 0:

```
   13 / 3 in 4 bits:  dividend 1101, divisor 11

   rem 0001  (brought down 1)   0001 < 0011   q = 0
   rem 0011  (brought down 1)   0011 >= 0011  q = 01,   rem = 0000
   rem 0000  (brought down 0)   0000 < 0011   q = 010
   rem 0001  (brought down 1)   0001 < 0011   q = 0100 = 4, remainder 1
```

The core does exactly this for 32 bits: 32 steps, each a 33-bit subtract and a choice, one
step per cycle. That is called *restoring division*. Signed division runs on the magnitudes
(`|a| / |b|`) and fixes the signs at the end: the quotient is negative if the signs differ,
the remainder takes the dividend's sign. With a cycle to latch the operands, one for the
magnitudes and one for the fix-up, a divide takes 35 cycles. Faster dividers exist (two or
four bits a cycle, or SRT division in big CPUs), at the cost of more logic.

## 28.4 Stalling part of the pipeline

The unit sits in EX, next to the ALU. A multiply needs 4 cycles there, a divide 35, and the
pipeline has to wait. Guide 26 froze the whole pipeline for a bus wait. Here that would be
wrong: the instructions *ahead* of the multiply, in MEM and WB, have nothing to do with it and
should finish. So:

```
          IF      ID      EX                 MEM        WB
         held    held    mul (busy)      bubble     older instr finishes
```

- PC, IF/ID and ID/EX hold, the same way a load-use stall holds them.
- EX sends a *bubble* into EX/MEM every cycle (nothing valid, nothing written).
- MEM and WB move as usual and drain.

One catch: the multiply's operands may have been *forwarded* from MEM or WB when it entered
EX. Once those instructions drain, the forwarding mux goes back to the register value read in
ID, which is stale. So the unit copies its operands into its own registers the first cycle
(`a_q`, `b_q`) and never looks at the mux again. The formal check had to learn the same
thing (section 28.6).

The signal that stalls everything, `busy`, comes straight from flops ("EX holds an M
instruction" from the ID/EX register, "the result is in" from the unit). It's known at the
very start of the cycle, so it adds nothing to the long paths the core already has.

## 28.5 Interrupts during a divide

An interrupt can come due while a divide grinds through its 35 cycles. The core lets the
divide finish, then takes the interrupt *on* the divide: `mepc` points at it, it is thrown
away, and after `mret` it runs again from the start. That wastes up to 35 cycles but keeps the
rule from guide 24: traps happen in EX, decided by flops. The alternative (abandon the divide
the moment the interrupt arrives) is a little faster to respond and a little more logic.

## 28.6 How it was checked

- **The unit alone** (`tb/tb_rv32i_mdu.cpp` in the core): every op on 21 corner operands
  crossed (0, 1, -1, INT_MIN, INT_MAX, the 16-bit split points...), then 40,000 random ones,
  against a C model written from the spec. It also checks the exact latency, that operands
  changing after the start don't matter, and back-to-back instructions.
- **Programs** (`tests/asm/muldiv.S`): forwarding into and out of an M instruction, a load
  right before it, a branch on its result, one killed by a taken branch, an interrupt in the
  middle of a chain of divides, and the cycle counts read from `mcycle`.
- **Random programs** (`dv/`): the testbench's reference model (the ISS) learned the M
  instructions, the program generator puts them everywhere, and coverage now has bins for
  every op's corner operands, divide by zero, overflow, and 19 pipeline events read off the
  RTL (an interrupt waiting for a divide, a bus wait just before one starts, a result
  forwarded on, ...). Two of those must never happen (EX committing, or anything redirecting, while
  the unit is busy).
- **Formal** (`formal/` in the core): proving a 32-bit multiplier correct is hopeless for an
  SMT solver (guide 15: never ask one to compare two multipliers). So the formal run builds
  the unit with `RV32I_MDU_ALTOPS`, which swaps the arithmetic for something cheap, like
  `a ^ constant` for `mul`, and the property checker computes the same stand-in. Everything
  *around* the arithmetic is then proved: the stall, the operands, forwarding, flushes and
  interrupts, for every instruction sequence up to the depth. This is what riscv-formal, the
  standard RISC-V formal suite, does too. The arithmetic itself is left to simulation, which
  is good at it. One change was needed in the property checker itself: it recorded each
  instruction's operands from the forwarding mux as the instruction left EX, which for an M
  instruction is stale by then, so for those it now records the operands the unit latched.

## 28.7 What it costs

On paper: 4 DSP48E1s for the multiplier, and a few hundred LUTs and flops for the divider and
the control. The longest new path is the 64-bit three-input add in the multiply's last step.
**Not yet measured in Vivado.** The next board build's `timing.rpt` and utilization report
will say (guide 11).

## 28.8 Try it

```sh
make run PROG=swbase       # no hardware multiply: ~20.1M cycles an image
make run PROG=swbase_m     # with it: ~5.6M
```

In the core repo: `make sim MODULE=rv32i_mdu` (the unit), `make fwsim TEST=muldiv`, and
`riscv64-unknown-elf-objdump -d tests/build/muldiv_m.elf | grep -E 'mul|div|rem'` to see what gcc
emitted.
