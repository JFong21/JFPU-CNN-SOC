# 54. A vector unit: the RISC-V V extension on the core

Guide 38 made the CPU four times faster at int8 neural-network arithmetic with three custom
instructions. They work, but only this firmware knows them: no compiler emits `nn.mac`, every
use is a hand-written macro, and code written for them runs nowhere else. RISC-V has a
**standard** answer to "do the same operation on many numbers at once": the vector extension,
ratified as version 1.0 in 2021. gcc and clang both generate it, Linux and the RTOSes know its
state, and the same binary runs on any core that has it, whatever its hardware width.

This guide adds a vector unit to the core: the extension's embedded integer profile, **Zve32x**,
in full. Then it checks it against the official reference simulator and an existing test
suite, makes sure a fault or an interrupt in the middle of a 128-element load comes out right,
and measures it on the MNIST network against the scalar core, `nn.mac` and the accelerator.

Files: core `rtl/rv32i_vec.sv` (the unit, new), `rtl/rv32i_vlane.sv` (one lane, new), the
`V_EXT` parts of `rv32i_datapath.sv`, `rv32i_control_unit.sv`, `rv32i_csr.sv`, `sw/crt0.S`,
`docs/vector.md` (the reference), `tests/vec/` (vtrap.S, vrand.py, autovec.c and their
scripts), `make sys-vtest`. SoC: `V_EXT`/`VLANES` in `rtl/soc_top.sv`, `fw/swvec.c`,
`make vec-test`.

## 54.1 Vectors, the RISC-V way

Older SIMD designs (Arm NEON, x86 SSE/AVX) bake the register width into the instruction set:
an SSE instruction works on exactly 128 bits, and when AVX doubled the width, every program had
to be rewritten or recompiled to use it. RISC-V vectors are **length-agnostic**. A program asks
for the number of elements it still has to do, and the hardware answers how many it will take
this time:

```
loop: vsetvli t0, a2, e32, m1, ta, ma   # "I have a2 32-bit elements; how many can you do?" -> t0
      vle32.v v8, (a0)                  # load t0 elements
      vadd.vx v8, v8, a3                # add a scalar to each
      vse32.v v8, (a1)                  # store t0 elements
      sub a2, a2, t0; sll t1, t0, 2; add a0, a0, t1; add a1, a1, t1
      bnez a2, loop
```

The same loop runs on a core with 128-bit registers (VLEN = 128, 4 elements a pass) and one
with 1024-bit registers (32 a pass), and the last pass handles the leftover elements with no
special code. That is the first idea worth stealing.

The second is **register grouping** (LMUL). `m1` above means one register per operand; `m8`
means a group of eight registers acts as one long vector (32 elements of 32 bits on this core).
Bigger groups mean fewer instructions for the same work, at the cost of fewer distinct
registers (4 groups of 8 instead of 32). The element width (SEW: 8, 16 or 32 bits) is set the
same way, by `vsetvli`, so `vadd.vv` is one instruction for every width.

The third is **masks**: `v0` can hold one bit per element, and most instructions take
`v0.t` to act only where the bit is set. That turns `if (x[i] > 0) y[i] = x[i]` into a compare
and a masked store, with no branches.

The full V extension also has 64-bit elements and floating point. The spec defines smaller
**embedded profiles** for cores like this one; **Zve32x** is the integer one with elements up to
32 bits. Everything in that profile is implemented; everything outside it (64-bit elements,
floats) is an illegal instruction, as the spec requires.

## 54.2 How wide, how many lanes

The spec leaves the hardware free. Two numbers matter:

- **VLEN**, the bits in one vector register. Zve32x needs at least 32; Linux-class software
  likes 128 (the Zvl128b extension). This core uses **128**: 32 registers x 16 bytes = 512
  bytes of state, small enough for LUTRAM, and enough that `m8` gives 32 int32 elements.
- **lanes**, how many elements the hardware works on per cycle. Here 4 lanes of 32 bits
  (`VLANES = 4`): one whole 128-bit register a cycle at SEW 32. A vector of 32 elements takes
  8 cycles. More lanes would only help 8- and 16-bit elements, since a register can't be read
  faster than one per cycle; `VLANES = 1` is the smallest build.

VLEN is fixed by the hardware; software reads it from `vlenb` (16 bytes here) or just lets
`vsetvli` tell it.

## 54.3 The unit in the pipeline

The core is a 5-stage pipeline (guide 5). The FPU (guide 43) and the M unit work the same way:
the instruction waits in EX while the unit works, then retires. A vector instruction can take
dozens of cycles, so that would stop the CPU for a long time. Two observations avoid it:

**Arithmetic can't trap once it has started.** Whether `vadd.vv` is legal depends only on the
instruction and `vtype`, known in its first cycle. So it retires right away, and the vector
engine finishes it **in the background** while the scalar instructions behind it carry on: loop
counters, address arithmetic, the next scalar loads. The next *vector* instruction waits until
the engine is free. This cut a one-step instruction (4 elements of 32 bits) from 7 cycles to 4.

**Loads and stores can trap on any element**, so they stay in EX until they finish. Rather
than give the unit its own memory port, each element (or, for unit-stride accesses, each
aligned 32-bit word) is sent down the scalar pipeline as an ordinary load or store "micro-op".
The data cache, the MMU's translation, the Wishbone bus and its wait states all work unchanged,
and the load data come back in WB with a small tag that says which vector register byte they
belong to.

The engine itself is a three-stage pipeline: read whole registers (S0), pick the elements and
start the lane arithmetic (S1), finish and write (S2). Each lane (`rv32i_vlane`) has an adder,
a multiplier (a DSP block), shifters and the fixed-point rounding. Slides, gathers and compress
use a one-element-a-cycle serial engine, divides a small divider.

## 54.4 A fault in the middle of a load

A `vle32.v` of 32 elements can cross from a mapped page into an unmapped one at element 17.
The OS must get a page fault, map the page, and return; the load must then finish. What it
must **not** do is redo elements 0-16: for a load that's harmless, but a store might have been
watched by a device, and an indexed load could read a register it just wrote.

RVV's answer is the `vstart` CSR. The unit stops at the faulting element, writes its index to
`vstart` and its address to `mtval`/`stval`, and traps with everything before it done and
nothing after. The handler fixes the page and returns to the **same instruction**, which starts
at element `vstart` and clears `vstart` when it finishes. Fault-only-first loads (`vle32ff.v`,
for `strlen`-like loops) shorten `vl` to the faulting element instead of trapping, unless it's
element 0.

Interrupts use the same mechanism. Without it, a 128-element strided load would hold off a
timer interrupt for 130 cycles. Instead the unit stops between elements, sets `vstart`, and the
interrupt is taken at once; after `mret` the load resumes. `tests/vec/vtrap.S` checks every
case: page faults in unit-stride, strided, indexed and segment loads and stores (with the
handler changing the memory of the already-done elements, so a redone element would show), a
fault in the middle of a segment, misaligned elements, and a timer firing every 150 cycles
during long loads and stores in machine and supervisor mode.

## 54.5 When it's off

`V_EXT = 0` is the default, and the core must then be exactly the one it was before: every
earlier guide's numbers assume it. The vector decode bits travel in their own flops instead of
new fields in the pipeline registers, every vector signal sits in a generate block or behind
`V_EXT &&`, and the vector CSRs read as 0 and trap as before. `formal/equiv.sh` (the method of
guide 48) then proves the old and new default cores equivalent gate for gate: 14,924 matched
points, none unproven.

`mstatus.VS` gives an OS the same lazy switching as `FS` for floats (guide 43): Off at reset,
every vector instruction traps while it is Off, and Dirty after a vector instruction runs, so a
context switch saves the 512 bytes of vector registers only for tasks that used them. A load
or store that an interrupt or a page fault stops part way has already written some elements,
so that makes VS Dirty too (the review found this missing: an OS restoring a task as Clean
would have dropped those elements at the next switch). No OS here saves vector state yet: the
FreeRTOS port (guide 33) doesn't, so only one task may use vectors, and xv6 leaves VS Off.

## 54.6 How it was checked

- **Spike**, RISC-V's reference simulator, on random programs (`tests/vec/vrand.py`): 300
  random vector instructions per seed (every kind, random `vtype`s including reserved ones,
  random strides, indices and `vstart`), run on Spike and on the core; memory, all 32 vector
  registers, the vector CSRs and a log of every trap must match. 110+ seeds pass. Writing the
  generator and running the suite below found two real bugs: immediate forms (`vadd.vi`) were checked for register-group
  overlap as if the immediate were a register, and an indexed segment load missed an overlap
  rule. The background engine's first version failed 18 of 20 seeds (it read rs1 after the
  forwarding value had gone stale while it waited); the random programs caught it at once.
- **riscv-vector-tests** (CHIPS Alliance), an existing suite generated from the spec and Spike:
  1111 self-checking tests for VLEN 128, Zve32x. All pass.
- **A stock compiler**: `tests/vec/autovec.c` is plain C loops that clang vectorizes by itself
  (75 vector instructions, no intrinsics), checked against the same loops compiled scalar.
- The other programs (count, systest, irqdemo, memtest, swnn) print the same and take the same
  number of cycles on the SoC with and without the unit (`make vec-test`).

## 54.7 The network on the vector unit

`fw/swvec.c` is the MNIST network once more, this time with the standard C intrinsics from
`<riscv_vector.h>`. The vector registers are small (512 bytes in all), so the layout is chosen
to keep every accumulator in a register:

- **conv + pool, vectorized across filters.** One 2x2 block of outputs (one pooled pixel) at a
  time: one vector holds all 8 (conv1) or 16 (conv2) filters' accumulators of one output pixel,
  four vectors the block. For each tap, one vector load brings that tap's weight for every
  filter (16-bit, packed at start-up), and four `vwmacc.vx` (widening multiply-add by a scalar)
  multiply it by the four input pixels, which come in as plain scalar loads. Those scalar loads
  run while the vector engine is still busy with the previous multiplies.
- **pool before requant.** The requant (multiply by m, rounding shift, clamp) can't change which
  of four numbers is largest, so the max of the four raw accumulators is taken first and only
  one requant is done per pooled pixel.
- **requant in one instruction.** `vsmul.vx` (fixed-point multiply) computes
  `(a * b + 2^30) >> 31` with round-to-nearest-up. With `b = m << (31 - s)` that is exactly
  `(acc * m + 2^(s-1)) >> s`, the model's requant, for any `s` from 16 to 31. Two narrowing
  clips (`vnclip`: int32 to int16 to int8, saturating) do the clamp, a `vmax` the ReLU.
- **fc as dot products**: 64 int8 pairs multiplied at a time (`vwmul.vv`) and summed into 32
  bits with `vwredsum`. gcc 13.2 refuses the reduction intrinsics for Zve32x (a compiler bug;
  clang takes the same C), so this one loop is in assembly.

Results, cycles per image (SoC simulation, on-chip memory, scores equal to the model's on 100
images):

| | conv1+pool1 | conv2+pool2 | fc | total |
|---|---|---|---|---|
| `swbase_m` plain C, scalar core (guide 28) | | | | 4,940,000 |
| `swnn` with `nn.mac` (guide 38) | 79,460 | 83,943 | 3,711 | 168,891 |
| `swvec` vector unit, 4 lanes | 58,201 | 80,424 | 6,812 | 145,965 |
| the CNN accelerator | | | | ~62,000 |

The vector unit is 34x faster than plain C on the scalar core and a bit faster than `nn.mac`.
Why only a bit? Four 32-bit lanes do four multiply-adds a cycle, and `nn.mac` also does four
(four int8 products in one instruction). Both are limited by the same thing; the vector unit
gains in the parts around the multiplies (the requant, the pooling, the loads). And each vector
instruction pays about 3 cycles to start and drain, which with 16-element vectors is nearly
half the time. The accelerator, with its 64 multipliers, is still 2.4x faster than either.

Per cycle, that is. What the vector unit buys is not raw speed on this one network but **generality**: the same
binary would run on any RVV core, compilers write it, and it does everything else too: image
filters, audio, string handling, memcpy.

## 54.8 What it costs

Open-source estimates (guide 31), core alone:

| | LUTs | flops | DSPs | LUT RAM | worst path |
|---|---|---|---|---|---|
| `V_EXT = 0` | 4.7k | 2.7k | 10 | 8 RAM32M | ~9.4 ns |
| `V_EXT = 1`, 4 lanes | 23.2k | 4.8k | 38 | 72 RAM32M | ~27 ns (~36 MHz) |

That is the honest bottom line of this project. The vector unit is **five times the size of the
whole core**, and its longest logic paths are nearly three times too long for the SoC's 100 MHz
clock: the load/store sequencer works out element positions, byte lanes and register-file
addresses all in one cycle, and the decode of the instruction in EX feeds straight into it.
The lanes themselves (adders, DSP multipliers) would be fine.

Two mistakes the synthesis caught first are worth knowing about, because they are easy to
make: the vector registers, written as one 2-D array that a loop addressed column by column,
came out as **4,096 flip-flops** instead of LUT RAM (one small memory per column fixed it), and
`vcpop`, written as "for each bit, if set, count++", became a **128-step chain of adders**,
about 200 ns (an adder tree and the `m & -m` trick for the lowest set bit fixed it). Simulation
can't see either: both were correct, just enormous.

At about 36 MHz the vector MNIST would take ~4 ms per image, against ~1.7 ms for `nn.mac` on
the 100 MHz core. So in wall time on this FPGA, today, the custom instructions win. Closing
timing (register the decode, pipeline the sequencer, simplify the register-file rotation) is
the next project; until then `V_EXT` stays off, and the SoC builds that use it are for
simulation. Not run in Vivado or on the board.

**Update (guide 55):** that next project took the estimate to ~13.5 ns (~74 MHz) for 3.5% more
cycles on the vector MNIST (151k an image), and a formal check of how loads and stores stop found
one more VS-dirty bug, now fixed.

## 54.9 Try it

```
make vec-test                       # swvec on 100 images + five programs with/without the unit
make run PROG=swvec                 # the vector MNIST alone (the Makefile sets V_EXT=1 for it)
make run PROG=swnn VEC=1            # any program on a CPU with the vector unit
make -C ip/riscv-core sys-vtest     # the core's vector tests (Spike comparisons if Spike is there)
```

Exercises:

1. In `fw/swvec.c`, process a 2x4 block in conv1 (two pooled pixels, eight accumulators) so
   each weight load feeds eight `vwmacc`s instead of four. How many cycles does it save, and
   why does conv2 not have room for the same trick?
2. Build the SoC model with `VLANES=8` (`rm -r sim/obj/swvec; make run PROG=swvec VLANES=8`: the model directory doesn't know about
   parameters). Which layers get
   faster, and why does a layer with 32-bit accumulators not?
3. Write `memcpy` with `vsetvli`/`vle8.v`/`vse8.v` and time it against the byte loop for 1 KB.
4. Make `vtrap.S` test 12 fire the timer every 40 cycles instead of 150. What happens, and why
   is "the handler takes longer than the gap between interrupts" a livelock rather than a bug in
   the unit?
