# 43. Floating point in hardware: the RISC-V F extension

Every program so far has used integers. The CNN accelerator works in int8, the software CNN in
int8 with `nn.mac`, the drone's tracker in fixed point. That is the usual embedded habit, and
it is a good one: integer hardware is small and fast. But some code wants real numbers: a
Kalman filter whose covariance spans six orders of magnitude, an FFT, a quaternion that has to
stay unit length. Written with `float` on a core without floating-point hardware, every `+` and
`*` becomes a call into libgcc (`__addsf3`, `__mulsf3`), dozens of integer instructions each.

This guide adds an FPU to the core: the RISC-V **F extension**, single precision, with
everything IEEE 754 asks for. Then it measures what that buys on a real float workload, and
checks the hardware against three independent references.

Files: core `rtl/rv32i_fpu.sv` (the unit, new), the `F_EXT` parts of `rv32i_datapath.sv`,
`rv32i_control_unit.sv`, `rv32i_csr.sv`, `docs/f_extension.md` (the reference),
`tb/tb_rv32i_fpu.cpp` + `tools/softfloat.sh` (SoftFloat testbench), `formal/fpu.sby` +
`formal/rv32i_fpu_formal.sv`, the `f_*` tasks in `formal/isa.sby`. SoC: `F_EXT` in
`rtl/soc_top.sv`, `fw/fpbench.c`, `fw/rtos/fregtest.S` and the `RTOS_FPU` parts of `fw/rtos.c`,
`make fp-test`.

## 43.1 What a float is

A single-precision number is 32 bits: a sign, an 8-bit exponent and a 23-bit fraction.

```
 31  30      23 22                    0
 s   eeeeeeee   fffffffffffffffffffffff      value = (-1)^s x 1.fff...f x 2^(e - 127)
```

The leading `1.` is not stored (it is always there for a *normal* number), so the significand
has 24 bits of precision: about 7 decimal digits. The exponent codes are special at both ends:

| exponent | fraction | meaning |
|---|---|---|
| 1-254 | any | normal: 1.f x 2^(e-127) |
| 0 | 0 | zero (+0 or -0: the sign is kept) |
| 0 | not 0 | **subnormal**: 0.f x 2^-126, numbers smaller than the smallest normal |
| 255 | 0 | infinity |
| 255 | not 0 | NaN, "not a number" (0/0, sqrt(-1), inf - inf) |

Subnormals are the part cheap FPUs skip ("flush to zero"). They matter: without them `x - y`
can be 0 while `x != y`, and a loop that divides by the difference blows up. RISC-V doesn't
allow flushing, so the unit handles them in and out.

## 43.2 Rounding, and the one right answer

The exact sum of two floats usually doesn't fit in 24 bits, so it has to be rounded. IEEE 754
defines five ways (RISC-V calls them `rm` 0-4): to nearest with ties to even (RNE, the
default), toward zero, down, up, and to nearest with ties away from zero. The rule that makes
floating point testable is this: **each operation's result is the exact result, rounded once**.
So for a given rounding mode there is exactly one correct answer for every `+ - * / sqrt` and
fused multiply-add. Not "close enough": one bit pattern.

That is why this guide can say the hardware and libgcc's soft-float give *bit-identical*
results: both must produce the one right answer. And a PC (x86 SSE does IEEE single too) must
match them as well.

Along with the result come five **flags**, sticky bits in `fflags` that say something happened:
NV (invalid, e.g. 0/0), DZ (divide by zero), OF (overflow), UF (underflow: tiny and inexact),
NX (inexact: the result was rounded). Software can clear them, run a computation, and ask.

**Fused multiply-add** `fmadd.s` computes `a * b + c` with a single rounding at the end: the
48-bit product is kept whole and added before anything is thrown away. It is faster (one
instruction instead of two) and more accurate, but it gives a *different* answer from `fmul`
then `fadd`. GCC fuses `a*b+c` by default (`-ffp-contract=fast`); `fpbench` is built both ways.

## 43.3 The unit

`rv32i_fpu` does one operation at a time while the instruction waits in EX, the same pattern as
the M unit (guide 22) and `nn.rq` (guide 38). The whole arithmetic is one fused datapath:

```
 start  latch op, rounding mode and the three f-register operands
 UNP    unpack: split sign/exponent/significand, normalize subnormals (leading-zero count),
        decide special cases (NaN, inf, zero): those answer here, 2 cycles in all
 MUL    24 x 24 -> 48-bit product (DSP blocks); the addend shifted beside it
 ADD    add or subtract in a 76-bit window, keep a sticky bit for what fell off
 NORM   leading-zero count of the sum, shift it back to 1.xxx
 DEN    if the exponent is below the normal range, shift down to a subnormal
 RND    round in the requested mode, pack, detect overflow, set the flags
```

`fadd` is `a x 1.0 + b` and `fmul` is `a x b + 0`, so every add and multiply goes through the
one datapath and gets exactly one rounding; there is no separate adder to get wrong. Division
and square root use a restoring algorithm, 2 bits per cycle for 13 cycles, then the same
NORM/DEN/RND. Conversions to and from integers have short paths of their own.

| instruction | extra cycles |
|---|---|
| sign injection, min/max, compares, `fclass`, moves; any op decided by a special operand | 2 |
| `fcvt.w.s` / `fcvt.s.w` | 4 / 5 |
| `fadd`, `fsub`, `fmul`, the four fused multiply-adds | 7 |
| `fdiv`, `fsqrt` | 18 |
| `flw`, `fsw` | 0 (ordinary loads and stores) |

The unit isn't pipelined, so a stream of independent multiply-adds pays 7 cycles each. A
pipelined FPU (start a new op every cycle) is the obvious next step; it would roughly triple
the dense-layer throughput below.

### Rounding in hardware

After NORM the significand is `1.xxxxxxxxxxxxxxxxxxxxxxx` followed by more bits. Only three
things about those extra bits matter: the first one (**guard**), whether any of the rest is 1
(**sticky**), and the last kept bit (for ties). RNE rounds up when guard is 1 and (sticky or
the last bit is 1). The datapath ORs everything that falls off a shift into the sticky bit
instead of keeping it. That is also why the formal mutants `f_rnd_sticky` and
`f_cvtw_sticky` (the sticky tied to 0) are caught: they round 1.5000001 like 1.5.

## 43.4 In the pipeline

The core gets 32 f registers, read in EX. An F result is written the cycle after its
instruction retires (EX is the commit point), so nothing behind it ever needs forwarding: by
the time the next F instruction is in EX, the value is there (a one-cycle bypass covers the
write cycle). An integer result (`fmv.x.w`, `feq.s`, `fcvt.w.s`) goes down the pipe like any
ALU result and is forwarded normally.

`flw` is an ordinary load that writes an f register at WB. An F instruction right behind it
that reads (or writes) that register must wait for it, two bubbles at most. The flag that says
"wait" (`fp_pend`) is computed a cycle ahead from flops, like the load-use flags in guide 34,
because it holds EX and anything that holds EX sits in front of every pipeline enable.

Timing taught one more lesson. The first version wrote the f registers *as* an instruction
retired. `retire` is late in the cycle (it waits for every hold), and a 32-way write decode
after it made the F build 2 ns slower. Writing one cycle later from a register, with a bypass
for that cycle, removed it at no cost in cycles.

## 43.5 FS: floating point and context switches

An OS that switches tasks has to save registers. With F there are 32 more, plus `fcsr`. Saving
them on every switch doubles the cost, though most tasks never touch a float. RISC-V's answer
is `mstatus.FS`, two bits:

| FS | meaning |
|---|---|
| Off | any F instruction (or access to `fcsr`) traps as illegal |
| Initial / Clean | F state exists but hasn't changed since it was last saved |
| Dirty | something wrote an f register or a flag: it must be saved |

The core sets FS to Dirty whenever an F instruction writes an f register, raises a flag, or
`fcsr` is written. A scheduler saves the f registers only when FS is Dirty, then marks it
Clean. FreeRTOS's RISC-V port does exactly this with `configENABLE_FPU`. `fw/rtos.c` built as
`rtos_f` adds two tasks that fill all 32 f registers and `frm` with their own patterns, one
yielding and one preempted by the timer tick, and check after every switch that nothing
changed. A mutant build with the FPU save switched off fails within a few ticks.

xv6 (guide 41) keeps FS Off: its kernel doesn't save f registers, so any F instruction in a
user program traps instead of silently corrupting another process.

## 43.6 The workload: `fpbench`

`fw/fpbench.c` has four kernels, each something an embedded float program really does, each
checked for being *right* (not just for matching): a 256-point FFT and its inverse, a 4-state
Kalman filter tracking a target from noisy positions, quaternion attitude integration with
normalisation (a sqrt and divide every step), and a 32x32 dense layer. Built three ways:

| kernel | soft-float (rv32im) | FPU, no fusing | speedup |
|---|---|---|---|
| fft | 4,331,549 | 393,861 | 11.0x |
| kalman | 3,224,734 | 319,492 | 10.1x |
| attitude | 6,420,198 | 483,141 | 13.3x |
| dense | 9,762,398 | 1,066,284 | 9.2x |
| **total** | **23,738,879** | **2,262,778** | **10.5x** |

With fused multiply-add (`fpbench_fma`) the total is 1,670,491 cycles, 14.2x. The no-fusing
build prints the same four checksums as soft-float, bit for bit, and the same as the file
compiled for the PC: three independent implementations of IEEE single agreeing on well over a
hundred thousand operations. `make fp-test` runs all of that and compares.

Attitude gains the most: its sqrt and divide cost hundreds of cycles in software and 19 in
hardware. Dense gains the least, because it is bound by the unpipelined multiply-add.

## 43.7 How it was checked

Floating point is famous for subtle bugs (the Pentium FDIV bug cost Intel $475M), so the unit
is checked against references that share no code with it:

- **Berkeley SoftFloat** (John Hauser's reference implementation, the one the RISC-V spike
  simulator uses) runs beside the unit in `tb_rv32i_fpu`, fed by **TestFloat**'s generator
  (every op, every rounding mode, the hard cases near rounding boundaries) plus random operands:
  32 million checks, every result, flag and latency equal.
- **riscv-tests** `rv32uf`: the official F tests, in machine mode and under virtual memory
  (`make sys-ftest` in the core).
- **Formal** (`formal/fpu.sby`): for every possible operand, the exact operations (sign
  injection, min/max, compares, `fclass`), both directions of integer conversion in all five
  modes, and every special case of the arithmetic (NaN in, inf x 0, x - x, divide by zero,
  signed zeros) are proven against a spec written separately from the RTL. Proving a general
  multiply or divide rounded correctly is beyond an SMT solver, so that part is SoftFloat's.
- **Formal, the pipeline** (`formal/isa.sby` `f_*`): every F instruction's result reaches the
  right register, flags reach `fflags`, FS goes Dirty exactly when it should, and a watched
  f register is never read stale, across hazards, interrupts and bus waits.
- **Equivalence**: with `F_EXT = 0` the core is proven gate for gate the same as before, so
  every existing build is untouched.

## 43.8 What it costs

Open-source estimates (guide 31), core alone:

| | LUTs | flops | DSPs | worst path |
|---|---|---|---|---|
| `F_EXT = 0` | 4.5k | 2.7k | 10 | ~9.1 ns |
| `F_EXT = 1` | 9.6k | 4.5k | 12 | ~13.4 ns |

The FPU doubles the core's logic: the unpacking, the 76-bit adder, two leading-zero counters,
the shifters and the rounding are all wide. The f registers alone are a thousand flops. And
the F build is slower: about 75 MHz instead of 100. The worst path is a bus wait in MEM
holding EX, a path the default core has too, but the extra logic hanging off it makes the
mapper do worse; the FPU's own worst path (unpack to the product stage) is about 12.6 ns. A
100 MHz F build would need one more stage in the unit and a look at that core path in Vivado.
So F is off by default, and a SoC built with it (`F_EXT=1` on `soc_top`) is for programs that
need floats, at a lower clock.

## 43.9 Try it

```
make fp-test                          # soft vs FPU vs PC checksums, fused build, FreeRTOS FP test
make run PROG=fpbench_soft            # the soft-float numbers alone
make run PROG=fpbench                 # the FPU build (the Makefile sets F_EXT=1 for it)
```

Exercises:

1. Build `fpbench` with `-ffp-contract=fast` but without `-DFP_FUSED` and see which checks
   fail and why the checksums move.
2. Change `fw/fpbench.c` to run the Kalman filter in double. GCC calls soft-float for doubles
   even with F: how much slower is it than the float version on the FPU?
3. In `rv32i_fpu.sv`, make `fsqrt` produce 3 bits per cycle instead of 2. What happens to the
   cycle table, the size, and the timing estimate?
4. Build `rtos_f` with `-DconfigENABLE_FPU=0` (the kernel stops saving f registers) and run
   it: which task notices first, and after how many switches?
