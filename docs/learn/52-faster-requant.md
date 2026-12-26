# 52. Shifting before rounding: the requantize stage and the timer compare at 100 MHz

Guides 47 and 51 put two builds on the board, the language model and the learning build, and
both ended on the same note: the open-source timing estimate (guide 31) put their worst path a
little over the 10 ns that 100 MHz allows. In both, that path was in the MNIST accelerator's
requantize unit, and right behind it was a path into the CPU's timer. This guide removes both,
with **no change in cycle counts and results identical bit for bit**, and says what is left.

## 52.1 What the slow path was

Requantization (guide 2) turns a 32-bit sum into an 8-bit activation:

```
prod = acc * M                         (M: 16-bit unsigned, prod: 48-bit signed)
y    = (prod + 2^(S-1)) >>> S          (S = 0..31: round half up, then shift)
y    = clamp(y, relu ? 0 : -128, 127)
```

`rtl/accel/requant.sv` runs it as a 4-stage pipeline: operand registers, the multiply (a DSP),
round and shift, clamp. Stage 3 did a 48-bit addition of `1 << (S-1)` and then a 48-bit shift
by `S`, both in one clock. The shift amount `S` is a configuration register, so the path was:
decode `S` into the rounding constant, carry it through 48 bits of adder, then 5 levels of
shifter. Estimated at **10.35 ns** in the learning build.

## 52.2 Shift first, round later

A small identity removes the adder. Write `prod = q * 2^(S-1) + r` with `0 <= r < 2^(S-1)`,
so `q = floor(prod / 2^(S-1))`, which is just `prod >>> (S-1)`. Then

```
floor((prod + 2^(S-1)) / 2^S) = floor((q + 1)/2 + r/2^S) = (q + 1) >>> 1
```

because `r/2^S` is less than one half, and `(q+1)/2` is either a whole number or a half, so
adding less than a half never carries it past the next whole number. For `S = 0` there should be
no rounding at all. Shifting `2*prod` instead of `prod` handles that without a special case:

```
q = (2*prod) >>> S        S >= 1: the same as prod >>> (S-1)
                          S  = 0: 2*prod, and (2*prod + 1) >>> 1 = prod
```

So stage 3 is now **one 49-bit arithmetic shift and nothing else**. Stage 4 takes the `+ 1` and
the `>>> 1`, but it doesn't need a 49-bit adder for them. The clamp can be tested on `q` against
constants:

| want | test on `q` |
|---|---|
| y > 127 | q >= 255 |
| y < 0 (ReLU) | q <= -2 |
| y < -128 | q <= -258 |

Comparing to a constant needs no carry chain. When nothing clamps, `q` is in -257..254 and the
output byte is bits 8..1 of `q[8:0] + 1`, a 9-bit add.

The worst path into the requantize unit went from 10.35 ns to **4.4 ns** estimated. Its size
barely moved: one more flip-flop per lane (49 bits instead of 48).

## 52.3 How we know nothing changed

- **The existing proof** `formal/requant` (k-induction, every acc, M, S and ReLU, against a
  reference written a different way: floor shift, then add the last bit shifted out) passes on
  the new RTL unchanged. Changing the `255` to `256` makes it fail, so it is really looking.
- **Old against new**: a SAT check with the old stage 3+4 and the new one side by side, the
  product `acc * M` feeding both, finds no input where they differ. (Without the product, with
  any 48-bit value, it does find one: near 2^47 the old 48-bit adder overflowed. The product
  can't get there, since |acc * M| < 2^47, so both designs are right for every real input.)
- **Simulation**: the 100 MNIST images, the detector's golden frame through every layer, the
  keyword spotter's 64 windows, and the learning build's self-test and taught writer give the
  same output and the same cycle count as `main`. `make -C dv requant accel accel_big` pass.

## 52.4 The next path: the timer's compare

With requantize gone, the worst path in the learning build was **10.28 ns**, from the debug
module through the CPU's bus address into the timer (`rv32i_timer.sv` in the core):

```
irq_timer <= mtime_n >= mtimecmp_n;
```

`mtime_n` and `mtimecmp_n` are what the registers become on this clock edge, which depends on
whether the CPU is writing one of them right now (the header of `rv32i_timer.sv` explains why
the compare must use the new values: a write that clears the interrupt has to take effect on the
same edge). So the chain was: bus address, decode, choose the next values, then a 64-bit compare
(a carry chain).

The fix does the compare **once for each kind of write**, in parallel, and lets the decode pick
one of the five answers at the end:

| this cycle | compare |
|---|---|
| no write | mtime + tick >= mtimecmp |
| write mtime low / high | mtime with the data merged into that half >= mtimecmp |
| write mtimecmp low / high | mtime + tick >= mtimecmp with the data merged into that half |

The writes go to different addresses, so at most one is true, and the answer is the same bit as
before on every edge. Yosys `equiv_induct` proves the old and new timer equal (with `DIV` 1
and 100), and catches a mutant that leaves out the tick in one compare. The core's firmware tests
(32, including `irq.S`), the SoC's `irqdemo` and FreeRTOS run identically. The path is now
9.2 ns. Four more 64-bit comparators sounds like a lot, but each one replaces a mux in front
of the old compare, and the builds' LUT counts moved by less than 20 (52.5).

The two-hart timer (`rv32i_clint.sv`, `HARTS = 2` builds only) has the same pattern and was
left alone: no board build uses it.

## 52.5 Results

Estimated Vivado post-synthesis delay (guide 31: raw depth x 0.865). "Before" is `main` put
through the same tools in the same session, because guide 31 found about 1 ns of noise between
Yosys runs on SoC-level paths. The worst four paths of each build:

| learning build (`nexys_a7_learn_top`) | before | after |
|---|---|---|
| MNIST requantize (`accel_top -> requant`) | **10.35** | 4.4 |
| debug halt -> bus -> timer compare | 10.28 | 9.22 |
| debug halt -> bus -> learning engine `CTRL` decode | 10.23 | **10.08** |
| CPU memory -> decode (`tcm_rdata -> id_ex`) | 9.89 | 9.82 |

| language model build (`nexys_a7_llm_top`, MIG not counted) | before | after |
|---|---|---|
| instruction cache RAM -> decode (`ic_rdata -> id_ex`) | **10.42** | **10.14** |
| data cache -> stall -> CSRs | 10.30 | < 7.9 * |
| debug halt -> bus -> timer compare | 10.23 | 8.89 |
| MNIST requantize | 10.16 | 4.4 |

\* Nothing on that path changed: it starts at a data cache flip-flop and runs through the
CPU's stall logic. It dropped out of the top 30 because Yosys's logic optimizer (ABC) built it
differently this time. Likewise the requantize path was 10.4 ns in guide 47's run and the
instruction cache path 9.8 ns. That is the noise guide 31 warned about, and why "before" and
"after" here come from the same session. Size, Yosys cells (`study/timing/results/*_top_stat_flat.txt`):

| | LUTs before | after | flip-flops before | after | DSP | BRAM36 |
|---|---|---|---|---|---|---|
| learning build | 17,022 | 17,027 | 10,831 | 10,838 | 120 | 59.5 |
| language model build | 17,950 | 17,934 | 11,167 | 11,176 | 117 | 68.5 |

Cycle counts: unchanged everywhere (both changes are the same logic, done faster).

## 52.6 What is left, and why it wasn't changed

Two paths are still estimated just over 10 ns, by 0.08 and 0.14 ns, which is well inside the
estimator's noise:

- **Learning build, 10.08 ns: a CPU write to the learning engine's `CTRL` register**, whose
  start decode (`go_fwd`/`go_train`, gated by `!busy`) enables the reset of about 365 engine
  registers. Registering that decode would cut it, but the engine would then start a clock
  after the write, and every `!busy` check (the RAM writes, the status register) would have to
  count the pending start as busy, or a write right behind `CTRL` could slip in. That is a
  protocol change for 0.08 ns of an estimate. If Vivado names this path, that is the fix.
- **Language model build, 10.14 ns: the instruction cache's RAM output into decode.** That is
  the core's fetch path; cutting it means another pipeline stage. In other runs it was 9.8 ns.

So the estimate no longer shows a path clearly over 10 ns, but it doesn't prove 100 MHz either:
it is a synthesis-only estimate calibrated on a few Vivado paths, and placement and routing
decide. Vivado's routed timing report is the answer. If its WNS is below 0, build with
`-clk_mhz 50` (guides 47 and 51 say how) and send the path it names back to the project.
