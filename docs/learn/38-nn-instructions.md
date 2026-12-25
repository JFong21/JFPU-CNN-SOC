# 38. Neural-network instructions in the CPU

The MNIST network has two ways to run on this SoC: on the systolic-array accelerator (guide 2
onwards), about 62 thousand cycles per image, or in software on the RV32IM core (`swbase_m`,
guide 28), about 4.9 million. That is an 80x gap, and the accelerator is a big block. This
guide adds a middle way: **three custom instructions** to the CPU that do the inner loop of
an int8 layer, and a software CNN that uses them. Same scores as the accelerator, bit for
bit, at **169 thousand cycles per image**: 29x faster than `swbase_m`, 2.7x slower than the
accelerator, for 6 DSP48s and about 800 LUTs in the core.

Files: `ip/riscv-core/rtl/rv32i_nnu.sv` (the unit), the "Xjfnn" parts of
`rv32i_control_unit.sv`, `rv32i_datapath.sv`, `rv32i_csr.sv`, `ip/riscv-core/docs/nn_extension.md`
(the reference), `ip/riscv-core/tests/asm/nn.S`, `fw/nn.h` (C macros), `fw/swnn.c` (the CNN).

## 38.1 Where the time goes in a software CNN

Every output of a convolution or a fully connected layer is a dot product: weights times
activations, added up, plus a bias, then requantized from int32 back to int8 (guide 2). In
`swbase_m` each multiply-add is a load of a weight byte, a load of an activation byte, a `mul`
and an `add`, plus address arithmetic: well over ten cycles for one 8x8 multiply. The network
has about 190 thousand of them.

A 32-bit register can hold **four** int8 values. An instruction that multiplies four bytes of
one register by four bytes of another and adds all four products into an accumulator does four
multiply-adds at once, and one word load brings four values instead of one. That is the whole
idea, and it is what DSP extensions of real CPUs do (Arm's `SMLAD`, the RISC-V P extension
draft, x86 VNNI).

## 38.2 Three instructions

RISC-V reserves four major opcodes for custom instructions ("custom-0" to "custom-3"), so an
extension never collides with a standard one. These use **custom-0** (`0001011`), R-type:

| instruction | does |
|---|---|
| `nn.mac aa, rs1, rs2` | `acc[aa] += Σ int8(rs1.byte[i]) * int8(rs2.byte[i])` for the 4 bytes |
| `nn.acc rd, aa, rs1` | `rd = acc[aa]`, then `acc[aa] = rs1` |
| `nn.rq rd, aa, rs1, rs2` | `rd = requant(acc[aa], rs1)`, then `acc[aa] = rs2` |

`aa` picks one of **four accumulators**, written in the `funct7` field. `requant` is exactly
the accelerator's requantizer: multiply by m, rounding shift right by s, optional ReLU, clamp to
int8, with m, s and the ReLU flag packed into one register (`NN_CFG(m, s, relu)` in `fw/nn.h`).

Each read also **sets** the accumulator. That makes the layer loop tight: `nn.rq` gives you one
finished output and loads the next output's bias into the same accumulator in the same
instruction, so there is no "clear" or "add the bias" step anywhere.

The assembler doesn't know these names. GNU as has `.insn` for exactly this case:
`.insn r 0x0b, 0, 2, x0, a0, a1` is `nn.mac 2, a0, a1`. `fw/nn.h` wraps that in C macros.

## 38.3 Why the accumulators are not registers

The obvious design is `nn.mac rd, rs1, rs2` with `rd += ...`. But that reads **three**
registers: rs1, rs2 and the old rd. The register file has two read ports, and the forwarding
network (guide 5) brings two operands into EX. A third read port and a third forwarding path
add multiplexers on the core's longest paths.

Keeping the accumulators inside the unit avoids all of that. `nn.mac` reads two registers and
writes none, so to the pipeline it looks like a store. The cost is **state the ISA doesn't
know about**: an interrupt handler that uses the instructions must save and restore the four
accumulators (`nn.acc t0, k, x0` reads one and clears it; `nn.acc x0, k, t0` puts it back). An
RTOS would have to do that on every context switch for tasks that use them. Nothing in this
firmware does.

Why four? The multiply takes a couple of cycles to land in the accumulator, so consecutive
`nn.mac`s to the same accumulator would have to wait for each other if the hardware didn't
pipeline them. Four accumulators also match a 2x2 block of outputs, which a 2x2 max pool turns
into one (38.5).

## 38.4 The unit in the pipeline

`rv32i_nnu` sits in EX next to the multiply/divide unit (guide 28):

- **`nn.mac` never stalls.** It retires from EX in one cycle like an ALU instruction. Its
  operands go into a register; next cycle four 8x8 multipliers (DSP48s) make the products; the
  cycle after, their sum is added to the accumulator. One per cycle, back to back. Only an
  `nn.mac` that actually retires counts: one killed in EX by a trap, an interrupt or a branch
  flush never reaches the accumulator.
- **`nn.acc` and `nn.rq` wait in EX**, the same way `div` does: IF, ID and EX hold while MEM
  and WB drain. First they wait for older `nn.mac`s still in flight to land (up to two
  cycles), then `nn.acc` takes one cycle and `nn.rq` four (a 32x16 multiply, a shift, a
  rounding add and the clamp). `nn.rq` alone measures 6 cycles from issue to the next
  instruction; 16 back-to-back `nn.mac`s, 16.
- The **accumulator write** of `nn.acc`/`nn.rq` happens when it retires. If an interrupt is
  taken on one of them, nothing changed, and it simply runs again after `mret`.

### A bug the random tests found

The first version took `nn.rq`'s operands when it **started**, after waiting for the `nn.mac`s
to drain. That looks harmless. But the operands come through the forwarding muxes, and the
forwarding mux only has the right value while the instruction that produced it is in MEM or
WB. Two cycles of waiting is long enough for that producer to leave: the mux then falls back
to the register file value read back in ID, which is **stale**. `nn.S` passed, because none of
its tests had a producer exactly that close. A random program from the cocotb testbench (guide
12) did, and the ISS comparison caught a wrong result (`0x7f7f8000` instead of `0x7f7f7f7f`).
The fix: take the operands in the instruction's first cycle in EX that isn't held by a bus
wait or a load, while the forwarding still has them, and keep them. The M unit (guide 28)
already did this for the same reason. The unit test, `nn.S` (subtests 33 and 34) and the
formal harness now all check it.

## 38.5 The CNN, rewritten for four-at-a-time

`fw/swnn.c` is not `swbase_m` with a few instructions swapped in. To use `nn.mac`, the four
bytes in each operand have to be four terms of the **same** dot product:

- **Weights are packed once** at start-up, from the accelerator's weight buffer into on-chip
  memory: conv2 and fc as four input channels per word, conv1 (one channel) as one 3-tap
  kernel row per word plus a zero.
- **Activations are stored channel-last** (HWC: all channels of a pixel next to each other), so
  one word load in conv2 and fc brings four channels of one pixel. The pools write that layout
  directly.
- **conv1 slides along the image row** instead: each 4-byte window is cut out of two aligned
  words with two shifts and an OR, and the zero tap ignores the fourth byte.
- **Each conv is fused with its pool.** The four accumulators hold a 2x2 block of one filter's
  outputs; four `nn.rq` requantize them (and load the next block's bias), and the max of the
  four goes straight into the pooled buffer. No conv output is ever stored, and conv2's 11th
  row and column, which the 2x2 pool drops, are never computed.

One more thing mattered more than expected. With block-RAM data memory, a load whose value is
used by the very next instruction costs **two bubbles** (guides 5 and 34). gcc doesn't know that and
moves every load right down to its use. In conv2 that cost about 20%. An empty `asm volatile`
that "uses" the loaded registers (`LOADED(...)` in `swnn.c`) forces all ten loads of a tap to
finish before its eight `nn.mac`s: conv2 went from 107k to 84k cycles.

## 38.6 Try it

```sh
make nn-test                       # swnn and swnn_soft on 2 images each, both must match the accelerator
make run PROG=swnn RUN_ARGS=+sw=0xE400   # all 100 images
make -C ip/riscv-core test         # includes nn.S, and nn.S + csr.S on an NN_EXT=0 core
```

Each image prints its cycles by stage, for example:

```
nn img 0 match copy 1777 conv1+pool1 79460 conv2+pool2 83943 fc 3711 total 168891
```

## 38.7 What they buy

| program | cycles per image | vs swbase_m |
|---|---:|---:|
| `swbase_m` (guide 28) | 4,938,119 | 1x |
| `swnn_soft`: `swnn.c` with the instructions written in C (`-DNN_SOFT`) | 3,110,275 | 1.6x |
| `swnn_rqsoft`: real `nn.mac`, requantize in C (`-DNN_RQ_SOFT`) | 793,873 | 6.2x |
| **`swnn`: all three instructions** | **169,257** | **29x** |
| `infer` (the accelerator, guide 2 onwards) | ~62,000 | 80x |

`swnn` is the mean of all 100 test images (range 168.1k to 170.1k), and every one matches.

`swnn_soft` separates the gain of the instructions from the gain of the rewrite: the same
code, the same packing and fusing, with each instruction emulated in plain rv32im C. The
rewrite alone is 1.6x; **the instructions are 18x on top of it**.

`swnn_rqsoft` shows that `nn.rq` is worth having, not just `nn.mac`: the rounding 64-bit
multiply-shift in C costs about 90 cycles (gcc calls libgcc for the 64-bit arithmetic at
`-Os`), and there are 7,000 of them per image.

Where the 169k go: conv1+pool1 about 80k, conv2+pool2 84k, fc 3.7k, copying the image in 1.8k.
conv1 does fewer multiply-adds than conv2 but takes as long, because each output costs an
`nn.rq` (about 5 cycles, it waits in EX) and its share of a max, for only 9 multiply-adds.
A pipelined `nn.rq` that doesn't stall would be the next step if this mattered.

The accelerator is still 2.7x faster: it does 64 multiply-adds a cycle against the CPU's 4,
but spends most of its time on control, copies and the software pools.

## 38.8 What they cost

Open-source estimate (guide 31: Yosys + `study/timing/core/run_core.sh`, not Vivado), core with
block-RAM memories:

| | main | with the instructions |
|---|---:|---:|
| DSP48 | 4 | 10 |
| LUTs (Yosys, ~20% high) | 3,877 | 4,614 |
| flip-flops | 2,360 | 2,685 |
| worst post-synthesis path (estimate) | 9.94 ns | 9.92 ns |
| nextpnr-xilinx, 3 seeds (min / median / max; ±10% noise) | 60.6 / 63.8 / 68.6 MHz | 68.9 / 71.1 / 74.7 MHz |

The first version made the core slower: the requantizer's 49-bit rounding add and barrel shift
in one cycle became the longest path (10.98 ns). Since `(p + 2^(s-1)) >> s` equals
`((p >> (s-1)) + 1) >> 1`, the shift now goes in one cycle and the add in the next, at no cost
in cycles. Then the unit's result had become a fifth input of EX's result mux, behind the
late ALU result (10.25 ns); choosing among the four inputs that come from flops first, and
the ALU result in a last 2:1 mux alone, brought it back.

## 38.9 How it was checked

- `tb/tb_rv32i_nnu.cpp`: the unit alone against a C model: 200k random operations with
  pipeline holds, kills and back-to-back traffic, and the exact wait of every read.
- `tests/asm/nn.S`: 34 checks on the whole core: signed corners, every requantize case,
  forwarding into and out of the unit, the cycle counts, the illegal encodings.
- the cocotb random testbench: the ISS knows the instructions; random programs use them,
  including as both ends of every hazard pair (288 producer x consumer x distance cells, all
  reached), with random interrupts. 14 pipeline coverage events, all hit.
- formal (guide 15): the unit is built with stand-in arithmetic (`nn.mac` adds `rs1 ^ rs2`,
  `nn.rq` returns `acc ^ cfg`), and the harness keeps its own copy of the four accumulators,
  updated from the spec as instructions retire. So the proof is about the plumbing: an
  `nn.mac` killed by a trap never counts, a read sees every older `nn.mac`, and its operands
  are the right ones however the pipeline stalls. 6 new mutants, all caught.
- the SoC: `make nn-test`, two images with the instructions and two with them emulated,
  scores against the accelerator's golden scores.

## 38.10 Not done

- Vivado timing and utilization (needs the PC with Vivado).
- Saving the accumulators on a context switch: no task or interrupt handler uses them today.
- A pipelined `nn.rq`, and a load that brings two words, would each cut conv1 further.
- A board run: the instructions only exist in simulation so far, the bitstream needs a rebuild.
