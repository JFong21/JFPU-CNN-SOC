# 68. Buying real margin at 100 MHz

Guide 64 got the CPU's paths under 10 ns, and the next Vivado runs met timing. They met it by a
hair: the DDR2 person detector passed by 0.082 ns, then failed by 0.141 ns after a change to the
DDR2 bridge that has nothing to do with the CPU. The search-and-rescue drone passed by 0.034 ns
and GPS by 0.054 ns. Margin that thin is noise: Vivado's placer starts from a slightly different
spot and the result flips. This guide is about adding a few tenths of a nanosecond that stay
there.

## 68.1 The two failing paths

The failing detector build had 20 failing endpoints, all one path:

| delay so far (ns) | what |
|---|---|
| 0.42 | `ex_mem_q.RegWrite`, a flop, fanout 43 |
| 1.62 | LUT2: "forward from MEM?" = `RegWrite && fm1_q`, fanout 33 |
| 2.67 | LUT6: `op_a[0]`, the forwarded operand |
| 4.21 | a LUT and a CARRY4: the jump target adder, bits 0 to 3 |
| 5.36 -> 6.86 | 3 LUTs: misaligned jump -> `exc_early` -> `trap` |
| 7.83 | `retire` |
| 8.89 -> 9.60 | LUT3, then fanout 32 to the clock enables of `minstret` (needed by 9.46) |

The same commit built again with Vivado's extra timing effort missed by 0.381 ns, and this time
every failing endpoint was in the **beamformer**: its history RAM's output, a 17-bit subtract,
then the multiplier's input. A CPU-only fix would just move the miss there, so this guide fixes
both. Everything below is bit-exact; only the beamformer gets one clock of extra latency.

## 68.2 Counting instructions a cycle later

`minstret` counts retired instructions. It is 64 flops, and every one of them had `retire` on
its clock enable. `retire` is the last thing EX knows, because it waits for the trap decision,
so the path ended in a fanout of 64 after the latest signal in the core.

Nothing says the counter has to be updated in the same cycle. Now `retire` only loads one flop,
`ret_q`, and the counter adds `ret_q` the next cycle. The catch is software: a `csrr` of
`minstret` right after an instruction must still count that instruction. So a read doesn't see
the counter itself but `minstret_a`:

```systemverilog
assign minstret_p1 = minstret + 64'd1;          // ready from the flop
assign minstret_a  = !ret_q ? minstret : minstret_p1;
```

The select is a flop and both inputs come from flops, so the read costs one mux. Writes need one
more thought. The spec says that when a CSR instruction writes `minstret`, "the write is done
instead of the increment": the writing instruction doesn't count itself. So `ret_q` is not set
for the writer. An *earlier* instruction's pending count is different: it happened before the
write. If the write replaces the low half, the high half must keep the carry from that count,
so it takes `minstret_a`'s high half, not the counter's.

Is `minstret_a` always what the old counter held? The formal harness keeps the old counter as a
model (`instret_ref`, counting in the cycle of `retire`) and asserts `minstret_a == instret_ref`
in every cycle of every proof (`instret_eq`). Two mutants check the two subtle rules: a write
that drops the pending count from the half it doesn't write (`instret_pend_lost`), and a writer
that counts itself after all (`instret_own_counted`).

## 68.3 A misaligned jump from two bits

A `jalr` traps if its target `rs1 + imm` has bit 1 set. The RTL asked for bit 1 of the target
adder, and Vivado built it from the adder's carry chain (the CARRY4 in the path). But bit 1 of a
sum only needs the two low bits of each input:

```
target[1] = rs1[1] ^ imm[1] ^ (rs1[0] & imm[0])
```

That's one LUT on `op_a[1:0]`. For `jal` the target is `pc + imm`, and bit 1 is `pc[1] ^ imm[1]`
(`pc[0]` and `imm[0]` are 0): all flops, so it is worked out in ID and loaded with ID/EX
(`jmj_q`). Formal checks the new form against the adder's bit 1 (`jmp_flag`).

## 68.4 The forwarding select, all flops now

Guide 64 moved the register-number compares a cycle ahead but left `RegWrite` in the cycle:
`forward from MEM = ex_mem_q.RegWrite && fm1_q`, the LUT2 with fanout 33 at the start of the
path. `RegWrite` can be folded into the flag too. MEM's next `RegWrite` is `ex_mem_d.RegWrite`,
which is late (it waits for the trap decision), but it already goes to the EX/MEM flop's input;
four more flop inputs don't make it later. WB's next `RegWrite` is simply EX/MEM's. So:

```systemverilog
fm1_q <= ex_mem_d.RegWrite && (fw_ld ? fmd[0] : fmq[0]);
fw1_q <= ex_mem_q.RegWrite && (fw_ld ? fwd_d[0] : fwq[0]);
assign fwd_a = fm1_q ? 2'b01 : fw1_q ? 2'b10 : 2'b00;
```

Now `op_a` is one LUT from its three sources (EX/MEM's result, WB's data, the register file),
selected by flops. The checkers from guide 64 (`fwd_flags` in formal, the dv testbench and
`tb_sys`) still compare the selects with the direct compare every cycle.

## 68.5 The beamformer

```
c1  x0 = hist0[...], x1 = hist1[...]     (block RAM)
c2  p3 = (x1 - x0) * f                   (subtract, then the DSP's multiplier)
```

The RAM's clock-to-out is slow (about 2 ns), the 17-bit subtract is four CARRY4s, and a DSP48
wants its A input early. Now the subtract has its own clock (`dx_q`), and the multiply takes
`dx_q`. The valid, first, last, beam and mic tags get one more stage to match. Each beam sample
comes out one clock later; the beamformer has 2,048 clocks per sample and uses at most 576, so
nothing else notices. `make -C beamformer test` (44 tests, including the bit-exact comparison
with the Python model) passes unchanged.

## 68.6 Results

**Cycles:** none of the CPU changes costs a clock. `irqdemo` 131,275, `systest` 278,353,
`infer` 6,517,051, `detect` 1,086,904, `kws` 8,561,484 and `rtos` 25,924,185 cycles, the same
as before, and the riscv-tests (141), the GDB tests and the random instruction regressions
(single-issue, debugger, dual-issue and out-of-order cores, all checking `minstret` against the
instruction-set model) pass. The beamformer's sound-tracking tests (line and ring arrays, with
the camera) and the drone tests pass, and its MAVLink link still loses nothing.

**Estimate** (the core alone with the debug module, Yosys + depth.py, raw ns; guide 31):

| path | before (core main e4fc27d) | after |
|---|---|---|
| WB data -> forward -> ... -> CSR (commit enables) | 9.55 | gone from the list (under 7.9) |
| WB data -> forward -> ALU -> `ex_result` | 9.08 | 8.63 |
| worst path outside the debug module | 9.55 | 9.03 (instruction RAM -> ID/EX, not EX) |

As in guide 64, these are open-source estimates: the real check is the next Vivado build of the
detector, the drone and GPS boards. The debug module's own path (a debugger request into the
CSR file, 10.5 raw here) only runs while the debugger works, and Vivado hasn't reported it.

**Checks added:** formal `instret_eq` (the delayed counter always reads as the old one) and
`jmp_flag` (the two-bit jump check equals the adder's bit 1), and mutants `instret_pend_lost`,
`instret_own_counted`, `mis_jalr_carry`, `fwd_mem_we_stale`: all caught.

## 68.7 What's left

If the next ex_mem path shows up, it will be the ALU result itself: `op_a` -> the adder ->
`ex_result` (the ALU, the CSR read and the M unit's answer muxed together) -> the EX/MEM flop.
That one has no cheap fix: the add has to happen in the cycle.
