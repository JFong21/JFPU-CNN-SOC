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

### The ALU's own copy

The first Vivado builds with these changes met timing on the detector (+0.165 ns) and on GPS
(+0.048 ns, where main needed extra effort), but the drone missed by 0.38 ns at default effort:

```
fm1_q (fanout 66, 1.3 ns of wire) -> op_a -> alu_op_a (the ALUSrcA mux, fanout 19)
      -> the adder's carry chain -> ex_result -> 8 copies of the EX/MEM flop (1.6 ns of wire)
```

Was the new flag to blame? No: `fm1_q` reaches `op_a`'s LUT at 1.77 ns, where the old
`RegWrite` -> LUT2 -> fanout-33 route reached it at about 2.6 ns. With extra effort the same
commit met timing on the drone too. It is placement: the drone's block RAMs are 98.9% used,
so everything is spread out. But two things on that path are cheap to remove. After `op_a`, the
ALU's input goes through one more mux, `ALUSrcA ? pc : op_a`. And one flag drives everything
that uses `op_a` (the ALU, the branch compare, the jump target, the store data, the CSR source).

So the ALU gets its own copy of the selects, with the ALUSrc mux folded in:

```systemverilog
am1_q <= ex_mem_d.RegWrite && (fw_ld ? fmd[0] && !id_ex_d.ALUSrcA : fmq[0] && !id_ex_q.ALUSrcA);
assign alu_a_reg = id_ex_q.ALUSrcA ? id_ex_q.pc : id_ex_q.rs1_val;     // all flops
assign alu_op_a  = am1_q ? ex_mem_q.ex_result : aw1_q ? wb_fwd : alu_a_reg;
```

A forward is only selected when the ALU takes the register. `pc`-or-register is worked out from
flops in parallel. `alu_op_a` is one LUT from its sources, and `fm1_q` keeps only the other users.
Formal `alu_ops` checks `alu_op_a`/`alu_op_b` against the old form in every valid cycle, and
mutant `alu_fwd_srca` (a forward selected for `auipc`) is caught.

## 68.5 The voice detector

With extra effort the drone's worst path moved to its voice detector: picking the best
autocorrelation lag of a frame. A later lag has to beat the best by 1/8, so the enable of the
best-lag registers was

```systemverilog
rac_3 > bestr + (bestr > 0 ? (bestr >>> 3) : 0)     // a 40-bit add, then a 40-bit compare
```

which is 15 CARRY4s in a row. The bar only changes when `bestr` does, so it gets its own
register, written from `rac_3` in the same cycle `bestr` is: `bestthr <= rac_3 + (rac_3 > 0 ?
(rac_3 >>> 3) : 0)`. The enable is now one compare of two flops. The voice tests (bit-exact
against the model) pass unchanged.

## 68.6 The beamformer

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

## 68.7 Results

**Vivado** (100 MHz, default effort, before the ALU copy and the voice detector fix): DDR2
detector +0.165 ns (was +0.082 / -0.141), GPS +0.048 ns (needed extra effort before), drone
-0.379 ns at default effort and +0.037 ns with extra effort (section 68.4). The worst detector
path is now in the accelerator, not the CPU.

With the ALU copy and the voice detector fix (default effort, no critical warnings): drone
+0.069 ns (was -0.379), DDR2 detector +0.198 ns, GPS -0.027 ns on one endpoint, a different
path (the debug module's memory address -> the data bus decode -> the GPS unit), 71% routing:
placement. With extra effort (`-effort ExtraTimingOpt`, now GPS's build setting) GPS meets
timing by +0.275 ns.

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

**Checks added:** formal `instret_eq` (the delayed counter always reads as the old one),
`jmp_flag` (the two-bit jump check equals the adder's bit 1) and `alu_ops` (the ALU's own
selects give the old inputs), and mutants `instret_pend_lost`, `instret_own_counted`,
`mis_jalr_carry`, `fwd_mem_we_stale`, `alu_fwd_srca`: all caught.

## 68.8 What's left

If the next ex_mem path shows up, it will be the ALU result itself: `alu_op_a` -> the adder ->
`ex_result` (the ALU, the CSR read and the M unit's answer muxed together) -> the EX/MEM flop.
That one has no cheap fix: the add has to happen in the cycle.
