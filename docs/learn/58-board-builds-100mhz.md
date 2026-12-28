# 58. Getting the learning and language-model boards to 100 MHz

Guide 52 left the two board builds of guides 47 and 51 estimated just over 10 ns. Then the first
real Vivado runs (2023.2, PR #73) gave the answer the estimate couldn't: both **miss 100 MHz by
about 0.8 ns** after place and route (learning build WNS -0.795 ns, language model -0.789 ns),
and both meet 50 MHz. In both, Vivado's worst path ran **from a peripheral's block RAM into the
CPU's pipeline**; in an earlier language-model run it was
`u_mve/ymem_reg` (the engine's Y buffer) to `id_ex_q.rs1_val[30]`.

This guide removes that path, plus the four next-worst paths the open-source estimate (guide 31)
shows, at a cost of **one clock per CPU read of a block-RAM peripheral** in these two builds and
one clock per learning-engine command. Vivado runs on the PC only, so **every number below is
an estimate until the next Vivado build**; section 58.5 says what to look at then.

## 58.1 Why a RAM read into the CPU is slow

The core's data bus (guide 6) is built so that a slave that answers on the next clock costs
nothing: the request goes out in MEM, the answer arrives in WB, and WB hands it straight on.
For a load, "straight on" means: through `soc_bus`'s AND-OR of all slaves' read data, through the
core's load alignment (byte or halfword, sign extension), and into the register file's
write-first bypass, which feeds the ID/EX register of the instruction behind it.

In the small builds the RAM slaves (the MNIST accelerator's activation, weight and bias buffers,
the image ROM, and slot 8's engine: `mve` or `odl`) answered on the next clock by putting the
**block RAM's own output** on the bus. A 7-series block RAM without its output register takes
about 2.45 ns from the clock edge to valid data, against 0.46 ns for a flip-flop. And these RAMs
sit wherever the placer puts the peripheral, often across the chip from the CPU. So that one path
had the slowest possible start, nine or more levels of logic, and the longest wires on the chip.
Synthesis estimates can't see the wires; that is why the estimate ranked this path around
9 ns while Vivado's routed report put it at 10.8.

## 58.2 Registering the read: `RD_REG`

The detector build (BIG) solved this long ago (guide 26): its big memories register their read
data and ack on the **second** clock. The core already waits for a late ack (the access sits in
WB and the pipeline holds), so nothing else changes. This guide gives the small builds the same
option, as a parameter of `soc_fabric`:

```
parameter bit RD_REG = !BIG && (LLM || LEARN)
```

With `RD_REG`:

| slave | what changed |
|---|---|
| `accel_top` (act0, act1, wbuf, bias) | new `BUS_REG` parameter (default `BIG`); `act_buf` gets `A_REG`, so only port A (the bus) is registered and the engine keeps its one-clock port B |
| `image_rom` | new `RD_REG` parameter and a `we` input (writes still ack on the next clock) |
| `mve`, `odl` | new `RD_REG`: every read answered from a flop, a clock later |
| `soc_bus` | `slow_rd` also covers those slaves' reads, so the bus's own ack flop (guide 34) still predicts every ack |

Writes are unchanged: they still ack on the next clock. Register reads of `mve` and `odl` are
delayed too, not only their RAMs, so `slow_rd` needs no address bits inside slot 8.

The rule from guide 34 still holds: **a slave whose latency changes must change `slow_rd` in
`rtl/soc_bus.sv` and in `formal/bus/fabric_formal.sv`**. The formal harness keeps its own map of
which reads are slow, written from `soc_pkg`'s windows rather than copied from the RTL, so a
slave that answers on the wrong clock fails the proof (`p_ack_lat`, `p_agree`, `p_slaves`).
Five new mutants check that it does: slot 8 left out of the map, `odl` acking early, `mve`
acking early, the image ROM acking early, and the small accelerator's activation buffers left
unregistered (`formal/mutate.py bus_rdreg_*`).

## 58.3 Four more paths

With the RAM path gone, the estimate's list was led by paths it could see. Each fix is local and
keeps every program's results bit for bit:

1. **The debug trigger's subtraction** (11.4-11.9 ns estimated, the worst in both builds). A
   load/store trigger compares `rs1` with `tdata2 - imm`, and the core precomputes the
   subtraction in ID. But `imm` comes out of the control unit and `imm_gen`, so the 32-bit
   carry chain started late. Only loads and stores read the result, and their immediate is the
   I-type field (loads), the S-type field (stores) or zero (amos). So the core now subtracts both
   fields straight from the instruction bits, in parallel, and the opcode picks one afterwards.
2. **The debugger's "no such CSR" check** (11.2 ns). An abstract register write was decoded
   against the whole CSR map in the same clock as the write itself, so that decode sat in front of
   every CSR's write enable. Now `dbg_csr_err` is a flop, and the core grants an access the clock
   after the request first shows. The debug module holds its request until the ack, so the flop
   always answers for the right address. Each register access now takes two clocks instead of one,
   which only the debugger notices.
3. **The learning engine's start** (11-12 ns). A write to `odl`'s `CTRL` decoded the address and
   the data bit straight into the enables of about 360 flops that a start loads. Now the write is
   caught in `go_q` and the engine starts from it a clock later. `BUSY` already includes the
   waiting clock, so a `STATUS` read right after the write sees it, and writes dropped while
   busy are dropped then too. `DONE` still clears with the write itself.
4. **The MNIST accelerator's tile end** (10.5-11 ns). `k == k_len - 1` and `k == p_len - 1` each
   ran a subtractor in front of a compare whose result resets a dozen counters. The two ends are
   now registers set one clock after the lengths (`k_last`, `p_last` in `CFG2`).

One more change was tried and dropped: granting the debugger's bus access from a flop, like the
page-table walker's. It moved nothing in the estimate (the grant was already a single LUT of
flops) and added a protocol risk, so it isn't in.

## 58.4 Results

Before and after, the same session and the same tools (Yosys 0.60 + depth.py, raw x 0.865 =
estimated Vivado post-synthesis delay; guide 31 measured about 0.5-1 ns of noise between runs on
SoC-level paths):

| estimated worst path | before | after |
|---|---|---|
| learning build (`nexys_a7_learn_top`) | 9.84 ns (11.37 raw): debug trigger subtraction | **9.13 ns** (10.55 raw): CPU memory into decode |
| language model (`nexys_a7_llm_top`) | 10.30 ns (11.91 raw): debug trigger subtraction | **9.37 ns** (10.83 raw): data cache into instruction cache |
| peripheral RAM into the CPU (Vivado's path) | 2.45 ns RAM start, about 9 ns estimated, 10.8 routed | gone: the RAM stops at a flop next to it |

Size (Yosys, flattened): learning build 17,092 -> 16,994 LUTs, 10,839 -> 11,067 flip-flops;
language model 17,999 -> 18,156 LUTs, 11,176 -> 11,407 flip-flops. Block RAMs and DSPs unchanged.
Full lists: `study/timing/results/learn_top_paths.txt`, `llm_top_paths.txt`.

What the extra clocks cost:

| | before | after |
|---|---|---|
| language model, cycles per character over the whole context | 520,794 (192/s) | 527,161 (190/s) |
| language model, first 16 characters | 383,621 (261/s) | 389,184 (257/s) |
| learning build, 500 training steps (`make learn-test`) | 439,524 | 439,527 |
| learning board top, 400 steps (`make learn-board-test`) | 351,624 | 351,627 |

About 1.2% for the language model, whose firmware reads the Y buffer after every product; three
clocks for a whole training run. Everything else is identical, text and weights included.

How it was checked:

- `formal/bus/fabric.sby`: every build's prove and cover task passes, including `prove_llm` and
  `prove_learn` with the new map; 9 bus mutants caught, including the five new ones.
- `formal/odl/odl.sby` (the harness now tells `run`, the engine working, from `busy`, which
  includes the waiting clock) and `formal/accel_engine/accel_engine.sby` (new invariant
  `h_last`: the precomputed ends equal the lengths minus one from `CFG3` on) prove.
- `make learn-test`, `make learn-board-test`, `make llm-test`: pass, results unchanged.
- The core: `formal/equiv.sh` proves the core with `DEBUG = 0` unchanged (default, synchronous
  memories, MMU with caches). With `DEBUG = 1`: `make debug-test` (stock OpenOCD and GDB,
  24 checks), `make sys-dbg-test`, and the DebugTest random regression in all four memory
  configurations.

## 58.5 What's left, and what to look for in Vivado

The estimate now shows nothing over 9.4 ns, and the remaining list is flat: the CPU's memory into
decode and the load-use flags (guides 34 and 37), the data cache into the instruction cache, the
debug module's bus access into the timer compare, the bus ack into the CSR enables. A flat list is
the sign the easy part is done (guide 55).

The estimate can't see wires, and Vivado's last answer was decided by them. So when the PC is
free, rebuild both tops with the usual flow (guides 47 and 51) and read the worst paths:

- **If WNS >= 0**: 100 MHz is closed. Program the boards as the pc-steps say.
- **If the worst path still crosses the chip**, the likely one is the other direction: the CPU's
  bus address and write data fanning out to every slave's write enables (fanout over 100;
  10.3-10.6 ns raw in the estimate from the debug module's bus grant, a little less from the
  CPU's own MEM stage). The fix would be a register stage on the request side of the bus, which
  costs a clock on every peripheral access and changes `soc_bus`'s ack prediction and the
  formal harness's latency model.
- **If it is inside the CPU**, it is one of the paths above, and `-clk_mhz 50` is still the
  fallback that is known to meet timing.
