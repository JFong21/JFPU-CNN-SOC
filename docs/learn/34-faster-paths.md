# 34. Shortening the two slowest paths, for free

Guide 31 built an open-source timing estimate of the detector build and left two paths at
roughly 11 ns against the 10 ns a 100 MHz clock allows:

- **instruction memory -> load-use check -> `pc_en`**: the core's hazard-to-enable path
- **a slave's ack -> the core's stall -> the whole pipeline**: the path guide 26 warned about

Both are fixed here without adding a single cycle: every firmware test and every simulation
runs the same number of clocks as before. This guide is about how: in both cases the slow
signal was *known earlier* than the design used it.

**Every number here is the open-source estimate of guide 31, not Vivado.** The next Vivado
build on the PC is still the answer.

Files: `ip/riscv-core/rtl/rv32i_hazard_unit.sv`, `rv32i_datapath.sv`, `rv32i_pipe_id_ex.sv`
(the core, jfpu_riscv), `rtl/soc_bus.sv` (the SoC), `study/timing/results/` (the numbers).

## 34.1 What a path is made of

A path starts at a register's clock edge and ends at the next register's input, which has to
be settled a little before the next edge. In between: the time for the first register's output
to appear (clock-to-out), the logic (LUTs, carry chains) and the wires. Two things make a path
long that have nothing to do with how clever the logic is:

- **Block RAM clock-to-out is slow**: about 2.5 ns before its data even leaves the RAM (a
  flip-flop takes about 0.5 ns). Anything computed from a BRAM's output starts 2 ns behind.
- **Fanout costs wire**: a signal that drives 150 flip-flops spreads across the chip, and the
  estimate charges up to 1.6 ns for that one net. The core's stall drives every pipeline
  register's enable.

So the worst paths are the ones that start at a BRAM *and* end at a high-fanout enable. The core
had one of each.

## 34.2 Path 1: catching a load's consumer one stage later

A load's data comes back in WB (guide 26), so an instruction that reads the loaded register
right behind the load has to wait. The core used to check this in ID:

```
ID:  the instruction just fetched   <- does it read the register the load in EX writes?
EX:  the load
```

With a block-RAM instruction memory (`IMEM_SYNC=1`, as on the board) the instruction in ID *is*
the BRAM's output. The check was: BRAM clock-to-out (2.5 ns) -> pick the right BRAM of the eight
(a LUT) -> the valid gate (a LUT and a 130-load net) -> compare register numbers (four LUTs) ->
`pc_en`, which drives 90 enables. About 11.9 ns.

The fix is to ask the same question one stage later, when both instructions sit in pipeline
registers:

```
EX:  the consumer, from ID/EX       <- does it read the register the load in MEM writes?
MEM: the load, from EX/MEM
```

Every input is now a flip-flop, so the check settles about 2 ns after the clock, and the BRAM
output only has to reach the ID/EX register's data inputs.

**Why it costs nothing.** The consumer used to wait in ID for exactly the cycles the load needed
to deliver; now it waits the same cycles in EX. With a block-RAM data memory (`DMEM_SYNC=1`) the
load's data is not forwarded out of WB at all (guide 11's timing fix), so:

| consumer | before: waits in ID while the load is in | now: waits in EX while the load is in | bubbles |
|---|---|---|---:|
| right behind the load | EX, then MEM | MEM, then WB | 2 |
| two behind | MEM | WB | 1 |

The instruction behind the consumer waits in ID just as it used to. Same bubbles, so the same
cycle count: the core's 30 firmware tests take exactly as many clocks as before in all four
memory setups.

**What waiting in EX needs.** The M extension (guide 28) already had an instruction waiting in
EX: IF, ID and EX hold, MEM and WB drain, and EX/MEM gets bubbles. Load-use joins it, with two
extra rules:

1. **EX commits nothing while it waits**: no register write, no store, no trap, no CSR write,
   no redirect, and the multiply/divide unit doesn't start. Its operands aren't all in yet, so
   its branch compare might even say "taken" on a stale value; the hold outranks the redirect.
2. **Operand refresh.** While the consumer waits, the instructions ahead of it drain out of MEM
   and WB, and the forwarding paths it was counting on go with them. Say `x5` is written by an
   `add` two ahead and the load writes `x6`: in the first wait cycle the `add` is in WB and
   forwarding gives `x5`, in the next it has left. So while EX waits, whatever WB writes to the
   register file is also written into ID/EX's `rs1_val`/`rs2_val` if the register numbers
   match. That is exactly the value the register file would give it now, and it is how the
   load's own data reaches the consumer with `DMEM_SYNC=1` (written in as the load leaves WB).

**Computing the answer a cycle ahead.** That first version had a catch the core-alone estimate
showed: the EX-side compare (three LUTs) now fed straight into everything that must not happen
while EX waits (CSR writes, traps, the M unit's start) and the pipeline enables, and the core's
worst path got *longer*, 10.35 -> 11.57 ns raw. The compare's inputs are flops, but the
answer can be known a cycle earlier still. Where will the instructions be next cycle?

- the pipeline moves on: EX will hold what is in ID now, MEM what is in EX now, WB what is in
  MEM now. So compare ID's register numbers against the instructions in EX and in MEM
- EX is held: EX keeps its instruction, MEM gets a bubble, WB gets what is in MEM now. So the
  "load in MEM" flag clears and the "load in WB" flag is this cycle's EX-against-MEM compare
- the bus freezes everything: keep the flags

Two flops, `hit_mem` and `hit_wb`, hold the result, and `load_use` is one LUT from them. The
compare's depth moved onto the flops' data inputs, which have nothing else to drive. It does
start from the instruction memory again (ID's register numbers), but now it ends at two D
inputs instead of at every enable in the pipeline. The direct compare is kept next to it for
checking only: the core's cocotb testbench stops and formal fails (`ld_flags`) the first cycle
they disagree.

**A smaller one.** After that change the next path was BRAM -> illegal-instruction check ->
ID/EX's trap bit, still through the valid gate's 130-load net. That net existed because the
register numbers in ID went through the gate on their way to the register file. A bubble's
register numbers don't matter (it writes nothing and its `uses_rs1/2` are off), so they now
skip the gate, and the gate only feeds the decoder.

## 34.3 Path 2: the bus already knew when the ack was coming

Each Wishbone slave acknowledges a request from a flip-flop. The bus ORs the ten slaves' acks
(plus nested ORs inside the video and accelerator blocks) and the core uses the result to decide
whether the whole pipeline holds this cycle (guide 26):

```
slave ack flop -> OR -> OR -> OR -> core stall (150 loads) -> pipeline enables, timer, CSRs,
                                                         -> the next request's strobe -> slaves
```

Registering the ack would cut it, but every bus access would then take a cycle longer.

The trick: **the latency of every access is fixed by the address**. Every slave acks on the next
cycle, except a read of one of the big memories in the detector build (the activation, weight
and bias buffers and video_eth's RAMs), which acks on the second. The formal bus proof
(`formal/bus`, guide 15) already proves exactly that, for every address and every history. So
`soc_bus` works out on the request which cycle the ack is due and keeps it in its own flop:

```systemverilog
ack_q     <= (req && !slow_rd) || slow_pend;   // m_ack = ack_q
slow_pend <= req && slow_rd;
```

The core's ack now comes straight from one flip-flop, in the same cycle as before. The read data
still comes from the slaves, gated by their own acks.

**What keeps this honest.** If a slave's latency ever changed and `slow_rd` didn't, the core would
take a read before its data arrived. Three things catch that:

- formal: `p_slaves` (each slave acks exactly when the address map says) and a new `p_agree`
  (the bus's ack equals the OR of the slaves' acks); a mutant that forgets the bias buffer in
  `slow_rd` fails the proof
- simulation: `soc_bus` stops with an error the first cycle its ack and the slaves' differ
- `test_bus` now models the slow reads, with its own independent copy of the map

## 34.4 Results

Detector build (WMEM=1), depth.py estimate, worst path per pair of blocks (`build/timing/
soc_wmem1/paths.txt`, `study/timing/results/soc_paths.txt`). ns est = raw x 0.865.

| path | before | after |
|---|---:|---:|
| instruction memory -> `pc_en` | 11.9 | gone (the enables no longer depend on the BRAM) |
| slave ack -> stall -> timer / PC / CSRs / weight cache | 10.4-11.1 | gone (ack from a flop) |
| instruction memory -> ID/EX | 11.0 | 9.8 |
| instruction memory -> the load-use flags | (new) | 9.8 |
| the core's worst now: EX/MEM address -> timer's compare (`irq_timer`) | 6.7 (the ack arrived later) | 10.0 |
| 100 MHz domain's worst now: accelerator config register -> requant | 10.0 | 10.0 (not touched) |

ABC maps the core a little differently on every run, so paths outside a change move by up to
~1 ns between runs (guide 31.5): the timer path went 9.5, 9.5, 10.0 over the three runs of this
work without its logic changing. Size: 24.0k -> 23.9k Yosys LUTs, flops +20.

The core alone, out of context (`study/timing/core/run_core.sh`, raw ns, and nextpnr's
post-route Fmax over six seeds for the board's setup; `results/core_versions.csv`):

| IMEM / DMEM | before (85dfa65) | after (1d0a7df) | worst path after |
|---|---:|---:|---|
| BRAM / BRAM (the board's) | 10.35 (IMEM -> `pc_en`) | 10.90 | WB forward -> CSR write data |
| LUTRAM / LUTRAM | 12.06 | 12.13 | WB load extend -> forward -> CSR |
| BRAM / LUTRAM | 12.47 | 11.15 | WB load extend -> forward -> CSR |
| LUTRAM / BRAM | 11.26 | 10.48 | WB forward -> CSR |
| nextpnr, BRAM / BRAM, median of 6 seeds | 66.3 MHz (63.9-69.4) | **71.4 MHz** (66.8-76.0) | |

The board's setup looks *slower* post-synthesis: its worst path is now the WB-forward -> CSR path,
which was already there at 10.32 before (second on the list) and came out 0.6 ns longer in
this run of ABC; an earlier run of the same logic (with a dead debug check still in it) gave
9.93. After place and route, where the real wires are, the core is about 8% faster on the median
of six seeds. nextpnr is 30-45% pessimistic against Vivado (guide 31.2), so read the ratio, not
the MHz.

## 34.5 How it was checked

- core: `make test` (unit testbenches incl. exhaustive hazard unit, firmware in 4 memory
  setups and M_EXT=0); cycle counts identical to before on every firmware test
- core: cocotb + pyuvm `make -C dv regress` in all four setups, 100% of the 1342 functional
  bins; the bins that described the ID-side check now describe the EX-side one (names kept)
- core: formal `run_all.sh`, all 39 tasks, plus `ld_flags` (the flags equal the direct compare)
  in every task; the M unit's wait bound (`mdu_live`) no longer counts the cycles an M
  instruction first waits on a load. `mutate.py` has five new mutants (no operand refresh, EX
  commits while waiting, a waiting store reaches memory, the M unit starts early, the held
  case's flag update dropped), all caught, and the hazard mutants were moved to the new code
- SoC: `make -C dv bus bus_big bus_kws fabric fabric_big`, the bus formal proof in all three
  builds, the firmware programs and the full-chip tests

## 34.6 The idea to keep

Before paying a cycle to cut a path, ask when the slow signal is *really* known. A load-use
hazard is known one stage later from registers alone; a bus ack is known on the request. Moving
the question to where the answer is already in a flip-flop shortens the path and keeps the
cycles.
