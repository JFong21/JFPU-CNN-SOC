# 15. Formal verification

Everything in [guide 12](12-verification.md) works the same way: pick some inputs, run the
design, compare against a model. However many tests you run, they are samples. A bug that
needs one particular sequence nobody thought of survives every one of them.

Formal verification asks a different question. Instead of *"does it work on these
inputs?"* it asks *"is there **any** input sequence that breaks this property?"* A solver
searches all of them at once, mathematically, and comes back with either a proof that none
exists or the exact cycle-by-cycle trace of one that does.

This guide explains how that works, then walks through every proof in `formal/` (and the
core's in `ip/riscv-core/formal/`), including the two real bugs it found in RTL that had
already passed thousands of simulated runs and 100% coverage.

## 15.1 Why bother, when simulation passes?

Look at the numbers. The 8x8 systolic array takes 16 new bytes every cycle: that is
2^128 possible inputs *per cycle*. Twenty cycles of history is 2^2560 sequences. A
simulation running a billion cycles a second for the age of the universe tests a
fraction of them too small to write down. Coverage (guide 12.6) tells you which *lines and
bins* you hit, not which *combinations*.

Formal does not enumerate. It turns the design into a giant logic formula and asks a SAT/SMT
solver whether the formula "the property is false at some cycle" can be satisfied. Solvers
are very good at this because they learn from dead ends: once they find that "if the engine
is in WAIT then the array inputs are zero", they never explore a branch that contradicts it
again.

Three things make formal worth learning on this project:

- **It finds the bugs that need a weird timing.** Both bugs below needed two CSR writes a
  couple of cycles apart, in an order no test and no firmware ever used.
- **It forces you to write down the contract.** To prove the engine correct you must say
  exactly what the array needs from it ("zeros for 14 cycles before a LOAD"). That sentence
  did not exist anywhere before, and the engine broke it.
- **It is how industry signs off control logic** (bus bridges, arbiters, FIFOs, CPU
  pipelines). riscv-formal, which section 15.11 imitates, is how many open RISC-V cores are
  checked.

## 15.2 Three statements: assert, assume, cover

A formal harness is a small Verilog module that instantiates the design and adds three
kinds of statement:

| statement | means | example |
|---|---|---|
| `assert(p)` | prove `p` holds in every reachable state | `assert(ack == stb_q)`: ack exactly one cycle after strobe |
| `assume(p)` | only consider input sequences where `p` holds | `assume(!busy \|\| cfg == cfg_q)`: config is stable while busy |
| `cover(p)` | find one trace where `p` happens | `cover(done && !err)`: a whole run completes |

Every input you do not constrain is **free**: the solver picks it, every cycle, adversarially.
So assumptions are where you encode the environment's promises, and they are also the
biggest risk in formal: an assumption that is too strong silently throws away the very
traces that contain the bug. An assumption that contradicts itself throws away *all*
traces, and then every assert "passes" vacuously.

That is what `cover` is for. Every harness here has covers that show the interesting
behaviour still happens under the assumptions (a full accelerator run, a whole UART frame,
a load-use stall). If a cover is unreachable, the proof proves nothing. Treat a passing
proof with no passing covers as a failing proof.

## 15.3 How the solver proves things: BMC and k-induction

**Bounded model checking (BMC).** Unroll the design k cycles from reset: k copies of the
logic, each copy's flops feeding the next. Ask the solver: is there an input to these k
copies that makes some assert false at some cycle? If not, no bug is reachable *within k
cycles of reset*. BMC is great at finding bugs (the trace it returns is the shortest one)
but on its own it proves nothing about cycle k+1.

**k-induction** removes the bound. It runs two checks:

1. **Base case:** BMC for k cycles from reset. Nothing fails.
2. **Induction step:** start from *any* state at all (not just reachable ones), assume the
   asserts held for k cycles in a row, and show they still hold on cycle k+1.

If both pass, the property holds forever: base case gets you through cycle k, and the step
carries you from any k good cycles to the next one. `mode prove` in a `.sby` file does both.

The catch is the word *any* in the step. The solver may start in a state the design can
never reach, say the engine in WAIT with `wcnt = 40` when WAIT only counts to 16, and the
property may fail from there. The step then fails even though the design is correct. sby
reports this as `UNKNOWN` (the base case passed, the step did not) and gives you the
induction trace `trace_induct.vcd` to look at.

The fix is a **helper assertion** that rules out the unreachable state: `assert(wcnt <
WAIT_CYC)` in WAIT. A helper is itself proved (it is an assert like any other), and once
proved the step may lean on it. Strengthening the property until it is inductive is the
real skill in formal. All the `h_*` asserts in `formal/` are helpers, each one a true fact
about the design that the solver could not work out within k cycles by itself. Reading them
is a good way to learn what the design's invariants really are.

```
   reachable states            k-induction step starts here, too
   ┌───────────────┐          ┌───────────────────────────────┐
   │ reset ─► ... ─┼─ ok ...  │ unreachable state ─► ... ─► ✗ │  <- add a helper
   └───────────────┘          └───────────────────────────────┘     that excludes it
```

## 15.4 The tools

All open source, all installed by `formal/setup.sh` (two `pip install`s, no compiler):

| tool | job |
|---|---|
| **Yosys** | reads the RTL and turns it into a netlist (`yowasp-yosys`, a WebAssembly build) |
| **slang** (`read_slang`) | Yosys' SystemVerilog frontend: structs, packages, unpacked array ports, all of which this RTL uses and Yosys' own parser can't read |
| **SymbiYosys** (`sby`) | the driver: reads a `.sby` file, runs Yosys, runs the engine, writes traces |
| **yosys-smtbmc** | turns the netlist into SMT-LIB formulas, one per cycle, and talks to the solver |
| **Yices 2** | the SMT solver doing the actual search (`yices-solver` on pip) |

A `.sby` file, annotated (`formal/requant/requant.sby`):

```ini
[tasks]          # named runs; "sby -f requant.sby prove" runs one
prove
cover

[options]
prove: mode prove        # k-induction
prove: depth 6           # k
cover: mode cover
cover: depth 8

[engines]
smtbmc yices             # unroll to SMT, solve with Yices

[script]                 # Yosys commands: read the RTL + harness, flatten it
read_slang -j 1 -D FORMAL requant.sv requant_formal.sv --top requant_formal
prep -top requant_formal

[files]                  # copied into the work directory
../../rtl/accel/requant.sv
requant_formal.sv
```

`sby -f requant.sby prove` creates `requant_prove/`. The last line of `logfile.txt` says
`DONE (PASS)`, `DONE (FAIL)` (a real counterexample, in `engine_0/trace.vcd`) or
`DONE (UNKNOWN)` (the induction step failed: look at `engine_0/trace_induct.vcd` and
think about which helper is missing).

Three tool notes that cost time to discover:

- `read_slang` ignores `(* anyconst *)`. To get a free constant, use a flop with no reset
  and no initial value that only reloads itself: `always @(posedge clk) wi <= wi;`. Formal
  starts every uninitialized flop at any value, and this one then never changes.
- Hierarchical references work (`dut.g_r[i].g_c[j].u_pe.prod`), so harnesses can look
  inside the design without adding debug ports. Enum constants inside the DUT
  (`dut.WAIT`) do not; use the numeric value.
- Give every assert a label (`p_ack: assert(...)`). sby reports failures by label.

## 15.5 requant: a reference model, written differently

Start with the simplest harness, `formal/requant/requant_formal.sv`. The spec is one line of
Python (`ml/intmodel.py`):

```
prod = acc * M;   if S > 0: prod = (prod + 2^(S-1)) >> S;   y = clamp(prod, relu ? 0 : -128, 127)
```

The harness feeds `requant` free inputs every cycle, keeps its own 4-deep copy of them, and
asserts that `y` four cycles later equals its own computation. The reference is
deliberately written another way: "round half up, then shift" equals "shift, then add the
last bit shifted out", and the clamp is two separate saturations. If the harness copied the
RTL's expression, a shared misunderstanding would prove itself correct.

It proves in under two seconds for all 2^32 accumulators × 2^16 multipliers × 32 shifts ×
ReLU on/off. Simulation covered a few thousand of those.

**The multiplier lesson.** The first version computed `acc * M` in the harness too, with its
own `*`. That never finished. Proving that two different multiplier circuits give the same
answer is one of the classic hard problems for SAT solvers, even at 8 bits: the solver has
to rediscover arithmetic bit by bit. The fix is to *not ask*: the harness multiplies the
same two registers the RTL multiplies (`dut.acc1 * dut.m1`), Yosys merges the two identical
multipliers into one, and the check reduces to "the right operands, the right width, the
right cycle". `*` itself is trusted, like `+`. Everything after it (rounding, shift, clamp,
ReLU, valid timing) is proved exactly. Knowing what to leave out is half of writing proofs
a solver can finish.

The harness also states requant's one requirement on its user: `S` and `relu` are not
registered with the data, so they must not change while a value is in the pipeline. It is
an `assume` here, and accel_top proves it (15.8).

## 15.6 pe_array: the systolic array computes a matmul

`formal/pe_array/pe_array_formal.sv` proves what guide 3 explains: PE(i,j) sees the act byte
fed on lane i and the weight byte fed on lane j *in the same feed cycle*, i+j cycles later,
and accumulates their product onto the bias.

Three properties, each easy for the solver on its own:

- **p_pipe (the dataflow).** Every pipeline register in the array, each edge-skew stage and
  each PE's `a_out`/`b_out`, holds exactly the byte the spec says: lane i's byte from
  i+j cycles ago. No arithmetic at all, so this proves for 8x8 in seconds.
- **p_prod.** Each PE's product register is last cycle's `a_in * b_in`. The harness uses the
  same merged-multiplier trick as requant.
- **p_timing.** `acc[i][j]` equals `bias[j]` plus the sum of those products since the last
  load, for every PE, every cycle.

Together they are the theorem: `acc[i][j] = bias[j] + Σ_k act_i[k] · wt_j[k]`, with feed k
landing in cycle k+i+j+2. Once the last i+j+1 feeds were zero, nothing is in flight and acc is
the finished dot product. A separate bounded task, `bmc_matmul`, also compares the far corner
PE with a plain untimed matmul written in four lines; it limits bytes to -2..2, because
comparing two differently ordered sums of full 8-bit products is the multiplier problem again.

Two techniques worth stealing:

**No warm-up: assume, then assert.** The array's flops have no reset, so in formal they
start at any value. A harness that keeps its own history of the last 14 feeds would need 14
cycles before its history means anything, and the induction step would have to look 14+
cycles deep. Instead, the harness *assumes* in cycle 0 that its history equals whatever the
array holds ("these are the bytes fed before we started watching"), then *asserts* it from
cycle 1 on. Every register is now tied to the model in every cycle, and induction needs
depth 2. This turns a proof that never finished into one that takes 33 s at the real 8x8.

**Sizes.** The array is parameterized, and the proof runs at 2x3, 3x2, 4x4 and 8x8. The small
non-square ones catch row/column mix-ups in seconds and give short traces when something
breaks; 8x8 is the shipped size.

**The contract.** The array needs one thing from whoever drives it: *in the N+M-2 cycles
before a LOAD, every byte fed is zero*, or a product from the previous tile still travelling
through the skew lands on top of the new bias. It is an `assume` in this harness. Next
section proves the engine provides it, and that is where the first bug was.

## 15.7 accel_engine: assume-guarantee, and a real bug

Proving the whole accelerator at once (64 multipliers, 8 requant pipelines, the FSM, the
address arithmetic) would drown the solver. Instead, each block is proved against its
neighbours' *contracts*: pe_array assumes "drained before LOAD"; the engine harness asserts
it. This is **assume-guarantee** reasoning, and it is how formal scales to big designs.

`formal/accel_engine/` replaces `pe_array` and `requant` with empty stubs (`stubs.sv`):
their outputs become free, which is fine because this proof is about *control*. The solver
plays the CSR block and every memory. Proved, for both builds (MNIST: BIG=0, 8 columns;
detector: BIG=1, 16 columns):

| property | what it says |
|---|---|
| `p_load_drained` | pe_array's contract: zeros on its inputs for ARRAY_LAT-2 cycles before every LOAD |
| `p_drain_settled` | when DRAIN reads kernel f, the last 8+f feeds were zero: every PE in that column is final |
| `p_wr_busy` | the activation buffer and SCORE are only written while BUSY: once DONE or SOFT_RST hands the buffers back to the CPU, nothing from the engine is still on its way |
| `p_rd_busy` | reads only while BUSY (BIG: or one cycle after, as it registers the request) |
| `p_raw_nowrite` | a raw (SCORE) run never writes an activation buffer |
| `p_done`, `p_done_pulse`, `p_err` | DONE is one cycle long, exactly when BUSY drops; ERR only with it |

**The bug.** The first induction run came back `UNKNOWN` on `p_load_drained`. The induction
trace showed: FEED, then SOFT_RST, then START straight away, then LOAD. That looked
reachable, so a BMC run from reset (`bmc_small`) went looking, and found it at cycle 32:

```
cycle  16  SOFT_RST arrives mid-FEED       engine -> IDLE; its last read is still on its way
cycle  18  that read's bytes reach the array's edge registers
           START (the earliest accel_top allows after a SOFT_RST)
cycle  19-31  CFG1..3, CHECK, BIAS (9 cycles)
cycle  32  LOAD: every acc <= bias
cycle  34  the stray bytes from cycle 18 reach PE(7,7)'s accumulator, 14 + 2 cycles
           after the edge: on top of the new bias
```

PE(7,7) of the new run's first tile would add a stray product from the aborted run. Only
that one PE, only if software restarts within a couple of cycles of a SOFT_RST, and only
off by one cycle: no test or firmware path ever did it (systest does SOFT_RST, but then
reads STATUS and writes seven descriptor registers before the next START). Simulation would
never have found it; the bug was real all the same.

The fix (`rtl/accel/accel_engine.sv`, `quiet_cnt`): count cycles since the last read, and
make sure the read pipeline and the array have emptied before LOAD. BIAS already spends
COLS+1 read-free cycles before LOAD, so CHECK only waits for the rest
(`QUIET_MIN = WAIT_CYC - COLS - 1`, 8 cycles on the MNIST build, 10 on the detector).
Reset counts as a read, because the array has no reset and a run interrupted by reset leaves
data in it. In every normal run the counter has long saturated by the time CHECK comes
around, so it costs no cycles; a START right after SOFT_RST can see RUN_CYCLES grow by a few
cycles. Every simulation and cocotb test still passes unchanged.

The AI review of this work caught a bug in the *harness*, not the RTL: the engine harness
packed its free config into a 60-bit vector that was a few bits too narrow, so on the
detector build the image height was always 0, every run ended in ERR, and `prove_big`
passed without ever reaching LOAD. That is why `cover_big` now exists: a proof is only as
good as the evidence that its traces reach the interesting states.

The helpers this proof needed tell the story of the FSM: in WAIT `since == wcnt`, in DRAIN
`since == WAIT_CYC + f`, in BIAS `since >= QUIET_MIN + bcnt` (`since` is the harness's own
count of cycles since the last read), and `quiet_cnt` tracks `since`.

## 15.8 accel_top: what software sees

`formal/accel_top/` proves the CSR block's promises, with the real engine and memories
inside and all five bus ports free:

| property | what it says |
|---|---|
| `p_cfg_frozen` | no config register changes while locked (BUSY or a START in flight): the engine's assumption |
| `p_start_idle` | the engine only sees START while idle |
| `p_status_live` | between an accepted START and the end of its run, a STATUS read never returns 0 (neither BUSY nor DONE) |
| `p_done_sticky` | DONE, once read, stays set until the next START or SOFT_RST |
| `p_ack` | every port acks exactly the cycle after its strobe |

**The second bug.** The base case failed a helper in three cycles: write CTRL = 3 (START and
SOFT_RST together) while idle. accel_top passed both to the engine, the engine's abort won,
so nothing ran, but `done_st` had been cleared by the START. STATUS read 0 forever, and
`run_layer()`'s `while (!(ACC_STATUS & DONE))` would spin forever. Fix: a CTRL write with
both bits is a SOFT_RST only (the START is dropped in accel_top), which is now documented in
the CSR table.

A smaller lesson from the same harness: `p_done_sticky` first failed on a STATUS read issued
in the same cycle as a SOFT_RST. The read returned the old DONE, as registered reads do.
That is correct behaviour; the property was wrong. Formal is as good at finding holes in your
spec as in your design, and deciding which one is wrong is your job.

## 15.9 The bus: the CPU can never hang

The core's MMIO port has no timeout: it issues a request and stalls until the ack
(`rv32i_dbus`). Registers and writes are acked on the next cycle; in the detector build a
read of one of the big memories (act buffers, weights, bias, video_eth's RAMs) is acked on
the second, because their read data is registered (guide 26). If any address ever went
unanswered, the CPU would hang; if two slaves answered, it would read two values OR-ed
together. `rtl/wb_checker.sv` watches for both in every simulation.
`formal/bus/fabric_formal.sv` proves them for **every address, every access, after any
history**, on the whole `soc_fabric` (every slave, the accelerator, the memories) in all
three builds. The solver may issue any request, one at a time (the next no earlier than the
cycle the last is acked), and the harness works out from the address map alone when each
request must be acked:

`p_ack_lat` (every request acked exactly on time: never early, never late, never missing),
`p_ack_req` (no ack without a request), `p_onehot` (at most one responder), `p_slaves`
(each slave acks exactly when its own request is due), `p_default` (unmapped addresses
read 0xDEAD_BEEF), `p_rdata` (the data is the acking slave's).

The latency is taken from the spec, not from the RTL's own `rd_q` flops, on purpose: a
harness that copies the design's answer proves nothing. The mutants `bus_bias_read_fast`,
`bus_tx_ram_read_fast`, `bus_act_write_slow`, `bus_eth_regs_slow` and `bus_wbuf_double_ack`
in `formal/mutate.py` check that it catches an ack a cycle early, late or twice.

A lesson in keeping proofs alive: when the wait states went in, the simulation checker was
updated but this harness was not, and `prove_big` failed on main for a day without anyone
seeing. Nothing ran it: the testplan checker only confirms each proof is listed, and there
was no CI. Now `.github/workflows/formal.yml` runs `make -C formal` and `make -C
netstack/formal` on every pull request; still run the proofs you touched before pushing.

It takes 3 seconds (5 for the detector build). Memories become SMT arrays, which the solver
handles symbolically, and ack logic is shallow, so the whole SoC is easy here. Not every
property is hard; pick the cheap wins first.

What it does not cover: the camera and Ethernet clock domains are held still. Proving
clock-domain crossings needs a different technique (multiclock models, or structural CDC
checks); see 15.12.

## 15.10 UART: the watched byte

`formal/uart/uart_formal.sv` proves the transmitter puts every byte on the wire, in order, as
a correct 8N1 frame. The trick is the **watched byte**: a free input `pick` lets the solver
mark any one accepted DATA write. The harness remembers its value and FIFO slot and checks
that exact byte when it reaches the shifter (`p_order`), then checks the wire bit by bit:
start bit 0, eight data bits LSB first, stop bit 1, each exactly DIV clocks (`p_frame`).
Because the solver may pick *any* byte, proving it for the picked one proves it for all of
them. (The pe_array proof's first version watched one solver-chosen PE the same way.)

Parameters are small (DIV = 4, 4-byte FIFOs) to keep the proof quick; the RTL is the same
for every DIV. A `loopback` task wires `txd` to `rxd` and checks, bounded from reset, that the
first byte received is the first byte sent with no framing error.

## 15.11 The core: a home-made riscv-formal

`ip/riscv-core/formal/` checks the RV32I pipeline against the **ISA spec**, the way
[riscv-formal](https://github.com/YosysHQ/riscv-formal) does. The idea is to stop checking
pipeline signals against what you think the pipeline should do, and check *retired
instructions* against what the RISC-V spec says they do.

For each instruction that reaches writeback, the harness collects what the pipeline actually
did: the instruction word, its pc, the rs1/rs2 values it used (after forwarding), the
register it wrote and with what, the next pc EX chose, the memory access MEM made. That
record is riscv-formal's RVFI. The harness builds it by watching the datapath's own pipeline
registers, so the core needs no new ports. Then five checks, each from the spec:

| check | what it catches |
|---|---|
| **insn** (split into alu, ctrl, mem) | wrong ALU result, immediate, branch decision, jump target, load/store address or data |
| **reg** | the rs values used are what the last writers of those registers wrote. *This* is what catches forwarding and hazard bugs: a stale or misrouted forward hands an instruction a value no earlier instruction wrote |
| **pc** | each retired pc is the previous one's next pc: nothing skipped, repeated, or retired from a killed wrong path |
| **live** | something retires at least every 7 cycles: no deadlock in the stall logic |
| **mem** | only valid, retiring instructions drive a store: a wrong-path store never reaches the bus |

The solver feeds any legal RV32I instruction words, in any order, with any register numbers,
and any load data. So every pairing of producer and consumer at every distance, every
load-use stall, every branch in the shadow of another, is covered up to the depth of the
check. It is BMC (bounded, from reset), like riscv-formal itself: k-induction on a CPU
pipeline needs far more helpers than it is worth here.

The assumptions are all features the core does not have: only legal encodings (no
illegal-instruction trap), no SYSTEM instructions (no traps or CSRs), aligned jump targets
(no misaligned-fetch trap). The day the core grows traps, those assumptions turn into
checks.

All four memory configurations (IMEM_SYNC × DMEM_SYNC) are checked, because DMEM_SYNC=1
changes the hazard rules (a consumer two behind a load also waits) and is exactly the kind of
change that breaks forwarding. All 20 checks pass, at a depth of 12 cycles from reset (20
for the register checks): no bugs in the pipeline.

The register checks taught a lesson about solvers. With yices (an SMT solver, which reasons
about 32-bit words) they sat at step 8 for over an hour. ABC's `bmc3` turns the same
problem into plain bits (an AIG) and a SAT solver, and finished all four configs at depth 20
in about a minute. Neither kind of engine always wins: try another engine before you give up
on a check. The catch is that this Yosys build can't turn an ABC counterexample into a VCD,
so a failing register check says "returned FAIL" without a trace; switch that task's engine
back to `smtbmc yices` to see the waveform (finding a bug is fast, it's proving there is
none that's slow). To be sure that means something,
`formal/mutate.py` there injects six classic pipeline bugs (forwarding priority swapped, no
flush after a taken branch, the DMEM_SYNC load stall removed, SRA as SRL, a load-use stall
that ignores rs2, JALR not clearing bit 0) and every one is caught, most within 8 cycles.
Details in `ip/riscv-core/formal/README.md`.

## 15.12 What formal did not prove (and why that's fine)

Be precise about what a proof covers:

- **Multipliers** are trusted, not proved (15.5). The DSP48 multiply is one `*` operator.
- **Bounded checks** (the core, UART loopback, `bmc_small`) prove "no bug within k cycles
  of reset". The depths are chosen so every pipeline interaction fits several times over.
- **Clock-domain crossings** (camera, Ethernet RX/TX) are out of scope: formal tools model
  them with special multiclock setups, and the usual industrial answer is a structural CDC
  checker plus a review of every synchronizer.
- **Liveness in general** ("the engine *eventually* finishes any legal layer") is not
  proved. The covers show runs complete, and the core's `live` check bounds stalls; a full
  liveness proof needs an engine like ABC's `pdr` with liveness-to-safety, a good next step.
- **The address generator's arithmetic** (that every write lands inside the declared output
  tensor) would need helpers relating `drain_addr` to `y`, `x0`, `nt` through multiplies.
  Simulation and the bit-exact golden comparison cover it; a proof is a good exercise.

## 15.13 Reading a counterexample

When a proof fails, sby writes `engine_0/trace.vcd`. Open it in GTKWave (or any VCD viewer)
and add the harness signals first: the history registers, the helper counters, the labels of
the failing assert. The last cycle is where the assert fails; walk backwards until you can
say in one sentence *why*. Then decide: is the design wrong, the property wrong, or an
assumption missing? All three happened in this project.

For an induction failure (`trace_induct.vcd`), first ask: *is the first state reachable?* If
it isn't (a counter out of range, two registers that always move together but here don't),
write the helper that says so. If it might be, run BMC deep enough to reach it from reset.

## 15.14 Running it

```sh
formal/setup.sh              # once: pip install yowasp-yosys yices-solver, link sby/yosys
make -C formal               # every SoC proof and cover, with a summary (about 5 minutes)
make -C formal pe_array      # one directory
python3 formal/mutate.py     # inject 12 known bugs (2 are the real ones), check each is caught
cd formal/accel_engine && sby -f accel_engine.sby prove_big    # one task
ip/riscv-core/formal/run_all.sh 4    # the core's ISA checks, 4 in parallel (longer, see its README)
```

## 15.15 Adding a property

1. Write the property in words first, from the spec or the block's header comment, never
   from the RTL. If you can't say it in one sentence, you don't know what to prove yet.
2. Add it as a labelled `assert` in the harness. Add a `cover` that shows the situation it
   talks about actually happens.
3. Run `prove`. `PASS`: check the cover too. `FAIL`: read the trace (15.13). `UNKNOWN`: find
   the unreachable start state and write a helper.
4. Inject a bug by hand (a wrong constant, an off-by-one) and check the property catches it,
   then add it to `formal/mutate.py`. A property that never fails is not yet a property you
   trust: the formal version of the mutation testing in 12.7.

`mutate.py` earned its keep twice while these proofs were written. The core's JALR mutant
(target without bit 0 cleared) first *passed*: the harness assumed the pipeline's own jump
target was aligned, which threw away exactly the traces where the pipeline got it wrong. And
the engine mutant that stops SOFT_RST from flushing the write pipeline only failed once the
BMC depth reached a DRAIN state (60 cycles, since a run now waits for `quiet_cnt` after
reset). An assumption about a design's *outputs*, or a bound shorter than the behaviour, is
how a formal check goes quietly blind.

## Check yourself

1. A proof passes but its only cover is unreachable. What do you know about the design?
2. Why does k-induction sometimes fail on a correct design, and why doesn't BMC?
3. pe_array's harness *assumes* its history equals the array's registers in cycle 0. Why is
   that sound, when the same assumption in cycle 5 would not be?
4. Why does the requant harness multiply `dut.acc1 * dut.m1` instead of the inputs it
   recorded itself? What does that leave unproved?
5. The engine bug needed START within about two cycles of SOFT_RST. Work out from the trace
   in 15.7 how many cycles of margin `quiet_cnt` now gives.
6. In the core's checks, which one would catch a forwarding unit that gave EX/MEM priority
   over a *newer* value? Which one would catch a branch that forgot to flush IF/ID?

## Labs

- **Lab F1.** Break `pe_array`: make lane 2's skew one cycle short. Which property fails, at
  which size, and how long is the trace?
- **Lab F2.** Delete the `quiet_cnt` wait in `accel_engine.sv` and run
  `sby -f accel_engine.sby bmc_small`. Find the SOFT_RST and the LOAD in the trace.
- **Lab F3.** Write `p_wr_inside`: every act buffer write lands below `out_bytes`. Start with
  BMC on small shapes (assume `cfg_h`, `cfg_w` ≤ 4), then try to make it inductive.
- **Lab F4.** In the core, change the forwarding unit to check WB before EX/MEM. Which ISA
  check fails first, and what instruction pair does the trace show?
