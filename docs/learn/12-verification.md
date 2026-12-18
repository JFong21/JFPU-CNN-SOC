# 12. Verification

**Verification** means convincing yourself the hardware does what it should *before* it's on
the board, where debugging is slow and you can't see inside. In professional chip design,
verification is often more than half the work. This guide explains the approach used here,
from a 60-line PE test up to a UVM-style SoC environment, and how to run and extend it.

---

## 12.1 The core idea: compare against a model

Every test here follows one pattern:

```
   stimulus ──┬──► DUT (the RTL, simulated by Verilator) ──► actual
              │                                                 │
              └──► reference model (Python)  ──────────► expected ──► compare: must be equal
```

For the accelerator, the reference model is **`ml/intmodel.py`**, the same code that defines
the network for training and export. Because everything is integer, the comparison is
**exact**. A single bit off is a failure (guide 2, section 6).

The project then checks the *same* golden values at every level:

| level | DUT | stimulus | checked against |
|---|---|---|---|
| block | one module (`pe`, `requant`, `act_buf`, `uart`, ...) | cocotb, random + edge cases | a small Python model per block |
| accelerator | `accel_top` | real and random layers over its bus ports | `intmodel.conv_acc` + `requant` |
| integration, no CPU | `soc_fabric` (bus + every slave) | pyuvm sequences | a whole-address-map scoreboard |
| integration, with CPU | `soc_top` running `fw/systest.c` | the real core | a C model on the core itself |
| system, simulation | `soc_top` running `fw/infer.c` / `detect.c` | 100 ROM images / the golden frame | `golden/*.npz` checksums and scores |
| system, simulation + host | the Verilator model on a pty | the **real** `host/cnn_host.py` | `intmodel.py` |
| system, hardware | the board | `cnn_host.py mnist -n 10000`, `detect_cam.py check` | `intmodel.py` |

## 12.2 Tools

- **Verilator** compiles SystemVerilog into a fast C++ model. It's free, fast, and two-state
  (no X values). `make sim` builds the whole SoC with it.
- **cocotb** lets you write testbenches in Python. You drive and read signals as
  `dut.signal.value`, and wait for edges with `await RisingEdge(dut.clk)`. Python makes
  reference models easy, since numpy and `intmodel.py` can be imported directly.
- **pyuvm** is a Python implementation of **UVM**, the industry-standard methodology for
  structuring testbenches.
- **SVA** (SystemVerilog assertions) are properties checked every cycle during simulation, such
  as `(cyc && stb) |=> ack` in `rtl/wb_checker.sv`.

The cloud setup: Verilator 5.020, `cocotb==1.9.2`, `pyuvm==3.0.0`, and
`gcc-riscv64-unknown-elf` for the firmware.

## 12.3 A cocotb test, read slowly (`dv/tests/test_pe.py`)

```python
@cocotb.test()
async def test_exhaustive(dut):
    """every (a, b) pair once; acc must track bias + sum of products exactly"""
    await start_clock(dut, reset=False)          # 100 MHz clock coroutine
    dut.load.value = 1; dut.bias.value = 12345
    await step(dut)                              # one clock: acc <= bias
    dut.load.value = 0
    await step(dut)
    want, prev = 12345, (0, 0)
    for a in range(-128, 128):
        for b in range(-128, 128):               # all 65,536 int8 pairs
            dut.a_in.value = a & 0xFF
            dut.b_in.value = b & 0xFF
            await step(dut)
            want = s32(want + prev[0] * prev[1])     # the model, one cycle behind (prod register)
            assert s32(dut.acc.value.integer) == want
            prev = (a, b)
```

Notice three things:

- **The model knows the pipeline.** The product register adds a cycle, so the expected sum lags by one.
- **Exhaustive where it's cheap.** 65,536 cases take seconds, and then there's nothing left to argue about.
- **`s32()` models wraparound.** The test covers 32-bit overflow on purpose.

## 12.4 BFMs: talking to a bus

A **BFM** (bus functional model) turns "write 5 to address X" into the right signal wiggles.
`dv/tb/wb_bfm.py`:

```python
async def _xfer(self, adr, we, data=0, sel=0xF):
    d.adr.value = adr; d.we.value = we; d.dat_w.value = data; d.sel.value = sel
    getattr(d, win + '_stb').value = 1
    await RisingEdge(d.clk); await FallingEdge(d.clk)
    getattr(d, win + '_stb').value = 0
    assert getattr(d, win + '_ack').value == 1, 'no next-cycle ack'     # the bus contract, checked
    return getattr(d, win + '_dat').value.integer
```

Tests then read like firmware: `await bus.write(CSR + 0x00, 1)`.

## 12.5 UVM in one page (`dv/tb/soc_env.py`)

UVM splits a testbench into reusable roles:

```
            ┌─────────── SocEnv ────────────────────────────────────────┐
 sequence ─►│ sequencer ─► WbDriver ──► DUT (soc_fabric) ◄── SerialAgent │ (UART line, bit level)
 (what to   │                             │                             │
  do)       │                     CycleMonitor (watches every cycle)    │
            │                             │ analysis port               │
            │                             ▼                             │
            │                        Scoreboard  ── reference model of  │
            │                                       the whole address map│
            └───────────────────────────────────────────────────────────┘
```

| role | here | job |
|---|---|---|
| **sequence item** | `WbItem` | one bus transaction (address, write/read, data, byte lanes) |
| **sequence** | `BaseSeq` and subclasses | a scenario: random traffic, a layer run, UART frames, a reset mid-run |
| **driver** | `WbDriver` | turns items into pin activity, one request a cycle |
| **monitor** | `CycleMonitor` | *passively* records what happened on the pins every cycle |
| **scoreboard** | `Scoreboard` | predicts what should have happened and flags any difference |

Keeping the driver and monitor separate means the checking doesn't trust the stimulus code.
The scoreboard here is ambitious. It models GPIO, the CSRs, every buffer as a byte array, the
ROM, the UART in both directions and the default slave. At each START it snapshots the
descriptor and **predicts the whole accelerator run** with `intmodel`, writes the prediction
into its own image of the output buffer, and checks later bus reads against it.

## 12.6 Coverage: how do you know you tested enough?

**Code coverage** (Verilator `--coverage-line --coverage-toggle`) asks: did every line run,
every branch go both ways, every bit toggle 0→1→0? It's automatic but shallow. A line can
run without its result ever being checked. Points that can't be reached (for example, the
unused upper bits of a constant) are **waived** with a reason in `dv/coverage_waivers.txt`.

**Functional coverage** (`dv/tb/fcov.py`) asks: did we exercise every *situation that
matters*? Every bin is **named up front**, so a hole is a bin with a zero count, not something
nobody thought of. Examples from the 400 bins: each of the 13 descriptor rejection causes,
SOFT_RST in each of the 10 engine states, M = 0 and 0xFFFF, a partial tile of width 1 to 8,
UART at ±3% baud, every pair of back-to-back bus targets.

The SoC result (`dv/COVERAGE.md`): **400/400 functional bins, 100% line, branch and toggle**
on `rtl/`. The core's own DV: 920/920 bins and 100% on all four memory configurations.

## 12.7 Mutation testing: testing the tests

Coverage says the code *ran*. It doesn't say a bug would be *caught*. **Mutation testing**
injects known bugs and checks that some test fails. `dv/scripts/mutate.py` has 29 one-line
mutants for the digit build, such as "the UART never sets overrun", "the RX FIFO pops when
empty", and "the STATUS register's TX_FULL bit shows TX_EMPTY instead". All 29 are caught.
For the BIG build, the README reports 14 more injected bugs (stride, padding, latency,
banking, FCS, framing), all caught. Those were run by hand and aren't in `mutate.py`'s list
yet, which would be a good small contribution. A mutant that survives means there's a hole
in the checking.

## 12.8 Bugs this found

The block and integration DV (PR #2) found **three real RTL bugs** that every
earlier test, firmware run and board test had missed:

1. A second START, or a config write, in the cycle a START was in flight was accepted.
   Fix: `locked = busy || start` in `accel_top`.
2. STATUS read 0 (neither BUSY nor DONE) for one cycle as a run ended, so a poll could
   misread it. Fix: DONE comes from the engine's pulse in that cycle.
3. After SOFT_RST, the requant pipeline still wrote up to 4 rows into the output buffer.
   Fix: abort also clears the writeback sideband.

All three are timing corner cases a few cycles wide. That's the kind of bug random,
cycle-accurate checking against a model finds, and directed tests almost never do.

Formal verification ([guide 15](15-formal.md)) later found two more of the same kind that
all of this had missed: a SOFT_RST followed within two cycles by a START could leave one
stray product in PE(7,7), and a CTRL write with START and SOFT_RST together left STATUS
reading 0 forever.

## 12.9 The core's DV, briefly (`ip/riscv-core/dv`)

The core is checked against an **ISS** (instruction set simulator, `dv/tb/iss.py`), a Python
RV32I model. A monitor pulls every retired register write and store out of the pipeline,
and the scoreboard steps the ISS until it produces the same kind of event, then compares.
`rvgen.py` generates constrained-random programs steered toward uncovered bins (hazard
distances, forwarding paths, branch directions, load/store lanes).

## 12.10 Running it

```sh
make test                                # firmware in the SoC model + every cocotb test
make -C dv accel N_IMAGES=10 SEED=1      # one block; SEED replays a random run
make -C dv fabric                        # the pyuvm integration env
make -C dv accel_big video_eth det_soc   # the detector's blocks and whole-SoC Ethernet test
make -C dv cov-regress                   # everything with coverage, then dv/COVERAGE.md numbers
python3 dv/scripts/mutate.py             # inject the known bugs
make -C dv WAVES=1 accel TESTCASE=test_status   # dump an FST waveform, view in GTKWave
```

## 12.11 Adding a test for a new feature

The project's rule (in project memory, and `dv/COVERAGE.md`) is:

1. Add the feature's situations as **named bins** in `dv/tb/fcov.py`.
2. Write the test, block level first, against a Python model (reuse `intmodel.py` for anything numeric).
3. Add at least one **mutant** to `mutate.py` that breaks the feature, and confirm it's caught.
4. Keep `make -C dv cov-regress` at **0 holes**.

## Check yourself

1. Why does 100% line coverage not mean the design is correct?
2. Why is the monitor separate from the driver?
3. What does it mean if a mutant survives?

<details><summary>Answers</summary>

1. Coverage says the line ran, not that its effect was checked or that every relevant situation happened.
2. So the checking observes what really happened on the pins, independent of what the stimulus code
   believes it did.
3. The tests can't tell the buggy design from the good one, so a check (or a stimulus) is missing.

</details>

Next: [13. Hands-on labs](13-labs.md).
