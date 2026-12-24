# 5. The RV32I core

The CPU in this SoC is [`jfpu_riscv`](https://github.com/JFong21/jfpu_riscv), a
5-stage in-order RV32I core. It's pulled in as a git submodule at `ip/riscv-core`,
pinned to commit d4a1991, and never edited here. In this SoC the CPU doesn't
do the neural network math. It **orchestrates**: it copies data, writes layer
descriptors, polls DONE, does the pooling for the digit network, and talks to the PC.

This guide explains how the core works, using its own source files.

---

## 5.1 What "RV32I" means

**RISC-V** is an open instruction set. **RV32I** is its smallest complete version:
32-bit registers, 32 of them (`x0` is always zero), and about 40 instructions:

| kind | instructions |
|---|---|
| arithmetic and logic | `add sub and or xor sll srl sra slt sltu` and the immediate forms `addi andi ...` |
| upper immediates | `lui` (load upper immediate), `auipc` (PC + upper immediate) |
| loads and stores | `lb lh lw lbu lhu`, `sb sh sw` |
| branches | `beq bne blt bge bltu bgeu` |
| jumps | `jal`, `jalr` |
| system | `fence ecall ebreak` (decoded as no-ops in this core) |

What's **missing** matters for the firmware:

- **No M extension** at first, so no hardware multiply or divide: `x * y` in C became a
  call to libgcc's `__mulsi3`, a slow shift-and-add loop. That's why the older firmware
  avoids multiplies (`maxpool_2x2` walks pointers, and `putdec` subtracts powers of ten),
  and why the software-only baseline takes 20M cycles per image. The core has the M
  extension now (a 5-cycle `mul`, a 36-cycle `div`), and the firmware is built for
  `rv32im`: see [guide 28](28-hardware-multiply.md).
- **Machine-mode traps, CSRs, interrupts and a timer** were added later; most firmware
  still polls. See [guide 24](24-interrupts.md).

## 5.2 The five stages

```
 ┌────┐   ┌────┐   ┌────┐   ┌─────┐   ┌────┐
 │ IF │──►│ ID │──►│ EX │──►│ MEM │──►│ WB │
 └────┘   └────┘   └────┘   └─────┘   └────┘
 fetch    decode,   ALU,     load/     write
 instr    read      branch   store,    register
 at PC    registers decide   MMIO      file
```

| stage | does | files |
|---|---|---|
| IF | read the instruction at PC; PC ← PC+4 or a redirect target | `rv32i_pc_reg`, `rv32i_pc_mux`, `rv32i_instr_mem` |
| ID | decode, read rs1/rs2, build the immediate | `rv32i_control_unit`, `rv32i_regfile`, `rv32i_imm_gen` |
| EX | ALU, branch compare, jump target | `rv32i_alu`, `rv32i_branch_unit`, `rv32i_target_adder`, `rv32i_forwarding_unit` |
| MEM | data memory or Wishbone request | `rv32i_dbus`, `rv32i_data_mem` |
| WB | write the result to rd | `rv32i_wb_mux` |

Between stages sit **pipeline registers** (`rv32i_pipe_if_id`, `_id_ex`, `_ex_mem`,
`_mem_wb`). Each one carries a packed struct defined in `rv32i_pkg.sv` (`if_id_t`,
`id_ex_t`, and so on). `rv32i_datapath.sv` wires all of it together.

**Why pipeline?** A single-cycle CPU has to fetch, decode, execute, access memory and
write back in one clock, so the clock is slow. With 5 stages, five instructions are in
flight, each in a different stage, and the clock only has to fit the slowest *stage*.
The core started single-cycle and was split later (`README.md` of the core).

## 5.3 Hazards: when the pipeline can't just flow

### Data hazards and forwarding

```asm
add  x5, x1, x2     # writes x5 in WB, 3 cycles from now
sub  x6, x5, x3     # needs x5 in EX, next cycle!
```

The `add`'s result exists at the end of its EX stage but isn't in the register file
until WB. **Forwarding** (bypassing) routes it straight back. `rv32i_forwarding_unit.sv`
compares the EX instruction's `rs1`/`rs2` with the `rd` of the instructions in MEM and WB:

```systemverilog
fwd_a = (mem_RegWrite && mem_rd != 0 && mem_rd == ex_rs1) ? 2'b01 :   // from EX/MEM
        (wb_RegWrite  && wb_rd  != 0 && wb_rd  == ex_rs1) ? 2'b10 :   // from MEM/WB
                                                            2'b00;    // from the regfile
```

EX/MEM wins when both match, because it's the younger write. `rd != 0` is essential:
a write to x0 is discarded and must never be forwarded. A producer **three** instructions
ahead is covered by the register file reading "write-first" (the value written this
cycle is visible to a read in the same cycle).

### Load-use: the one stall

```asm
lw   x5, 0(x1)      # data arrives in WB
add  x6, x5, x3     # needs it in EX, the same cycle the lw is in MEM
```

There's deliberately no MEM→EX bypass, so `rv32i_hazard_unit.sv` detects this
(`ex_MemRead && ex_rd == id_rs1/rs2`) and **stalls**: the PC and IF/ID hold, and a
bubble (a flushed ID/EX) goes into EX. That costs one cycle.

With `DMEM_SYNC=1` (block RAM data memory, which this SoC uses), a load's data only
arrives *late* in WB, at the BRAM's clock-to-out. Forwarding it put
`BRAM → load extend → forward mux → branch compare → redirect → PC enable` into one cycle,
and that missed 100 MHz by 0.7 to 1.4 ns. The fix (`LATE_LOAD`, commit ac740f8) is to
never forward a load out of WB. The consumer waits in ID until the register file's
write-first read hands it the value. That costs two bubbles right behind a load and one
for an instruction two behind, but it took that path out of the timing picture entirely.

### Control hazards: branches

Branches are decided in **EX** (`rv32i_branch_unit.sv` has its own comparator). By then,
two younger instructions have already been fetched (in IF and ID). If the branch is taken,
those two are wrong, so the hazard unit **flushes** them (`if_id_flush`, `id_ex_flush`) and
the PC jumps to `redirect_target`. A taken branch or jump costs 2 cycles, unless the
branch predictor (`rv32i_btb`, guide 35) already sent fetch to the target: then it costs
nothing, and EX only redirects when the guess was wrong.

Redirect outranks stall: if a load-use stall and a taken branch happen together, the
stalled instruction is on the wrong path anyway, so the redirect wins.

### `lui`, `jal`, `jalr`, `auipc`

Their results (the immediate, or PC+4) are known in EX, so `rv32i_datapath.sv` folds them
into `ex_result` there. Forwarding then works for them like for any ALU op.

## 5.4 Memories: Harvard inside, one address space outside

`rv32i_core.sv` holds two memories:

- **IMEM** (instruction memory, `rv32i_instr_mem`) is read by IF.
- **DMEM** (data memory, `rv32i_data_mem`) is read and written by MEM, with byte enables.

Both load the **same** `.hex` file at configuration (`IMEM_HEXFILE = DMEM_HEXFILE = FW_HEX`
in `soc_top.sv`), so code is in IMEM and constants (`.rodata`, `.data`) are in DMEM. In this
SoC each is 4096 words = 16 KiB (`MEM_WORDS`), and `fw/link.ld` says `LENGTH = 16K` to match.
Both use **block RAM** (`IMEM_SYNC=1`, `DMEM_SYNC=1`).

A BRAM read is synchronous: the data comes out the cycle *after* the address. The core
hides this:

- **IMEM_SYNC:** the BRAM's output register *is* IF/ID's instruction field. It latches
  `mem[pc]` on the same edge IF/ID latches `pc`. On a stall it re-reads the instruction
  already in ID (`imem_addr = load_use ? if_id_q.pc : pc`).
- **DMEM_SYNC:** the load's data comes out in WB, which is exactly where `rv32i_dbus` hands
  load data back anyway.

## 5.5 The data bus and MMIO

Every load or store in MEM goes to one of two places (`rv32i_dbus.sv`):

```
is_io = (addr & IO_MASK) == IO_BASE         // 0xF000_0000 / 0x1000_0000 in this SoC
  is_io = 0 → data memory (RAM), aliased into its 16 KiB
  is_io = 1 → Wishbone master port → soc_bus → peripherals and the accelerator
```

So every address `0x1xxx_xxxx` is **memory-mapped I/O**. A C pointer write like
`ACC_CTRL = 1` becomes a `sw` to `0x1100_0000`, which becomes a one-cycle Wishbone request.

The Wishbone contract (B4 pipelined, simplified):

- a request is **one cycle of `stb`**, with `cyc` held through the ack
- `we`, `adr`, `dat_o`, and `sel` (byte lanes) qualify it
- **the slave must ack on the very next cycle**

That last rule used to be the big simplification: the core had no MEM-stage stall, so every
peripheral had to ack the next cycle. Now the core **waits**: while a bus access waits for its
ack (or the slave holds `stall_i`), the whole pipeline freezes. Most peripherals in this SoC
still ack the next cycle (`ack <= stb`); the BIG build's registered memory reads ack on the
second (see [4. The accelerator RTL](04-accelerator-rtl.md)). The core also traps a misaligned
load, store or jump target now (mcause 4, 6, 0; guide 24), where it used to touch the aligned
word.

Read data returns in WB, a cycle after the request, the same timing as RAM, so the
pipeline sees one rule for both.

## 5.6 Startup: from reset to `main()`

`ip/riscv-core/sw/crt0.S` is the first code that runs, at address 0:

```asm
_start:
    la gp, __global_pointer$     # for short gp-relative addressing of globals
    la sp, _stack_top            # top of RAM - 16, from link.ld
    # zero .bss (_bss_start.._bss_end)
    call main
3:  j 3b                         # main shouldn't return; park if it does
```

`fw/link.ld` places `.text` (code), then `.rodata` and `.data`, then `.bss` from address 0,
and the stack grows down from the top of the 16 KiB. It also asserts at link time that the
image doesn't run into the stack.

## 5.7 Why the core's timing is tight

The core is small (about 2,000 LUTs of the detector build's 13,700), but its worst path is
long. In the detector build that's the SoC's critical path:

```
EX/MEM.rd ─► forward compare ─► operand mux (32 bits) ─► 32-bit branch compare (4 CARRY4)
          ─► redirect_taken ─► PC / IF-ID clock enable (95 flops)
9.63 ns of 10 ns, 11 logic levels, 77% of it routing
```

That's the whole "decide where to fetch next" loop in one cycle. It's the classic critical
path of a simple 5-stage RISC-V. [11. Vivado and timing closure](11-vivado-and-timing.md)
reads this exact path line by line and lists the fixes.

## 5.8 How it's verified

The core repo has its own two-layer testbench: C++ Verilator tests per module, plus a
cocotb/pyuvm environment (`dv/`) that runs every instruction against a Python ISS
(`dv/tb/iss.py`) and generates constrained-random programs (`dv/tb/rvgen.py`). Coverage:
920/920 functional bins and 100% line, branch and toggle, on all four memory
configurations. See [12. Verification](12-verification.md).

## Check yourself

1. How many cycles does a taken `beq` cost, and why?
2. In this SoC, why does `lw x5, 0(x1)` followed immediately by `add x6, x5, x5` cost two bubbles instead of one?
3. What happens if a peripheral acks two cycles after the request?

<details><summary>Answers</summary>

1. 2: it resolves in EX, by which time the two following instructions are in IF and ID and get flushed.
2. `DMEM_SYNC=1` sets `LATE_LOAD`. Loads are never forwarded out of WB, so the consumer waits
   until the load writes the register file.
3. The core has already moved on. The load reads 0, and the late ack is ignored. Every slave must
   ack next cycle.

</details>

Next: [6. The SoC: bus, address map, peripherals](06-soc-bus-and-peripherals.md).
