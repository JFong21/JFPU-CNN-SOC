# 36. Debugging the firmware with GDB

Until now, when firmware misbehaved, the only tools were `printf` over the UART, the LEDs, and
a waveform from the simulation. This guide adds what every commercial microcontroller has: a
**debug port**. With it, the stock open-source tools (OpenOCD and GDB) can stop the processor
at any instruction, look at and change every register and memory location, step one line at
a time, and stop when a variable changes. And because the core follows the RISC-V debug
specification, none of those tools needed a single change.

Files: `ip/riscv-core/rtl/rv32i_dtm.sv` (the JTAG port), `rv32i_dm.sv` (the debug module),
the "debug" parts of `rv32i_datapath.sv`, `rv32i_csr.sv` and `rv32i_core.sv`,
`ip/riscv-core/docs/debug.md` (the reference), `fw/gdbdemo.c` (a program to debug),
`ip/riscv-core/tests/debug/` (the OpenOCD config and the GDB test).

## 36.1 What a debugger needs from the hardware

GDB itself knows nothing about chips. It talks to a "GDB server" over TCP with a simple
protocol: *read register 5*, *write these bytes at this address*, *continue*, *step*,
*stop when pc = X*. For RISC-V, the usual server is **OpenOCD**, which turns those requests
into JTAG traffic. JTAG is a four-wire serial interface (TCK clock, TMS mode, TDI data in, TDO
data out) that almost every chip has for testing and debugging.

So the hardware has to answer JTAG and, behind it, be able to:

1. **halt** the processor between two instructions, with everything older finished and
   nothing younger started, and remember where it stopped,
2. let the debugger **read and write registers** while halted,
3. let the debugger **read and write memory** (to load a program, inspect variables, and
   plant breakpoints),
4. **resume**, or run exactly **one** instruction and halt again,
5. halt by itself at a chosen **pc** or **data address** (hardware breakpoints and
   watchpoints).

The RISC-V External Debug Support specification (version 0.13.2 is the one OpenOCD 0.12
speaks) defines exactly how each of these looks from the outside. Follow it, and OpenOCD's
generic `riscv` target driver works unchanged.

## 36.2 The three layers

```
 GDB --TCP--> OpenOCD --JTAG--> DTM --DMI--> Debug Module --> the core
```

- The **DTM** (Debug Transport Module, `rv32i_dtm`) is the JTAG part: a small state machine
  (the "TAP") with an instruction register and three data registers: IDCODE (the chip's ID,
  `0x1DEB0001` here), `dtmcs` (version and status), and `dmi`. A scan of `dmi` carries one
  request to the debug module: a 7-bit address, 32 bits of data and a read/write op, and
  shifts out the result of the previous request.
- The **DMI** (Debug Module Interface) is just that: a tiny register bus, 7-bit addresses,
  32-bit data.
- The **Debug Module** (`rv32i_dm`) holds the registers the spec defines at those addresses:
  `dmcontrol` (halt request, resume request, reset), `dmstatus` (halted? running? resumed?),
  `command` + `data0` (abstract commands: "read register 0x1005 into data0"), and
  `sbcs`/`sbaddress0`/`sbdata0` (system bus access: memory reads and writes).

One design choice in the DTM is worth a closer look. JTAG has its own clock, TCK, from the
adapter. The textbook TAP runs on TCK, which means a second clock domain, a clock-domain
crossing to the debug module, and extra timing constraints. Here the TAP runs on the system
clock instead: TCK, TMS and TDI go through two-flop synchronizers and the TAP
watches for TCK's edges. The whole debug path is then ordinary single-clock logic. The price
is speed: TCK must stay below about clk/8 in simulation, and on a board about clk/16 (6 MHz at
100 MHz), because TDO changes about three clk cycles after TCK falls and the adapter samples it on
the next rising edge. OpenOCD typically uses 1-4 MHz anyway, and a full program load of 16 KiB takes well under a second at that speed.

## 36.3 Halting a pipeline

Halting is the interesting part. The core has five instructions in flight; which one stops?

The core already solved this problem once, for interrupts (guide 24): everything is decided in
EX, the *commit point*. An instruction that has passed EX is going to finish; one that hasn't
can be thrown away and run again later. A halt works the same way:

```
cycle        1        2        3        4        5
IF         i5       i6       -        -        -
ID         i4       i5->x    -        -        -        ID/EX is flushed while halted
EX         i3->x    -        -        -        -        i3 killed: dpc = pc of i3
MEM        i2       -        ...                        i2 finishes
WB         i1       i2       -                          i1, i2 finish
                                      halted            everything older is done
```

When a halt request arrives, the instruction in EX (i3) is killed without running, its pc is
saved in the `dpc` CSR, and the core enters *debug mode*. In debug mode EX lets nothing
through: whatever IF and ID keep fetching is turned into bubbles, and nothing writes a
register, memory or CSR. The two older instructions in MEM and WB finish normally. When the
pipeline behind EX is empty, the core tells the debug module it is halted.

To **resume**, the core does what an `mret` does: a redirect, this time to `dpc`. i3 is fetched
again and runs as if nothing had happened. Interrupts that arrived meanwhile are still pending
and are taken as usual.

To **single-step**, the debugger sets `dcsr.step` and resumes. The first instruction to leave
EX arms the step, and the next one to reach EX halts the core again. (Interrupts are masked
while stepping, which is what the spec's `stepie = 0` means and what GDB expects: `stepi`
shouldn't land you in an interrupt handler.)

Two details make this cheap in hardware:

- The halt decision comes from flops computed a cycle early, exactly like `irq_pending`, so it
  adds nothing to the core's longest path (the branch-redirect path from guide 34).
- The register write for the debugger (`set $a0 = 5` in GDB) needs no extra register-file port.
  While halted, MEM is empty, so the core slips the write into the MEM/WB pipeline register and
  the normal WB stage does it. Reads use the register file's second read port, which ID isn't
  using while halted.

## 36.4 Breakpoints

GDB has two kinds.

A **software breakpoint** replaces the instruction with `ebreak`. With `dcsr.ebreakm` set (OpenOCD
sets it), an `ebreak` enters debug mode instead of trapping. GDB puts the original instruction
back when it's done. For this to work the debugger must be able to *write the instruction
memory*: in this core, instructions and data live in two separate RAMs with the same contents
(guide 5). So a debugger write to RAM goes to both; the instruction memory got a second
(write) port for that.

A **hardware breakpoint** (`hbreak`) or **watchpoint** (`watch`, `rwatch`, `awatch`) uses a
*trigger*: a comparator in the core, set up through the `tselect`/`tdata1`/`tdata2` CSRs. The
core has two. An execute trigger compares the pc of the instruction in ID with `tdata2`. A
load/store trigger compares the address the instruction will access. That address is
`rs1 + imm`, an add, and an add followed by a compare in EX would be a new long path. So the
core computes `tdata2 - imm` in ID, a cycle early, and EX only has to compare `rs1` with that.

## 36.5 Memory while running

Reading a variable shouldn't require stopping the program. The debug module's *system bus
access* asks the core for a memory cycle, and `rv32i_core` slips it onto the data bus in a
cycle where the core's own MEM stage isn't using it (most cycles: only loads and stores use
it). So OpenOCD's `mdw` can watch a counter climb while the firmware runs.

## 36.6 Try it

In simulation, no board needed:

```
make gdb-test
```

builds the SoC model, starts it with `+jtag=PORT` (sim/tb_soc.cpp then accepts OpenOCD's
`remote_bitbang` protocol on that TCP port instead of a real JTAG adapter), starts OpenOCD,
and runs a GDB script (`ip/riscv-core/tests/debug/gdb_test.py`) that debugs `fw/gdbdemo.c`.
A shortened session:

```
(gdb) target extended-remote :3333
(gdb) monitor reset halt
(gdb) load                                  <- the program, over JTAG into RAM
(gdb) break bump
(gdb) continue
Breakpoint 1, bump (i=i@entry=0) at gdbdemo.c:22
(gdb) print counter
(gdb) finish                                <- back in main () at gdbdemo.c:33
(gdb) set var poked = 0xc0ffee              <- the program copies it to `copy`
(gdb) hbreak mix                            <- hardware breakpoint (trigger 0)
(gdb) continue
Breakpoint 2, mix (x=x@entry=4) at gdbdemo.c:15
(gdb) watch watched                         <- hardware watchpoint (trigger 1)
(gdb) continue
Hardware watchpoint 3: watched
Old value = 0
New value = 7
0x000000b4 in bump (i=i@entry=7) at gdbdemo.c:26
(gdb) rwatch poked                          <- stops on a read
(gdb) continue
Hardware read watchpoint 4: poked
Value = 12648430
0x00000090 in bump (i=i@entry=7) at gdbdemo.c:27
```
To use it by hand, run `make sim PROG=gdbdemo` once to build the model, then
`sim/obj/gdbdemo/Vsoc_top +jtag=9824`, then (in two more terminals)
`openocd -f ip/riscv-core/tests/debug/openocd.cfg` and
`gdb-multiarch fw/build/gdbdemo.elf -ex "target extended-remote :3333"`. `fw/gdbdemo.c` is built
with `-Og -g`, so GDB can show source lines and local variables.

## 36.7 On the board

The MNIST board build (`nexys_a7_top`) and the keyword spotter (`nexys_a7_kws_top`) bring the
JTAG pins out on Pmod **JA**: JA1 TCK, JA2 TMS, JA3 TDI, JA4 TDO, JA5 GND, JA6 3.3 V
(`constraints/nexys_a7_jtag.xdc`). Any OpenOCD-supported 3.3 V JTAG adapter works, for example
an FT232H or FT2232H breakout board (a few dollars), a Digilent HS2, or a J-Link. In
`openocd.cfg`, replace the three `remote_bitbang` lines with the adapter's config, e.g. for an
FT232H:

```
adapter driver ftdi
ftdi vid_pid 0x0403 0x6014
ftdi layout_init 0x0008 0x000b
adapter speed 4000
```

The Nexys A7's own USB-JTAG port can't be used for this: it's wired to the FPGA's
configuration TAP, not to user pins. (Xilinx's `BSCANE2` primitive can tunnel a user JTAG
chain through it; that would be a nice follow-up.)

The detector build (`nexys_a7_det_top`) uses every Pmod for its camera, microphones and motor,
so it is built with `DEBUG = 0` for now.

## 36.8 Did it break anything?

Three kinds of check, in the core's repo:

- the **GDB test** above, against the core alone in all four memory configurations and against
  this SoC (24 checks each),
- a **random stress test** (`make -C dv dbg-regress`): random programs with random interrupts
  and bus wait states, while a simulated debugger halts them at random moments, reads and
  writes registers and memory, and single-steps. The same instruction-by-instruction comparison
  against a reference model (guide 12) that every other test uses checks that the program
  did exactly what it would have done without the debugger,
- **formal proofs** (guide 15): the pipeline checks, with a debugger that may halt and resume
  at any cycle, prove that a halt never loses, repeats or corrupts an instruction and that a
  killed load or store never reaches the bus.

With `DEBUG = 0` (the default for the core) nothing is built, and the core is the same as before.
