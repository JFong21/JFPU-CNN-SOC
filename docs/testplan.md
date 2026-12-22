# Full-chip testplan: JFPU-CNN-SOC and the RV32I core

One plan for the whole chip. It lists what every build of the SoC does, alone and together,
and how each behaviour is driven, checked and measured, down to the coverage bins. It maps
every scenario to the tests that already exist (cocotb under `dv/`, `netstack/dv`,
`beamformer/dv`, `voice/dv`; formal proofs under `formal/`, `netstack/formal` and the core's
`formal/`; the firmware's PC-side tests in `fw/`; the whole-SoC firmware runs) and marks
what isn't tested.

The plan lives in `dv/testplan.yaml`; this page is generated from it. The checker,
`python3 dv/scripts/testplan_check.py`, fails if a scenario names a test that doesn't
exist, if any coverage bin of any model belongs to no scenario, or if a simulation target or
formal task file is left out of the plan. After a regression,
`python3 dv/scripts/testplan_check.py --results --strict` scores every scenario against the
coverage JSONs and cocotb results on disk and fails on a hole or a failure in a covered one.

Bins are the existing functional coverage models: `soc` is `dv/tb/fcov.py`, `net` is
`netstack/dv/fcov.py`, `bf` is `beamformer/dv/fcov.py`, and `core` is the RV32I core's
`dv/tb/fcov.py` (all four memory configurations). Blocks with no bins of their own (the PE
array, requant, the activation buffers, the voice detector) are measured by bit-exact
comparison with their Python models, line/branch/toggle coverage and formal proofs, and say
so in the coverage column.

## Builds

| build | what it is | how it is selected |
|---|---|---|
| `core` | jfpu_riscv RV32I core, 5-stage pipeline with forwarding, four memory configurations (sync/async IMEM x DMEM) | submodule ip/riscv-core; IMEM_SYNC, DMEM_SYNC |
| `base` | MNIST digit SoC: 8x8 output-stationary array, act/weight/bias buffers, image ROM, GPIO/7-seg, UART | BIG=0; board/nexys_a7_top.sv; PROG=count\|memtest\|systest\|infer\|swbase |
| `det` | person detector: 8x16 pipelined array (PIPE=1), padding/stride, one-access-late memories, Ethernet video (video_eth), 4 Mbaud UART | BIG=1; board/nexys_a7_det_top.sv; PROG=detect |
| `smartcam` | OV7670 camera input, VGA box overlay, zone alarm on the detector build | det build, fw/detect.c SW1 (camera), BTNL/BTNR (zone) |
| `counter` | privacy-first people counter: line-crossing counts and status as JSON over UDP, commands on port 5006 | det build, fw/detect.c (fw/counter.h, fw/people.h), BTNU/BTND, SW2 |
| `track` | sound-tracking pan camera: 4-mic line array, beamformer front end, servo pan (snd_track) | det build, SND_RING=0, fw/detect.c SW3 |
| `ring` | 360-degree sound tracker: 8-mic ring (72 beams), stepper pan with homing | det build, SND_RING=1 |
| `sar` | search-and-rescue drone payload: FLIR Lepton thermal (VoSPI), MAVLink, drop release interlock, beacon, aerial person weights, colour zoom scan, voice detector | det build + sar_io slot 9; PROG=sar (fw/sar.c, 32 KiB); mem/det_aerial |
| `ddr2` | detector weights streamed from DDR2 through a ring stream buffer (wcache, MIG bridge) | WMEM=1 (PR #27, not merged yet) |
| `netstack` | pure-RTL UDP/IP stack (RMII MAC, ARP, IPv4, ICMP echo, UDP) with its own board top | netstack/ (separate top) |
| `beamformer` | stand-alone mic-array beamformer with UDP audio out, display and switches | beamformer/ (separate top) |

## How to read the tables

- **kind**: feature (one block's behaviour), cross (two features at once in one block),
  concurrency (blocks working at the same time), reset, error (bad input, recovery), flow
  (a firmware or host procedure end to end), system (the whole SoC on real firmware),
  proof (a formal property), perf (cycle counts that must not regress).
- **coverage**: the bins that must be hit, as `model:pattern` (glob), or, in italics, how
  the scenario is measured when it has no bins.
- **tests**: `dv/<target>::<test>` is a cocotb test run by `make -C dv <target>`;
  `net/...` the same under `netstack/dv`; `formal/<file>:<task>` a SymbiYosys task
  (`make -C formal`); `core/<Test>` the core's cocotb test (`make -C ip/riscv-core/dv`);
  `coreformal/<task>` a task of the core's `formal/isa.sby`; `make/<dir>:<target>` a make
  target (no dir: the top-level Makefile); `py/<file>::<function>` a Python test or script.
- **status**: covered, closed (a gap closed by the work that wrote this plan), gap (open, with
  the reason), pending (waits on a change that isn't merged).

## Summary

128 scenarios: 17 closed, 108 covered, 3 gap. Coverage bins claimed: soc 1181, net 166, bf 159, core 1040.

| section | scenarios | covered | closed here | gap | pending |
|---|---:|---:|---:|---:|---:|
| [CORE](#core) RV32I core (jfpu_riscv, submodule ip/riscv-core) | 16 | 15 | 0 | 1 | 0 |
| [BASE](#base) Base SoC: MNIST build (BIG=0) | 34 | 34 | 0 | 0 | 0 |
| [DET](#det) Person detector build (BIG=1) | 16 | 15 | 1 | 0 | 0 |
| [CAM](#cam) Smart camera (OV7670 in, VGA overlay out, zone alarm) | 8 | 4 | 4 | 0 | 0 |
| [CNT](#cnt) People counter (line crossing, JSON over UDP) | 6 | 2 | 4 | 0 | 0 |
| [SND](#snd) Sound tracker: line array + servo, ring array + stepper | 10 | 9 | 1 | 0 | 0 |
| [SAR](#sar) Search-and-rescue drone payload | 16 | 9 | 6 | 1 | 0 |
| [DDR](#ddr) Detector weights in DDR2 (PR #27) | 4 | 4 | 0 | 0 | 0 |
| [NET](#net) Netstack: UDP/IP in RTL (separate top) | 5 | 5 | 0 | 0 | 0 |
| [BF](#bf) Beamformer (separate top) | 4 | 4 | 0 | 0 | 0 |
| [SYS](#sys) Whole-chip system scenarios across builds | 9 | 7 | 1 | 1 | 0 |

## Gaps

Closed by this plan's own work, still open, or waiting on an unmerged change.

| id | scenario | status | why / what closed it |
|---|---|---|---|
| CORE-16 | misaligned load/store traps, MEM-stage wait states | gap | misaligned accesses are not trapped (the bus sees the aligned word) and the MEM stage can't stall; the SoC works around slow memories in firmware (the BIG build's read-twice rd32). Add bins and scenarios when the RTL gets them. |
| DET-16 | CPU reset while the accelerator runs a frame: warm boot keeps the power-up self-test result, state back to defaults, next frame exact | closed | new test dv/cam_soc::test_warm_reset (this plan) |
| CAM-05 | camera mode on the SoC: SW1 finds the camera over SCCB (LED10), frames flow with no PC, the overlay draws the model's boxes | closed | new test dv/cam_soc::test_camera_zone (this plan) |
| CAM-06 | zone alarm x where the people are: every zone (none, thirds, whole frame), alarm on and off, LED11 and the zone colour | closed | new test dv/cam_soc::test_camera_zone (this plan) |
| CAM-07 | SW1 down: the camera stops, LED10 and the alarm clear, Ethernet is the frame source again | closed | new test dv/cam_soc::test_camera_zone (this plan) |
| CAM-08 | detector board top: every pin past clocking, reset and Ethernet (camera, VGA, mics, servo, stepper, Lepton, MAVLink, release servo, beacon, alarm) carries its signal through the top | closed | new test dv/board_pins::test_board_pins (fw/pintest.c, board_pins_tb) |
| CNT-03 | UDP commands on the SoC: CQ status, CL line (and its overlay line), CR, CH report host, CP periodic status and off | closed | new test dv/cam_soc::test_counter_commands (this plan) |
| CNT-04 | bad commands: unknown, too short (C, CL, CH, CP), empty datagram | closed | new test dv/cam_soc::test_counter_commands (this plan) |
| CNT-05 | crossings end to end: frames over Ethernet slide two people across the line both ways | closed | new test dv/cam_soc::test_counter_crossing (this plan) |
| CNT-06 | buttons: BTNU steps the line presets (drawn in cyan), BTND zeroes the totals | closed | new tests in dv/cam_soc (this plan) |
| SND-10 | sound tracking and the camera together on the SoC (SW1 + SW3): the tracked person is kept centred and drawn in magenta | closed | new test dv/camtrack_soc::test_sound_then_track (camtrack_soc_tb: a panning camera model) |
| SAR-01 | SAR slot registers, ID, partial writes, holes; the voice detector's register window | closed | bins added to dv/tb/fcov.py; test_sar_io now saves them (they were hit but never scored) |
| SAR-02 | Lepton VoSPI: three frames with discard packets and repeat segments; tile stats; off | closed | bins added to dv/tb/fcov.py (hit but never scored before) |
| SAR-03 | Lepton errors: a CRC error and a missing packet, counted; resync; broken frames published without mask F; next frames exact | closed | bins added to dv/tb/fcov.py (hit but never scored before) |
| SAR-04 | MAVLink serial port both ways | closed | bins added to dv/tb/fcov.py; MAV_IRQ_EN (off at reset) and the slot's irq added with the interrupt-driven driver |
| SAR-05 | drop interlock: refused without the safety switch, wrong keys, partial writes, fire unarmed; arm and fire; auto close; arm timeout; disarm and safety close the hook | closed | bins added to dv/tb/fcov.py |
| SAR-06 | beacon: strobe double flash, siren two tones, off | closed | bins added to dv/tb/fcov.py |
| SAR-15 | open items from the SAR review: late tile-table read mixes frames; MAVLink parser doesn't rescan after a false 0xFD; commands unauthenticated | gap | design limitations accepted in PR #25's review, not bugs a test can close today |
| SYS-09 | firmware stack stays above .bss on every fw/detect.c path (16 KiB build: main -> overlay -> decode_boxes is the deepest) | closed | bug found by cam_soc: decode_boxes kept 80 candidate boxes (400 B) on the stack, which ran ~200 B into .bss and overwrote the people counter every frame with a person. Fixed in fw/boxes.h (candidates as one-byte cell numbers, bit exact on fw/test_boxes.py), detect.elf now links with STACK_MIN, and cam_soc_tb watches the stack |
| SYS-08 | hardware-only behaviour: timing closure, real sensors, real PHY, real motors | gap | simulation can't close these; Vivado reports and board bring-up are tracked per build in docs/learn/11 and the build notes (not every build has been on hardware: SAR, DDR2) |

## CORE

**RV32I core (jfpu_riscv, submodule ip/riscv-core)** (builds: core)

The core's own testbench runs the RISC-V firmware suite, constrained-random programs
against a reference ISS, and reset storms, in all four memory configurations; its formal
harness checks every instruction class against a riscv-formal style RVFI spec. These are
the core's 1040 bins (union of the four configurations). Machine-mode traps, the Zicsr
CSRs, interrupts and the CLINT-style timer (docs/interrupts.md in the core) are CORE-11..15;
a MEM-stage stall and misaligned-access traps are not in the RTL (CORE-16).

| id | kind | scenario | stimulus | check | coverage | tests | status |
|---|---|---|---|---|---|---|---|
| CORE-01 | feature | every R-type ALU op, with x0 / same-register / value-class corners | random programs (rvgen) and the firmware suite | retired-instruction trace against the ISS, register file at the end | `core:op:*`<br>`core:add:*`<br>`core:sub:*`<br>`core:sll:*`<br>`core:slt:*`<br>`core:sltu:*`<br>`core:xor:*`<br>`core:srl:*`<br>`core:sra:*`<br>`core:or:*`<br>`core:and:*` | `core/RandomTest`<br>`core/FirmwareTest` | covered |
| CORE-02 | feature | every I-type ALU op and shift-immediate, immediate classes, shamt classes | random programs with immediate and shift-amount classes weighted to the corners | trace against the ISS | `core:addi:*`<br>`core:slti:*`<br>`core:sltiu:*`<br>`core:xori:*`<br>`core:ori:*`<br>`core:andi:*`<br>`core:slli:*`<br>`core:srli:*`<br>`core:srai:*` | `core/RandomTest` | covered |
| CORE-03 | feature | loads and stores at every byte offset, sign extension, store-load to the same word | random programs with aligned and byte/half offsets, back-to-back store/load pairs | trace and data memory against the ISS | `core:lb:*`<br>`core:lh:*`<br>`core:lw:*`<br>`core:lbu:*`<br>`core:lhu:*`<br>`core:sb:*`<br>`core:sh:*`<br>`core:sw:*`<br>`core:mem:*` | `core/RandomTest`<br>`core/FirmwareTest` | covered |
| CORE-04 | feature | branches taken / not taken, forward / back, jal / jalr (link, lsb clear), lui / auipc | random programs with loops and calls; the firmware suite (recursion, sort) | PC sequence and link registers against the ISS | `core:beq:*`<br>`core:bne:*`<br>`core:blt:*`<br>`core:bge:*`<br>`core:bltu:*`<br>`core:bgeu:*`<br>`core:br:*`<br>`core:jal:*`<br>`core:jalr:*`<br>`core:lui:*`<br>`core:auipc:*`<br>`core:ctrl:*` | `core/RandomTest`<br>`core/FirmwareTest` | covered |
| CORE-05 | cross | data hazards: every producer x consumer x distance (forwarding from EX/MEM/WB, load-use stall) | random programs with dependency chains at distance 1..3 | trace against the ISS (a wrong forward changes a register) | `core:raw:*`<br>`core:pipe:*` | `core/RandomTest` | covered |
| CORE-06 | cross | control hazards: every instruction class squashed in each slot after a redirect | taken branches and jumps followed by every class | squashed instructions never write registers or memory (trace) | `core:squash:*` | `core/RandomTest` | covered |
| CORE-07 | feature | every register as rd / rs1 / rs2 | random register allocation | trace against the ISS | `core:rd:*`<br>`core:rs1:*`<br>`core:rs2:*` | `core/RandomTest` | covered |
| CORE-08 | feature | data bus (Wishbone-style) byte selects and read/write handshakes | loads and stores of every width and offset through the dbus | bus monitor: select lanes match the access; ack protocol | `core:wb:*` | `core/RandomTest`<br>`core/FirmwareTest` | covered |
| CORE-09 | reset | reset mid-program, during a bus request / ack / stall | random reset pulses during random programs | the core restarts from the reset PC and the rerun's trace matches the ISS | `core:reset:*` | `core/ResetTest` | covered |
| CORE-10 | proof | ISA compliance by bounded model checking (riscv-formal style RVFI): ALU, control flow, memory, register file, PC | any instruction stream (solver) | RVFI spec per instruction class, depth 12 (registers 20), four memory configurations; cover reaches retirement | _formal: 20 BMC tasks + cover, and the core's formal/mutate.py (6 mutants)_ | `coreformal/alu_i0d0`<br>`coreformal/alu_i0d1`<br>`coreformal/alu_i1d0`<br>`coreformal/alu_i1d1`<br>`coreformal/ctrl_i0d0`<br>`coreformal/ctrl_i1d1`<br>`coreformal/mem_i0d0`<br>`coreformal/mem_i1d1`<br>`coreformal/reg_i0d0`<br>`coreformal/reg_i1d1`<br>`coreformal/pc_i0d0`<br>`coreformal/pc_i1d1`<br>`coreformal/cover`<br>`py/ip/riscv-core/formal/mutate.py` | covered |
| CORE-11 | feature | Zicsr: every CSR instruction on every implemented CSR, read-only and rd=x0 / rs1=x0 forms, counters | random csr items in rvgen (all six ops, every CSR, 15% rd=x0); csr.S in the firmware suite | trace against the ISS's CSR model; mcycle/time/mip reads are volatile (the core's value is taken and patched into the ISS) | `core:csr:*`<br>`core:csrrw:*`<br>`core:csrrs:*`<br>`core:csrrc:*`<br>`core:csrrwi:*`<br>`core:csrrsi:*`<br>`core:csrrci:*` | `core/RandomTest`<br>`core/FirmwareTest` | covered |
| CORE-12 | error | exceptions: illegal instruction (every kind), ecall, ebreak, mret, trap vector, mepc / mcause / mtval | random illegal words (bad opcode/funct, CSR that doesn't exist, write to a read-only CSR), ecall, ebreak, mret to random targets; trap.S | the ISS takes the same trap at the same instruction; handler sees the right mepc, mcause, mtval | `core:trap:*`<br>`core:illegal:*`<br>`core:mret:*` | `core/RandomTest`<br>`core/FirmwareTest` | covered |
| CORE-13 | concurrency | interrupts against the pipeline: taken on a stall, a redirect, a load / store / CSR / mret in EX, priority MEI > MSI > MTI, masked by mie / mstatus.MIE | random external interrupt line (testbench IO register, 0.2% to 5% per cycle), software and timer interrupts poked by the program; irq.S | interrupts replayed into the ISS at the retirement index the core took them; nothing after the interrupted instruction writes registers or memory | `core:pipe:trap:*`<br>`core:timer:*` | `core/RandomTest`<br>`core/FirmwareTest` | covered |
| CORE-14 | proof | traps by bounded model checking: interrupts never missed, trap vector / mepc / mcause / mtval, mret target, CSR reads, illegal words always trap | any instruction stream and any interrupt inputs (solver) | 12 trap assertions in the core's RVFI harness, depth 16 (ABC bmc3), four memory configurations; regtrap keeps the register-file check with traps on; covertrap reaches every trap kind | _formal: trap_* / regtrap_* tasks + covertrap, and 12 trap mutants in the core's formal/mutate.py_ | `coreformal/trap_i0d0`<br>`coreformal/trap_i0d1`<br>`coreformal/trap_i1d0`<br>`coreformal/trap_i1d1`<br>`coreformal/regtrap_i0d0`<br>`coreformal/regtrap_i1d1`<br>`coreformal/covertrap` | covered |
| CORE-15 | system | interrupts on the SoC: ecall / illegal handler, a 100 us timer tick while a checksum loop runs, UART RX by interrupt, msip masked shows in mip | make run PROG=irqdemo (fw/irqdemo.c, UART loopback) | firmware self-checks print irqdemo PASS; the testbench ends with SIM PASS | _firmware self-check (the core's bins are CORE-11..13)_ | `make/run` | covered |
| CORE-16 | feature | misaligned load/store traps, MEM-stage wait states | (not in the RTL) | (none) | _not implemented in the core_ |  | gap: misaligned accesses are not trapped (the bus sees the aligned word) and the MEM stage can't stall; the SoC works around slow memories in firmware (the BIG build's read-twice rd32). Add bins and scenarios when the RTL gets them. |

## BASE

**Base SoC: MNIST build (BIG=0)** (builds: base)

The interconnect and every slave, alone and under the pyuvm fabric environment (a
whole-address-map scoreboard that predicts accelerator runs), and the firmware programs on
the real core.

| id | kind | scenario | stimulus | check | coverage | tests | status |
|---|---|---|---|---|---|---|---|
| BASE-01 | feature | bus decode: every slave read and written, its first and last word | random addresses biased to window edges | bus_tb reference decoder; wb_checker SVAs (one ack per strobe, no ack without strobe) | `soc:bus:*:r`<br>`soc:bus:*:w`<br>`soc:bus:*:first`<br>`soc:bus:*:last` | `dv/bus::test_random`<br>`dv/fabric::FabricRandomTest` | covered |
| BASE-02 | error | bus holes, empty slots and the default slave (0xDEADBEEF, writes dropped), STB without CYC | addresses above every window, slots 8-15, protocol corner | read data 0xDEADBEEF, ack in one cycle, no slave selected | `soc:bus:*:hole`<br>`soc:bus:empty_slot:*`<br>`soc:bus:stb_without_cyc` | `dv/bus::test_random` | covered |
| BASE-03 | cross | back-to-back accesses between every pair of targets | random access pairs with no idle cycle | reference decoder per access, data per access | `soc:bus:b2b:*` | `dv/bus::test_random` | covered |
| BASE-04 | proof | the bus can never hang the CPU: every strobe is acked, decode is one-hot | any bus master behaviour (solver), base and BIG maps | SVA proof (k-induction) and cover | _formal_ | `formal/bus/fabric.sby:prove`<br>`formal/bus/fabric.sby:prove_big`<br>`formal/bus/fabric.sby:cover` | covered |
| BASE-05 | feature | GPIO registers both ways, every byte-lane write select | register sweep with every sel value | read-back model | `soc:gpio:*:r`<br>`soc:gpio:*:w`<br>`soc:gpio:wsel:*` | `dv/gpio::test_registers` | covered |
| BASE-06 | feature | buttons: press, release, bounce rejected by the debouncer, sticky press bits cleared per lane | bouncing button waveforms, sticky clears on right and wrong lanes | debounce model; sticky bits | `soc:gpio:btn*`<br>`soc:gpio:sticky_clear_wrong_lane` | `dv/gpio::test_buttons` | covered |
| BASE-07 | feature | 7-segment display: every digit lit and blanked, every glyph, switches, cycle counter | values, blank masks, switch patterns | segment decoder model on the scanned pins; cycle counter monotonic | `soc:gpio:digit*`<br>`soc:gpio:glyph:*`<br>`soc:gpio:sw:*`<br>`soc:gpio:cycles:monotonic` | `dv/gpio::test_display`<br>`dv/gpio::test_registers` | covered |
| BASE-08 | feature | UART receive: byte classes, baud tolerance (slow/fast), back to back | random bytes at the nominal bit time and one clock fast or slow per bit, with gaps | received byte stream equals sent | `soc:uart:rx:zero`<br>`soc:uart:rx:ff`<br>`soc:uart:rx:other`<br>`soc:uart:rx:slow`<br>`soc:uart:rx:fast`<br>`soc:uart:rx:nominal`<br>`soc:uart:rx:back_to_back` | `dv/uart::test_random` | covered |
| BASE-09 | error | UART receive errors: glitch, framing error, break, FIFO full, overrun set/keep/clear, reads of an empty FIFO | glitches, missing stop bits, break, bursts with no reads | the testbench's UART model: FIFO contents and STATUS bits after every access | `soc:uart:rx:glitch`<br>`soc:uart:rx:framing`<br>`soc:uart:rx:break`<br>`soc:uart:rx:fifo_full`<br>`soc:uart:rx:overrun_*`<br>`soc:uart:rx:read_empty`<br>`soc:uart:rx:data_after_overrun`<br>`soc:uart:rx:unmapped_read` | `dv/uart::test_overrun`<br>`dv/uart::test_random` | covered |
| BASE-10 | feature | UART transmit: full, drop when full, idle, byte-lane rule, back to back, TX with RX at once, every STATUS value | TX bursts, writes when full, concurrent RX | line decoder; STATUS model | `soc:uart:tx:*`<br>`soc:uart:txrx:concurrent`<br>`soc:uart:status:*` | `dv/uart::test_tx_full`<br>`dv/uart::test_random` | covered |
| BASE-11 | proof | UART frames: TX framing, RX sampling, loopback | solver-chosen bytes and timing | SVA proof, BMC, cover, loopback equivalence | _formal_ | `formal/uart/uart.sby:prove`<br>`formal/uart/uart.sby:bmc`<br>`formal/uart/uart.sby:cover`<br>`formal/uart/uart.sby:loopback` | covered |
| BASE-34 | feature | UART interrupts: IRQ_EN reset value and read-back, RX interrupt while a byte waits, TX interrupt while the FIFO is at most half full, the line falls on the edge of the pop / IRQ_EN write / filling write that acknowledges it | random IRQ_EN writes inside test_random's traffic; directed test_irq | model predicts irq every cycle; formal p_irq, p_irq_pop, p_irq_off, p_irq_fill | `soc:uart:irq:*` | `dv/uart::test_irq`<br>`dv/uart::test_random`<br>`formal/uart/uart.sby:prove`<br>`formal/uart/uart.sby:cover` | covered |
| BASE-12 | feature | image ROM: first/last/past-the-end words, image boundaries, writes dropped | a synthetic image with every word different | ROM contents model | `soc:rom:*` | `dv/rom::test_random_reads`<br>`dv/fabric::FabricRandomTest` | covered |
| BASE-13 | feature | PE: every int8 x int8 product, accumulator bias load and wrap | exhaustive 65,536 operand pairs; bias loads | Python product/accumulator model | _exhaustive; code coverage_ | `dv/pe::test_exhaustive`<br>`dv/pe::test_bias_load_and_wrap` | covered |
| BASE-14 | feature | systolic array tiles (output-stationary 8x8), back-to-back tiles | random tiles of every K | numpy matmul, bit exact; formal: the array computes a matmul | _bit-exact model + code coverage + formal_ | `dv/array::test_random_tiles`<br>`dv/array::test_back_to_back`<br>`formal/pe_array/pe_array.sby:prove_2x3`<br>`formal/pe_array/pe_array.sby:prove_3x2`<br>`formal/pe_array/pe_array.sby:prove_4x4`<br>`formal/pe_array/pe_array.sby:prove_8x8`<br>`formal/pe_array/pe_array.sby:bmc_matmul`<br>`formal/pe_array/pe_array.sby:cover` | covered |
| BASE-15 | feature | activation buffers: both ports, every bank, random collisions; requant (multiply, round, shift, clamp, ReLU) | random port traffic; random and extreme requant operands | memory model; ml/intmodel.py requant, bit exact; formal requant equals the Python model | _bit-exact model + code coverage + formal_ | `dv/act_buf::test_random_ports`<br>`dv/requant::test_requant`<br>`formal/requant/requant.sby:prove`<br>`formal/requant/requant.sby:cover` | covered |
| BASE-16 | feature | accelerator CSRs: every register both ways, unmapped, the 16 score registers | register sweep | read-back model | `soc:csr:*:w`<br>`soc:csr:*:r`<br>`soc:csr:score*`<br>`soc:csr:unmapped:*` | `dv/accel::test_csr_regs` | covered |
| BASE-17 | cross | CSR writes while BUSY, START while BUSY, START with SOFT_RST (locked config) | writes during a run | the run uses the config it started with; the write is ignored; STATUS never reads 0 | `soc:csr:*:w_busy`<br>`soc:csr:start_busy`<br>`soc:csr:ctrl:*` | `dv/accel::test_csr_regs`<br>`dv/accel::test_soft_reset` | covered |
| BASE-18 | reset | SOFT_RST when idle, after an error, and in every engine state (CFG1..FLUSH) | SOFT_RST at a random cycle of each state | engine idle next cycle, no stray writes to the output buffer, next run exact | `soc:csr:soft_rst*`<br>`soc:accel:after_abort` | `dv/accel::test_soft_reset` | covered |
| BASE-19 | feature | STATUS values (idle, busy, done, done+error), RUN_CYCLES, back-to-back runs | runs with polling every cycle | STATUS sequence model; cycle count equals the engine's schedule | `soc:csr:status:*`<br>`soc:csr:run_cycles:r`<br>`soc:csr:back_to_back_runs`<br>`soc:accel:run_cycles` | `dv/accel::test_status` | covered |
| BASE-20 | feature | accelerator layers: raw and requant modes, both buffer directions, the MNIST net layer by layer | the real network's layers and N_IMAGES test images | ml/intmodel.py per layer, bit exact | `soc:accel:mode:*`<br>`soc:accel:dir:*`<br>`soc:accel:raw:*` | `dv/accel::test_layers` | covered |
| BASE-21 | feature | layer shapes: partial widths, column tiles, cout partial/full, K 1 and >= 256, kernel shapes, size limits | random descriptors at and inside every legal boundary | integer conv model, bit exact | `soc:accel:width:*`<br>`soc:accel:nt:*`<br>`soc:accel:cout_*`<br>`soc:accel:k:*`<br>`soc:accel:kernel:*`<br>`soc:accel:out:*`<br>`soc:accel:in:max`<br>`soc:accel:w_end:max`<br>`soc:accel:b_end:max` | `dv/accel::test_random_shapes`<br>`dv/accel::test_boundaries`<br>`dv/accel::test_random_descriptors` | covered |
| BASE-22 | feature | requant extremes: ReLU on/off, shift 0 and 31, multiplier 0 and max, saturation high/low | descriptors with extreme requant fields | integer model | `soc:accel:relu:*`<br>`soc:accel:s:*`<br>`soc:accel:m:*`<br>`soc:accel:sat:*` | `dv/accel::test_random_descriptors`<br>`dv/accel::test_boundaries` | covered |
| BASE-23 | error | every descriptor rejection cause, several at once, and a good run after an error | descriptors with each illegal field | DONE+ERR with nothing written; fcov.accel_errors predicts the cause | `soc:accel:err:*`<br>`soc:accel:after_err` | `dv/accel::test_errors` | covered |
| BASE-24 | proof | engine and CSR contracts: one run per START, STATUS never 0 once started, SOFT_RST drains the array | any CSR traffic (solver) | SVA proofs and covers, small/BIG/pipelined engines | _formal_ | `formal/accel_engine/accel_engine.sby:prove_small`<br>`formal/accel_engine/accel_engine.sby:bmc_small`<br>`formal/accel_engine/accel_engine.sby:cover_small`<br>`formal/accel_top/accel_top.sby:prove`<br>`formal/accel_top/accel_top.sby:cover` | covered |
| BASE-25 | concurrency | CPU traffic to every slave while the accelerator runs: polling, UART, GPIO, ROM, default slave; ROM copied to an act buffer | pyuvm sequences interleaving bus traffic with runs | whole-address-map scoreboard (predicts runs from its own image of the buffers) | `soc:soc:poll_while_busy`<br>`soc:soc:uart_during_run`<br>`soc:soc:gpio_during_run`<br>`soc:soc:rom_during_run`<br>`soc:soc:default_during_run`<br>`soc:soc:rom_to_act` | `dv/fabric::FabricRandomTest` | covered |
| BASE-26 | reset | system reset mid accelerator run and mid UART byte | reset at random points of a run / a byte | every slave back to its reset state, next run and byte exact | `soc:soc:reset_mid_run`<br>`soc:soc:reset_mid_uart` | `dv/fabric::FabricResetTest` | covered |
| BASE-27 | system | SoC system test on the real core: byte/half lanes, a layer, raw mode, an error, SOFT_RST, UART loopback, default slave, ROM | fw/systest.c (+uart_loop) | each check prints @cov <bin> only when it passes; SIM PASS | `soc:soc:fw:*` | `make/soc-cov-systest` | covered |
| BASE-28 | flow | firmware programs: count (M0), memtest (M2), infer (100 images, bit exact), software baseline | make run PROG=count\|memtest\|infer\|swbase | SIM PASS; infer: every score equals golden/scores.hex, accuracy and cycle counts printed | _code coverage (soc-cov-*)_ | `make/soc-cov-count`<br>`make/soc-cov-memtest`<br>`make/soc-cov-infer`<br>`make/run` | covered |
| BASE-29 | flow | MNIST UART protocol: ping, image, bad checksum, timeouts, unknown, busy queue, overrun and recovery | scripts/uart_proto_sim.py over TCP against the model (main and fast-UART overrun suites) | every reply byte; scores bit exact vs the integer model | `soc:proto:mnist:*` | `make/uart-proto-infer`<br>`make/uart-sim` | covered |
| BASE-30 | flow | host tools: draw-a-digit preprocessing, cnn_host image path | host/test_draw_digit.py (strokes -> 28x28 -> integer model) | same prediction as the integer model on the ROM images | _host script_ | `py/host/test_draw_digit.py` | covered |
| BASE-31 | reset | board top: power-on reset until lock, direct clock, MMCM clock, synchronous release, CPU_RESETN async assert, lock loss | fw/boardtest.c on board/nexys_a7_top.sv with stand-in primitives, 100 MHz and the 50 MHz MMCM | reset release exactly 4 edges after both inputs; async assert between edges; SoC runs after each | `soc:board:por_until_lock`<br>`soc:board:direct_clock`<br>`soc:board:mmcm_clock`<br>`soc:board:sync_release`<br>`soc:board:btn_reset_async`<br>`soc:board:run_after_reset`<br>`soc:board:btn_reset_pulse`<br>`soc:board:lock_loss` | `dv/board_base::test_board`<br>`dv/board_mmcm::test_board` | covered |
| BASE-32 | feature | board pins: every switch to its LED through the core, 7-seg scan, buttons, UART echo at the top's baud | fw/boardtest.c | pin-level monitors | `soc:board:sw_to_led`<br>`soc:board:seg7`<br>`soc:board:buttons`<br>`soc:board:uart_echo` | `dv/board_base::test_board`<br>`dv/board_mmcm::test_board` | covered |
| BASE-33 | system | mutation: 29 known bugs injected in a copy of the RTL, each caught | dv/scripts/mutate.py | every mutant fails at least one test | _mutation score_ | `py/dv/scripts/mutate.py`<br>`py/formal/mutate.py` | covered |

## DET

**Person detector build (BIG=1)** (builds: det)

The bigger accelerator (8x16, pipelined array, padding and stride), the one-access-late
memories the CPU must read twice, Ethernet video, and fw/detect.c on the whole SoC.

| id | kind | scenario | stimulus | check | coverage | tests | status |
|---|---|---|---|---|---|---|---|
| DET-01 | feature | BIG accelerator: every detector layer, stride/pad modes, widths, limits (255x255 out, cout 255, K max) | the detector's layers on random frames, random legal descriptors, limit descriptors | ml/det_netdef.py integer model, bit exact | `soc:big:layer:*`<br>`soc:big:mode:*`<br>`soc:big:width:*`<br>`soc:big:in:max`<br>`soc:big:out:*`<br>`soc:big:w_end:max`<br>`soc:big:b_end:max`<br>`soc:big:pad:*`<br>`soc:big:pad`<br>`soc:big:no_pad`<br>`soc:big:h:255`<br>`soc:big:w:255`<br>`soc:big:nt:3plus`<br>`soc:big:k:max`<br>`soc:big:cout:255`<br>`soc:big:back_to_back` | `dv/accel_big::test_det_layers`<br>`dv/accel_big::test_random`<br>`dv/accel_big::test_limits`<br>`dv/accel_big::test_big_extremes`<br>`dv/accel_big_load::test_det_layers` | covered |
| DET-02 | error | BIG descriptor errors (pad not 3x3, kernel > input, too big, weight/bias end) | descriptors with each illegal field | DONE+ERR, nothing written | `soc:big:err:*` | `dv/accel_big::test_errors` | covered |
| DET-03 | reset | SOFT_RST in every state of the pipelined schedule and while a drain runs on its own | SOFT_RST at random cycles of BIAS, LOAD, FEED, PAD, PUSH, FLUSH and during the drain | no stray PE product, next run exact | `soc:big:soft_rst_in:*`<br>`soc:big:soft_rst:draining`<br>`soc:big:soft_rst_mid_run` | `dv/accel_big::test_soft_reset_big` | covered |
| DET-04 | proof | pipelined array computes a matmul; BIG and pipelined engine contracts | solver | SVA proofs, BMC and covers | _formal_ | `formal/pe_array/pe_array.sby:pipe_prove_2x3`<br>`formal/pe_array/pe_array.sby:pipe_prove_3x2`<br>`formal/pe_array/pe_array.sby:pipe_prove_4x4`<br>`formal/pe_array/pe_array.sby:pipe_bmc_matmul`<br>`formal/pe_array/pe_array.sby:pipe_cover`<br>`formal/accel_engine/accel_engine.sby:prove_big`<br>`formal/accel_engine/accel_engine.sby:prove_big_load`<br>`formal/accel_engine/accel_engine.sby:prove_small_pipe`<br>`formal/accel_engine/accel_engine.sby:bmc_small_pipe`<br>`formal/accel_engine/accel_engine.sby:cover_small_pipe`<br>`formal/accel_engine/accel_engine.sby:cover_big` | covered |
| DET-05 | feature | one-access-late memories: back to back, with gaps, after a write, byte writes, surviving register reads; immediate slaves | bus sequences to act0/act1/wbuf/bias/video with every spacing | the read-twice contract: the second read returns the addressed word | `soc:big:mem:*`<br>`soc:big:act0:*`<br>`soc:big:act1:*`<br>`soc:big:wbuf:*`<br>`soc:big:bias:*`<br>`soc:big:video:*`<br>`soc:big:imm:*` | `dv/accel_big::test_mem_reads`<br>`dv/accel_big::test_mem_reads_gap`<br>`dv/accel_big::test_mem_reads_random`<br>`dv/fabric_big::test_read_twice`<br>`dv/fabric_big::test_not_late` | covered |
| DET-06 | feature | BIG address map: every slave (incl. sound tracker, SAR slot) first/last/hole, empty slot, random | map sweep and random addresses | reference decoder (soc_pkg WIN_BITS_BIG) | `soc:bus_big:*`<br>`soc:big:map:*`<br>`soc:big:random` | `dv/bus_big::test_random`<br>`dv/fabric_big::test_map` | covered |
| DET-07 | feature | video_eth receive: video frames in packets, edges, ids, duplicates, held frames, runts, non-video traffic | fast PHY model: frames, every header field wrong once, chatter | frame RAM contents, FRAME_READY/ID, counters | `soc:eth:video:*`<br>`soc:eth:not_video:*` | `dv/video_eth::test_video_frame`<br>`dv/video_eth::test_frames_back_to_back`<br>`dv/video_eth::test_video_edges`<br>`dv/video_eth::test_not_video`<br>`dv/video_eth::test_sender_with_chatter`<br>`dv/video_eth::test_same_id_again`<br>`dv/video_eth::test_big_packets`<br>`dv/video_eth::test_datagram_checks`<br>`dv/video_eth::test_long_frame`<br>`dv/video_eth_50::test_video_frame` | covered |
| DET-08 | error | video_eth RX errors: bad FCS (video / other), tiny, false carrier, toggling DV, over 2k/4k, preamble length, counter wrap | malformed frames from the PHY model | frame dropped and counted, next frame exact | `soc:eth:rx:*` | `dv/video_eth::test_bad_fcs`<br>`dv/video_eth::test_toggling_dv`<br>`dv/video_eth::test_rx_errors`<br>`dv/video_eth::test_preamble`<br>`dv/video_eth::test_count_wrap`<br>`dv/video_eth::test_other_frame` | covered |
| DET-09 | feature | video_eth transmit: lengths 0/padded/60/61/max, write while busy, back to back, during RX, loopback | TX requests from the bus | wire decoder: preamble, FCS, padding | `soc:eth:tx:*` | `dv/video_eth::test_tx`<br>`dv/video_eth::test_tx_more`<br>`dv/video_eth::test_loopback` | covered |
| DET-10 | reset | video_eth reset in every RX and TX state; register races; FSM transitions | reset at each state; status writes racing events | clean restart; every legal FSM arc seen | `soc:eth:fsm:*`<br>`soc:eth:reg:*`<br>`soc:eth:mem:*`<br>`soc:eth:clk:*` | `dv/video_eth::test_reset_mid_frame`<br>`dv/video_eth::test_reset_every_state`<br>`dv/video_eth::test_fsm_transitions`<br>`dv/video_eth::test_status_races`<br>`dv/video_eth::test_regs`<br>`dv/video_eth::test_bus`<br>`dv/video_eth::test_sender_bits`<br>`dv/video_eth_50::test_regs` | covered |
| DET-11 | system | detector SoC on fw/detect.c: boot self-test, ARP, a frame over RMII with a bit-exact reply, UART commands, two frames back to back | cocotb PC on the RMII and UART pins | reply grid equals ml/det_export integer model; protocol bytes | `soc:det:*` | `dv/det_soc::test_system`<br>`dv/det_soc::test_reply_with_chatter`<br>`dv/cam_soc::test_counter_commands` | covered |
| DET-12 | flow | detector UART protocol: ping, frame, checksum, timeouts, PHY read, busy queue, overrun, host link | scripts/uart_proto_sim.py (main and overrun suites) | every reply byte; grids bit exact | `soc:proto:det:*` | `make/uart-proto-detect` | covered |
| DET-13 | feature | detector board top: PHY reference clock, PHY pins and MDIO, RMII TX at the pins | fw/boardtest.c on nexys_a7_det_top | pin monitors | `soc:board:det:*` | `dv/board_det::test_board` | covered |
| DET-14 | flow | host UDP link: retries and timeouts of the PC side | host/test_udp_link.py (a fake board with delays) | every frame answered once, in order | _host script_ | `py/host/test_udp_link.py` | covered |
| DET-15 | perf | cycles per frame (golden frame 1,428,975) and the systolic dataflow study | det_soc golden self-test; study/systolic sweep | RUN_CYCLES printed by the self-test; gemm engines equal a matmul (formal) | _cycle counts_ | `dv/det_soc::test_system`<br>`make/study/systolic:smoke`<br>`formal/systolic/gemm.sby:os_333`<br>`formal/systolic/gemm.sby:pipe_333`<br>`formal/systolic/gemm.sby:ws_333`<br>`formal/systolic/gemm.sby:cover_os_333` | covered |
| DET-16 | reset | CPU reset while the accelerator runs a frame: warm boot keeps the power-up self-test result, state back to defaults, next frame exact | rst_n pulsed while accel_busy, mid layer | boot without the golden test (< 8 ms), no reply to the cut frame, status at defaults, next reply bit exact | `soc:cam_soc:reset:*` | `dv/cam_soc::test_warm_reset` | closed (new test dv/cam_soc::test_warm_reset (this plan)) |

## CAM

**Smart camera (OV7670 in, VGA overlay out, zone alarm)** (builds: smartcam)

| id | kind | scenario | stimulus | check | coverage | tests | status |
|---|---|---|---|---|---|---|---|
| CAM-01 | feature | camera input: QQVGA, QVGA decimation, byte swap, arm/one-shot, short and oversize frames, PCLK rates, start/stop mid frame | DVP sensor model | frame RAM dump against the model's picture | `soc:cam:*` | `dv/cam::test_qqvga`<br>`dv/cam::test_qvga_decim`<br>`dv/cam::test_swap`<br>`dv/cam::test_arm`<br>`dv/cam::test_short`<br>`dv/cam::test_oversize`<br>`dv/cam::test_pclk_rates`<br>`dv/cam::test_fast`<br>`dv/cam::test_start_mid_frame`<br>`dv/cam::test_regs`<br>`dv/cam::test_huge_frame`<br>`dv/cam::test_short_count`<br>`dv/cam::test_arm_short` | covered |
| CAM-02 | feature | VGA overlay: 640x480 timing, frame scaling, rectangles (border, fill, clipped, overlap, disabled), commit at vblank, fetch stealing, underrun | frames and rectangle sets | pixel-by-pixel model of every pixel clock | `soc:vga:*` | `dv/vga::test_frame`<br>`dv/vga::test_rects`<br>`dv/vga::test_commit`<br>`dv/vga::test_modes`<br>`dv/vga::test_steal`<br>`dv/vga::test_regs` | covered |
| CAM-03 | concurrency | camera, Ethernet and VGA on one frame RAM: decode, ownership, display while the camera or Ethernet writes | video_sys with the PHY model, the sensor model and the VGA dump together | frame RAM and VGA dump models | `soc:vsys:*` | `dv/video_sys::test_decode`<br>`dv/video_sys::test_camera_frame`<br>`dv/video_sys::test_ownership`<br>`dv/video_sys::test_display_while_writing` | covered |
| CAM-04 | feature | firmware box decode (fw/boxes.h) equals det_netdef.decode_int | random grids | boxes identical | _PC-side firmware test_ | `py/fw/test_boxes.py` | covered |
| CAM-05 | system | camera mode on the SoC: SW1 finds the camera over SCCB (LED10), frames flow with no PC, the overlay draws the model's boxes | model OV7670 showing the golden frame; SW1 up | SCCB probe, DECIM on, VGA rectangles 0..5 equal the integer model's boxes of the camera picture, status src cam | `soc:cam_soc:cam:start`<br>`soc:cam_soc:cam:boxes` | `dv/cam_soc::test_camera_zone` | closed (new test dv/cam_soc::test_camera_zone (this plan)) |
| CAM-06 | cross | zone alarm x where the people are: every zone (none, thirds, whole frame), alarm on and off, LED11 and the zone colour | BTNR/BTNL steps through the zones with people in the right third | LED11, rect 7 colour (yellow / red), status zone and alarm, per zone | `soc:cam_soc:zone:*` | `dv/cam_soc::test_camera_zone` | closed (new test dv/cam_soc::test_camera_zone (this plan)) |
| CAM-07 | flow | SW1 down: the camera stops, LED10 and the alarm clear, Ethernet is the frame source again | SW1 down with the alarm on | LEDs, camera RUN bit, next Ethernet frame bit exact, status src eth | `soc:cam_soc:cam:stop` | `dv/cam_soc::test_camera_zone` | closed (new test dv/cam_soc::test_camera_zone (this plan)) |
| CAM-08 | feature | detector board top: every pin past clocking, reset and Ethernet (camera, VGA, mics, servo, stepper, Lepton, MAVLink, release servo, beacon, alarm) carries its signal through the top | fw/pintest.c (a bus monitor on the USB UART) on nexys_a7_det_top with a model OV7670 (SCCB as an open-drain pad), a model Lepton, noise per PDM data pin, the home switch, the MAVLink line, SW14 | XCLK / RESET / PWDN follow CTRL; SCCB reads the PID and reads back a write; the picture grabbed off the VGA pins equals the camera picture 4x with two rectangles, pixel for pixel; HS / VS timing; each PDM pin raises the beam power; servo and release pulse widths; STEP count and DIR per move; the tile table from MISO equals sar/lepton.py's; MAVLink bytes both ways; strobe and siren | `soc:board:pins:*` | `dv/board_pins::test_board_pins` | closed (new test dv/board_pins::test_board_pins (fw/pintest.c, board_pins_tb)) |

## CNT

**People counter (line crossing, JSON over UDP)** (builds: counter)

| id | kind | scenario | stimulus | check | coverage | tests | status |
|---|---|---|---|---|---|---|---|
| CNT-01 | feature | counter.h tracking and crossing logic: known scenes and random scenes against host/people_counter.py | fw/test_counter.py (counter.h compiled for the PC): walkers, jitter, misses, opposite crossings, turn-backs, id wrap | tracks and crossings equal the Python twin after every frame | _PC-side firmware test_ | `py/fw/test_counter.py` | covered |
| CNT-02 | flow | report host side: JSON parse, seq gaps, MQTT bridge | host/test_counter_listen.py | messages decoded, gaps reported | _host script_ | `py/host/test_counter_listen.py` | covered |
| CNT-03 | flow | UDP commands on the SoC: CQ status, CL line (and its overlay line), CR, CH report host, CP periodic status and off | cocotb PC sends each command to port 5006 | every reply parsed as JSON, field by field; periodic reports' seq; reports move to the CH host and port | `soc:cam_soc:cmd:status`<br>`soc:cam_soc:cmd:line`<br>`soc:cam_soc:cmd:period`<br>`soc:cam_soc:cmd:host` | `dv/cam_soc::test_counter_commands` | closed (new test dv/cam_soc::test_counter_commands (this plan)) |
| CNT-04 | error | bad commands: unknown, too short (C, CL, CH, CP), empty datagram | malformed command datagrams | error JSON with code 1 or 2 to the sender, seq unchanged | `soc:cam_soc:cmd:errors` | `dv/cam_soc::test_counter_commands` | closed (new test dv/cam_soc::test_counter_commands (this plan)) |
| CNT-05 | system | crossings end to end: frames over Ethernet slide two people across the line both ways | nine shifted golden frames over RMII, vertical counting line | each reply bit exact; overlay boxes per frame; cross reports (id, dir, in, out, occ, frame, seq) equal people_counter.py on the same boxes | `soc:cam_soc:eth:boxes`<br>`soc:cam_soc:cross:*` | `dv/cam_soc::test_counter_crossing` | closed (new test dv/cam_soc::test_counter_crossing (this plan)) |
| CNT-06 | feature | buttons: BTNU steps the line presets (drawn in cyan), BTND zeroes the totals | button presses on the SoC | status line and totals, VGA rect 6 | `soc:cam_soc:btn:*` | `dv/cam_soc::test_camera_zone`<br>`dv/cam_soc::test_counter_crossing` | closed (new tests in dv/cam_soc (this plan)) |

## SND

**Sound tracker: line array + servo, ring array + stepper** (builds: track, ring)

| id | kind | scenario | stimulus | check | coverage | tests | status |
|---|---|---|---|---|---|---|---|
| SND-01 | feature | sound tracker registers, every block's direction against the beamformer model, PEAK hold/clear rules | PDM mics from tests/test_snd_track.py (line and ring builds) | DOA and power per block against beamformer/model, PEAK model | `soc:snd:reg:*`<br>`soc:snd:unmapped`<br>`soc:snd:block`<br>`soc:snd:peak_*`<br>`soc:snd:moved_block` | `dv/snd::test_registers`<br>`dv/snd::test_direction`<br>`dv/snd_ring::test_direction` | covered |
| SND-02 | feature | servo pulse: on, slew up/down, clamp, lo > hi, off mid pulse | servo register writes | servo_pwm width model every period; formal servo proof | `soc:snd:servo:*` | `dv/snd::test_servo`<br>`formal/servo/servo.sby:prove`<br>`formal/servo/servo.sby:cover` | covered |
| SND-03 | feature | stepper through the tracker: move, limits, homing both ways, polarity, home fail, set pos, fast | stepper register writes | STEP/DIR monitor and position model | `soc:snd:stp:*` | `dv/snd::test_stepper`<br>`dv/snd_ring::test_stepper` | covered |
| SND-04 | feature | stepper drive alone: ramps, reverse, crawl, limits, homing, set_pos, random | dv/stepper tests | protocol monitors (DIR setup, pulse widths, speed steps), position tracker, formal stepper proof | _its crossed bins are SND-05; code coverage_ | `dv/stepper::test_move`<br>`dv/stepper::test_reverse`<br>`dv/stepper::test_crawl`<br>`dv/stepper::test_limits`<br>`dv/stepper::test_homing`<br>`dv/stepper::test_set_pos`<br>`dv/stepper::test_random`<br>`formal/stepper/stepper.sby:prove`<br>`formal/stepper/stepper.sby:cover` | covered |
| SND-05 | cross | stepper crossed: motion phase x input event, end of move x DIR, speed profile x DIR, homing outcome x direction x moving | test_cross | as SND-04, classified in SV with the phase before the event | `soc:xstp:*` | `dv/stepper::test_cross` | covered |
| SND-06 | cross | tracker crossed: register write x drive state, byte selects, servo period classes, block end x PEAK x moved (line and ring) | test_cross_regs, test_cross_blocks in both builds | read-back through a byte-merge model, servo width model, PEAK model, per-motor monitors | `soc:xsnd:*` | `dv/snd::test_cross_regs`<br>`dv/snd::test_cross_blocks`<br>`dv/snd_ring::test_cross_regs`<br>`dv/snd_ring::test_cross_blocks` | covered. Note: test_cross_blocks used to stop after 40 blocks and missed xsnd:blk:line:louder on some seeds; it now runs on (up to 160 blocks) until every block bin of its build is hit |
| SND-07 | system | line build on the SoC: a sound at +40 degrees swings the servo, SW3 down brings it home and stops the pulses | PDM noise source, SW3 / threshold switches, fw/detect.c | servo pulse width reaches the source's angle; home and off | `soc:track_soc:swing`<br>`soc:track_soc:off` | `dv/track_soc::test_turns_to_sound` | covered |
| SND-08 | system | ring build on the SoC: homing, a sound from behind turns the stepper the short way, SW3 down returns and disables | ring PDM source behind the camera, home switch model | steps to the expected position, 7-seg angle, EN high at the end | `soc:track_soc:ring_*` | `dv/track_soc_ring::test_ring_turns_round` | covered |
| SND-09 | flow | tracker firmware logic (fw/tracker.h): clap then centre, walkers, motor noise, edge clamps, ring short/long way, unwind | fw/test_tracker.py (tracker.h on the PC) | servo / stepper targets equal the Python model | _PC-side firmware test_ | `py/fw/test_tracker.py` | covered |
| SND-10 | cross | sound tracking and the camera together on the SoC (SW1 + SW3): the tracked person is kept centred and drawn in magenta | fw/detect.c with SW1 then SW3; the room's noise source at +40 degrees on the PDM pins; a model OV7670 the servo pans across a panorama with two people at +40 degrees; then the people walk right | the servo swings to the sound, then turns on until the locked person (the box nearest the middle) is within TRK_DEAD of the centre; VGA rectangles equal the integer model's boxes of the picture taken at that pan, the locked one magenta; the camera follows the walk and keeps the same person; SW3 down: no magenta with people in view, then home and the pulses stop | `soc:camtrack_soc:*` | `dv/camtrack_soc::test_sound_then_track`<br>`py/fw/test_tracker.py` | closed (new test dv/camtrack_soc::test_sound_then_track (camtrack_soc_tb: a panning camera model)) |

## SAR

**Search-and-rescue drone payload** (builds: sar)

| id | kind | scenario | stimulus | check | coverage | tests | status |
|---|---|---|---|---|---|---|---|
| SAR-01 | feature | SAR slot registers, ID, partial writes, holes; the voice detector's register window | register sweep | read-back model | `soc:sar:regs`<br>`soc:sar:vd:regs` | `dv/sar::test_regs` | closed (bins added to dv/tb/fcov.py; test_sar_io now saves them (they were hit but never scored)) |
| SAR-02 | feature | Lepton VoSPI: three frames with discard packets and repeat segments; tile stats; off | model Lepton streaming sar/lepton.py frames | tile table equals sar/lepton.py tile_stats; segment mask F; no errors | `soc:sar:th:clean`<br>`soc:sar:th:off` | `dv/sar::test_thermal_frames`<br>`formal/vospi/vospi.sby:prove`<br>`formal/vospi/vospi.sby:cover` | closed (bins added to dv/tb/fcov.py (hit but never scored before)) |
| SAR-03 | error | Lepton errors: a CRC error and a missing packet, counted; resync; broken frames published without mask F; next frames exact | errors.hex stream | error counters, resync count, masks, tile stats after | `soc:sar:th:crc`<br>`soc:sar:th:order`<br>`soc:sar:th:partial_frame`<br>`soc:sar:th:after_error` | `dv/sar::test_thermal_errors` | closed (bins added to dv/tb/fcov.py (hit but never scored before)) |
| SAR-04 | feature | MAVLink serial port both ways | a MAVLink frame in, bytes out | bytes equal; TX idle | `soc:sar:mav`<br>`soc:sar:mav_irq` | `dv/sar::test_mavlink_uart` | closed (bins added to dv/tb/fcov.py; MAV_IRQ_EN (off at reset) and the slot's irq added with the interrupt-driven driver) |
| SAR-05 | error | drop interlock: refused without the safety switch, wrong keys, partial writes, fire unarmed; arm and fire; auto close; arm timeout; disarm and safety close the hook | key writes, safety switch | DROP_ARM state, servo pulse 1000/2000 us; formal drop_guard proof | `soc:sar:drop:*` | `dv/sar::test_drop`<br>`formal/drop/drop.sby:prove`<br>`formal/drop/drop.sby:cover` | closed (bins added to dv/tb/fcov.py) |
| SAR-06 | feature | beacon: strobe double flash, siren two tones, off | BEACON writes | edge timing | `soc:sar:beacon` | `dv/sar::test_beacon` | closed (bins added to dv/tb/fcov.py) |
| SAR-07 | system | SAR firmware on the SoC: heartbeat, thermal finds geotagged, arm/drop/refusals, beacon, config, other systems ignored | cocotb flight controller on MAVLink, model Lepton, safety switch | STATUSTEXT finds at sar/geo.py's positions; ACKs; servo/strobe/siren monitors; thresholds in registers | `soc:sar_soc:heartbeat`<br>`soc:sar_soc:finds`<br>`soc:sar_soc:arm`<br>`soc:sar_soc:drop`<br>`soc:sar_soc:drop_refused`<br>`soc:sar_soc:beacon`<br>`soc:sar_soc:config`<br>`soc:sar_soc:not_ours` | `dv/sar_soc::test_sar_payload` | covered |
| SAR-08 | system | bench mode: the aerial detector weights find the golden frame's people as P finds | SW13, golden aerial frame | finds after 3 frames | `soc:sar_soc:bench` | `dv/sar_soc::test_bench_detect` | covered |
| SAR-09 | system | colour zoom scan: 2x sweep in serpentine order with finds at sarcore.h's positions; 4x sweep; zoom 3 denied | model OV7670, MAVLink commands | window order and size per frame; finds within 5 cm of the PC model | `soc:sar_soc:zoom*` | `dv/sar_soc::test_zoom_camera` | covered |
| SAR-10 | system | voice: RPM -> notch plan equals vdmodel; a shout under rotors gives one V alert at the model's beam | ESC_STATUS, +MIC samples into the voice detector | notch registers and lag mask; alert position | `soc:sar_soc:voice_*` | `dv/sar_soc::test_voice` | covered |
| SAR-11 | feature | voice detector core bit exact: shout under rotors, manoeuvring, clean voice every direction, saturation, board rate | voice/dv/test_vd.py scenes | voice/model/vdmodel.py bit exact | _bit-exact model; no functional bins in vd_core yet_ | `py/voice/dv/test_vd.py::test_shout_under_rotors`<br>`py/voice/dv/test_vd.py::test_rotors_manoeuvring`<br>`py/voice/dv/test_vd.py::test_clean_voice_all_directions`<br>`py/voice/dv/test_vd.py::test_saturation_and_notch_edges`<br>`py/voice/dv/test_vd.py::test_board_rate` | covered |
| SAR-12 | flow | SAR firmware on the PC: geotag math, MAVLink codec, fusion/merge, zoom, voice plan | fw/test_sar.py | against sar/ Python models | _PC-side firmware test_ | `py/fw/test_sar.py::test_geo`<br>`py/fw/test_sar.py::test_mavlink`<br>`py/fw/test_sar.py::test_sarcore`<br>`py/fw/test_sar.py::test_zoom`<br>`py/fw/test_sar.py::test_voice` | covered |
| SAR-13 | flow | ground tools: search plans, POD, exports; alert merge, coverage, GeoJSON/KML/CoT; Lepton model | pytest sar/tests | geometry and formats | _pytest_ | `py/sar/tests/test_plan.py`<br>`py/sar/tests/test_gcs.py`<br>`py/sar/tests/test_lepton_model.py` | covered |
| SAR-14 | concurrency | MAVLink commands served while a detector layer runs (ACCEL_IDLE hook) | heartbeats and commands during zoom-scan inference | every command ACKed while frames keep coming (test_zoom_camera's fly loop) | `soc:sar_soc:zoom2_finds` | `dv/sar_soc::test_zoom_camera` | covered |
| SAR-16 | concurrency | interrupt-driven MAVLink: the line saturated (1 Mbaud, positions, heartbeats, RPM, commands that each want an ACK, half also a 66-byte STATUSTEXT) while the detector runs frames back to back: every byte taken, nothing lost, no FIFO overrun, every command answered; the polled build measured beside it | make -C dv sar_link: test_link_flood on fw/hex/sar.hex and fw/hex/sar_poll.hex (SW11\|SW13) | the firmware's own 'SAR link' counters (rx = bytes sent, lost 0, ovr 0); ACK count; the bench's FIFO peak and head-of-line wait | `soc:sar_soc:link_flood` | `dv/sar_link::test_link_flood` | covered |
| SAR-15 | error | open items from the SAR review: late tile-table read mixes frames; MAVLink parser doesn't rescan after a false 0xFD; commands unauthenticated | (not tested) | (none) | _known limitations, documented in docs/learn/20_ |  | gap: design limitations accepted in PR #25's review, not bugs a test can close today |

## DDR

**Detector weights in DDR2 (PR #27)** (builds: ddr2)

The detector build streams its weights from DDR2 (WMEM=1, guide 22): rtl/accel/wcache.sv is
a ring stream buffer in front of rtl/ddr/ddr_bridge.sv, which crosses into the MIG's UI
clock. In simulation rtl/ddr/mig_ui_model.sv stands in for the MIG, preloaded with the
weights.

| id | kind | scenario | stimulus | check | coverage | tests | status |
|---|---|---|---|---|---|---|---|
| DDR-01 | feature | wcache ring: request/grant/take, hits and misses, wrap, live bit per read in flight, write combining, CPU readback CSRs | make -C dv wcache: weight streams against a Python engine, random block lengths, CPU writes and readback | every word the engine takes equals the weight image; readback equals what was written | `soc:ddr:req:*`<br>`soc:ddr:wr:*`<br>`soc:ddr:rb:*` | `dv/wcache::test_stream`<br>`dv/wcache::test_random_blocks`<br>`dv/wcache::test_writes`<br>`dv/wcache::test_restart_storm` | covered |
| DDR-02 | reset | ddr_bridge across clock domains: reset handshake with MIG reads outstanding, before calibration, command / write-data stalls, refresh, row misses | wcache tests with the MIG model's stalls and refreshes; resets with reads in flight | no lost or duplicated read after a reset; the stream restarts from the right address | `soc:ddr:link:*` | `dv/wcache::test_reset_inflight`<br>`dv/wcache::test_wdf_stall`<br>`dv/wcache::test_stream` | covered |
| DDR-03 | feature | the detector accelerator fed from DDR2: every layer shape, random layers, ring errors, soft reset, exact stall count | make -C dv accel_ddr (the BIG accelerator tests with ACCEL_DDR=1); formal accel_engine prove_big_wc / cover_big_wc | outputs bit exact against the Python model; WSTALL equals the predicted stalls | `soc:ddr:big:*` | `dv/accel_ddr::test_random`<br>`dv/accel_ddr::test_limits`<br>`dv/accel_ddr::test_mem_reads`<br>`dv/accel_ddr::test_errors`<br>`dv/accel_ddr::test_mem_reads_gap`<br>`formal/accel_engine/accel_engine.sby:prove_big_wc`<br>`formal/accel_engine/accel_engine.sby:cover_big_wc` | covered |
| DDR-04 | system | weights over the UART: 'W' upload, range and checksum errors, golden frame again with good and bad weights, restore | make uart-proto-detect (det_weights) | replies and the golden frame's grid match host/load_weights.py's expectations | `soc:ddr:proto:*` | `make/uart-proto-detect` | covered |

## NET

**Netstack: UDP/IP in RTL (separate top)** (builds: netstack)

| id | kind | scenario | stimulus | check | coverage | tests | status |
|---|---|---|---|---|---|---|---|
| NET-01 | feature | receive path: good frames, bad FCS, preamble abort, jabber, both slots pending, frame kinds, ARP, drops | netbfm frames: ARP, ping sizes, UDP echo, bad fields, PHY variants and errors | scapy-built expected replies; counters | `net:rx:*` | `net/net::test_arp`<br>`net/net::test_ping_sizes`<br>`net/net::test_udp_echo`<br>`net/net::test_drops`<br>`net/net::test_drops_bad_fields`<br>`net/net::test_phy_variants`<br>`net/net::test_phy_errors`<br>`net/net::test_udp_other_port`<br>`net/net::test_udp_checksum_ffff` | covered |
| NET-02 | feature | engine: every FSM arc, every job, app interface, send wait, deliver stall, ARP cache | stack tests: broadcast, ARP then cached, too long, slow app, send while receiving, give up | Board scoreboard explains every transmitted frame | `net:eng:*` | `net/stack::test_send_broadcast`<br>`net/stack::test_send_arp_then_cached`<br>`net/stack::test_send_too_long`<br>`net/stack::test_receive_slow_app`<br>`net/stack::test_send_while_receiving`<br>`net/stack::test_app_cannot_starve_rx`<br>`net/stack::test_ping_overtakes_held_udp`<br>`net/stack::test_arp_reply_beats_timeout`<br>`net/stack::test_give_up_many`<br>`net/net::test_arp_resolve`<br>`net/net::test_arp_timeout`<br>`net/net::test_arp_reply_buffers_full`<br>`net/net::test_arp_poison`<br>`net/net::test_identity`<br>`net/net::test_line_rate`<br>`net/net::test_burst`<br>`net/net::test_random_traffic` | covered |
| NET-03 | cross | crossed: job x TX busy x waiting work, arrival kind x engine state x slots, sizes x addressing, ARP learn and lookup x cache fill | test_cross_traffic (eight moods) and test_arrive_during_sink | Board scoreboard and the stack's own counters | `net:x:*` | `net/stack::test_cross_traffic`<br>`net/stack::test_arrive_during_sink` | covered |
| NET-04 | system | netstack board top: address switches, display, link | board test | pins | _code coverage_ | `net/board::test_board`<br>`net/board::test_board_address_switches`<br>`net/board::test_board_display` | covered |
| NET-05 | proof | CRC, checksum, RMII, echo, engine and netrx proofs | solver | SVA proofs, BMC and covers; netstack/formal/mutate.py | _formal_ | `netformal/crc/crc.sby:prove`<br>`netformal/csum/csum.sby:prove`<br>`netformal/rmii/rmii.sby:prove`<br>`netformal/echo/echo.sby:prove`<br>`netformal/engine/engine.sby:prove`<br>`netformal/netrx/netrx.sby:prove`<br>`py/netstack/formal/mutate.py` | covered |

## BF

**Beamformer (separate top)** (builds: beamformer)

| id | kind | scenario | stimulus | check | coverage | tests | status |
|---|---|---|---|---|---|---|---|
| BF-01 | feature | every beam wins DOA; auto, manual, clamp, quiet, raw-mic modes; saturation points | test_bf direction sweep, extremes, manual steer | beamformer/model/bfmodel.py bit exact | `bf:doa:*`<br>`bf:mode:*`<br>`bf:sat:*` | `py/beamformer/dv/test_bf.py::test_tone_bitexact`<br>`py/beamformer/dv/test_bf.py::test_direction_sweep`<br>`py/beamformer/dv/test_bf.py::test_extremes_bitexact`<br>`py/beamformer/dv/test_bf.py::test_manual_steer_and_quiet`<br>`py/beamformer/dv/test_bf.py::test_every_direction`<br>`py/beamformer/dv/test_bf.py::test_quiet_room`<br>`py/beamformer/dv/test_bf.py::test_raw_mic_wiring_check` | covered |
| BF-02 | feature | UDP audio packets, display and LEDs, switches live, board top | test_bf board and UDP tests; host listener | packet fields, seq, digits | `bf:pkt:*`<br>`bf:tx:*`<br>`bf:disp:*`<br>`bf:led:*` | `py/beamformer/dv/test_bf.py::test_udp_tx_unit`<br>`py/beamformer/dv/test_bf.py::test_board_top`<br>`py/beamformer/dv/test_bf.py::test_switches_live`<br>`py/beamformer/dv/test_bf.py::test_power_digits`<br>`py/beamformer/dv/test_bf.py::test_full_block_size`<br>`py/beamformer/host/test_bf_listen.py` | covered |
| BF-03 | cross | crossed: beam region x mode, mode x level, signal x region, packet flags, display form x mode | test_cross (16 runs) | bit exact against bfmodel, source within one beam step | `bf:x:*` | `py/beamformer/dv/test_bf.py::test_cross` | covered |
| BF-04 | feature | model sanity: CIC moving sum, FIR, delay table, beam peaks, Ethernet frame | test_model | numpy references | _model tests_ | `py/beamformer/dv/test_model.py` | covered |

## SYS

**Whole-chip system scenarios across builds** (builds: det, smartcam, counter, track, ring, sar)

What only shows when several features run on one chip at once, or across a reset.

| id | kind | scenario | stimulus | check | coverage | tests | status |
|---|---|---|---|---|---|---|---|
| SYS-01 | concurrency | UART commands alongside Ethernet video on fw/detect.c | UART ping while frames arrive; UART frame during an Ethernet inference | both answered; the UART frame queued or reported as overrun (error 3), never corrupted | `soc:det:uart:ping`<br>`soc:proto:det:busy_queue`<br>`soc:proto:det:err_overrun` | `dv/det_soc::test_system`<br>`make/uart-proto-detect` | covered |
| SYS-02 | concurrency | ARP, commands and video frames interleaved on one RMII link | ARP and port-5006 commands between video frames; other traffic during a frame | every frame answered once; replies bit exact | `soc:det:arp`<br>`soc:det:eth_back_to_back`<br>`soc:cam_soc:cmd:status` | `dv/det_soc::test_reply_with_chatter`<br>`dv/cam_soc::test_counter_commands`<br>`dv/cam_soc::test_counter_crossing` | covered |
| SYS-03 | concurrency | sound tracking during detection: the PDM front end and servo/stepper run while the accelerator infers frames | track_soc, track_soc_ring | motors reach their targets; golden self-test passes on the same boot | `soc:track_soc:*` | `dv/track_soc::test_turns_to_sound`<br>`dv/track_soc_ring::test_ring_turns_round` | covered |
| SYS-04 | concurrency | camera capture, VGA scan-out and inference on one frame RAM with the counter reporting | cam_soc camera mode with commands | boxes per frame, status counts | `soc:cam_soc:cam:boxes`<br>`soc:vsys:vga:cam_writing` | `dv/cam_soc::test_camera_zone`<br>`dv/video_sys::test_display_while_writing` | covered |
| SYS-05 | reset | every reset source: power-on, CPU_RESETN, MMCM lock loss, SOFT_RST, warm reset mid inference | board tops, fabric, accel, cam_soc | as in BASE-26, BASE-31, BASE-18, DET-03, DET-16 | `soc:board:btn_reset_async`<br>`soc:board:lock_loss`<br>`soc:soc:reset_mid_run`<br>`soc:csr:soft_rst_in:*`<br>`soc:cam_soc:reset:mid_run` | `dv/board_base::test_board`<br>`dv/board_mmcm::test_board`<br>`dv/fabric::FabricResetTest`<br>`dv/accel::test_soft_reset`<br>`dv/cam_soc::test_warm_reset` | covered |
| SYS-06 | error | every external input wrong once: bad FCS, bad UART frame, bad Lepton CRC, short camera frame, bad counter command, bad accel descriptor | the error scenarios of each block | each recovers and the next good input is exact | `soc:eth:rx:bad_fcs_video`<br>`soc:uart:rx:framing`<br>`soc:sar:th:crc`<br>`soc:cam:short:lines`<br>`soc:cam_soc:cmd:errors`<br>`soc:accel:err:multi`<br>`soc:proto:det:after_err`<br>`soc:proto:mnist:after_err` | `dv/video_eth::test_bad_fcs`<br>`dv/uart::test_random`<br>`dv/sar::test_thermal_errors`<br>`dv/cam::test_short`<br>`dv/cam_soc::test_counter_commands`<br>`dv/accel::test_errors`<br>`make/uart-proto-detect`<br>`make/uart-proto-infer` | covered |
| SYS-07 | flow | boot flows: golden self-test on cold boot for every firmware (detect, sar), result on LED15/14 | det_soc, cam_soc, track_soc, sar_soc boots | LEDs 0x8000 after boot; layer checksums equal golden | `soc:det:boot` | `dv/det_soc::test_system`<br>`dv/sar_soc::test_sar_payload`<br>`dv/cam_soc::test_counter_commands` | covered |
| SYS-09 | system | firmware stack stays above .bss on every fw/detect.c path (16 KiB build: main -> overlay -> decode_boxes is the deepest) | cam_soc drives every detect.c path: commands, Ethernet frames with people, camera mode, buttons, warm reset | the testbench's low-water mark of x2 (every register-file write of sp) is at or above _end in fw/hex/detect.end (written by fw/Makefile with the image), checked at the end of every cam_soc test; the link reserves STACK_MIN for it | _a check, not a bin: the low-water mark is compared with _end_ | `dv/cam_soc::test_counter_commands`<br>`dv/cam_soc::test_counter_crossing`<br>`dv/cam_soc::test_camera_zone`<br>`dv/cam_soc::test_warm_reset` | closed (bug found by cam_soc: decode_boxes kept 80 candidate boxes (400 B) on the stack, which ran ~200 B into .bss and overwrote the people counter every frame with a person. Fixed in fw/boxes.h (candidates as one-byte cell numbers, bit exact on fw/test_boxes.py), detect.elf now links with STACK_MIN, and cam_soc_tb watches the stack) |
| SYS-08 | system | hardware-only behaviour: timing closure, real sensors, real PHY, real motors | Vivado build and the board | WNS/WHS >= 0; bring-up checklists | _lab_ |  | gap: simulation can't close these; Vivado reports and board bring-up are tracked per build in docs/learn/11 and the build notes (not every build has been on hardware: SAR, DDR2) |

## Test reference forms

- `dv/<target>[::<test>]`: make -C dv <target> (TESTCASE=<test> for one)
- `net/<target>[::<test>]`: make -C netstack/dv <target>
- `formal/<dir>/<file>.sby:<task>`: make -C formal (task listed in formal/Makefile)
- `netformal/<dir>/<file>.sby:<task>`: make -C netstack/formal
- `core/<TestClass>`: make -C ip/riscv-core/dv TESTCASE=<TestClass> (regress: all four memory configs)
- `coreformal/<task>`: ip/riscv-core/formal/run_all.sh (a task of isa.sby)
- `make/[<dir>:]<target>`: make [-C <dir>] <target>
- `py/<file>[::<function>]`: python3 <file>, or python3 -m pytest <file>::<function>
