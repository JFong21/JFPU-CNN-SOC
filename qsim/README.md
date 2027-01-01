# Hardware quantum computer simulator

A 16-qubit state-vector quantum computer simulator in RTL, with no CPU, on the Nexys A7. The PC
sends a circuit over Ethernet (the repository's own UDP/IP stack, `netstack/`): gates, measurements,
resets and gates conditioned on measured bits. The board keeps all 65,536 complex amplitudes in
block RAM, applies each gate to the whole state in one pass, measures with a hardware random
generator, and shows the state on the VGA port, gate by gate: every amplitude as a coloured cell
(colour = phase, brightness = size) and every qubit's chance of reading 1 as a bar. The
beginner's guide is [docs/learn/88-quantum-simulator.md](../docs/learn/88-quantum-simulator.md).

## What it reaches

| qubits | clocks a gate | gates a second (100 MHz) |
|------:|--------------:|-------------------------:|
| 1..4 | 26 | 3.8 million |
| 8 | 41 | 2.4 million |
| 12 | 281 | 356,000 |
| 14 | 1,049 | 95,000 |
| 16 (max) | 4,121 | 24,300 |

A gate is one pass over the state: 16 amplitudes (8 pairs) a clock, so 2^nq / 16 clocks, plus 25
clocks of pipeline (`qs_model.pass_clocks`, which the engine test checks against the RTL's own
clock count). A measurement is two passes and a draw (about 40 clocks). Any 2x2 unitary on any
target, with any number of controls on any other qubits (each control on |1> or |0>), is one
pass, so a 15-controlled Z costs the same as an X.

Accuracy: amplitudes are 18-bit (re, im) in block floating point (one exponent for the whole
state), gate coefficients 25-bit. Against a float64 simulator, random circuits (up to 3 controls)
keep fidelity above 1 - 10^-4 at 3, 8, 12 and 16 qubits (16 qubits, 150 gates: about 5 x 10^-7);
Grover on 12 qubits (1,312 gates) 0.99998; a 16-qubit QFT is exact to the last bit of the model.

Vivado 2023.2 (xc7a100t) at 120fc34: 100 MHz met, WNS +0.318 ns, WHS +0.013 ns; 23,616 LUT,
18,198 FF, 88 of 135 block RAM tiles, 192 of 240 DSPs. The board itself hasn't been run yet.

## Numbers

* Amplitude a_i = (re_i + j im_i) 2^-(15+E) / norm: re, im 18-bit signed, E one exponent for the
  whole state. Each pass normalises the biggest component to [2^15, 2^16) in the next pass.
* Gate: a 2x2 complex matrix, each entry 25 bits with 23 fraction bits, applied to every pair
  (i, i | 2^t) whose index matches the controls (cmask, cval); the other pairs get the identity.
* Probabilities: p_i = re² + im², T = Σ p_i, M_q = Σ p_i over i with bit q set (52 bits), so
  P(q = 1) = M_q / T without a division in hardware.
* Measurement: r = (rand32 x T) >> 32, outcome 1 when r ≥ T - M_q, then the projection and a
  renormalising pass. rand32 is xorshift32; a seed `E` s starts it at fmix32(s ^ 0x2545F491) (MurmurHash3's finaliser, 68 clocks), so neighbouring seeds give unrelated runs. A shot (`H`) samples the whole
  register without collapsing it: the smallest index whose running sum of p passes r.
* Classical bits: 16. Every instruction can be conditioned on (cbits & ccmask) == ccval.

`model/qs_model.py` is the bit-exact specification of all of it, down to the VGA pixels.

## Instructions

A program is up to 512 instructions of 44 bytes (big-endian): op, t, cbit, 0, cmask(16), cval(16),
ccmask(16), ccval(16), then the matrix as 8 int32 (u00.re u00.im u01.re u01.im u10.re ... ).

| op | name | does |
|---|---|---|
| 0 | nop | nothing |
| 1 | gate | the matrix on qubit t, controls cmask/cval |
| 2 | measure | measure qubit t into cbit |
| 3 | resetq | measure qubit t, then put it in \|0> |
| 4 | reset | the whole state to \|0...0> |

An instruction whose condition fails is skipped, and so is a gate, measurement or reset on a
qubit at or above the qubit count. A record with op above 4, t above 15 or cbit above 15 loads as a
nop, and each coefficient is clamped to ±(2^24 - 1) (so a value meant as 2.0 can't wrap to -2.0).

## Protocol (UDP port 28950)

| request | bytes | reply |
|---|---|---|
| `L` 0 i(16) cnt 0 + cnt instructions | load instructions i .. i+cnt-1 (cnt 1..32) | counters, once they are in |
| `N` 0 n(16) | qubit count 1..16; the state to \|0...0>, cbits 0 | counters, when done |
| `Z` | the state to \|0...0>, cbits 0 | counters, when done |
| `R` 0 i(16) n(16) fpg | run instructions i .. i+n-1, fpg video frames between instructions (0 = full speed) | counters, when done |
| `H` 0 n(16) | n shots (1..4096) into the shot buffer | counters, when done |
| `X` | stop a run or shots | counters |
| `E` 0 seed(32) | seed the random generator | counters |
| `A` 0 i(16) cnt | amplitudes i .. i+cnt-1 (cnt 1..180) | `Q` `A` cnt i(16) E(32) + cnt x (re(32) im(32)) |
| `B` 0 i(16) cnt | shots i .. i+cnt-1 (cnt 1..255) | `Q` `B` cnt i(16) + cnt x index(16) |
| `M` | | `Q` `M` T(64) M_0(64) .. M_15(64) |
| `Q` | | counters |

Counters: `Q` `S` + 16 32-bit words: instructions run, passes, the last pass's clocks, flags (bit 0
busy, 1 running, 2 shooting, 8..12 the qubit count, 16..24 the program counter), cbits, E, the
pending shift, datagrams, bad datagrams, replies, shots taken, video frames, the last run's clocks,
saturated components, instructions loaded, the random generator's state. While the simulator is
busy, everything but `Q` and `X` is answered with the counters at once (busy set) and not done. A
datagram with an unknown first byte, too short (an `L` of any other length than its count says), or a field out of range is counted as bad and
not answered; bytes past a request's fields are ignored. The board serves one request at a time; a datagram that arrives meanwhile is dropped
and counted, so wait for each reply (`host/qs_host.py` does).

## The picture

* Left, 448 x 448: the amplitudes as a 2^ceil(nq/2) x 2^floor(nq/2) grid of cells, index
  = row x columns + column (qubit 0 is the lowest column bit). Hue = phase (16 steps around the
  colour wheel: red = positive real), brightness = |a|² in steps of a factor of 2 (16 levels, from
  the biggest amplitude down; black below about 2^-15 of it). Grid lines while cells are at least 14 pixels wide.
* Right: one bar per qubit, P(qubit = 1), from 0 to full width; a legend of the 16 phase colours;
  the 16 classical bits as squares.
* `R` with fpg > 0 shows each gate for fpg frames (60 = a second), so a circuit plays as an
  animation.

## The board

* Address 192.168.7.10, or 192.168.7.<SW[7:0]> when SW[7:0] isn't 0. It answers ping.
* 7-segment: program counter | qubit count. With SW15 up, the last pass's clocks in hex.
* LEDs: 0/1 a frame received/sent, 2 busy, 3 running a program, 15..8 the address's last octet.
* CPU_RESETN resets everything (the state comes back as 16 qubits in \|0...0>).

## Files

| | |
|---|---|
| `model/qs_model.py` | the bit-exact specification: state, passes, measurement, shots, display, picture, protocol; a float64 reference |
| `model/qs_qasm.py` | gate matrices, a circuit builder, an OpenQASM 2.0 reader (qelib1 gates, mcx/mcz, measure, reset, if), QFT, Grover, random circuits |
| `model/qs_tables.py` | writes `rtl/qs_tables.svh` (the palette) |
| `rtl/qs_pkg.sv` | widths, the instruction record, the memory layout functions |
| `rtl/qs_ram.sv`, `qs_mac4.sv`, `qs_pair.sv`, `qs_lane.sv` | a bank, a 4-term DSP chain, a pair unit (2x2 complex matrix), a lane's probability and display byte |
| `rtl/qs_engine.sv` | 16 banks, the pass pipeline, the sums, the shift, the sample scan |
| `rtl/qs_core.sv`, `qs_vga.sv` | the controller (program, measurement, shots, pacing), the picture |
| `rtl/qs_udp.sv` | the network side |
| `board/nexys_a7_qs_top.sv` | the board top: MMCM 100/50 MHz, netstack |
| `host/qs_host.py` | the PC side: run a .qasm file, read the state, check against the model, demo, bench |
| `host/qs_pictures.py` | the model's pictures and an animated Grover search |
| `examples/` | bell, ghz (12 qubits), qft, teleport, grover8 |
| `dv/` | Verilator tests: `test_model.py`, `test_engine.py`, `test_core.py`, `test_board.py` |
| `../formal/qs_agen/` | proof that the memory layout never puts two of a clock's 16 amplitudes in one bank |

## Running

```
make -C qsim model engine test board formal gen-check lint   # sim (apt verilator, pip numpy pytest pillow)
make -C qsim pictures                                        # build/*.png, build/grover10.gif from the model
python3 qsim/host/qs_host.py run qsim/examples/teleport.qasm --model     # no board: the model
python3 qsim/host/qs_host.py run qsim/examples/grover8.qasm --fpg 10     # on the PC, board on the network
python3 qsim/host/qs_host.py state qsim/examples/qft.qasm
python3 qsim/host/qs_host.py check qsim/examples/ghz.qasm                # board == model, bit for bit
python3 qsim/host/qs_host.py demo grover --n 12 --fpg 4
python3 qsim/host/qs_host.py bench
```

Vivado: `cd qsim && vivado -mode batch -source scripts/build.tcl` (writes `build/nexys_a7_qs.bit`
and `build/timing_summary.txt`).
