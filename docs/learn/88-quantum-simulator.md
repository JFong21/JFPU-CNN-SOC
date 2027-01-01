# 88. A quantum computer in hardware: a 16-qubit state-vector simulator

`qsim/` turns the Nexys A7 into a small quantum computer, or rather into the machine physicists use
to check one: a **state-vector simulator**. A PC sends a quantum circuit over Ethernet (an OpenQASM
file: Hadamards, controlled gates, measurements, gates that depend on measured bits). The board
keeps all 65,536 complex numbers that describe 16 qubits, changes all of them for every gate,
measures with a hardware random number generator, and draws the state on a VGA screen gate by
gate. There is no CPU. Eight pair units on 128 DSP slices update 16 amplitudes a clock, so a gate on
16 qubits takes 41 µs, and a circuit plays on the screen as an animation.

What you'll meet:

- what a **qubit** is in numbers: amplitudes, probabilities, and why n qubits need 2^n of them
- a **gate** as a 2x2 complex matrix applied to pairs of amplitudes, and **controls** as a filter
  on which pairs
- **measurement**: a weighted coin, the collapse, and classical bits that later gates can depend on
  (quantum teleportation)
- why 16 qubits is exactly what this chip's block RAM holds
- **block floating point**: one exponent for 65,536 numbers, and why fixed point alone fails
- **memory banking**: reading 16 amplitudes a clock from 16 block RAMs with no two in the same RAM,
  for any gate, and a formal proof of it
- the **pass pipeline**: complex multiply-adds on DSP cascades, sums of probabilities for free, a
  measurement without a single division
- drawing a complex number as a **colour**: phase as hue, size as brightness

![Grover's search on 8 qubits after 12 rounds, as the board draws it: 256 cells, one per amplitude,
and one lit, |11011110> (index 222). On the right, each qubit's chance of reading 1: all bars full
except qubits 0 and 5, the zeros of 222. A picture of the bit-exact model (`make -C qsim pictures`);
the board's VGA picture is the same, pixel for pixel, in the board test](img/88-grover8.png)

## 88.1 Qubits as numbers

A classical bit is 0 or 1. A qubit's state is two complex numbers, a₀ and a₁, the **amplitudes** of
|0> and |1>, with |a₀|² + |a₁|² = 1. Measure it and you get 0 with probability |a₀|² and 1 with
probability |a₁|². Until then, both amplitudes matter, including their **phases** (the angle of each
complex number): two paths to the same result can add up or cancel, and that interference is what
quantum algorithms use.

Two qubits have four amplitudes, a₀₀ a₀₁ a₁₀ a₁₁, one for each result you could read. In general
n qubits need 2^n amplitudes, and you can't store them as n separate pairs: in an **entangled**
state like the Bell state (|00> + |11>)/√2, neither qubit has a state of its own. That doubling is
the whole difficulty of simulating a quantum computer, and the reason anyone builds one: 50 qubits
would need 2^50 numbers, a petabyte or so.

16 qubits need 65,536 amplitudes. The simulator numbers them by the binary value of the result, so
amplitude i is the one for reading the bits of i, with qubit 0 as bit 0.

## 88.2 Gates are 2x2 matrices on pairs

A gate on one qubit t is a 2x2 complex matrix U. It acts on every **pair** of amplitudes whose
indices differ only in bit t:

    (a_i0, a_i1) <- U (a_i0, a_i1)        for every i0 with bit t clear, i1 = i0 + 2^t

So a gate on 16 qubits is 32,768 small matrix-vector products, all independent. That is the
hardware-friendly part: the same tiny computation, tens of thousands of times, on data that fits on
the chip.

The common gates are just particular matrices: X (NOT) swaps the pair, H (Hadamard) makes
(a+b)/√2 and (a-b)/√2, Z flips the sign of the |1> half, and S, T and the rotations multiply by a
phase or turn by an angle.

A **controlled** gate, like CNOT, applies U only to pairs whose index has some other bits set
(or clear). In the simulator that is a filter: `(i0 & cmask) == cval`. Pairs that fail the filter
get the identity matrix. So any number of controls costs nothing extra: a Toffoli, or the
15-controlled Z that Grover's search uses on 16 qubits, is one pass, the same as an X. With
controls allowed on |0> as well as |1>, every gate in OpenQASM's standard library is one
instruction, except a swap (three CNOTs).

## 88.3 Measurement, and bits that come back

Measuring qubit q gives 1 with probability P = (sum of |a_i|² over i with bit q set). The
simulator flips a weighted coin, then **collapses** the state: every amplitude that disagrees with
the result becomes 0. In matrix terms that is just another pass, with U = diag(1, 0) or diag(0, 1).

The result goes into one of 16 **classical bits**, and any later instruction can be conditioned on
them (`if (c == 1) x q[2];` in OpenQASM). This is how **teleportation** works: Alice measures two
qubits and Bob fixes up his qubit with an X and a Z depending on her two bits. `examples/teleport.qasm`
does exactly that.

![Teleportation: qubit 0's state, ry(1.1) rz(0.7) applied to |0>, has moved to qubit 2. The two lit
cells are |q2 q1 q0> = |001> and |101>: qubits 0 and 1 were measured (bars full and empty), and
qubit 2's bar shows P(1) = sin²(0.55) = 0.27, the state qubit 0 started with. The two colours are
the phase rz gave it. The first classical bit is lit](img/88-teleport.png)

A **shot** is what a real quantum computer gives you: run the circuit, read every qubit, write down
the bits, start again. A simulator can cheat: it can sample from the final state as often as it
likes without collapsing it. `H 1024` on the board takes 1,024 samples of the whole register into a
shot buffer, which the PC reads back as a histogram.

## 88.4 Why 16 qubits

Each amplitude is two 18-bit numbers (88.5), so 36 bits, which is the natural width of a Xilinx
block RAM. 65,536 of them are 2.36 Mbit, or 64 of the xc7a100t's 135 RAMB36 tiles. A display byte
per amplitude for the VGA picture adds 16 more, the program and the shot buffer a few, and the
network stack its own. 17 qubits would need 128 tiles for the state alone. So 16 is the most this
chip holds, with everything kept on chip, and it is a good number: 16 qubits is enough for Grover's
search over 65,536 items, a 16-qubit QFT, or a GHZ state across all of them.

## 88.5 Block floating point

How should an amplitude be stored? In plain fixed point, 18 bits with 17 fraction bits, the state
|0...0> is fine (one amplitude is 1.0). But after Hadamards on all 16 qubits every amplitude is
1/256, which is only 9 bits of the 18: half the precision is gone. A real algorithm spreads and
gathers amplitudes all the time, so fixed point loses accuracy exactly when it is needed.

Floating point per number would solve it but costs a lot of logic per lane. The simulator uses
**block floating point**: one exponent E for the whole state, and 18-bit mantissas.

    a_i = (re_i + j im_i) 2^-(15 + E) / norm

Every pass watches the largest |component| it writes. The next pass shifts everything so that
largest one lands between 2^15 and 2^16 again (one spare bit, because a 2x2 unitary can at most
double a component), and adjusts E. The shift happens inside the pass's rounding step, so it costs
nothing. With all 16 qubits in superposition, every amplitude is stored as 2^15 with E = 8: full
precision.

Notice the `/ norm` too. The simulator never normalises the state to length 1. Probabilities are
always ratios (88.8), so the length cancels, and a collapse needs no division by √P.

Against a float64 simulator this keeps random circuits above fidelity 1 - 10^-4 (16 qubits, 150
random gates with up to 3 controls: about 5 x 10^-7 lost). Grover on 12 qubits, 1,312 gates, ends at
0.99998.

## 88.6 Sixteen amplitudes a clock, sixteen banks

The state lives in 16 block RAMs (banks). To update 16 amplitudes a clock, the 16 must come from 16
different banks, for every target qubit, since each bank gives one read a clock. A naive layout
(bank = the low 4 bits of i) works for t ≥ 4 but fails for t = 0: the pair partners i and i + 1 sit
next to each other, and the next group needs the same banks.

The trick is to choose, per gate, which 4 index bits the 16 lanes sweep: t itself (so each pair is
inside the group) and three of bits 0..3. And the bank number is the **XOR fold** of the index's
four nibbles:

    bank(i) = i[3:0] ^ i[7:4] ^ i[11:8] ^ i[15:12]        address = i >> 4

Bit b of the index flips bit (b mod 4) of the bank. Pick the three low bits whose (b mod 4) differs
from t's, and the four swept bits flip four different bank bits, so the 16 lanes land in 16
different banks, whatever the other 12 bits are. The groups go through the other 12 bits in turn,
4,096 groups for a whole pass.

That argument is easy to get subtly wrong, so it is proved, not just tested: `formal/qs_agen`
gives SymbiYosys the layout functions from `qs_pkg.sv` with every target, qubit count and group as
free inputs, and proves that a clock's 16 lanes never share a bank, that every amplitude is visited
exactly once per pass, that lane pairs differ only in bit t, and that the address and bank give
back the index. Four deliberate mutants of the layout functions are all caught.

## 88.7 The pass pipeline

A pass reads a group, computes, and writes it back, one group a clock, 25 clocks deep:

1. **address**: group number → 16 (bank, address) pairs, lanes routed to banks
2. **read**: 16 amplitudes from the 16 banks (2 clocks)
3. **pair units**: 8 of them, each a 2x2 complex matrix times a complex pair: an output component
   is four 18 x 25 products added, re = u.r a.r - u.i a.i + u'.r b.r - u'.i b.i. Each is one
   **4-term DSP cascade** (`qs_mac4`): four DSP48E1 slices chained through their PCIN ports, so the
   adds happen inside the DSPs at full speed. 4 outputs x 4 DSPs = 16 DSPs per pair unit, 128 in all.
   A pair that fails the controls is fed the identity coefficients instead (selected per term,
   delayed to match the cascade)
4. **shift, round, saturate** (block floating point)
5. **write back** to the same addresses
6. **probabilities**: p = re² + im² per lane, and the display byte (88.9)
7. **sums**: the total T and, for each qubit q, M_q = the sum of p over indices with bit q set

A pass takes 2^nq / 16 clocks plus 25, so 4,121 clocks at 16 qubits (41.2 µs at 100 MHz), and 26
at 4 qubits. The engine test checks the RTL's own clock count against that formula.

## 88.8 Measuring without dividing

The sums from step 7 are exactly what measurement needs: P(qubit q = 1) = M_q / T. And because
every gate pass computes them for every qubit, they are always ready, for the bars on the screen
and for the next measurement.

The coin flip avoids the division. Draw a 32-bit random number (xorshift32), scale it to the range
of T with one multiply, r = (rand32 x T) >> 32, and compare: the result is 1 when r ≥ T - M_q. That
happens with probability M_q / T, to within 2^-32. Then a collapse pass and an identity pass (so
the block exponent catches up at once), and the bit goes into the classical register.

A shot uses the same r, but looks for the smallest index whose running sum of p passes r: a
read-only pass where each group compares its partial sum, and a 16-step scan inside the one group
that crosses.

The seed matters more than you'd think. xorshift is linear (each step is a fixed XOR of shifted
copies), so two seeds that differ in one bit stay "one fixed pattern apart" however many times you
step them, and that pattern can leave the top bits, the ones a draw uses, almost untouched. Stepping
the seed 32 times (the first version) left seeds 0, 1, 2 and 3 with first draws within 3 % of each
other, and neighbouring seeds agreed on 70 % of fair coin flips instead of 50 %. So the seed now
goes through a non-linear hash first: MurmurHash3's finaliser fmix32 (xor-shift, multiply by a
constant, xor-shift, multiply, xor-shift), where any change of the seed flips about half the bits.
The two multiplies are done a bit a clock with one adder, 68 clocks in all.

## 88.9 Drawing complex numbers

The left of the screen is 448 x 448 pixels of cells, one per amplitude (16 x 16 cells for 8 qubits,
256 x 256 cells, under 2 pixels each, for 16). Each cell shows its amplitude as a colour: the
**hue** is the phase, in 16 steps around the colour wheel (red = positive real, then yellow, green,
cyan, blue, magenta), and the **brightness** is its size, in 16 levels a factor of 2 apart in |a|².

The display byte is computed in the pass, with no trigonometry and no square root: rotate the
complex number into the first quadrant by 90° steps (that gives 4 of the 16 hues), then decide which
of four 22.5° slices it is in by comparing im/re against tan(11.25°) and tan(33.75°), as
multiplications by 51/256 and 171/256. The size uses max + min/4 + min/8 as |a| (within 7 %),
and its leading one and the next bit give half-octave steps.

![The 4-qubit QFT of |0101>: every amplitude the same size, phases stepping by 5/16 of a turn from
one cell to the next](img/88-qft.png)

The right side has a bar per qubit, P(1) from the sums (an 8-bit result of M_q x 144 / T, worked out bit by bit
by a restoring divider that goes round the qubits over and over, so the bars follow every pass), a legend of the 16 phase colours, and the 16 classical bits.

## 88.10 Ethernet, programs and OpenQASM

The PC talks UDP to port 28950 (`qsim/README.md` has the protocol). A program is up to 512
instructions of 44 bytes: an op (gate, measure, reset a qubit, reset all), a target, the controls,
a condition on the classical bits, and the 2x2 matrix as eight 32-bit numbers (25 bits used). The
PC loads a program, runs it at full speed or paced by video frames (`fpg`, so you can watch each
gate), then reads back shots, amplitudes or the sums.

`host/qs_host.py` reads OpenQASM 2.0 (the qelib1 gates, plus `mcx` and `mcz` with any number of
controls, `measure`, `reset`, `if`), turns it into instructions, and runs it on the board or, with
`--model`, on the bit-exact model. `check` reads the board's whole state back and compares it with
the model, amplitude for amplitude.

## 88.11 Checks

| check | what it shows |
|---|---|
| `make -C qsim model` (14 tests) | fidelity vs float64 at 3, 8, 12 and 16 qubits with no saturation; measurement trajectories with conditions and resets; block floating point at 16 qubits in superposition; QFT and Grover; measurement statistics (P(1) = sin²(θ/2) within 4 sigma, GHZ shots only all-0 or all-1); teleportation for all four measurement outcomes; the banking layout; the OpenQASM reader and its parameter walker; seeds independent; hostile instruction records; the palette |
| `make -C qsim engine` (7) | the engine vs the model bit for bit, display bytes included: small cases, random gates at 1, 3, 4, 5 and 8 qubits with samples at every group boundary, all 16 targets at 16 qubits, pass clocks == the formula |
| `make -C qsim test` (7) | the controller: Bell and teleport, random programs with measurements and conditions at 2, 5, 7 and 12 qubits, a 16-qubit Grover with shots; qubits above the count skipped, a zero matrix then a measurement and shots, seeds 0..3 |
| `make -C qsim board` (2) | the whole board top with a PC on its RMII pins: an 8-qubit Grover loaded over UDP, amplitudes, sums, shots and counters vs the model, bad datagrams counted, a VGA frame off the pins == the model's picture; teleport under 8 seeds, hostile instruction records (op, qubit, cbit out of range, coefficients past 25 bits), a paced run refusing other commands while busy, an abort, the picture with both classical bits set |
| `make -C formal qs_agen` | the bank layout for every target, qubit count and group (88.6) |

Bugs found on the way: the shot scan used a stale partial sum when the crossing group was the
last one issued (fixed, and the engine test now samples at every group boundary), and the seed
bias of 88.8. The independent review found four more: the seed warm-up didn't actually remove the
bias (now fmix32); the model applied gates and measurements on qubits above the qubit count while
the hardware skips them (the model now skips too); instruction records were cut to their field
widths, so op 9 ran as a gate, qubit 20 as qubit 4 and a coefficient of 2.0 as -2.0 (now a nop or a
clamp, in the RTL and the model alike); and the OpenQASM reader evaluated gate parameters with
Python's eval, which a crafted file could use to reach Python's internals (now a small expression
walker).

## 88.12 What it reaches on the chip

Vivado 2023.2, xc7a100t, at 120fc34 (the reviewed head):

| | |
|---|---|
| timing | 100 MHz met: WNS +0.318 ns (reset recovery), worst ordinary setup path +0.368 ns; WHS +0.013 ns; the 50 MHz network side +3.302 ns |
| LUT | 23,616 of 63,400 (37 %) |
| FF | 18,198 (14 %) |
| block RAM | 88 of 135 tiles (65 %) |
| DSP | 192 of 240 (80 %) |
| build | 8 minutes, no critical warnings |

The first build missed 100 MHz by 0.257 ns. Two paths were too long: each lane multiplied by the
slope constants and compared in the same clock (DSP, then a 28-bit carry chain), and the shot scan
picked a lane's p through a 16-way multiplexer, added it to a 52-bit running sum and compared that
with the threshold, 20 logic levels in one clock. The lane now registers the products and compares
in the next clock (the same latency: the compare moved into the stage that had room), and the scan
keeps the *remainder* (threshold minus the sum so far), so each clock is one compare and one
subtraction side by side, with the lanes' p shifted past instead of selected. That gave +0.5 ns.
The margin left is all wiring: the reset reaching every register and the coefficients driving the
DSPs' inputs across the chip.

The open-source estimate (guide 31) had said 196 DSP, 88 RAMB36, about 31k LUT and worst paths near
9 ns: right on the memories, 30 % high on LUTs, and, as guide 31 warns, it did not see the two
paths Vivado found. The board itself hasn't been run yet.

## 88.13 Try it

- Run `examples/grover8.qasm` with `--fpg 10` and watch the marked cell brighten round by round,
  then fade if you run it too long: Grover overshoots after about (π/4)√N rounds.
- Run `qft.qasm`, then add the inverse QFT and watch the colours unwind back to a single cell.
- Change the teleport example's starting state and check that qubit 2's bar follows it.
- Make the state 17 qubits by storing amplitudes in 16 bits instead of 18: is block floating point
  still good enough? `qs_model.py`'s `W` and the fidelity test will tell you before the RAM does.
- Add a two-qubit gate unit (a 4x4 matrix on quadruples): fewer passes for a swap or a controlled
  rotation, at the cost of a different banking rule. What would the fold have to guarantee?
