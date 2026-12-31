# 82. An LDPC error-correcting decoder in hardware

`ldpc/` turns the Nexys A7 into the error-correcting half of a radio receiver. The PC takes a
picture, protects it with the same LDPC code that 802.11n Wi-Fi uses (5G's data channel uses
the same kind of code), pushes it through a simulated noisy radio link, and sends what the
receiver would have heard over Ethernet. The board repairs every codeword in RTL, with no CPU,
and shows the damaged picture and the repaired one side by side on a VGA monitor, with live
counts of what it fixed.

What you'll meet:

- why radios need error correction, and how to describe a noisy channel: **BPSK**, Gaussian
  noise, **Eb/N0**, and the receiver's **soft values** (log-likelihood ratios)
- **parity checks** and the **Tanner graph**, and what makes a code "low-density"
- **quasi-cyclic** codes: a big sparse matrix built from shifted identity blocks, the trick
  that makes LDPC practical in hardware
- encoding with the **dual-diagonal** parity part
- decoding by passing messages: **belief propagation**, its cheap approximation **min-sum**,
  the **offset** that repairs min-sum's over-confidence, and the **layered** schedule that
  halves the iterations
- fixed point: how few bits a soft value needs
- the hardware: 81 check lanes, one rotator for every shift, messages kept compressed, two
  banks and two slots so loading, decoding and drawing overlap
- measuring a decoder honestly: error rate against noise, next to a floating-point decoder on
  the same codewords and a published curve

![what the board shows at rate 1/2, Eb/N0 = 1.25 dB, in the middle of the waterfall: left the
channel's hard decisions (13.6% of bits wrong), right the decoded picture (1.1% wrong: 230 of
949 codewords didn't converge in 20 iterations; the rest are perfect). Rendered by the model,
which the board matches bit for bit; codewords per second set to the cable's limit](img/82-screen.png)

![rate 5/6 at 3.5 dB: 2.9% of bits wrong before, 0.03% after](img/82-screen-r56.png)

## 82.1 Noise, and soft values

A radio sends bits as a waveform. In the simplest scheme, **BPSK**, a 0 is sent as +1 and a 1
as -1. The receiver hears y = x + n, where n is Gaussian noise of standard deviation sigma. If
it just decides "positive means 0" (a **hard decision**), some bits come out wrong: at the
noise levels in this chapter, between 1 in 7 and 1 in 55.

Noise is measured as **Eb/N0**, the energy per *information* bit over the noise density, in
dB. "Per information bit" matters: a rate-1/2 code sends two channel bits per information bit,
so each channel bit gets half the energy. Comparing codes at the same Eb/N0 is fair: the code
has to earn back the energy it spends on parity.

A good receiver doesn't throw away *how sure* it is. y = +0.9 is almost certainly a 0;
y = +0.05 could easily be either. The **log-likelihood ratio** LLR = log(P(0)/P(1)) =
2y / sigma^2 says both: the sign is the guess, the size is the confidence. The decoder works
on these **soft values**, which is worth about 2 dB over hard decisions, the same as making
the transmitter 60% more powerful.

## 82.2 Parity checks and LDPC codes

A **parity check** says "these bits add up to an even number". Send 7 information bits plus a
parity bit and a single flip is detected. A code is a set of parity checks, written as a
matrix H: each row is a check, each column a bit, and a word c is a codeword exactly when
H c = 0 (mod 2).

Draw it as a **Tanner graph**: a node for each bit, a node for each check, an edge for each 1
in H. A **low-density parity-check (LDPC)** code has a big H with very few 1s: in the 802.11n
code here, 1944 bits and 972 checks at rate 1/2, but each check involves only 7 or 8 bits and
each bit only 2 to 11 checks. Gallager invented them in 1962; they were forgotten (too hard to
compute then) and rediscovered in the 1990s, when they turned out to come within a fraction of
a dB of Shannon's limit.

## 82.3 Quasi-cyclic codes

A random sparse 972 x 1944 matrix would need a wire for every edge in hardware. The codes in
Wi-Fi and 5G are **quasi-cyclic** instead: H is a small grid of Z x Z blocks (here Z = 81, a
12 x 24 grid at rate 1/2), and every block is either all zero or the identity matrix with its
columns rotated by some amount s. The whole code is described by a table of shifts:

    rate 1/2, first block row:  57 -  -  -  50 -  11 -  50 -  79 -  1  0  -  -  ...
                                (- = zero block; s = identity rotated by s)

That structure is the key to the hardware: the 81 checks of a block row never share a bit, so
they can all be worked on at once, and the 81 bits of a block column move together, rotated by
the block's shift. One block row is called a **layer**. The four rates have 12, 8, 6 and 4
layers, with 7-8, 11, 14-15 and 19-20 blocks each.

The tables are in `ldpc/model/ld_codes.py`, copied from three independent open-source
implementations that agree entry for entry; `make -C ldpc model` also checks one row against
the standard's printed table, the block structure, and the row weights.

**Encoding.** The last part of H (the parity columns) has a **dual-diagonal** shape: each
parity block is linked to the next. So with the information bits known, the first parity block
falls out of the sum of all layers, and each next one from the layer before: back-substitution,
no matrix inversion. The code is **systematic**: the first k bits of the codeword are the
information bits themselves (k = 972, 1296, 1458, 1620).

## 82.4 Decoding by passing messages

Each check knows its bits must add up to even. If a check's other bits are all confident, it
can tell the remaining bit what it must be. That is **belief propagation** (BP): bits send
their current beliefs to their checks; each check sends back, to each of its bits, what the
*other* bits imply about it; every bit adds up what its checks said and its channel value.
Repeat until every check is satisfied.

The check's answer to bit i is, in LLRs, "the product of the other bits' signs, with a
confidence that is roughly the *smallest* of the other bits' confidences" (one doubtful bit
makes the whole check doubtful). Exact BP uses a tanh formula there; **min-sum** uses just the
minimum. Min-sum needs only comparisons, so it is what hardware uses, but it is
over-confident. Subtracting a small **offset** from every magnitude (offset min-sum) recovers
most of the loss.

A trick makes the check node cheap: each check only needs to remember the smallest magnitude,
the second smallest, which bit had the smallest, and the signs. Every bit gets "the minimum of
the others", which is min1 unless it *was* the minimum, in which case min2. This compressed
form (min1, min2, index, signs) is how the hardware stores messages.

**Layered schedule.** Plain BP updates all checks, then all bits. The **layered** schedule
goes layer by layer and updates the bits' totals straight away, so the next layer already sees
the improvement. It converges in about half the iterations. For each layer, for each of its
block columns:

    Q   = APP - R_old          (the bit's belief without this check's last message)
    min1, min2, index, signs over the layer's Q values, offset taken off
    R_new = sign x (min1 or min2)
    APP = Q + R_new            (written straight back)

**Stopping.** After an iteration in which no bit's sign changed and every parity check is
satisfied (H x = 0), the answer is a codeword and won't change: stop. Otherwise stop at the
iteration limit (20 by default, 1 to 64 in each datagram) and report "not converged".

## 82.5 How many bits?

The board's numbers (`ld_model.py`), chosen by simulation (`make -C ldpc tune`):

| | bits | |
|---|---|---|
| channel value | 4 (-7..+7) | LLR rounded at a step of 1.0 |
| APP total | 9 | channel value x 2 at the start (never clips: Q + message fits) |
| Q | 8 | saturating |
| message magnitude | 5 (capped at 31) | offset 1 |

4-bit inputs cost about 0.05 to 0.1 dB against 5-bit ones and halve the datagram. The
quantizer step matters more than you'd think: too small and confident values saturate and look
alike, too large and the weak values all round to 0. Step 1.0 and offset 1 were best at both
rate 1/2 and rate 5/6.

## 82.6 The hardware

```
 Ethernet ─ netstack ─ ld_udp ─ ld_in ─▶ bank 0 ┐      ┌─ slot 0 ┐
  (UDP 28600)          header,  nibbles  bank 1 ┴ ld_dec┴─ slot 1 ┴ ld_out ─▶ frame buffers ─ ld_vga
                       counters  into 81-lane columns   81 lanes   PRBS check,  raw | decoded   + text
```

- **81 lanes.** `ld_dec` works on a whole block at once: 81 check-node units side by side.
- **One rotator, rotated storage.** A layer with shift s needs block column c rotated by s.
  Instead of rotating there and back, the APP memory keeps each block *in the rotation of the
  last layer that wrote it*, and the schedule table (`model/gen.py` -> `rtl/ld_tables.svh`)
  gives the *relative* rotation from that layer to this one. So one 81-lane barrel rotator
  (`ld_rot`, 7 stages of 1, 2, 4 .. 64 lanes, each a true rotation mod 81) is enough; at the
  end each column is rotated home once while it is unloaded.
- **Per layer:** pass A reads each block, rotates it, takes the old message off, saves Q and
  keeps the running min1/min2/index/sign product; pass B computes R_new, writes APP back and
  watches for sign changes and odd parity. About 2d + 7 clocks a layer (d = blocks in it):
  ~245 clocks an iteration at rate 1/2.
- **Messages** are stored compressed: per layer per lane, min1, min2, index and d signs.
- **Two banks** (APP + the raw hard decisions): ld_in fills one while ld_dec decodes the other.
  **Two output slots** of decoded bits: ld_dec unloads into one while ld_out checks and draws
  the other. `ld_ctl` keeps the turns: a bank is full from its last column until it has been
  decoded; the decoder starts only when the slot it will unload into is free, so unloading
  never waits. When the decoder falls behind, ld_udp stops taking datagrams and netstack's two
  receive buffers hold them; beyond that the stack drops them, and counts it.
- **ld_out** either compares the decoded bits with the PRBS-31 test pattern (counting errors
  before and after) or writes both versions of the picture into the frame buffers.
- **ld_vga** draws the two 320 x 240 pictures over a text panel; the numbers are converted to
  decimal one at a time by a shared double-dabble unit.

Speed: at rate 1/2 and 12 iterations a codeword takes ~2,940 clocks (59 us at 50 MHz). The
cable needs ~4,100 clocks to deliver one 980-byte datagram, so whenever the noise is low
enough to need fewer than about 16 iterations, the Ethernet link is the limit.

## 82.7 Checking it

1. **The model on its own** (`make -C ldpc model`): the encoder against the full matrix, the
   generated tables, a plain re-statement of the RTL's rotated-domain schedule against the
   model's decoder, the C copy against the model, the PRBS recurrence, the datagram, the
   screen text.
2. **The RTL against the model**, bit for bit: the decoder alone for every rate and limit
   (`make units`), the whole core with pictures and the VGA pins (`make test`), and the whole
   board top with Ethernet frames on the PHY pins, bad datagrams and overrun (`make board`).
3. **Formal** (`make formal`): k-induction that `ld_ctl` never lets a bank or slot be used
   twice at once and keeps codewords in order (with abstract loader, decoder and output
   models that have the real blocks' timing, including the decoder's registered done), and
   that the rotator really rotates for every r < 81. Five broken copies (mutants) must be
   caught, and are.
4. **The error rate** (`make eval`): the hardware's decoder (the C copy, bit exact) against
   floating-point layered BP with 20 and 50 iterations, on the very same noisy codewords, and
   against a published floating-point curve.

Eb/N0 needed for 1% and 0.1% of codewords wrong (lower is better):

| rate | 1%: board | BP 20 | BP 50 | board behind BP 50 | 0.1%: board | BP 50 |
|---|---|---|---|---|---|---|
| 1/2 | 1.59 dB | 1.44 | 1.34 | 0.25 dB | 1.79 | 1.57 |
| 2/3 | 2.30 dB | 2.18 | 2.14 | 0.16 dB | 2.49 | 2.35 |
| 3/4 | 2.82 dB | 2.75 | 2.71 | 0.11 dB | 3.02 | 2.90 |
| 5/6 | 3.57 dB | 3.50 | 3.44 | 0.12 dB | 3.79 | 3.67 |

![error rates: the board's decoder (solid) against floating-point layered BP with 20 and 50
iterations, and the published points (x)](../../ldpc/model/results.png)

So the 4-bit min-sum decoder costs 0.1 to 0.25 dB against floating-point BP with 50
iterations: the price of comparisons instead of tanh, 4-bit inputs and 20 iterations. The
loss is largest at rate 1/2 (`make tune` is the place to find out why).

Comparing with someone else's curve needs care, because "BP" isn't one thing. The published
curve used here ([tavildar/LDPC](https://github.com/tavildar/LDPC)) looked 0.2-0.3 dB *worse*
than our floating-point BP, which is suspicious until you read its source: it uses the
**flooding** schedule with 20 iterations. Running that same decoder here lands on all 8
published points within the accuracy of reading a plot. That is the real check: our channel,
encoder and BP agree with an independent program. And it shows the layered schedule's worth:
the board's 4-bit layered min-sum is level with (or slightly better than) floating-point
flooding BP at the same 20 iterations.

One more honest note, and a lesson in where an error floor comes from. The first version of
this decoder had 4-bit message magnitudes (capped at 15) and a 7-bit Q. At rate 1/2 its curve
flattened: around 7 in 10,000 codewords at 2.25 dB never converged, and more iterations
barely helped. The first error-rate run hid most of that, because it counted only codewords
with a wrong *information* bit, and most of the stuck ones were wrong only in parity bits; the
screen's NOT CONVERGED counter would have shown them all. Floating-point BP decoded every one
of those codewords, so the code wasn't to blame. Looking inside one: a few weak bits on the
dual-diagonal parity chain, each check holding two of them, so every message they got was the
weaker one's magnitude minus the offset: 0 or 1. Nothing grew, and the decoder sat on that
fixed point forever. Letting messages reach 31 (5 bits, with Q 8 bits and APP 9 so nothing
clips) removed the floor at no cost to the waterfall: 0 stuck codewords in 60,000 at 2.5 dB,
against 35 before. Widening Q alone, or keeping a magnitude of 1 through the offset, didn't
help. Both versions always flagged the stuck codewords as "not converged", so a receiver would
have asked for a resend rather than accepted a wrong codeword. `model/results.md` has the
numbers.

## 82.8 Try it

- `make -C ldpc model test`, then look at `ldpc/model/results.md` and `results.png`.
- Change `STEP`, `OFF` or the widths in `ld_model.py`, run `make tune` and `make eval`, and
  watch the curves move. Make the RTL match (`ld_pkg.sv`) and `make units` tells you when it
  does.
- On the board: `python3 ldpc/host/ld_send.py --picture photo.jpg --ebn0 1.5 --loop`, then
  lower `--ebn0` until the right picture starts to break up: that's the waterfall, live.
  `--ber 0.5:2.5:0.25` measures the curve with the board's own counters.

Ideas for more: measure where the error floor is now (it needs millions of codewords: the C
model on more cores), a different offset per rate, a second decoder core to beat the Ethernet
limit at high noise, 5G NR's base graphs (Z up to 384, lifting sizes chosen per block), normalized min-sum (multiply by 0.75
instead of subtracting), or early termination of hopeless codewords.

References: R. G. Gallager, "Low-Density Parity-Check Codes", MIT Press 1963; D. J. C. MacKay,
"Good Error-Correcting Codes Based on Very Sparse Matrices", IEEE Trans. IT 1999; J. Chen and
M. Fossorier, "Near Optimum Universal Belief Propagation Based Decoding of LDPC Codes", IEEE
Trans. Comm. 2002 (offset/normalized min-sum); D. Hocevar, "A Reduced Complexity Decoder
Architecture via Layered Decoding of LDPC Codes", SiPS 2004; IEEE 802.11-2020 clause 19.3.11.7
(the LDPC matrices).
