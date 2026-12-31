# ldpc: an LDPC error-correcting decoder in hardware

The PC encodes a picture with the LDPC code of 802.11n Wi-Fi (n = 1944 bits, rates 1/2, 2/3,
3/4 and 5/6; 5G NR's data channel uses the same kind of quasi-cyclic LDPC code), sends it
through a simulated noisy radio link and sends the receiver's soft values over Ethernet. The
Nexys A7 decodes every codeword in RTL, with no CPU, and shows the damaged picture (the
channel's hard decisions) and the repaired one side by side on a VGA monitor, with live
counters: codewords a second, average iterations, bits corrected, codewords that didn't
converge, and, for the built-in test pattern, bit errors before and after. Learning guide:
[docs/learn/82-ldpc-decoder.md](../docs/learn/82-ldpc-decoder.md).

| | |
|---|---|
| `model/ld_codes.py` | the 802.11n base matrices (Z = 81, copied from three public implementations that agree entry for entry), the parity-check matrix, the systematic encoder |
| `model/ld_model.py` | the specification: a bit-exact model of the decoder (layered offset min-sum, 4-bit inputs), the datagram, the test pattern, the pictures, the board's counters and the VGA screen |
| `model/gen.py` | writes `rtl/ld_tables.svh`, the decoder's schedule (which block, how far to rotate) |
| `model/ld_fast.c`, `model/ber.py` | the same fixed-point decoder in C (checked equal to the model) next to floating-point layered belief propagation; error rate against Eb/N0, writes `model/results.md` and `results.png` |
| `rtl/` | `ld_in` (soft values into 81-lane columns), `ld_dec` (the decoder: 24 APP block memories x 2 banks, one 81-lane rotator, 81 check-node units, compressed messages), `ld_rot`, `ld_ctl` (whose turn each bank and slot is), `ld_out` (checks the test pattern, writes pictures), `ld_fbuf`, `ld_vga`, `ld_core`, `ld_udp` (datagrams in, statistics out) |
| `board/`, `constraints/`, `scripts/` | Nexys A7 top (netstack for Ethernet), the Vivado build, the open-source estimate |
| `host/ld_send.py` | sends pictures (looping, fresh noise each time) or runs an error-rate curve on the board; reads the board's counters |
| `dv/` | model, decoder, core and whole-board tests against the model |
| `../formal/ld_ctl/`, `../formal/ld_rot/` | k-induction proof of the bank and slot turns; proof that the rotator rotates |

Run: `make -C ldpc model | gen | units | test | board | formal | eval | tune | lint | est`
(see the Makefile header). Tests need Verilator 5 and `pip install numpy pytest pillow
matplotlib`; `eval` and the model tests compile `model/ld_fast.c` with gcc.

## Error rate

`make eval` (`model/ber.py`): BPSK on white Gaussian noise, Eb/N0 per information bit, random
codewords, every decoder on the same noisy codewords, each point until the hardware decoder
saw 200 codeword errors or 100,000 codewords. "hw" is the board's decoder bit for bit (4-bit
inputs, layered offset min-sum, at most 20 iterations); BP 50 is floating-point layered belief
propagation with up to 50 iterations, about the best a practical decoder of this code does.

| rate | Eb/N0 for 1% codeword errors: hw | BP 20 | BP 50 | hw behind BP 50 | at 0.1%: hw | BP 50 | behind |
|---|---|---|---|---|---|---|---|
| 1/2 | 1.59 dB | 1.44 | 1.34 | 0.25 dB | 1.79 | 1.57 | 0.22 dB |
| 2/3 | 2.30 dB | 2.18 | 2.14 | 0.16 dB | 2.49 | 2.35 | 0.14 dB |
| 3/4 | 2.82 dB | 2.75 | 2.71 | 0.11 dB | 3.02 | 2.90 | 0.12 dB |
| 5/6 | 3.57 dB | 3.50 | 3.44 | 0.12 dB | 3.79 | 3.67 | 0.13 dB |

The 4-bit hardware decoder gives up 0.11 to 0.25 dB against floating-point BP with 2.5 times
the iterations, the most at rate 1/2. Against a published curve for the same codes
([tavildar/LDPC](https://github.com/tavildar/LDPC), floating-point *flooding* BP with 20
iterations): the same flooding decoder run here lands on its 8 points within the accuracy of
reading the plot, which cross-checks the channel, the encoder and the BP here against an
independent program; the hardware decoder is level with that published curve or slightly
better, because the layered schedule needs about half the iterations of flooding. An earlier
version with 4-bit messages had an error floor at rate 1/2 (about 7 in 10,000 codewords not
converged at 2.25 dB, where BP fixed all of them): stuck fixed points of the integer decoder,
not of the code. 5-bit messages took it away (results.md, "Error floor"); the points below
0.1% rest on few errors. Every table, the published comparison and the notes:
[model/results.md](model/results.md), curves: [model/results.png](model/results.png).

## How it works

- **The code.** 802.11n's parity-check matrix is a 12 x 24 (rate 1/2) to 4 x 24 (rate 5/6)
  grid of 81 x 81 blocks, each either zero or the identity shifted by a number in the table.
  Encoding is back-substitution on the dual-diagonal parity part.
- **The decoder.** Layered offset min-sum: each block row (layer) is a set of 81 independent
  parity checks. For each layer the decoder reads every block column it touches (7 to 20),
  rotates it by the layer's shift, takes the old message away, finds the smallest and second
  smallest magnitudes and the sign product (with an offset of 1), and writes the new
  estimates back, still rotated: the schedule table gives the rotation relative to the last
  layer that wrote the column, so one rotator is enough. Messages are kept compressed (min1,
  min2, index, signs): 4-bit channel values, 9-bit estimates, 8-bit Q, message magnitudes of
  5 bits capped at 31.
- **Stopping.** After an iteration with no sign change and every parity check satisfied, or
  at the iteration limit (1-64 from the datagram, 20 by default).
- **Speed.** About 2d + 7 clocks a layer: ~245 clocks an iteration at rate 1/2, so 12
  iterations take ~2,940 clocks (59 us) at 50 MHz. A codeword takes ~4,100 clocks on the
  100 Mbit/s wire, so above the waterfall (a few iterations a codeword) the cable is the limit.
  Two banks let the next codeword load while one decodes; two output slots let the decoder
  unload while the last one is checked and drawn. When the decoder falls behind, ld_udp holds
  the next datagram in the stack, and the stack drops what it can't hold (counted).
- **The pictures.** 320 x 240, 12-bit colour, sent as a bit stream: codeword i carries bits
  i x k onwards. The board keeps the hard decisions and the decoded bits in two frame
  buffers (6-bit half-pixels, so every rate's k divides evenly).

## Board

UDP port 28600, one codeword a datagram (980 bytes): 'L' 'D', flags (bit 1: test pattern),
rate | iterations << 2, codeword number (16 bits), sequence number (16), then 1944 values, two
4-bit values a byte, the even bit in the high nibble. Test pattern: PRBS-31 seeded from the
sequence and codeword numbers (`ld_model.prbs_seed`). Port 28601 answers 'Q' with 18 counters
(`ld_send.py --stats`). Address 192.168.7.10 (or 192.168.7.SW[7:0]). SW8: 7-segment shows not
converged | bit errors after instead of codewords | codewords a second; BTNC held shows the
last codeword's clock count. LED2 blinks per codeword, LED3 when one didn't converge, LED4
while the decoder works. Clock 50 MHz.

Vivado 2023.2 (22eafdf): 50 MHz met, WNS +3.197 ns (RMII input), worst internal +3.355 ns
(ld_dec state -> 2,767 clock enables of the per-lane registers, 96% routing: duplicate or
register that enable first if the clock goes up), WHS +0.030 ns; 20,139 LUT, 12,232 FF, 74 of
135 BRAM, 1 DSP; ~9 min build. Board not run yet (LDPC-08).
Those numbers are from before the review's wider messages (5-bit, Q 8, APP 9): rebuild.
