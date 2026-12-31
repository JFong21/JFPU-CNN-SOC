# dna: a DNA search engine in hardware

The PC loads a reference sequence (a genome of up to 1,048,576 bases) into the Nexys A7 over
Ethernet and then sends short reads (up to 128 bases). For every read, a systolic array of 128
processing elements runs the Smith-Waterman local alignment with affine gaps over the whole
reference, on one or both strands, one reference base a clock at 100 MHz (12.8 billion cell
updates a second at full width). The board traces the best alignment back and answers with the
score, a second-best score, where the match lies and the alignment itself (as CIGAR-like runs).
A VGA monitor shows the counters, a map of where the reads landed along the reference, and the
last alignment letter by letter. All RTL, no CPU. Learning guide:
[docs/learn/83-dna-search.md](../docs/learn/83-dna-search.md).

![the screen after 3,000 reads on 50,000 bases, rendered by the model (the board matches it
pixel for pixel in simulation)](../docs/learn/img/83-screen.png)

| | |
|---|---|
| `model/dn_model.py` | the specification: a bit-exact model of the engine (scan, tracker, window pass, traceback, runs), the datagrams, the counters, the screen |
| `model/dn_fast.c` | the scan and the window pass in C for long references (checked equal to the Python) |
| `model/evaluate.py` | agreement with parasail and Biopython, mapping accuracy on simulated reads, speed; writes `model/results.md` |
| `model/shot.py` | renders the screen picture above |
| `gfx/` | `dn_font.py` and `dn_screen.py` write `rtl/dn_font.svh` and `rtl/dn_screen.svh` (the font, the screen layout) |
| `rtl/` | `dn_pe` (one cell of the array), `dn_array` (128 of them in a chain), `dn_ref` (the reference, 4 bases a byte), `dn_trace` (the traceback), `dn_render` (alignment text), `dn_engine` (the schedule, the tracker, coverage, counters), `dn_cmd` (requests in), `dn_tx` (answers out), `dn_vga`, `dn_core`, `dn_udp` (the stack side and the two clock crossings) |
| `board/`, `constraints/`, `scripts/` | Nexys A7 top (netstack for Ethernet), the Vivado build, the open-source estimate |
| `host/dn_host.py` | loads FASTA, maps FASTA/FASTQ reads (SAM out, optional parasail check of every score), a demo with simulated reads, the counters; `--model` runs the same against the model |
| `dv/` | model tests, the core vs the model bit for bit (answers and VGA frames), the whole board with a PC on its Ethernet pins |
| `../formal/dn_pe/` | k-induction proof that a chain of PEs computes the signed affine-gap recurrences |

Run: `make -C dna model | gen | test | board | formal | demo | lint | est` (see the Makefile
header). Tests need Verilator 5, gcc and `pip install numpy pytest pillow parasail biopython`.

## How good, how fast

From [model/results.md](model/results.md) (`make -C dna` ... `python3 model/evaluate.py`):

- **Scores.** On 3,000 random problems with random scoring, the best score equals parasail's
  (a widely used SIMD Smith-Waterman library) every time, and Biopython's on every problem it
  can score (reads without N). Every alignment the board returns re-scores to the score it
  reports; the few longer than the 896-base traceback window are flagged as clipped.
- **Mapping.** Simulated reads on a random million-base reference (substitutions, short indels,
  both strands) land where they came from; the only misses are short reads with many errors,
  whose best match really is somewhere else. The second-best score tells a user when a hit is
  ambiguous (in repeats).
- **Speed.** A read against the full reference takes 2 x 1,048,832 clocks for both strands, 21
  ms at 100 MHz, whatever the read: ~48 reads a second. With 128-base reads that's 12.8 GCUPS
  (billions of cell updates a second); with 100-base reads 10. One core of a modern CPU running
  parasail's SIMD kernel does 4-9 GCUPS on the same job (score only), so the board is about one
  CPU core's worth: exact, simple, and no faster than a PC. Real read mappers (BWA, minimap2)
  skip almost all of the reference with seeds and run Smith-Waterman only near them.

## How it works

- **The cell.** Each PE holds one base of the read. Reference bases flow down the chain, one a
  clock; PE i works on cell (i, j) while PE i+1 works on (i+1, j-1), the anti-diagonal
  wavefront. Each PE keeps H and E of its row from the last column and gets H and F from the PE
  above: H = max(0, diag + s, E, F), E = max(H_left - (go+ge), E_left - ge), F likewise down
  the column. All values are unsigned with floors at 0, which the formal proof shows changes
  nothing. For 100 MHz the subtractions are done a clock early (a PE keeps E - ge and the three
  possible diagonal terms, and passes H - goe and F - ge down), so a cell is two levels of
  compares.
- **The best cell.** A running (score, row) maximum travels down the chain with the column, so
  the last PE delivers each column's best cell. A tracker keeps the best (s1, where it ends) and
  a second best at least a read length away.
- **Both strands.** A second pass with the reverse complement of the read; the larger best wins.
- **The alignment.** A window pass re-runs the array over the 896 columns before the best end
  and stores each cell's 4 direction bits (where H came from; whether E and F extended or
  opened) in a 1024-word skewed memory: PE i's cell of column j lands at address i + j, so 128
  PEs write one wide word a clock. The traceback walks back from the best cell through the H,
  E and F states, 4 clocks a step, writing runs (=, X, I, D) backwards.
- **Reference memory.** 2^20 bases at 2 bits = 256 KB of block RAM, read 4 bases a byte.
- **Clocks.** The engine and VGA run at 100 MHz; the Ethernet stack at 50 MHz (RMII). Requests
  and answers cross in two asynchronous FIFOs with Gray-coded pointers.
- **Order.** Requests act in order: a write or length change waits while a read is being
  searched, so every answer refers to the reference as it was when its request arrived.

## Board

UDP port 28700 (replies from 28700). Address 192.168.7.10 (or 192.168.7.SW[7:0]); answers ping.
All numbers big-endian.

| request | bytes | answer |
|---|---|---|
| write | 'D' 'N' 'W' 0, first base (4, a multiple of 4), then up to 1400 bytes of 4 bases each (A0 C1 G2 T3, first base in bits 7:6) | 'D' 'N' 'a' 'W', first base (4), bytes (2) |
| length | 'D' 'N' 'L' 0, number of bases (4); also clears the coverage map | 'D' 'N' 'a' 'L', length (4), 0 (2) |
| query | 'D' 'N' 'Q' flags (bit 0 forward, bit 1 reverse, bit 2 no alignment), id (2), match 0-15, mismatch, gap open, gap extend, N penalty (0-31 each), m (1-128), region start (4), region length (4, 0 = to the end), then m letters (anything but ACGT is N) | result |
| stats | 'D' 'N' 'S' | 'D' 'N' 's' + 16 counters (4 bytes each) |

Result: 'D' 'N' 'r', flags (bit 0 found, 1 reverse strand, 2 clipped by the window, 3 runs
truncated, 4 aligned), id (2), score (2), second best (2), reference start (4), reference end
(4), read start, read end (1 each, along the strand that matched), engine clocks (4), number of
runs (2), then runs of 2 bytes: op (2 bits: 0 '=', 1 'X', 2 'I', 3 'D') and length (14 bits).
Counters: datagrams, bad datagrams, reference bytes, reference length, queries, results, good
hits (score >= half of a perfect match), cells (2 words), busy clocks, the last query's clocks,
clipped, clocks the parser waited, frames the stack dropped, config (128 << 16 | 896), capacity.
Bad datagrams (wrong type, sizes or ranges) are counted and dropped without an answer.

SW8: 7-segment shows the last query's engine clocks instead of queries | good hits; BTNC held
shows the last score. LED0/1 Ethernet frames in/out, LED2 a query answered, LED3 a good hit,
LED4 the engine busy, LED15..8 the IP's last octet.

Vivado 2023.2 (ec3d605): 100 MHz engine met, WNS +0.021 ns (PE to next PE, H - goe through two
compare levels, 13 levels, 54% route), WHS +0.016 ns; 50 MHz stack +4.749 ns; bus skew on the
Gray pointers met (worst +8.58 ns of 10); 42,829 LUT (68%), 22,269 FF, 83.5 of 135 BRAM, 0 DSP;
~14 min build. The margin is thin: the cell is the limit on every build (+0.047 ns on 970a411,
same RTL). Before the retiming the cell missed by 14 ps. Board not run yet (DNA-07).
