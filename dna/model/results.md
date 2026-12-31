# DNA search engine: results

Written by `model/evaluate.py` from the bit-exact model (`dn_model.py`), which the RTL matches
result for result (`make -C dna test`). Scoring is the board's default unless a row says
otherwise: match +2, mismatch -4, gap of length k costs 4 + 2k, N in the read -1.

## 1. Scores against trusted aligners

3000 random problems: references of 20-3,000 bases, reads of 1-128 bases (half of them a damaged
piece of the reference with substitutions, N and indels, half unrelated), two thirds of them
with random scoring (match 1-15, mismatch, gap open, gap extend and N 0-31).

| check | agree |
|---|---|
| best score == parasail `sw_trace_scan_32` (open = go + ge, extend = ge) | 3000 / 3000 |
| best score == Biopython `PairwiseAligner` local (reads without N) | 2388 / 2388 |
| returned alignment re-scores to the reported score and end (not clipped) | 2985 / 2985 |
| alignment clipped by the 896-column window (flagged) | 14 of 2999 found |

A clipped alignment is one longer than the traceback window (896 reference bases): the board
still reports the right score and end, flags the result, and returns the best alignment that
fits. Only scorings with free or near-free gaps make such long alignments from a 128-base read.

## 2. Mapping simulated reads

1,048,576 random bases (the board's whole reference memory). Each read is taken from a random
place, on a random strand, with the given rate of substitutions and of short indels (1-3
bases), and searched on both strands. *Right* means the best hit is on the read's strand and
starts within 8 bases of where the read came from. *Unique* means the second-best score (best
elsewhere, more than a read length away, or the other strand) is lower than the best. *parasail*
counts reads whose best score parasail, run over the whole reference on both strands, also finds.
The *repeats* genome has 10% of it made of 1-3% diverged copies of 20 elements of 1-3 kb.

| genome | read | subst. | indel | right | unique | right of unique | parasail same |
|---|---|---|---|---|---|---|---|
| random | 100 | 1.0% | 0.2% | 200 / 200 | 200 | 200 / 200 | 200 / 200 |
| random | 100 | 3.0% | 1.0% | 200 / 200 | 200 | 200 / 200 | 200 / 200 |
| random | 100 | 8.0% | 2.0% | 200 / 200 | 200 | 200 / 200 | 200 / 200 |
| random | 128 | 3.0% | 1.0% | 200 / 200 | 200 | 200 / 200 | 200 / 200 |
| random | 50 | 3.0% | 1.0% | 200 / 200 | 200 | 200 / 200 | 200 / 200 |
| random | 50 | 12.0% | 3.0% | 198 / 200 | 198 | 198 / 198 | 200 / 200 |
| random | 32 | 5.0% | 1.0% | 198 / 200 | 198 | 198 / 198 | 200 / 200 |
| random | 24 | 5.0% | 1.0% | 195 / 200 | 194 | 192 / 194 | 200 / 200 |
| repeats | 100 | 3.0% | 1.0% | 197 / 200 | 194 | 194 / 194 | 200 / 200 |

Reads that aren't placed right on the random genome have a better-scoring place elsewhere
(short reads with many errors score little, and a million bases hold chance matches), so the
engine is right to report them there; the *unique* flag (second < best) is how a user tells.

## 3. Speed

One read against the full 1,048,576-base reference, both strands, with the alignment.
Board: the engine's schedule at 100 MHz (copy, 2 x (128 + 1,048,576 + 128) columns, the
1,152-column window pass, traceback, screen), checked against the RTL's clock counts by
`dv/test_core.py`. CPU: parasail's fastest score-only kernel (`sw_striped_profile_16`, SIMD,
one core of this container's CPU, best of 5), which finds the score but not the alignment.
Cells are read length x reference length x 2 strands.

| read | board ms | board reads/s | board GCUPS | 1 CPU core ms | reads/s | GCUPS |
|---|---|---|---|---|---|---|
| 32 | 21.0 | 47.6 | 3.2 | 16.2 | 61.8 | 4.1 |
| 64 | 21.0 | 47.6 | 6.4 | 21.1 | 47.3 | 6.4 |
| 100 | 21.0 | 47.6 | 10.0 | 28.7 | 34.8 | 7.3 |
| 128 | 21.0 | 47.6 | 12.8 | 31.5 | 31.7 | 8.5 |

The array's peak is 128 cells a clock = 12.8 GCUPS; a read shorter than 128 leaves PEs idle,
so the board's rate grows with read length while the CPU's SIMD kernel is about flat. The board
takes the same time per read whatever the read: one column per clock. One SIMD core is in the
same range; a many-core PC, or BWA-style seeding that skips almost all of the reference, is far
faster. The engine's worth here is that it's exact (no seeds to miss) and simple, and it's what
hardware aligners (GPU and FPGA ones) build on.
