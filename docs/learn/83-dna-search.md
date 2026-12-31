# 83. A DNA search engine in hardware

`dna/` turns the Nexys A7 into a small sequence aligner, the kind of job at the heart of
genomics. The PC loads a genome of up to a million bases into the board over Ethernet and then
sends short **reads**, the 50-150-letter fragments a DNA sequencer produces. For every read the
board searches the whole genome, on both strands, for the place where the read fits best,
allowing for mismatches and gaps, and answers with the score, the position and the alignment
itself. A VGA monitor shows the counters, where the reads have landed, and the last alignment
letter by letter. It's all RTL, with no CPU: a **systolic array** of 128 small cells running the
**Smith-Waterman** algorithm, one genome letter per clock at 100 MHz.

What you'll meet:

- what sequence alignment is for, and how to score one: matches, mismatches, and **affine
  gaps** (opening a gap costs more than making it longer)
- **dynamic programming**: the Smith-Waterman matrix, the three recurrences (H, E, F) of
  Gotoh's affine-gap version, and why a *local* alignment needs the 0
- the **anti-diagonal wavefront**, and how it maps onto a **systolic array** where each cell
  holds one letter of the read and the genome streams past
- doing the arithmetic in unsigned numbers with floors at 0, and a formal proof that this
  changes nothing
- finding the best cell, a second-best score as a mapping-quality hint, and both strands
- getting the alignment back without storing a 64-megabyte matrix: a **window pass** with a
  skewed direction memory, and a traceback state machine
- the parts around the engine: two clock domains joined by Gray-code FIFOs, a request
  protocol that keeps answers in order, a text-mode VGA screen
- checking it against trusted software (parasail, Biopython), and measuring honestly: about
  one CPU core's worth of speed

![what the board shows after 3,000 simulated reads on a 50,000-base genome (more of them from
one region, the bump in the map). The last read had two substitutions, an unknown base (N), a
3-base deletion and a 2-base insertion, and matched the reverse strand. Rendered by the model,
which the RTL matches pixel for pixel](img/83-screen.png)

## 83.1 Reads, references and alignment

A DNA molecule is a string over four letters: A, C, G, T. The two strands of the double helix
are complementary (A pairs with T, C with G) and run in opposite directions, so a fragment can
come from either strand: read backwards and complemented, `ACCGT` becomes `ACGGT`, its
**reverse complement**.

A sequencer reads millions of short fragments. To know where each came from, you **map** it to
a **reference** genome: find the place where it matches best. It won't match exactly. The
sample's DNA differs from the reference (that's often the point: those differences are the
mutations you're looking for), and the sequencer makes errors: a wrong letter now and then, or
(on some machines) a letter added or skipped. So the question is not "where does this string
occur" but "where does it fit best, allowing for changes", which is **alignment**.

    reference  ...TCGGCCTACTAAGTTTACG-TTCGCACG...
                  ||||||||||.|||||||| ||||||||
    read          TCGGCCTACTCAGTTTACGATTCGCACG

Here one letter differs (a **mismatch**, `.`) and the read has an extra letter (an
**insertion**; a letter missing from the read would be a **deletion**). Insertions and
deletions together are **indels**, shown as gaps `-`.

## 83.2 Scoring an alignment

An alignment gets a score: each match adds `ma` (2 by default), each mismatch subtracts `mi`
(4), and each gap costs something. Real indels are often several letters long (one event, not
three), so a gap of length k costs `go + k*ge`, a big price to open and a small one to extend:
an **affine gap** penalty (default go 4, ge 2, so 6 for one letter, 10 for three). An unknown
letter N in the read costs `mn` (1) whatever it's against. The board takes all five per read:
match 0-15, the others 0-31.

(Libraries disagree on how to write affine gaps. Here, as in BWA, the k-letter gap costs go +
k ge. In parasail the "open" penalty is the cost of the first letter, so its open = go + ge.)

The best alignment is the one with the highest score, and a **local** alignment may use any
piece of the read against any piece of the reference: a read whose last letters are garbage
just leaves them out. That's what we want for mapping.

## 83.3 Smith-Waterman

Trying every alignment is hopeless, but the best alignment ending at a given pair of letters
only depends on the best ones ending just before it. That's **dynamic programming**. Put the
read down the side (row i, m letters) and the reference along the top (column j, n letters).
H(i, j) is the best score of an alignment ending with read letter i against reference letter j.
With Gotoh's affine gaps you need two helpers: E, the best ending in a gap in the read
(moving along the reference), and F, the best ending in a gap in the reference:

    E(i,j) = max(H(i,j-1) - (go+ge),  E(i,j-1) - ge)       open a gap, or extend one
    F(i,j) = max(H(i-1,j) - (go+ge),  F(i-1,j) - ge)
    H(i,j) = max(0,  H(i-1,j-1) + s(i,j),  E(i,j),  F(i,j))

s(i, j) is +ma or -mi (or -mn for an N). The 0 is what makes it **local** (Smith and Waterman,
1981): an alignment that has gone negative is dropped and a new one may start anywhere. The
best local alignment ends at the largest H in the whole matrix. Every cell needs only its left,
upper and upper-left neighbours, and there are m x n cells: a 100-letter read against a
million-letter genome is 100 million cells per strand. A CPU does each in a handful of
instructions, a few hundred million a second per core, or billions with SIMD tricks (parasail's
"striped" kernels). Hardware can do one per cell per clock, as many cells at once as it has
room for.

## 83.4 The wavefront and the systolic array

Which cells can be computed at the same time? Cell (i, j) needs (i, j-1), (i-1, j) and
(i-1, j-1). So all the cells on one **anti-diagonal** (i + j = constant) are independent: they
only need the two anti-diagonals before them. A wave sweeps across the matrix.

The classic hardware for this is a **systolic array** (Kung and Leiserson, 1978: data pulses
through a chain of identical cells like blood through the heart). Each of 128 **processing
elements** (PEs) holds one letter of the read: PE i is row i. The reference flows down the
chain one letter a clock. PE 0 sees reference letter j at clock j, PE 1 at clock j + 1, and so
on: at any clock, PE i is computing cell (i, t - i), and together the PEs compute one
anti-diagonal per clock.

    clock t:   PE0: (0, t)    PE1: (1, t-1)    PE2: (2, t-2)   ...
               ^ reference letter t enters        letters move one PE a clock

Each PE keeps its own row's H and E from the last column (they're "to the left"), and receives
from the PE above, one clock late, H and F of the row above in the same column ("up") plus the
H it had a clock before that ("diagonal"). Nothing is shared beyond the neighbour: wires stay
short however many PEs there are. After the last reference letter, 127 more clocks drain the
wave: n + 128 clocks for n x 128 cells, so a 128-letter read keeps every PE busy and the array
does 128 cells a clock, 12.8 billion a second (**GCUPS**, giga cell updates per second) at
100 MHz. A shorter read leaves PEs idle; a PE past the read's end is switched off and passes H =
F = 0, which can't affect anything below it.

## 83.5 Inside a PE

`dna/rtl/dn_pe.sv` is under 100 lines. The arithmetic is the three max-of-differences above,
but unsigned: every value is 12 bits (the best possible score is 15 x 128 = 1920), and a
subtraction that would go below 0 gives 0. Is that allowed? A negative E or F can never win
against the 0 in H's max, and E and F only feed H and themselves through the same kind of max,
so flooring them at 0 changes no H. The model checks it against the textbook version with
minus-infinity boundaries on random problems, and a formal proof (83.9) shows it for every
input.

Each PE also produces 4 **direction bits** for the traceback: where H came from (0 = it was
the 0, 1 = the diagonal, 2 = E, 3 = F, in that order on ties) and whether E and F came from
extending (only if strictly better than opening). The tie rules don't change any score, but
they decide which of several equal alignments you get, so the RTL, the model and the C copy
must use exactly the same ones, or the alignments would differ while the scores agree.

**Making it fast enough.** Written as above, one clock has to do a subtract-and-floor, then
three compare-and-choose steps in a row, then the column-best compare (83.6): the open-source
estimate put that at about 15 ns, too slow for 100 MHz. Two changes, neither costing a clock of
throughput:

- Every subtraction is done a clock early, on the side. A PE keeps E - ge instead of E, and the
  three possible diagonal terms Hup + ma, Hup - mi and Hup - mn instead of Hup; it sends H - goe
  and F - ge down instead of F. H - goe itself would need a subtraction after H is known, but
  the floor commutes with max: (max(d, E, F) - goe) floored is the same choice made among
  d - goe, E - goe and F - goe, which are computed alongside the compares. So the cell is two
  compares and a choice: E (one compare), then H (three compares side by side: d >= E, F > d,
  F > E).
- The column-best compare moves a clock later: each PE compares the H it registered last clock
  with the best from above, which also arrives a clock later. The best cell comes out of the
  array one clock after the column, which the engine simply waits for.

The estimate dropped to about 7.6 ns, and the array got smaller too (fewer chained
comparators). The formal proof checks the new registers against the textbook values.

A `first` flag travels with the first reference letter of a pass: when a PE sees it, it treats
"left" as zeros. So starting a new pass or a new read needs no clearing clock.

## 83.6 Finding the best

The best cell can be anywhere. Alongside H, each PE passes down a running (score, row) maximum
of its column: the larger of what came from above and its own H, the upper row on ties. The
last PE delivers each column's best cell 128 clocks after the column entered. A tracker then
keeps:

    if s > s1:   if j > j1 + m: s2 = s1      (the old best was far away: now it's second)
                 s1, i1, j1 = s, i, j        (the best score and where it ends)
    elif j > j1 + m and s > s2:  s2 = s      (a different place nearly as good)

s2, the best score at least a read length away from the best, is a cheap **mapping quality**
hint: if s2 equals s1 the read fits two places equally well (it comes from a repeat), and the
position means little. Real mappers compute a probability from the same idea.

For the other strand the engine runs the whole pass again with the read's reverse complement
loaded into the PEs. The reverse strand wins only if strictly better; the loser's best becomes
the second best if it's higher.

## 83.7 Getting the alignment back

The score is not enough: you want to see the mismatches and gaps. Software keeps the whole
matrix of direction bits and walks back from the best cell. Here that would be 128 x 1,048,576
x 4 bits = 64 MB, far more than the FPGA's 600 KB of block RAM.

The trick: the alignment ends at column j1 and can't start very far before it. A 128-letter
read can only span many more than 128 reference letters through long gaps in the read, and
every gap letter costs ge while a match only earns ma. So once the scan pass knows j1, a
**window pass** runs the array again over just the columns j1 - 895 to j1 (starting fresh at
the window's edge) and this time stores the direction bits. If the window cuts the true
alignment short, the last column's best comes out below s1, and the result is flagged as
**clipped** (the board then returns the best alignment that fits). The window always holds the
alignment when ma x m <= ge x (896 - m), so with the default scoring no read can be clipped;
only near-free gaps make it happen.

Storing them is its own puzzle. At each clock the 128 PEs produce cells of 128 different
columns (they're on an anti-diagonal). The direction memory is 1024 words of 128 x 4 bits, and
PE i's cell of window column j goes to address i + j: a **skewed** layout. Every clock, all
128 PEs write one wide word, each into its own 4-bit lane, at an address shifted by its row.
Reading cell (i, j) back is just lane i of word i + j.

The traceback (`dn_trace.sv`) is a small state machine with three states, matching H, E and F:

    H: direction 1 -> '=' or 'X' (letters equal or not), go diagonal;  2 -> state E;  3 -> state F;
       0 -> done
    E: 'D' (a deletion from the read), go left, stay in E if this E was an extension
    F: 'I' (an insertion in the read), go up, stay in F likewise

It takes 4 clocks a step (one memory read, its latency, decide, write), writes the operations
backwards into a run buffer, merging repeats into runs like `60M3D30M2I27M` in CIGAR terms (the
board sends = and X separately), and finally a renderer turns them into the three lines of
text on the screen.

## 83.8 Around the engine

- **The reference.** 2 bits a letter, 4 letters a byte: 1,048,576 letters in 256 KB of block
  RAM. The engine reads a byte and shifts letters out. The PC writes it in 1,400-byte pieces.
- **One query.** The engine copies the read and its scoring out of the request buffer, loads
  the PEs (128 clocks, shifting letters down the chain), scans both strands, picks the winner,
  runs the window pass and the traceback, renders the text, and hands the result to the
  answer serializer: 2 x (n + 256) + ~1,700 clocks, 21 ms for a million letters.
- **Two clocks.** The Ethernet stack (`netstack/`) runs at the RMII's 50 MHz; the engine and
  VGA at 100 MHz. Requests and answers cross in two asynchronous FIFOs whose pointers are in
  Gray code (one bit changes per step, so a pointer caught mid-change is either the old or the
  new value, never garbage; guide 45 has the details), and the counters cross the same way.
- **Order.** A write or a length change waits while a query is pending or being searched, so
  every answer is about the reference as it was when the query arrived, and the PC can stream
  queries and new references without waiting.
- **The screen.** 80 x 30 characters from an 8 x 8 font with doubled rows, a layout generated
  by a Python script (`gfx/dn_screen.py`, the same table the model uses to draw it), decimal
  numbers by double dabble (one shared converter, round robin), and a coverage plot: each good
  hit adds one to the bin of its position, green for the forward strand, pink for reverse.

## 83.9 How it's checked

1. **The model is the specification.** `dna/model/dn_model.py` describes every integer the
   engine produces, ties included. Its column update is checked against a textbook
   Smith-Waterman (signed, minus infinity, no floors) on random problems with random scoring,
   and a C copy (for million-letter references) against the Python.
2. **Trusted software.** The scores are compared with **parasail** (a widely used SIMD
   alignment library) and **Biopython**'s pairwise aligner; every alignment the engine returns
   is re-scored letter by letter and must give the reported score and end.
3. **The RTL against the model, bit for bit.** `dv/test_core.py` runs the core in Verilator
   with random references, reads, scorings, regions and strands, edge cases (a 1-letter read,
   a zero match score, an empty region, a region at the very end, no reference, a clipped
   window, a write arriving while queries wait), bad datagrams of every kind, queries piling up
   behind a busy engine, a full 2^20-letter reference, and captured VGA frames; every answer and every pixel must
   equal the model's. `dv/test_board.py` does the same through the whole board top, with a
   simulated PC on the Ethernet pins (ARP, UDP, both clocks).
4. **A formal proof of the array.** `formal/dn_pe/` puts a chain of PEs next to a "shadow"
   chain that computes the textbook recurrences in signed arithmetic, fed the same arbitrary
   inputs (any read, scoring, reference stream with gaps and restarts), and proves by
   k-induction, for chains of 2, 3 and 4 PEs, that H always equals the textbook value, the
   early subtractions (E - ge, H - goe, F - ge, the diagonal terms) equal the textbook values
   minus the same, floored at 0, and the direction bits agree wherever a traceback could look.
   Six deliberate bugs ("mutants": a wrong tie rule, a missing restart, an N scored like a
   letter, a switched-off PE leaking F, two wrong selects) are each caught
   (`formal/mutate.py`). (A 5-PE chain no longer proves within 30 minutes since the retiming;
   one PE talks only to its neighbours, so 4 already covers every pairing.)

## 83.10 Results

From `dna/model/results.md` (`python3 dna/model/evaluate.py`):

- **Agreement.** 3,000 random problems with random scoring: the best score equals parasail's
  3,000 times out of 3,000, and Biopython's on all 2,388 it can score; every unclipped
  alignment re-scores correctly, and the 14 clipped ones (all with near-free gaps) are flagged.
- **Mapping.** On a random million-letter genome, 100- and 128-letter reads with up to 8%
  substitutions and 2% indels all land where they came from, on the right strand (200 of 200
  in each test). Short reads with many errors sometimes really do fit better somewhere else:
  195 of 200 at 24 letters, 198 of 200 at 50 letters with 12% substitutions. On a genome where
  10% is diverged copies of repeated elements, 197 of 200 land right and the second-best score
  flags 6 as ambiguous. parasail, run over the whole genome, finds the same best score for every
  read.
- **Speed.** 21 ms a read, both strands, any read length: 12.8 GCUPS for 128-letter reads,
  10 for 100. One core of this container's CPU running parasail's fastest SIMD kernel does
  about 4-9 GCUPS on the same job (score only, no alignment). So the board is worth about one
  CPU core: what it shows is how the hardware works, not a speed record. Real mappers (BWA,
  minimap2) first look up short exact **seeds** in an index and run Smith-Waterman only around
  them, thousands of times faster; FPGA and GPU genomics accelerators use arrays like this one
  for that last step, with many arrays side by side.

## 83.11 Try it

    make -C dna model test board formal      # the checks (~5 min)
    make -C dna demo                         # the PC program against the model
    python3 dna/host/dn_host.py --model map reads.fq --ref genome.fa --both --check --sam out.sam

On the board: build with `dna/scripts/build.tcl`, plug in Ethernet and VGA, give the PC
192.168.7.1, then `python3 dna/host/dn_host.py demo`, or load a real genome (a bacterial
plasmid or a virus fits; the E. coli genome at 4.6 million letters doesn't) and map reads from
a FASTQ file.

Things to try:

- Change the scoring per read (`--match`, `--gap-open`...) and watch how the alignments of
  reads with indels change; set the gap extension to 0 to see clipping.
- Two arrays side by side would scan both strands at once (twice the speed for +100% PEs);
  where does the board run out of room? Run `make -C dna est`.
- Real mappers start from seeds. A k-mer index of the reference in DDR2 could restrict each
  read's scan to a few windows: how fast would that be, and what would it miss?
