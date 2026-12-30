# 77. A SAT solver in hardware

`sat/` turns the Nexys A7 into a solver for the most famous hard problem in computer science:
**Boolean satisfiability**. You give it a formula over thousands of true/false variables, and it
either finds values that make the formula true, or proves that no such values exist. The PC
sends the formula over the USB-UART. For Sudokus you don't even need the PC: type the grid on a
USB keyboard, press Enter, and watch the VGA monitor fill in the digits while the solver
guesses, hits contradictions and backs up.

There is no CPU. The solver is the same algorithm that runs inside the software tools chip
designers use every day (MiniSat, CaDiCaL, Kissat): **conflict-driven clause learning**. Here it
is built from block RAMs and one big state machine.

What you'll meet:

- what SAT is, CNF, and why a Sudoku or a "are these two circuits the same?" question is a SAT
  problem
- conflict-driven clause learning: propagation, conflicts, learning, backjumping, restarts
- two watched literals, with the watch lists stored inside the clause headers (no pointers to
  allocate, only fixed memories)
- the VMTF decision queue, and the formal proof that found a stale copy in it
- forgetting learnt clauses: reduction with compaction in place
- trusting an answer you didn't compute: models checked on the PC, and DRAT proofs of UNSAT
- a reference model that the RTL matches decision for decision
- what a clock cycle buys: the solver against CaDiCaL on a PC

![The VGA screen after a solve: the typed Sudoku with the solver's digits in green, its counters on the right](img/sat_vga.png)

## 77.1 The problem

A **CNF formula** (conjunctive normal form) is an AND of **clauses**; each clause is an OR of
**literals**; a literal is a variable or its negation. For example

```
(x1 OR NOT x2) AND (x2 OR x3) AND (NOT x1 OR NOT x3)
```

is satisfied by x1 = 1, x2 = 1, x3 = 0. The question "is there any assignment that makes every
clause true?" is NP-complete: nobody knows an algorithm that is fast on every formula, and if
you find one, you've solved P vs NP. Yet practical solvers handle formulas with millions of
clauses from chip verification, scheduling and planning, because real formulas have structure
a solver can learn.

The file format everyone uses is **DIMACS**: variables are numbers 1..n, a negative number is
a negation, each clause ends with 0.

```
p cnf 3 3
1 -2 0
2 3 0
-1 -3 0
```

Many problems turn into CNF with a little thought (`sat/model/puzzles.py` has the generators):

- **Sudoku**: variable (r, c, d) = "cell (r, c) holds digit d", 729 of them. Each cell holds at
  least one digit (one clause of 9 literals) and at most one (36 clauses of two negated
  literals); each row, column and box holds each digit at least once and at most once; each
  given is a one-literal clause. 11,988 clauses, plus the givens.
- **Pigeonhole**: put n + 1 pigeons in n holes, no two in one hole. Obviously impossible, and
  famously hard for this kind of solver: the proof needs exponentially many steps.
- **Circuit equivalence (a miter)**: build two circuits that should compute the same function
  (a ripple-carry adder and a different adder; `a*b` and `b*a`), XOR their outputs, and ask for
  an input that makes the XOR 1. UNSAT means the circuits are equivalent. Each gate becomes a
  few clauses (the Tseitin encoding: an AND gate y = a AND b is `(-y a) (-y b) (y -a -b)`).
  This is how formal equivalence checkers work, and it is exactly what SymbiYosys hands to its
  solvers when we prove things about our RTL.
- **Factoring**: a multiplier circuit with the product fixed; a satisfying assignment is a
  factorization, UNSAT means the number is prime.

## 77.2 Conflict-driven clause learning

The basic search is the obvious one: pick an unassigned variable, guess a value, and see what
follows. **Unit propagation** does the "what follows": a clause whose literals are all false
except one unassigned literal forces that literal to be true. Propagation repeats until nothing
more follows. Then either every variable has a value (SAT), or some clause has every literal
false: a **conflict**.

A simple backtracking search would undo the last guess and try the other value. CDCL does
something smarter at every conflict:

1. **Analyze** the conflict. Every forced literal remembers the clause that forced it (its
   *reason*). Walking backwards from the conflicting clause through the reasons, the solver
   finds a small set of earlier decisions and facts that together caused the contradiction.
   The standard cut is the **first unique implication point** (1-UIP): stop at the one literal
   of the current decision level that every path to the conflict goes through.
2. **Learn** a new clause that says "not all of these at once". It follows from the formula,
   so adding it changes nothing about the answer, but it stops the solver from ever making the
   same mistake again, in any part of the search.
3. **Backjump**: undo the decisions, not to the last one, but to the level where the learnt
   clause becomes unit, which can skip many levels at once. The learnt clause then propagates
   immediately.

If a conflict happens with no decisions made at all (level 0), the formula is UNSAT.

Around that core sit the heuristics that make it fast in practice:

- **Decisions** go to variables that were involved in recent conflicts (here **VMTF**, below).
- **Phase saving**: a variable is guessed with the value it had last time.
- **Restarts** undo every decision every so often (the Luby sequence: 1, 1, 2, 1, 1, 2, 4, ...
  times 64 conflicts), keeping the learnt clauses. The search resumes in a better place.
- **Reduction**: learnt clauses pile up and slow propagation, so every so often the solver
  forgets about half of them. Clauses with a low **LBD** (literal block distance: how many
  different decision levels their literals came from) are the valuable ones and are kept.

## 77.3 The specification: a Python model the RTL matches event for event

`sat/model/sat_model.py` is the spec. It is a complete CDCL solver in ~400 lines of Python, but
written the way the hardware works: fixed-size arrays instead of lists of lists, literal codes
`2*var + sign`, a stamp counter of exactly 24 bits. It writes a trace: every decision (D),
conflict (K), learnt clause with its LBD and backjump level (L), restart (S), reduction (G) and
stamp renumbering (N). The RTL testbench writes the same trace from the RTL's internal signals,
and every test compares the two line by line, then the answer, the statistics, the value of
every variable and every byte of the proof. A difference shows up at the first event that
differs, not as a wrong answer a million clocks later.

The model itself is checked against a solver I didn't write: CaDiCaL (through `python-sat`)
must agree on SAT/UNSAT for every problem, every SAT model must satisfy every clause, and every
UNSAT proof must pass a proof checker (77.7). `make -C sat model` runs 60 random 3-SAT problems
that way.

The model also decides the corner cases the hardware must get right, because a solver for
anyone's CNF gets anyone's CNF: duplicate literals in a clause are dropped, a clause with both
`x` and `NOT x` is always true and is dropped, an empty clause makes the formula UNSAT at once,
a one-literal clause is a fact at level 0, a literal above the declared variable count is a load
error, and a formula too big for the memories answers MEMORY rather than silently losing clauses.

## 77.4 Clauses in fixed memories

A software solver keeps, for every literal, a growable list of the clauses watching it. Growable
lists are exactly what hardware doesn't have. The trick here: **thread the lists through the
clauses themselves**.

Every clause of two or more literals has an id and a header:

```
  W0, W1   the two watched literals
  N0, N1   the next clause on W0's list, the next clause on W1's list
  start, len, lbd, learnt     where its other literals sit in LITS
```

and `HEAD[lit]` points at the first clause watching `lit`. To walk the list of literal `f`, start
at `HEAD[f]`, look at the clause, and follow N0 if `f` is its W0, else N1. Moving a watch from
`f` to a new literal `q` unlinks the clause from `f`'s list (one write to the previous clause's
N field or to HEAD) and pushes it on the front of `q`'s list (one write to HEAD[q], one to the
clause's own N field). All of it is a handful of memory writes, no allocation, and the memory
sizes are fixed when you build: 4,095 variables, 16,383 clauses, 32,768 literals in LITS on the
board.

Why two watches? A clause can only become unit or conflicting when one of its watched literals
becomes false. So when `x` becomes true, only the clauses watching `NOT x` need a look. For each:

- if the other watch is already true, the clause is fine: **2 clocks** (read the header, see
  the other watch's value);
- else look through the other literals for one that isn't false; if found, it becomes the new
  watch: about **7 clocks + one per literal looked at**;
- else, if the other watch is unassigned, it is forced (an implication); if false, conflict.

Most visits are the first kind. That is the whole reason two watches beat counting false
literals: nothing has to be updated when a variable is unassigned on backjump.

The memories (`sat_core.sv`'s header lists them all) are simple dual-port RAMs with registered
reads, so every read issued in one state is answered in the next. The core's next-state logic
is one `always_comb` over one packed struct of registers, computing the memory addresses for the
next clock as it goes; the `PSCAN` state is a three-stage pipeline that streams the literals of a
clause past the value memory one per clock.

## 77.5 Deciding: VMTF, and what formal found

The decision heuristic is Kissat's **VMTF** (variable move-to-front): all variables sit in one
doubly-linked list, and every variable met during conflict analysis moves to the end with a
fresh **stamp** (a counter that only grows). The decision is the newest unassigned variable. To
find it without walking the whole list, the queue keeps a **search** pointer with the invariant

> every variable newer than search is assigned

so the walk starts at search and goes back to the first unassigned variable. Backjumping keeps
the invariant cheaply: a variable that becomes unassigned moves search to itself if its stamp is
newer. When the 24-bit stamp runs out, the list is renumbered 1, 2, 3, ...

This lives in its own block, `sat_vmtf.sv`, with the list memories outside it. The block's
contract is small enough to prove, so `sat/formal/vmtf/` does: a harness plays the solver
(assigns any variable at any time, unassigns through the queue's port, bumps any variable,
picks), and the properties say that the list stays one ordered doubly-linked list with growing
stamps, that the invariant above holds whenever the queue is idle, and that a pick returns an
unassigned variable with every newer one assigned. `abc pdr` (property-directed reachability, an
unbounded method: it finds an inductive invariant itself) proves it for every run on a queue of
3 variables with 3-bit stamps, small enough that renumbering happens every few bumps.

The first attempt failed in 19 steps, and the RTL was wrong. The queue keeps a copy of search's
stamp in a register (`sstamp`), to compare against without a memory read. Bumping the search
variable itself while it was assigned gave it a new stamp but left the copy at the old one. The
model reads the real stamp, so the RTL and the model disagreed about whether a later unassign
should move search. It never showed in the tests, because the walk then still finds the same
variable (the formal harness confirmed that: with only the pick property, the old RTL passes).
But the stated invariant was false, and the next change to the code could have depended on it.
The fix is one condition: when the bumped variable is search, its copy follows.

`python3 sat/formal/mutate.py` breaks the queue seven ways, including putting that bug back; the
proof catches every one. The proof needs a newer `yosys-abc` than Ubuntu's (its `pdr` lacks an
option SymbiYosys passes), so it uses the native Yosys build from guide 31 and is not in the CI.
It also found a size rule: the queue needs `nv <= 2^STW - 2`, because the bump after a
renumbering takes stamp nv + 1. `sat_core` now refuses to elaborate with a stamp too narrow for
its variable count.

## 77.6 Forgetting

When the learnt clauses reach a limit (2,000 at first, then 1/8 more each time), or LITS or the
clause ids are nearly full, the solver goes back to level 0 and runs a **reduction**: keep the
original clauses, keep learnt clauses with LBD <= 2 ("glue" clauses), keep the newer half of the
rest, and forget the others. Forgetting in fixed memories means **compacting**: the kept clauses
are copied down over the gaps, both their headers and their literals, and then every watch list
is rebuilt from scratch, since the clause ids changed. (Facts at level 0 keep their old reason
ids, which may now point at a different clause. That is harmless: analysis never looks at a
level-0 literal's reason.)

If the memories are still nearly full after that, the reduction runs again without the glue
exception. A multiplier miter needed this: it learns glue clauses faster than anything else,
and without it the solver ran out of room and answered MEMORY.

These tight rounds keep the newer half **rounded down**, so each one forgets at least one learnt
clause. The first version kept the half rounded up: with one learnt clause left
it kept that clause, found the memories still full, and reduced again, forever. The solver never
reached a decision again, so neither the conflict limit nor stop could end it. Random fuzzing of
the model against CaDiCaL found it (problems whose original clauses leave just `nv` free literal
slots), and `make -C sat test` now has such a problem.

With very little room the solver can still **churn**: every learnt clause fills the memories,
every fill means a reduction (a full rebuild of the watch lists) and a restart at level 0, and
the search crawls. The rule that ends it: if the memories are full again fewer than 64 conflicts
(one restart unit) after the last time they were full, **256 times in a row**, the answer is
MEMORY. The model and the RTL keep the same counts (a 7-bit counter set to 64 at a full reduction
and lowered at each conflict, and an 8-bit count of quick refills in a row), so they still agree
event for event. The same test problem used to churn until its conflict limit; it now answers
MEMORY after 256 reductions.

Why 256 in a row and not one: when the original clauses leave room for only a handful of learnt
clauses, one quick refill is normal, and the search often still finishes. The first version of
this rule gave up at the first quick refill. Run on 1,464 random problems in small test
memories, it turned 29 answers the old solver found (some after 22 conflicts) into MEMORY.
With 256 in a row it loses 7 (the ones checked had churned for 900 to 6,600 conflicts before
answering) and still ends 16 searches that only churned until their conflict limit.

## 77.7 Trusting the answer

A solver is software you can't easily review, and this one is hardware I wrote. So neither
answer is taken on trust:

- **SAT** comes with the **model**, the value of every variable. `sat_host.py` checks it against
  every clause of the CNF it sent. (The core checks it too before it answers, walking every
  clause once: a CHECKFAIL answer would mean an RTL bug. It costs about 4 clocks per clause, which
  is most of the time on an easy Sudoku.)
- **UNSAT** comes with a **DRAT proof**: the learnt clauses in order, each of which must follow
  from the formula plus the earlier ones by unit propagation alone (it is "RUP", reverse unit
  propagation), plus the clauses deleted by reductions. The proof ends with the empty clause. The
  binary DRAT format writes a literal as a varint of `2*var + sign`, which is exactly the
  core's literal code, so `sat_drat.sv` is 46 lines. `sat_model.check_drup` is an independent
  forward checker (it shares no code with the solver) and every UNSAT answer in the tests is
  checked with it; standard tools like `drat-trim` read the same files.

## 77.8 The board

```
 USB-UART 1 Mbaud -- sat_link ------+                         +-- sat_vga (640x480)
   L load CNF                       |                         |     grid, variable map,
   S solve / G grid / Y Sudoku      +-- tokens -- sat_core ---+     counters (double dabble)
   X stop / Q progress              |    (loader, CDCL,       +-- 7-segment: conflicts
   R answer + model, D proof bytes, |     VMTF, reduction,    +-- LEDs
   C solve abandoned                |
 USB keyboard (PS/2) -- sat_keys    |     model check)
   grid editing -- sat_sudoku ------+  on-board CNF for the grid
```

- **Loading**: a Sudoku CNF is ~50 KB over the UART, half a second at 1 Mbaud, far longer than
  the solve. So the board encodes Sudokus itself: `sat_sudoku.sv` streams the same 11,988
  clauses as `puzzles.sudoku` from counters, then the givens.
- **Answers** come back as a packet: result, conflicts, decisions, propagations, restarts,
  reductions, clock cycles, then the model as a bitmap. With the proof flag set, proof bytes
  stream out in `D` chunks while the solver works (a FIFO absorbs bursts; the solver waits when
  it is full).
- **Two masters, one solver**: the PC and the board's own keys both start solves, and a few
  races used to freeze the link until reset. Now the board's solve key is ignored while the PC
  is in the middle of a command and for 0.33 ms after its last byte (the gap between an `L` and
  the `S` behind it). PC commands that load the solver or change the grid (`L` `S`
  `Y` `G`) wait in a 256-byte receive buffer while the board's encoder runs: it takes 142.5k
  clocks (1.43 ms, 143 bytes at 1 Mbaud). A new load in the middle of a solve abandons that solve:
  its proof tokens and bytes still on the board are dropped, and a one-byte `C` packet tells
  the PC to throw away the proof bytes it already has, so the next answer's proof is exactly its
  own. Before this, the stale bytes came first and the next proof failed its check.
- **Watching it think**: SW[15:12] slows the search to one clock in 2^(k+5), loading at full
  speed. In the Sudoku view the grid shows the solver's current digits in cyan as it assigns and
  unassigns them; in the CNF view, a 64x64 map shows every variable's value.
- **Keys**: arrows, digits, Enter (solve), Esc (stop), Tab (next built-in grid: easy, hard,
  AI Escargot, Arto Inkala's 2012 puzzle, Golden Nugget, a 17-clue grid, the empty grid, a
  contradiction), F1 (clear). Buttons do the same without a keyboard.

`sat/dv/test_board.py` runs the whole board top on its pins in Verilator: a CNF over the UART
(answer, model and proof checked), Sudokus through the on-board encoder (same answer,
statistics and proof as the model on `puzzles.sudoku`'s CNF), typing a grid on the
keyboard and reading the solved grid and the counters back out of a dumped VGA frame, the
progress and stop commands, and broken input (a literal out of range, too many variables, a solve
with nothing loaded). It also runs the races: a button press during a PC upload, a PC load while
the board's encoder runs, and reloads in the middle of a proof (the next proofs must check).
Without the fixes the first of these gets a Sudoku answer in place of the CNF's.

## 77.9 Speed

`python3 sat/dv/perf.py` counts the simulated clocks (exact) for a set of problems and times
CaDiCaL on the same CNFs on the PC this ran on:

| problem | answer | conflicts | implications | clocks | at 100 MHz | CaDiCaL (PC) |
|---|---|---|---|---|---|---|
| Sudoku "easy" | SAT | 0 | 699 | 50,845 | 0.51 ms | 5.4 ms |
| Sudoku "golden nugget" | SAT | 277 | 23,787 | 910,801 | 9.1 ms | 5.6 ms |
| 12 queens | SAT | 41 | 792 | 49,216 | 0.49 ms | 1.7 ms |
| 8-bit adder miter | UNSAT | 179 | 6,530 | 228,370 | 2.3 ms | 2.2 ms |
| factor 251 (prime) | UNSAT | 137 | 10,251 | 215,277 | 2.2 ms | 1.8 ms |
| pigeonhole 7 in 6 | UNSAT | 1,338 | 16,338 | 2,520,249 | 25 ms | 5.1 ms |
| 5-bit `a*b = b*a` | UNSAT | 2,554 | 180,191 | 8,418,341 | 84 ms | 34 ms |
| random 3-SAT, 100 vars | UNSAT | 4,074 | 113,027 | 7,718,646 | 77 ms | 6.0 ms |

Read the CaDiCaL column with care: it includes Python handing the clauses over (a few
milliseconds for ten thousand clauses), and CaDiCaL does far more than this solver (it simplifies
the formula before and during the search, has better heuristics, and on these small problems
needs fewer conflicts). The honest comparison is per step. The solver spends **35 to 70 clocks
per implication** (0.35-0.7 us at 100 MHz; the pigeonhole problem, with its long learnt clauses,
150). A software solver on a desktop CPU does a propagation step in tens of nanoseconds, roughly
ten times faster. The time goes to waiting: every step of the watch-list
walk is a memory read whose answer decides the next address. Research hardware solvers win by
running many propagation engines in parallel over partitions of the clauses; this one shows the
algorithm, one memory access at a time.

The board's time on an easy Sudoku is mostly the model check (about 4 clocks per clause, 12,000
clauses); a conflict-free solve of an easy grid takes 0.5 ms of which about 0.47 is the check.

## 77.10 Size and timing

`make -C sat est` (the open-source estimate from guide 31) next to Vivado 2023.2 (commit 7c70d24, with the link and churn fixes, 100 MHz):

| | estimate (Yosys, guide 31) | Vivado |
|---|---|---|
| LUTs | ~7,100 (+30 LUT RAM) | 6,590 (+156 LUT RAM) |
| flip-flops | ~3,600 | 3,666 |
| block RAM | 56 RAMB36 + 49 RAMB18 (60% of the chip) | 75 RAMB36 + 12 RAMB18 = 81 tiles (60%) |
| DSP | 1 | 0 |
| worst path | 9.6 ns est (Sudoku encoder's variable number), solver 8.5-8.9 ns | 100 MHz met: WNS +0.170 ns, WHS +0.036 ns |

Most of the block RAM is the clause and literal memories at the board's sizes. Every memory
has one write and one registered read port, so none of them can turn into flip-flops (the
LUT-RAM blind spot of guide 31 doesn't apply). The solver's own worst paths are the clock enable
and memory write enables, 8.5-8.9 ns estimated: inside 10 ns, but the estimate is a few
nanoseconds optimistic once routing is added on big designs (guide 70's chess engine: 9.9 ns
estimated, missed 100 MHz). Here Vivado closed 100 MHz with 0.170 ns to spare (0.340 ns at
a962e75, 0.363 ns at 0da6af1, 0.108 ns at 3a0edeb: placement noise of a few tenths, none of these
changes touched the path). Its worst path is inside the solver: a memory read through four LUTs
into another memory's address pins (clause-header high bits into a watch-list memory), 9.0 ns of
which 67% is routing (at 0da6af1 it was a
clause's length through the literal-address carry chain). The link fixes cost 166 LUTs and 36
LUT RAM (the 256-byte receive buffer). The
margin is thin, so a later change may need the build script's `-clk_mhz 75` (an MMCM makes the
clock; the UART divider, debounce and VGA pixel divider follow).

The first estimate found three slow paths, all outside the solver, all fixed before Vivado ever
saw the design:

- the VGA text panel picked a character from the pixel position, a row's number and a digit,
  through a font ROM, in one clock (38 ns estimated, from the variable count through a
  divide-by-ten). The variable count now goes through the same double-dabble converter as the
  other counters, the row's string or number is registered once a line, and the pixel pipeline
  is one pixel clock deeper (lookups, colour, pins). The grid's cell number (`row * 9 + col`)
  and the thick-line test (`col % 3`, a divider chain: 15 ns) became counters;
- the Sudoku encoder divided its group number by 27 and multiplied by 9 in a DSP (23 ns): the
  digit and unit are now counters that step with the group, `/ 3` and `% 3` of a box number are
  tables, `* 9` is a shift and an add, and a register sits between the encoder and the solver;
- the slow-motion clock enable decoded the speed switches in front of a fanout of every flop
  and memory of the core (12.6 ns): the decode is registered, only `tick OR NOT searching`
  remains.

## 77.11 Run it

```
make -C sat model test board        # model, core (~2 min), board top (~20 s)
make -C sat formal formal-mut       # the VMTF proof and its mutants
make -C sat host                    # PC tool on the model: Sudoku, pigeonhole proof
```

On the board, after `vivado -mode batch -source sat/scripts/build.tcl`:

```
python3 sat/host/sat_host.py problem.cnf --port COM6 --proof p.drat --ref
python3 sat/host/sat_host.py --sudoku golden --port COM6 --show
```

## 77.12 Things to try

1. **Binary clauses on a fast path.** Two-literal clauses are most of a Sudoku. Keep them in
   their own implication lists (no header, no LITS) and count the clocks saved.
2. **Two propagation engines.** Split the clauses in two halves with their own memories and
   walk both watch lists at once. Where do they have to agree?
3. **A faster model check.** The check reads every clause; with the trail it could skip clauses
   that a watched literal already satisfies. How much of the easy-Sudoku time goes away?
4. **Chronological backtracking** (as in modern CaDiCaL): backjump less far when the learnt
   clause's levels are far apart. Change the model first; the tests will tell you where the
   RTL has to follow.
5. **Bigger problems.** The solver's memories take 60% of the block RAM. Which ones grow with
   the clause count, which with the variable count, and what is the largest problem that fits
   if the variable map and the proof FIFO go?
