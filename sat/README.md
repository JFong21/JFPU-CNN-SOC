# sat/ — a Boolean SAT solver in RTL

A CDCL SAT solver built from memories and state machines, with no CPU, for the Nexys A7-100T.
The PC sends any CNF over the USB-UART and gets back SAT with a model (checked on the PC), or
UNSAT with a binary DRAT proof (checked on the PC), or UNKNOWN when a conflict limit or a stop
came first. Sudokus can be typed on a USB keyboard: the board turns the grid into 11,988
clauses itself, solves it, and the VGA monitor shows the grid filling in while the solver
searches (slow it down with SW[15:12] to watch it backtrack).

Guide: [docs/learn/77-sat-solver.md](../docs/learn/77-sat-solver.md).

| | |
|---|---|
| algorithm | conflict-driven clause learning: two watched literals (watch lists inside the clause headers), 1-UIP learning with LBD, VMTF decisions with phase saving, Luby restarts, clause-database reduction with compaction, model self-check, DRAT proof |
| spec | `model/sat_model.py`: the RTL makes the same decisions, conflicts, learnt clauses, restarts and reductions in the same order and writes the same proof bytes |
| sizes (board) | 4,095 variables, 16,383 clauses, 32,768 literals beyond the two watched ones, 24-bit VMTF stamps |
| speed | ~35-70 clocks per implication; Sudokus 0.5-9 ms of search at 100 MHz (`make -C sat` `dv/perf.py`) |
| checks | RTL == model event for event on random k-SAT, Sudokus, pigeonhole, adder/multiplier miters, factoring, queens, colouring; SAT models satisfy every clause; CaDiCaL agrees on SAT/UNSAT; UNSAT proofs pass an independent RUP checker; formal proof of the decision queue |

## Run

```
make -C sat model        # reference model vs CaDiCaL, proofs checked
make -C sat test         # core RTL == model (Verilator)
make -C sat board        # board top on its pins: UART, keyboard, buttons, VGA frame
make -C sat formal       # decision-queue proof (needs study/timing/setup.sh's yosys-abc)
make -C sat host         # the PC tool on the model
python3 sat/dv/perf.py   # clock counts on the benchmarks
```

On the board (after `vivado -mode batch -source sat/scripts/build.tcl`):

```
python3 sat/host/sat_host.py problem.cnf --port COM6 --proof out.drat --ref
python3 sat/host/sat_host.py --sudoku golden --port COM6
```

## Files

| | |
|---|---|
| `model/sat_model.py` | specification and reference model, DIMACS, DRAT parser + RUP checker, CaDiCaL wrapper |
| `model/puzzles.py` | CNF generators: Sudoku (the board's exact encoding), pigeonhole, queens, colouring, adder/multiplier miters, factoring |
| `rtl/sat_core.sv` | the solver: loader, propagation, analysis, learning, restarts, reduction, model check |
| `rtl/sat_vmtf.sv` | the VMTF decision queue (formally proven) |
| `rtl/sat_drat.sv` | proof tokens to binary DRAT bytes |
| `rtl/sat_link.sv` | UART protocol: L load, S solve, G grid, Y Sudoku, X stop, Q progress; R/P/D answers, C abandoned solve |
| `rtl/sat_sudoku.sv` | grid to CNF on the board |
| `rtl/sat_vga.sv`, `sat_keys.sv`, `sat_seg.sv` | VGA view, PS/2 keys, 7-segment |
| `board/nexys_a7_sat_top.sv` | the board top |
| `host/sat_host.py`, `host/sat_proto.py` | PC side |
| `dv/` | Verilator testbenches and pytest suites; `formal/` the decision-queue proof and mutants |
| `scripts/build.tcl`, `scripts/est.sh` | Vivado build; open-source size/timing estimate |
