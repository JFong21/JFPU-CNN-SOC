# Boolean SAT solver in RTL (no CPU): CDCL with watched literals, 1-UIP learning, VMTF decisions,
# Luby restarts, clause-database reduction and DRAT proofs. CNFs over the USB-UART, Sudokus typed
# on a USB keyboard, VGA view of the search. docs/learn/77-sat-solver.md.
#
#   make model     the reference model self-test (60 random 3-SAT vs CaDiCaL, proofs checked)
#   make test      core RTL vs the model event for event: random k-SAT, Sudokus, benchmarks,
#                  reductions, renumbering, loader edge cases, limits and stop (~15 min)
#   make board     the whole board top on its pins: CNF over the UART, Sudoku on the board,
#                  keyboard + buttons + VGA frame, progress/stop/errors (~5 min)
#   make formal    proof of the decision queue (sat/formal, abc pdr; needs study/timing tools)
#   make formal-mut  mutants the proof must catch (~10 min)
#   make host      the PC tool on the model: a Sudoku and a pigeonhole UNSAT with its proof
#   make lint      Verilator -Wall lint of the board top
#   make est       open-source size/timing estimate (needs study/timing/setup.sh tools)
#   make puzzles   regenerate rtl/sat_puzzles.svh from model/puzzles.py
PY ?= python3

.PHONY: model test board formal formal-mut host lint est puzzles
model:
	cd model && $(PY) sat_model.py

test:
	$(PY) -m pytest -q dv/test_core.py

board:
	$(PY) -m pytest -q dv/test_board.py

formal:
	$(MAKE) -C formal

formal-mut:
	cd formal && $(PY) mutate.py

host:
	$(PY) host/sat_host.py --sudoku golden --model --ref
	$(PY) -c "import sys; sys.path.insert(0, 'model'); import puzzles as z, sat_model as m; \
	    open('/tmp/sat_php6.cnf', 'w').write(m.write_dimacs(*z.pigeonhole(6)))"
	$(PY) host/sat_host.py /tmp/sat_php6.cnf --model --ref --proof /tmp/sat_php6.drat

lint:
	verilator --lint-only -Wall -Wno-UNUSEDPARAM -Wno-PINCONNECTEMPTY -Wno-DECLFILENAME -Wno-UNOPTFLAT \
	    -Irtl -I../chesshw/rtl -DSAT_NO_MMCM $$(sed 's#^#rtl/#' rtl/board.f) \
	    ../chesshw/rtl/ch_uart.sv ../synth/rtl/sy_ps2.sv board/nexys_a7_sat_top.sv \
	    --top-module nexys_a7_sat_top 2>&1 | grep '%' || true

est:
	cd .. && bash sat/scripts/est.sh

puzzles:
	$(PY) scripts/gen_puzzles.py
