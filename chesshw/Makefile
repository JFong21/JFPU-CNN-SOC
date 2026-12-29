# Hardware chess computer: legal moves, evaluation and alpha-beta search in RTL (no CPU),
# a VGA board you play on with a USB keyboard, and a UCI link to the PC over the USB-UART.
#
#   make model        the reference model (Python spec + C port) self-tests and the model tests:
#                     legal moves == python-chess, published perft counts, C == Python (~3 min)
#   make test         engine RTL tests against the model: perft, move order, searches with every
#                     iteration's report, node and clock limits (~8 min)
#   make board        the whole board top in simulation on its pins: keyboard game, UART link,
#                     promotion / mate / stalemate screens and the VGA picture (~3 min)
#   make nps          nodes per second of the RTL engine on middle-game positions (~3 min)
#   make pty          the board simulation with its UART on a pseudo-terminal, for host/ch_uci.py
#   make formal       SymbiYosys: attack table == geometric spec, move iterator k-induction (~2 min)
#   make formal-mut   mutants the proofs must catch (~6 min)
#   make cov          engine + board tests with Verilator line/toggle coverage, then the report
#   make lint         Verilator -Wall lint of the board top
#   make est          open-source size/timing estimate (needs study/timing/setup.sh tools)
#   make tables art   regenerate rtl/ch_tables.svh + model/ch_tables.h, rtl/ch_art.svh
PY ?= python3

.PHONY: model test board nps pty formal formal-mut cov cov-report lint est tables art
model:
	cd model && $(PY) ch_model.py
	$(PY) -m pytest -q dv/test_model.py

test:
	$(PY) -m pytest -q dv/test_engine.py

board:
	$(PY) -m pytest -q dv/test_board.py

nps:
	$(PY) dv/measure_nps.py

pty:
	$(PY) dv/run_pty.py

formal:
	@$(PY) ../netstack/formal/run.py ../../chesshw/formal/att/att.sby:prove ../../chesshw/formal/iter/iter.sby:prove

formal-mut:
	$(PY) formal/mutants.py

cov:
	rm -rf dv/build/cov
	CH_VCOV=1 $(PY) -m pytest -q dv/test_engine.py dv/test_board.py
	$(MAKE) --no-print-directory cov-report

cov-report:
	$(PY) ../dv/scripts/cov_report.py dv/build/cov/*.dat

lint:
	verilator --lint-only -Wall -Wno-UNUSEDPARAM -Wno-PINCONNECTEMPTY -Wno-DECLFILENAME -Wno-UNOPTFLAT -Irtl \
	    $$(sed 's#^#rtl/#' rtl/board.f) board/nexys_a7_chess_top.sv \
	    --top-module nexys_a7_chess_top 2>&1 | grep '%' || true

est:
	cd .. && bash chesshw/scripts/est.sh

tables:
	cd model && $(PY) ch_tables.py

art:
	cd gfx && $(PY) ch_art.py
