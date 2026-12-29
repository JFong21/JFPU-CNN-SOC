# Market data engine: a MoldUDP64 / ITCH-style feed in, order books, top of book out, latency.
#
#   make model        the Python reference model's self-test (book == simulated exchange, ~2 s)
#   make test         engine block tests, byte exact against the model (~2 min)
#   make board        the whole board top in simulation, a Python exchange + PC on the RMII pins:
#                     full line rate, paced, 10% loss with re-requests (~1 min)
#   make cov          both with Verilator line/toggle coverage, then the report
#   make lint         Verilator -Wall lint of the board top
#   make tap          (root) md_feed.py + md_watch.py on Linux's network stack, through a TAP
#                     device wired to the board simulation (~10 s)
#   make formal       SymbiYosys: parser k-induction proof + order book BMC (~6 min)
#   make formal-slow  parser cover (~30 min) and the book induction attempt
PY ?= python3
NET = ../netstack/rtl/net_pkg.sv ../netstack/rtl/rmii_rx.sv ../netstack/rtl/rmii_tx.sv \
      ../netstack/rtl/net_rx.sv ../netstack/rtl/net_engine.sv ../netstack/rtl/net_ram.sv \
      ../netstack/rtl/net_stack.sv

.PHONY: model test board tap cov cov-report lint formal formal-slow
model:
	cd model && $(PY) md_model.py

test:
	$(PY) -m pytest -q dv/test_mde.py

board:
	$(PY) -m pytest -q dv/test_board.py

tap:
	$(PY) -m pytest -q -rs dv/test_tap.py

cov:
	rm -rf dv/build/cov
	MDE_VCOV=1 $(PY) -m pytest -q dv/test_mde.py dv/test_board.py
	$(MAKE) --no-print-directory cov-report

cov-report:
	$(PY) ../dv/scripts/cov_report.py dv/build/cov/*.dat

lint:
	verilator --lint-only -Wall -Wno-UNUSEDPARAM -Wno-PINCONNECTEMPTY -Wno-DECLFILENAME -Wno-UNOPTFLAT $(NET) \
	    $$(sed 's#^#rtl/#' rtl/mde.f) board/nexys_a7_mde_top.sv ../netstack/dv/xilinx_stubs.sv \
	    --top-module nexys_a7_mde_top 2>&1 | grep -v xilinx_stubs | grep '%' || true

formal:
	@$(PY) ../netstack/formal/run.py ../../mde/formal/rx/rx.sby:prove ../../mde/formal/book/book.sby:bmc

formal-slow:
	@$(PY) ../netstack/formal/run.py ../../mde/formal/rx/rx.sby:cover ../../mde/formal/book/book.sby:prove
