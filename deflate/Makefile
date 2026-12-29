# Hardware gzip compressor: a PC sends a file over Ethernet, the board sends back a .gz file.
#
#   make model      the Python model's self-test (gunzip round trips, sizes against gzip -6, ~1 s)
#   make test       compressor block tests, byte exact against the model + gunzip (~1 min)
#   make board      the whole board in simulation with a Python PC on the cable: files, lost /
#                   repeated / late datagrams, jobs, a 260 KB file (~40 s; Linux TAP test skipped
#                   unless root)
#   make tap        as root: Linux is the PC (TAP device): ping, host/gz_send.py, gunzip (~10 s)
#   make cov        both with Verilator line/toggle coverage, then the report
#   make lint       Verilator -Wall lint of the board top
#   make est        open-source synthesis estimate (study/timing/deflate/run_deflate.sh, guide 31)
PY ?= python3
NET = ../netstack/rtl/net_pkg.sv ../netstack/rtl/rmii_rx.sv ../netstack/rtl/rmii_tx.sv \
      ../netstack/rtl/net_rx.sv ../netstack/rtl/net_engine.sv ../netstack/rtl/net_ram.sv \
      ../netstack/rtl/net_stack.sv

.PHONY: model test board tap cov cov-report lint est
model:
	cd model && $(PY) dfl_model.py

test:
	$(PY) -m pytest -q dv/test_deflate.py

board:
	$(PY) -m pytest -q dv/test_board.py

tap:
	$(PY) -m pytest -q dv/test_board.py -k tap -rs

cov:
	rm -rf dv/build/cov
	DFL_VCOV=1 $(PY) -m pytest -q dv/test_deflate.py dv/test_board.py
	$(MAKE) --no-print-directory cov-report

cov-report:
	$(PY) ../dv/scripts/cov_report.py dv/build/cov/*.dat

lint:
	verilator --lint-only -Wall -Wno-UNUSEDPARAM -Wno-PINCONNECTEMPTY -Wno-DECLFILENAME -Wno-UNOPTFLAT $(NET) \
	    $$(sed 's#^#rtl/#' rtl/deflate.f) board/nexys_a7_gzip_top.sv ../netstack/dv/xilinx_stubs.sv \
	    --top-module nexys_a7_gzip_top 2>&1 | grep -v xilinx_stubs | grep '%' || true

est:
	bash ../study/timing/deflate/run_deflate.sh
