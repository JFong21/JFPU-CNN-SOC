# Hardware key-value store: a memcached server (UDP text protocol) in RTL, values in DDR2, no CPU.
#
#   make model       the reference model's self-test (~1 s)
#   make memcached   the model against a real memcached 1.6 (apt memcached), answer for answer (~1 min)
#   make test        engine block tests: every answer and all of DDR2 == the model (~4 min)
#   make board       the whole board top with a Python PC on its RMII pins: mixed traffic, a client
#                    restart, latency and throughput into dv/build/perf.txt (~3 min)
#   make tap         (root) kv_client.py, memccp --udp and memcaslap -U on Linux's network stack,
#                    through a TAP device wired to the board simulation; answers == real memcached
#   make formal      k-induction proofs of the UDP framing (kv_tx) and request slots (kv_rx) (~30 s)
#   make lint        Verilator -Wall lint of the board top
#   make est         open-source size/timing estimate (needs study/timing/setup.sh tools)
PY ?= python3
NET = ../netstack/rtl/net_pkg.sv ../netstack/rtl/rmii_rx.sv ../netstack/rtl/rmii_tx.sv \
      ../netstack/rtl/net_rx.sv ../netstack/rtl/net_engine.sv ../netstack/rtl/net_ram.sv \
      ../netstack/rtl/net_stack.sv
DDR = ../rtl/ddr/async_fifo.sv ../rtl/ddr/ddr_bridge.sv ../rtl/ddr/mig_ui_model.sv

.PHONY: model memcached test board tap formal lint est
model:
	cd model && $(PY) kv_model.py

memcached:
	$(PY) -m pytest -q dv/test_memcached.py

test:
	$(PY) -m pytest -q dv/test_kvs.py

board:
	$(PY) -m pytest -q dv/test_board.py

tap:
	$(PY) -m pytest -q -rs dv/test_tap.py

formal:
	$(MAKE) --no-print-directory -C ../formal kvs

lint:
	verilator --lint-only -Wall -Wno-UNUSEDPARAM -Wno-PINCONNECTEMPTY -Wno-DECLFILENAME -Wno-UNOPTFLAT $(NET) \
	    $$(sed 's#^#rtl/#' rtl/kvs.f) $(DDR) board/nexys_a7_kv_top.sv ../dv/tb/xilinx_stubs.sv \
	    --top-module nexys_a7_kv_top 2>&1 | grep -v 'xilinx_stubs\|mig_ui_model' | grep '%' || true

est:
	cd .. && bash kvs/scripts/est.sh
