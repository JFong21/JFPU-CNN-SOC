# Hardware network threat detector: a passive sniffer that matches every TCP/UDP payload against
# up to 256 regex rules at once (bit-parallel shift-and, 1024 positions), TCP streams across
# segments, rules loaded over UDP without rebuilding the FPGA, no CPU. docs/learn/79.
#
#   make model        compiler + model self-test: vs Python re and Hyperscan (~5 s)
#   make test         engine block tests, alert for alert against the model (~1 min)
#   make oracle       the RTL against Hyperscan (own reassembler) and Suricata 7 on the same traffic
#   make board        the whole board top in simulation with a Python PC on its RMII pins (~1 min)
#   make tap          (root) ids_load.py, ids_alerts.py and tcpreplay on Linux's own network stack
#                     through a TAP device wired to the board simulation (~10 s)
#   make cov          test + board with Verilator line/toggle coverage, then the report
#   make lint         Verilator -Wall lint of the board top
#   make formal       SymbiYosys: shift-and step == reference NFA, capture ring, alert framing
#   make est          open-source size/timing estimate (needs study/timing/setup.sh tools)
#   make pcap         a demo pcap for tcpreplay: build/demo.pcap
PY ?= python3
NET = ../netstack/rtl/net_pkg.sv ../netstack/rtl/rmii_rx.sv ../netstack/rtl/rmii_tx.sv \
      ../netstack/rtl/net_rx.sv ../netstack/rtl/net_engine.sv ../netstack/rtl/net_ram.sv \
      ../netstack/rtl/net_stack.sv

.PHONY: model test oracle board tap cov cov-report lint formal est pcap
model:
	cd model && $(PY) ids_model.py

test:
	$(PY) -m pytest -q dv/test_ids.py

oracle:
	$(PY) -m pytest -q -rs dv/test_oracle.py

board:
	$(PY) -m pytest -q dv/test_board.py

tap:
	$(PY) -m pytest -q -rs dv/test_tap.py

cov:
	rm -rf dv/build/cov
	IDS_VCOV=1 $(PY) -m pytest -q dv/test_ids.py dv/test_board.py
	$(MAKE) --no-print-directory cov-report

cov-report:
	$(PY) ../dv/scripts/cov_report.py dv/build/cov/*.dat

lint:
	verilator --lint-only -Wall -Wno-UNUSEDPARAM -Wno-PINCONNECTEMPTY -Wno-DECLFILENAME -Wno-UNOPTFLAT $(NET) \
	    $$(sed 's#^#rtl/#' rtl/ids.f) board/nexys_a7_ids_top.sv ../dv/tb/xilinx_stubs.sv \
	    --top-module nexys_a7_ids_top 2>&1 | grep -v xilinx_stubs | grep '%' || true

# sby file:task; the step proofs are one clock (the step is combinational), "broken" is a cover
# showing a match goes wrong without the layout rule
FORMAL = step/step.sby:seg64 step/step.sby:multi16 step/step.sby:multi32 step/step.sby:broken \
         cap/cap.sby:prove cap/cap.sby:cover ctl/ctl.sby:prove ctl/ctl.sby:cover
formal:
	@for t in $(FORMAL); do f=formal/$${t%%:*}; k=$${t##*:}; \
	  if (cd $$(dirname $$f) && sby -f $$(basename $$f) $$k 2>&1 | grep -q "DONE (PASS"); \
	  then echo "PASS $$t"; else echo "FAIL $$t"; exit 1; fi; done

est:
	cd .. && bash ids/scripts/est.sh

pcap:
	mkdir -p build && $(PY) host/ids_traffic.py rules/demo.rules build/demo.pcap --flows 40 --udp 40
