# Hardware Wi-Fi (802.11a/g OFDM) receiver: the whole receive chain in RTL, no CPU, on the
# Nexys A7 with baseband samples from the PC over Ethernet (the board has no radio).
#
#   make model        the test transmitter vs the standard's published example and figures, the
#                     receiver model's error rates, carrier offsets and false alarms (~30 s)
#   make units        the FFT block vs the model and numpy (~5 s)
#   make test         front end and the whole receiver core vs the model, bit for bit: all 8 rates,
#                     weak packets, 1..4095-octet frames, back to back, throughput (~2 min)
#   make board        the whole board top with a PC on its Ethernet pins (~1 min)
#   make cov          core + board tests with Verilator line/toggle coverage, then the report
#   make lint         Verilator -Wall lint of the board top
#   make est          open-source size/timing estimate (needs study/timing/setup.sh tools)
#   make tables       regenerate rtl/wf_tables.svh from model/wf_model.py
PY ?= python3
NET = ../netstack/rtl/net_pkg.sv ../netstack/rtl/rmii_rx.sv ../netstack/rtl/rmii_tx.sv \
      ../netstack/rtl/net_rx.sv ../netstack/rtl/net_engine.sv ../netstack/rtl/net_ram.sv \
      ../netstack/rtl/net_stack.sv

.PHONY: model units test board cov cov-report lint est tables
model:
	cd dv && $(PY) -m pytest -q test_model.py

units:
	cd dv && $(PY) -m pytest -q test_units.py

test:
	cd dv && $(PY) -m pytest -q test_front.py test_rx.py

board:
	cd dv && $(PY) -m pytest -q test_board.py

cov:
	rm -rf dv/build/cov
	cd dv && WF_VCOV=1 $(PY) -m pytest -q test_front.py test_rx.py test_board.py
	$(MAKE) --no-print-directory cov-report

cov-report:
	$(PY) ../dv/scripts/cov_report.py dv/build/cov/*.dat

lint:
	verilator --lint-only -Wall -Wno-UNUSEDPARAM -Wno-PINCONNECTEMPTY -Wno-DECLFILENAME -Wno-UNOPTFLAT \
	    -Wno-WIDTHEXPAND -Wno-GENUNNAMED $(NET) -Irtl $$(sed 's#^#rtl/#' rtl/wifi.f) board/nexys_a7_wifi_top.sv \
	    ../netstack/dv/xilinx_stubs.sv --top-module nexys_a7_wifi_top 2>&1 | grep -v xilinx_stubs | grep '%' || true

est:
	cd .. && bash wifi/scripts/est.sh

tables:
	cd model && $(PY) gen.py
